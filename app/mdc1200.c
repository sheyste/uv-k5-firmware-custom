/* Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

#ifdef ENABLE_MDC

#include <string.h>

#include "ARMCM0.h"
#include "app/mdc1200.h"
#include "audio.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "misc.h"
#include "settings.h"

#define MDC_TX_BIT_TICKS 39870u
#define MDC_FEC_K        7u

uint16_t gMDC_RX_ID = 0;
uint8_t  gMDC_RX_OP = 0;
uint8_t  gMDC_RX_ARG = 0;
uint8_t  gMDC_RX_Timeout_500ms = 0;

static const uint8_t mdc_sync[5]     = { 0x07u, 0x09u, 0x2Au, 0x44u, 0x6Fu };
static const uint8_t mdc_sync_xor[5] = { 0xFBu, 0x72u, 0x40u, 0x99u, 0xA7u };

static uint8_t      mdc_rx_buf[5 + (MDC_FEC_K * 2)];
static unsigned int mdc_rx_buf_idx = 0;

static struct {
	uint8_t      bit;
	uint8_t      xor_bit;
	uint64_t     shift_reg;
	unsigned int bit_count;
	unsigned int stage;
	unsigned int data_index;
	uint8_t      data[MDC_FEC_K * 2];
} mdc_rx_state;

static uint16_t MDC_ScaleFreq(const uint16_t freq)
{
	return (uint16_t)((((uint32_t)freq * 1353245u) + (1u << 16)) >> 17);
}

static uint16_t MDC_ComputeCRC(const uint8_t *pData, unsigned int len)
{
	uint16_t crc = 0x0000u;

	for (unsigned int i = 0; i < len; i++) {
		crc ^= pData[i];
		for (unsigned int j = 0; j < 8; j++) {
			if (crc & 1u)
				crc = (crc >> 1) ^ 0x8408u;
			else
				crc >>= 1;
		}
	}

	return crc ^ 0xFFFFu;
}

static void MDC_XorModulation(uint8_t *data, unsigned int size)
{
	uint8_t prev_bit = 0;

	for (unsigned int i = 0; i < size; i++) {
		const uint8_t in = data[i];
		uint8_t out = 0;
		for (int bit_num = 7; bit_num >= 0; bit_num--) {
			const uint8_t new_bit = (in >> bit_num) & 1u;
			if (new_bit != prev_bit)
				out |= (uint8_t)(1u << bit_num);
			prev_bit = new_bit;
		}
		data[i] = out ^ 0xFFu;
	}
}

static void MDC_EncodePacket(uint8_t packet[19], uint8_t op, uint8_t arg, uint16_t unit_id)
{
	memcpy(packet, mdc_sync, sizeof(mdc_sync));

	uint8_t *p = packet + sizeof(mdc_sync);
	p[0] = op;
	p[1] = arg;
	p[2] = (uint8_t)((unit_id >> 8) & 0xFFu);
	p[3] = (uint8_t)(unit_id & 0xFFu);

	const uint16_t crc = MDC_ComputeCRC(p, 4);
	p[4] = (uint8_t)(crc & 0xFFu);
	p[5] = (uint8_t)((crc >> 8) & 0xFFu);
	p[6] = 0x00u;

	// Rate-1/2 K=7 convolutional encoder
	uint8_t shift_reg = 0;
	for (unsigned int i = 0; i < MDC_FEC_K; i++) {
		const uint8_t bi = p[i];
		uint8_t bo = 0;
		for (unsigned int bit_num = 0; bit_num < 8; bit_num++) {
			shift_reg = (uint8_t)((shift_reg << 1) | ((bi >> bit_num) & 1u));
			bo |= (uint8_t)((((shift_reg >> 6) ^ (shift_reg >> 5) ^ (shift_reg >> 2) ^ (shift_reg >> 0)) & 1u) << bit_num);
		}
		p[MDC_FEC_K + i] = bo;
	}

	// 16x7 bit interleaver (112 bits)
	uint8_t interleaved[112];
	for (unsigned int i = 0, k = 0; i < (MDC_FEC_K * 2); i++) {
		const uint8_t b = p[i];
		for (unsigned int bit_num = 0; bit_num < 8; bit_num++) {
			interleaved[k] = (b >> bit_num) & 1u;
			k += 16;
			if (k >= sizeof(interleaved))
				k -= sizeof(interleaved) - 1;
		}
	}
	for (unsigned int i = 0, k = 0; i < (MDC_FEC_K * 2); i++) {
		uint8_t b = 0;
		for (int bit_num = 7; bit_num >= 0; bit_num--) {
			if (interleaved[k++])
				b |= (uint8_t)(1u << bit_num);
		}
		p[i] = b;
	}

	MDC_XorModulation(packet, 19);
}

static void MDC_ErrorCorrection(uint8_t *data8)
{
	uint8_t shift_reg = 0;
	uint8_t syn = 0;

	for (int i = 0; i < (int)MDC_FEC_K; i++) {
		const uint8_t bi = data8[i];
		for (int bit_num = 0; bit_num < 8; bit_num++) {
			shift_reg = (uint8_t)((shift_reg << 1) | ((bi >> bit_num) & 1u));
			const uint8_t b = ((shift_reg >> 6) ^ (shift_reg >> 5) ^ (shift_reg >> 2) ^ (shift_reg >> 0)) & 1u;
			syn = (uint8_t)((syn << 1) | (((b ^ (data8[i + MDC_FEC_K] >> bit_num)) & 1u) ? 1u : 0u));

			unsigned int k = 0;
			if (syn & 0x80u) k++;
			if (syn & 0x20u) k++;
			if (syn & 0x04u) k++;
			if (syn & 0x02u) k++;

			if (k >= 3u) {
				int ii = i;
				int bn = bit_num - 7;
				if (bn < 0) {
					bn += 8;
					ii--;
				}
				if (ii >= 0)
					data8[ii] ^= (uint8_t)(1u << bn);
				syn ^= 0xA6u;
			}
		}
	}
}

static bool MDC_DecodeData(uint8_t *data8)
{
	uint8_t encoded[MDC_FEC_K * 2];
	uint8_t deinterleaved[MDC_FEC_K * 2 * 8];

	for (unsigned int i = 0, k = 0; i < 16u; i++) {
		for (unsigned int m = 0; m < MDC_FEC_K; m++) {
			const unsigned int n = (m * 16u) + i;
			deinterleaved[k++] = (data8[n >> 3] >> ((7u - n) & 7u)) & 1u;
		}
	}

	for (unsigned int i = 0, m = 0; i < (MDC_FEC_K * 2); i++) {
		uint8_t b = 0;
		for (unsigned int k = 0; k < 8u; k++) {
			if (deinterleaved[m++])
				b |= (uint8_t)(1u << k);
		}
		data8[i] = b;
	}

	memcpy(encoded, data8, sizeof(encoded));
	MDC_ErrorCorrection(data8);

	uint16_t crc1 = MDC_ComputeCRC(data8, 4);
	uint16_t crc2 = (uint16_t)(((uint16_t)data8[5] << 8) | data8[4]);
	if (crc1 == crc2)
		return true;

	// Single coded-bit retry
	for (unsigned int bit = 0; bit < sizeof(encoded) * 8u; bit++) {
		memcpy(data8, encoded, sizeof(encoded));
		data8[bit >> 3] ^= (uint8_t)(1u << (bit & 7u));
		MDC_ErrorCorrection(data8);

		crc1 = MDC_ComputeCRC(data8, 4);
		crc2 = (uint16_t)(((uint16_t)data8[5] << 8) | data8[4]);
		if (crc1 == crc2)
			return true;
	}

	return false;
}

static bool MDC_ProcessRXData(const uint8_t *buffer, unsigned int size)
{
	for (unsigned int index = 0; index < size; index++) {
		const uint8_t rx_byte = buffer[index];
		for (int bit = 7; bit >= 0; bit--) {
			mdc_rx_state.bit = (rx_byte >> bit) & 1u;
			mdc_rx_state.xor_bit = (mdc_rx_state.xor_bit ^ mdc_rx_state.bit) & 1u;
			mdc_rx_state.shift_reg = (mdc_rx_state.shift_reg << 1) | mdc_rx_state.xor_bit;
			mdc_rx_state.bit_count++;

			if (mdc_rx_state.stage == 0u) {
				if (mdc_rx_state.bit_count >= 40u) {
					uint64_t sync_nor = 0x07092A446FULL ^ mdc_rx_state.shift_reg;
					uint64_t sync_inv = (0xFFFFFFFFFFULL ^ 0x07092A446FULL) ^ mdc_rx_state.shift_reg;
					unsigned int nor_count = 0;
					unsigned int inv_count = 0;
					for (unsigned int i = 40u; i > 0u; i--, sync_nor >>= 1, sync_inv >>= 1) {
						nor_count += (unsigned int)(sync_nor & 1u);
						inv_count += (unsigned int)(sync_inv & 1u);
					}
					if ((40u - nor_count) >= 32u || (40u - inv_count) >= 32u) {
						mdc_rx_state.data_index = 0;
						mdc_rx_state.bit_count  = 0;
						mdc_rx_state.stage      = 1u;
					}
				}
				continue;
			}

			if (mdc_rx_state.bit_count < 8u)
				continue;

			mdc_rx_state.bit_count = 0;
			mdc_rx_state.data[mdc_rx_state.data_index++] = (uint8_t)(mdc_rx_state.shift_reg & 0xFFu);

			if (mdc_rx_state.data_index < sizeof(mdc_rx_state.data))
				continue;

			const bool ok = MDC_DecodeData(mdc_rx_state.data);
			const uint8_t op  = mdc_rx_state.data[0];
			const uint8_t arg = mdc_rx_state.data[1];
			const uint16_t id = (uint16_t)(((uint16_t)mdc_rx_state.data[2] << 8) | mdc_rx_state.data[3]);
			memset(&mdc_rx_state, 0, sizeof(mdc_rx_state));

			if (ok) {
				gMDC_RX_OP  = op;
				gMDC_RX_ARG = arg;
				gMDC_RX_ID  = id;
				return true;
			}
		}
	}

	return false;
}

void MDC1200_EnableRX(bool bEnable)
{
	BK4819_WriteRegister(BK4819_REG_70, 0x0000);
	if (bEnable) {
		BK4819_WriteRegister(BK4819_REG_72, MDC_ScaleFreq(1200u));
		BK4819_WriteRegister(BK4819_REG_58,
			(1u << 13) | // FFSK 1200/1800 TX
			(7u << 10) | // FFSK 1200/1800 RX
			(3u << 8)  | // 0xAA preamble
			(1u << 1)  | // FFSK 1200/1800 RX BW
			(1u << 0));  // FSK enable
		BK4819_WriteRegister(BK4819_REG_5A, 0x7240);
		BK4819_WriteRegister(BK4819_REG_5B, 0x99A7);
		BK4819_WriteRegister(BK4819_REG_5C, 0x5625);
		BK4819_WriteRegister(BK4819_REG_5E, (64u << 3) | 1u);
		BK4819_WriteRegister(BK4819_REG_5D, ((MDC_FEC_K * 2u) - 1u) << 8);

		const uint16_t reg59 = (1u << 3); // 4-byte sync, 0-byte preamble
		BK4819_WriteRegister(BK4819_REG_59, (1u << 15) | (1u << 14) | reg59);
		BK4819_WriteRegister(BK4819_REG_59, (1u << 12) | reg59);
	} else {
		BK4819_WriteRegister(BK4819_REG_58, 0x0000);
		BK4819_WriteRegister(BK4819_REG_59, 0x0000);
	}
	mdc_rx_buf_idx = 0;
	memset(&mdc_rx_state, 0, sizeof(mdc_rx_state));
}

void MDC1200_SolveRX(uint16_t interrupt_bits)
{
	const bool rx_sync = (interrupt_bits & BK4819_REG_02_FSK_RX_SYNC) != 0;
	const bool rx_fifo = (interrupt_bits & BK4819_REG_02_FSK_FIFO_ALMOST_FULL) != 0;
	const bool rx_done = (interrupt_bits & BK4819_REG_02_FSK_RX_FINISHED) != 0;

	if (!rx_sync && !rx_fifo && !rx_done)
		return;

	const bool rx_sync_neg = (BK4819_ReadRegister(BK4819_REG_0B) & (1u << 7)) != 0;

	if (rx_sync) {
		mdc_rx_buf_idx = 0;
		for (unsigned int i = 0; i < sizeof(mdc_sync_xor); i++)
			mdc_rx_buf[mdc_rx_buf_idx++] = (uint8_t)(mdc_sync_xor[i] ^ (rx_sync_neg ? 0xFFu : 0x00u));
	}

	if (rx_fifo) {
		const uint16_t count = BK4819_ReadRegister(BK4819_REG_5E) & 7u;
		for (uint16_t i = 0; i < count; i++) {
			const uint16_t data = BK4819_ReadRegister(BK4819_REG_5F) ^ (rx_sync_neg ? 0xFFFFu : 0x0000u);
			if (mdc_rx_buf_idx < sizeof(mdc_rx_buf))
				mdc_rx_buf[mdc_rx_buf_idx++] = (uint8_t)(data & 0xFFu);
			if (mdc_rx_buf_idx < sizeof(mdc_rx_buf))
				mdc_rx_buf[mdc_rx_buf_idx++] = (uint8_t)(data >> 8);
		}

		if (mdc_rx_buf_idx >= sizeof(mdc_rx_buf)) {
			if (MDC_ProcessRXData(mdc_rx_buf, mdc_rx_buf_idx)) {
				gMDC_RX_Timeout_500ms = 20;
				BACKLIGHT_TurnOn();
				gUpdateDisplay        = true;
			}
			mdc_rx_buf_idx = 0;
		}
	}

	if (rx_done) {
		const uint16_t reg59 = BK4819_ReadRegister(BK4819_REG_59) &
			(uint16_t)~((1u << 15) | (1u << 14) | (1u << 12) | (1u << 11));
		BK4819_WriteRegister(BK4819_REG_59, (1u << 15) | (1u << 14) | reg59);
		BK4819_WriteRegister(BK4819_REG_59, (1u << 12) | reg59);
	}
}

void MDC1200_SendPacket(uint8_t op, uint8_t arg, uint16_t unit_id)
{
	uint8_t packet[19];
	MDC_EncodePacket(packet, op, arg, unit_id);

	const uint16_t saved_reg30 = BK4819_ReadRegister(BK4819_REG_30);
	const bool speaker_was_enabled = gEnableSpeaker;
	uint16_t saved_reg47 = 0;

	BK4819_EnterTxMute();

	if (gEeprom.MDC_SIDE_TONE) {
		saved_reg47 = BK4819_ReadRegister(BK4819_REG_47);
		AUDIO_AudioPathOn();
		gEnableSpeaker = true;
		BK4819_SetAF(BK4819_AF_BEEP);
	}

	BK4819_WriteRegister(BK4819_REG_70,
		BK4819_REG_70_ENABLE_TONE1 | (96u << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));

	const uint16_t reg71_1200 = MDC_ScaleFreq(1200u);
	const uint16_t reg71_1800 = MDC_ScaleFreq(1800u);
	BK4819_WriteRegister(BK4819_REG_71, reg71_1800);

	BK4819_EnableTXLink();
	BK4819_ExitTxMute();

	const uint32_t bit_ticks_q8 = MDC_TX_BIT_TICKS << 8;
	const uint32_t reload       = SysTick->LOAD + 1u;
	const uint32_t primask      = __get_PRIMASK();
	uint32_t acc_q8 = 0;
	uint8_t cur_bit = 0;

	__disable_irq();
	uint32_t last = SysTick->VAL;

	#define MDC_TX_SEND_SYMBOL(sym) do { \
		const uint8_t bit = (uint8_t)(sym); \
		if (bit != cur_bit) { \
			BK4819_WriteRegister(BK4819_REG_71, bit ? reg71_1200 : reg71_1800); \
			cur_bit = bit; \
		} \
		acc_q8 += bit_ticks_q8; \
		while (acc_q8 >= 256u) { \
			const uint32_t now = SysTick->VAL; \
			const uint32_t elapsed = (last >= now) ? (last - now) : (last + reload - now); \
			last = now; \
			const uint32_t elapsed_q8 = elapsed << 8; \
			if (elapsed_q8 >= acc_q8) { \
				acc_q8 = 0; \
				break; \
			} \
			acc_q8 -= elapsed_q8; \
		} \
	} while (0)

	// Normal Motorola preamble: 20 symbols @ 1800 Hz, 33 symbols @ 1200 Hz
	for (unsigned int s = 0; s < 20u; s++)
		MDC_TX_SEND_SYMBOL(0u);
	for (unsigned int s = 0; s < 33u; s++)
		MDC_TX_SEND_SYMBOL(1u);

	for (unsigned int byte_idx = 0; byte_idx < sizeof(packet); byte_idx++) {
		for (int bit_idx = 7; bit_idx >= 0; bit_idx--)
			MDC_TX_SEND_SYMBOL((packet[byte_idx] >> bit_idx) & 1u);
	}

	#undef MDC_TX_SEND_SYMBOL

	if (!primask)
		__enable_irq();

	BK4819_EnterTxMute();
	BK4819_WriteRegister(BK4819_REG_70, 0x0000);
	BK4819_WriteRegister(BK4819_REG_30, saved_reg30);

	if (gEeprom.MDC_SIDE_TONE) {
		BK4819_WriteRegister(BK4819_REG_47, saved_reg47);
		if (!speaker_was_enabled)
			AUDIO_AudioPathOff();
		gEnableSpeaker = speaker_was_enabled;
	}

	BK4819_ExitTxMute();
}

void MDC1200_SendID(bool bPreId)
{
	MDC1200_SendPacket(
		MDC1200_OP_PTT_ID,
		bPreId ? MDC1200_ARG_PRE_ID : MDC1200_ARG_POST_ID,
		gEeprom.MDC_ID);
}

#endif
