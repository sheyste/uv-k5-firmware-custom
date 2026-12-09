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
#include "driver/bk4819.h"
#include "misc.h"
#include "settings.h"

#define MDC_TX_BIT_TICKS 39870u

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
	static const uint8_t sync[5] = { 0x07u, 0x09u, 0x2Au, 0x44u, 0x6Fu };
	memcpy(packet, sync, sizeof(sync));

	uint8_t *p = packet + sizeof(sync);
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
	for (unsigned int i = 0; i < 7; i++) {
		const uint8_t bi = p[i];
		uint8_t bo = 0;
		for (unsigned int bit_num = 0; bit_num < 8; bit_num++) {
			shift_reg = (uint8_t)((shift_reg << 1) | ((bi >> bit_num) & 1u));
			bo |= (uint8_t)((((shift_reg >> 6) ^ (shift_reg >> 5) ^ (shift_reg >> 2) ^ (shift_reg >> 0)) & 1u) << bit_num);
		}
		p[7 + i] = bo;
	}

	// 16x7 bit interleaver (112 bits)
	uint8_t interleaved[112];
	for (unsigned int i = 0, k = 0; i < 14; i++) {
		const uint8_t b = p[i];
		for (unsigned int bit_num = 0; bit_num < 8; bit_num++) {
			interleaved[k] = (b >> bit_num) & 1u;
			k += 16;
			if (k >= sizeof(interleaved))
				k -= sizeof(interleaved) - 1;
		}
	}
	for (unsigned int i = 0, k = 0; i < 14; i++) {
		uint8_t b = 0;
		for (int bit_num = 7; bit_num >= 0; bit_num--) {
			if (interleaved[k++])
				b |= (uint8_t)(1u << bit_num);
		}
		p[i] = b;
	}

	MDC_XorModulation(packet, 19);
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
