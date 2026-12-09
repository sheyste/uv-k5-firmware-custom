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

#include "app/mdc1200.h"
#include "audio.h"
#include "driver/bk4819.h"
#include "driver/system.h"
#include "misc.h"
#include "settings.h"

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

static void MDC_EncodeData(uint8_t op, uint8_t arg, uint16_t unit_id, uint8_t out[14])
{
	uint8_t raw[14];

	raw[0] = op;
	raw[1] = arg;
	raw[2] = (uint8_t)((unit_id >> 8) & 0xFFu);
	raw[3] = (uint8_t)(unit_id & 0xFFu);

	const uint16_t crc = MDC_ComputeCRC(raw, 4);
	raw[4] = (uint8_t)(crc & 0xFFu);
	raw[5] = (uint8_t)((crc >> 8) & 0xFFu);
	raw[6] = 0x00u;

	// Rate-1/2 K=4 systematic convolutional encoder: G2(D) = 1 + D^2 + D^3
	uint8_t csr = 0;
	for (unsigned int i = 0; i < 7; i++) {
		uint8_t ecc = 0;
		for (unsigned int j = 0; j < 8; j++) {
			const uint8_t bit = (raw[i] >> j) & 1u;
			csr = (uint8_t)(((csr << 1) | bit) & 0x0Fu);
			const uint8_t parity = (uint8_t)(((csr >> 0) ^ (csr >> 2) ^ (csr >> 3)) & 1u);
			ecc |= (uint8_t)(parity << j);
		}
		raw[7 + i] = ecc;
	}

	// Bit interleaver across 14 bytes (112 bits)
	memset(out, 0, 14);
	unsigned int m = 0;
	unsigned int k = 0;
	for (unsigned int i = 0; i < 14; i++) {
		for (unsigned int j = 0; j < 8; j++) {
			if ((raw[i] >> j) & 1u)
				out[m] |= (uint8_t)(0x80u >> k);
			if (++m >= 14) {
				m = 0;
				k++;
			}
		}
	}
}

void MDC1200_SendPacket(uint8_t op, uint8_t arg, uint16_t unit_id)
{
	uint8_t encoded[14];
	MDC_EncodeData(op, arg, unit_id, encoded);

	// 5-byte MDC1200 sync is 07 09 2A 44 6F:
	// first 4 bytes go in REG_5A/REG_5B, 5th byte (0x6F) + 14 data bytes = 15 bytes in TX FIFO
	const uint16_t words[8] = {
		(uint16_t)((0x6Fu << 8) | encoded[0]),
		(uint16_t)((encoded[1] << 8) | encoded[2]),
		(uint16_t)((encoded[3] << 8) | encoded[4]),
		(uint16_t)((encoded[5] << 8) | encoded[6]),
		(uint16_t)((encoded[7] << 8) | encoded[8]),
		(uint16_t)((encoded[9] << 8) | encoded[10]),
		(uint16_t)((encoded[11] << 8) | encoded[12]),
		(uint16_t)(encoded[13] << 8)
	};

	BK4819_EnterTxMute();

	if (gEeprom.MDC_SIDE_TONE) {
		AUDIO_AudioPathOn();
		BK4819_SetAF(BK4819_AF_BEEP);
	} else {
		BK4819_SetAF(BK4819_AF_MUTE);
	}

	BK4819_WriteRegister(BK4819_REG_58, 0x37C3); // FSK enable, FFSK 1200/1800
	BK4819_WriteRegister(BK4819_REG_72, 0x3065); // Tone-2 1200Hz
	BK4819_WriteRegister(BK4819_REG_70, 0x00E0); // Enable Tone-2 & gain
	BK4819_WriteRegister(BK4819_REG_5D, 0x0E00); // 15 bytes (14 + 1)
	BK4819_WriteRegister(BK4819_REG_59, 0x8068); // Clear TX FIFO, 4-byte sync, 6-byte preamble
	BK4819_WriteRegister(BK4819_REG_59, 0x0068);
	BK4819_WriteRegister(BK4819_REG_5A, 0x0709); // Sync bytes 1-2
	BK4819_WriteRegister(BK4819_REG_5B, 0x2A44); // Sync bytes 3-4
	BK4819_WriteRegister(BK4819_REG_5C, 0xAA30); // Disable hardware CRC

	for (unsigned int i = 0; i < ARRAY_SIZE(words); i++)
		BK4819_WriteRegister(BK4819_REG_5F, words[i]);

	SYSTEM_DelayMs(20);

	BK4819_WriteRegister(BK4819_REG_59, 0x0868); // Enable FSK TX

	SYSTEM_DelayMs(190);

	BK4819_WriteRegister(BK4819_REG_59, 0x0068);
	BK4819_WriteRegister(BK4819_REG_70, 0x0000);
	BK4819_WriteRegister(BK4819_REG_58, 0x0000);

	if (gEeprom.MDC_SIDE_TONE) {
		AUDIO_AudioPathOff();
		BK4819_SetAF(BK4819_AF_MUTE);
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
