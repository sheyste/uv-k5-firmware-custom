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

#ifndef APP_MDC1200_H
#define APP_MDC1200_H

#include <stdbool.h>
#include <stdint.h>

#ifdef ENABLE_MDC

#define MDC1200_OP_PTT_ID   0x01u
#define MDC1200_ARG_PRE_ID  0x80u
#define MDC1200_ARG_POST_ID 0x00u

extern uint16_t gMDC_RX_ID;
extern uint8_t  gMDC_RX_OP;
extern uint8_t  gMDC_RX_ARG;
extern uint8_t  gMDC_RX_Timeout_500ms;

void MDC1200_SendPacket(uint8_t op, uint8_t arg, uint16_t unit_id);
void MDC1200_SendID(bool bPreId);
void MDC1200_EnableRX(bool bEnable);
void MDC1200_SolveRX(uint16_t interrupt_bits);

#endif

#endif
