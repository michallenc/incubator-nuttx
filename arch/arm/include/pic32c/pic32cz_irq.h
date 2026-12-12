/****************************************************************************
 * arch/arm/include/pic32c/pic32cz_irq.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/* This file should never be included directly but, rather,
 * only indirectly through nuttx/irq.h
 */

#ifndef __ARCH_ARM_INCLUDE_PIC32C_PIC32CZ_IRQ_H
#define __ARCH_ARM_INCLUDE_PIC32C_PIC32CZ_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

/****************************************************************************
 * Pre-processor Prototypes
 ****************************************************************************/

/* PIC32CZ Peripheral Identifiers */

#define PIC32C_PID_DSU          (0)
#define PIC32C_PID_FCW          (1)
#define PIC32C_PID_FCR_APB      (2)
#define PIC32C_PID_PM           (3)
#define PIC32C_PID_SUPC         (4)
#define PIC32C_PID_RSTC         (5)
#define PIC32C_PID_OSCCTRL      (6)
#define PIC32C_PID_OSC32KCTRL   (7)
#define PIC32C_PID_GCLK         (8)
#define PIC32C_PID_MCLK         (9)
#define PIC32C_PID_FREQM        (10)
#define PIC32C_PID_WDT          (11)
#define PIC32C_PID_RTC          (12)
#define PIC32C_PID_EIC          (13)
#define PIC32C_PID_PAC          (14)
#define PIC32C_PID_DRMTCM       (15)
#define PIC32C_PID_MCRAMC_APB   (16)
#define PIC32C_PID_TRAM         (17)
#define PIC32C_PID_PORT         (18)
#define PIC32C_PID_DMAC         (19)
#define PIC32C_PID_BROMC        (21)
#define PIC32C_PID_EVSYS        (22)
#define PIC32C_PID_SERCOM0      (23)
#define PIC32C_PID_SERCOM1      (24)
#define PIC32C_PID_SERCOM2      (25)
#define PIC32C_PID_SERCOM3      (26)
#define PIC32C_PID_SERCOM4      (27)
#define PIC32C_PID_SERCOM5      (28)
#define PIC32C_PID_SERCOM6      (29)
#define PIC32C_PID_SERCOM7      (30)
#define PIC32C_PID_SERCOM8      (31)
#define PIC32C_PID_SERCOM9      (32)
#define PIC32C_PID_TCC0         (33)
#define PIC32C_PID_TCC1         (34)
#define PIC32C_PID_TCC2         (35)
#define PIC32C_PID_TCC3         (36)
#define PIC32C_PID_TCC4         (37)
#define PIC32C_PID_TCC5         (38)
#define PIC32C_PID_TCC6         (39)
#define PIC32C_PID_TCC7         (40)
#define PIC32C_PID_TCC8         (41)
#define PIC32C_PID_TCC9         (42)
#define PIC32C_PID_ADC          (43)
#define PIC32C_PID_AC           (44)
#define PIC32C_PID_PTC          (45)
#define PIC32C_PID_SPI_IXS0     (46)
#define PIC32C_PID_SPI_IXS1     (47)
#define PIC32C_PID_CAN0         (48)
#define PIC32C_PID_CAN1         (49)
#define PIC32C_PID_CAN2         (50)
#define PIC32C_PID_CAN3         (51)
#define PIC32C_PID_CAN4         (52)
#define PIC32C_PID_CAN5         (53)
#define PIC32C_PID_RSVD54       (54)
#define PIC32C_PID_RSVD55       (55)
#define PIC32C_PID_GMAC         (56)
#define PIC32C_PID_SQI0         (57)
#define PIC32C_PID_SQI1         (58)
#define PIC32C_PID_TRNG         (59)
#define PIC32C_PID_SDHC0        (60)
#define PIC32C_PID_SDHC1        (61)
#define PIC32C_PID_HSUSB0       (62)
#define PIC32C_PID_HSUSB1       (63)
#define PIC32C_PID_EBI          (64)
#define PIC32C_PID_RSVD65       (65)
#define PIC32C_PID_MLB          (66)
#define PIC32C_PID_NVMWFT       (68)
#define PIC32C_PID_MBIST        (69)

#define NR_PIDS                 (70)  /* Number of peripheral identifiers */

/* External interrupts */

#define PIC32C_IRQ_FCW              (PIC32C_IRQ_EXTINT + 0)  /* FCW */
#define PIC32C_IRQ_FCR_0            (PIC32C_IRQ_EXTINT + 1)  /* ECERR */
#define PIC32C_IRQ_FCR_1            (PIC32C_IRQ_EXTINT + 2)  /* FAULT or CRCERR */
#define PIC32C_IRQ_PM               (PIC32C_IRQ_EXTINT + 3)  /* SLEEPRDY */
#define PIC32C_IRQ_SUPC_0           (PIC32C_IRQ_EXTINT + 4)  /* LVDDET, LVDRDY, BORVDDUSB[1:0], ADDVREGRDY[2:0] */
#define PIC32C_IRQ_SUPC_1           (PIC32C_IRQ_EXTINT + 5)  /* XOSCFAIL or CLKFAIL */
#define PIC32C_IRQ_SUPC_2           (PIC32C_IRQ_EXTINT + 6)  /* XOSCRDY */
#define PIC32C_IRQ_OSCCTRL_0        (PIC32C_IRQ_EXTINT + 7)  /* DFLLRDY */
#define PIC32C_IRQ_OSCCTRL_1        (PIC32C_IRQ_EXTINT + 8)  /* DFLLLOCK, DFLLLOCKR, DFLLLOVF, DFLLUNF, DFLLRCS, or DFLLFAIL */
#define PIC32C_IRQ_OSCCTRL_2        (PIC32C_IRQ_EXTINT + 9)  /* PLLLOCKR0 or PLLLOCKR1 */
#define PIC32C_IRQ_OSC32KCTRL_0     (PIC32C_IRQ_EXTINT + 10) /* XOSC32KFAIL */
#define PIC32C_IRQ_OSC32KCTRL_1     (PIC32C_IRQ_EXTINT + 11) /* XOSC32KRDY */
#define PIC32C_IRQ_MCLK             (PIC32C_IRQ_EXTINT + 12) /* CKRDY */
#define PIC32C_IRQ_FREQM            (PIC32C_IRQ_EXTINT + 13) /* DONE or WINMON */
#define PIC32C_IRQ_WDT              (PIC32C_IRQ_EXTINT + 14) /* Early Warning Interrupt (EW_A) */
#define PIC32C_IRQ_RTC_0            (PIC32C_IRQ_EXTINT + 15) /* TAMPER */
#define PIC32C_IRQ_RTC_1            (PIC32C_IRQ_EXTINT + 16) /* Overflow (OVF) */
#define PIC32C_IRQ_RTC_2            (PIC32C_IRQ_EXTINT + 17) /* Period x (PERx), x = 0,1,...7 */
#define PIC32C_IRQ_RTC_3            (PIC32C_IRQ_EXTINT + 18) /* Compare/Alarm (CMPx), x = 0,1,2,3 */

#define PIC32C_IRQ_EIC_0            (PIC32C_IRQ_EXTINT + 19) /* External Interrupt 0 (EXTINT0) */
#define PIC32C_IRQ_EIC_1            (PIC32C_IRQ_EXTINT + 20) /* External Interrupt 1 (EXTINT1) */
#define PIC32C_IRQ_EIC_2            (PIC32C_IRQ_EXTINT + 21) /* External Interrupt 2 (EXTINT2) */
#define PIC32C_IRQ_EIC_3            (PIC32C_IRQ_EXTINT + 22) /* External Interrupt 3 (EXTINT3) */
#define PIC32C_IRQ_EIC_4            (PIC32C_IRQ_EXTINT + 23) /* External Interrupt 4 (EXTINT4) */
#define PIC32C_IRQ_EIC_5            (PIC32C_IRQ_EXTINT + 24) /* External Interrupt 5 (EXTINT5) */
#define PIC32C_IRQ_EIC_6            (PIC32C_IRQ_EXTINT + 25) /* External Interrupt 6 (EXTINT6) */
#define PIC32C_IRQ_EIC_7            (PIC32C_IRQ_EXTINT + 26) /* External Interrupt 7 (EXTINT7) */
#define PIC32C_IRQ_EIC_8            (PIC32C_IRQ_EXTINT + 27) /* External Interrupt 8 (EXTINT8) */
#define PIC32C_IRQ_EIC_9            (PIC32C_IRQ_EXTINT + 28) /* External Interrupt 9 (EXTINT9) */
#define PIC32C_IRQ_EIC_10           (PIC32C_IRQ_EXTINT + 29) /* External Interrupt 10 (EXTINT10) */
#define PIC32C_IRQ_EIC_11           (PIC32C_IRQ_EXTINT + 30) /* External Interrupt 11 (EXTINT11) */
#define PIC32C_IRQ_EIC_12           (PIC32C_IRQ_EXTINT + 31) /* External Interrupt 12 (EXTINT12) */
#define PIC32C_IRQ_EIC_13           (PIC32C_IRQ_EXTINT + 32) /* External Interrupt 13 (EXTINT13) */
#define PIC32C_IRQ_EIC_14           (PIC32C_IRQ_EXTINT + 33) /* External Interrupt 14 (EXTINT14) */
#define PIC32C_IRQ_EIC_15           (PIC32C_IRQ_EXTINT + 34) /* External Interrupt 15 (EXTINT15) */

#define PIC32C_IRQ_PAC              (PIC32C_IRQ_EXTINT + 35) /* Peripheral Access Error (ERR) */
#define PIC32C_IRQ_DRMTCM           (PIC32C_IRQ_EXTINT + 36) /* All interrupts shown in TCMECC.INTFLAG */
#define PIC32C_IRQ_MCRAMC           (PIC32C_IRQ_EXTINT + 37) /* INT */
#define PIC32C_IRQ_TRAM             (PIC32C_IRQ_EXTINT + 38) /* ERR or DRP */
#define PIC32C_IRQ_DMAC_0           (PIC32C_IRQ_EXTINT + 39) /* Priority 3 */
#define PIC32C_IRQ_DMAC_1           (PIC32C_IRQ_EXTINT + 40) /* Priority 2 */
#define PIC32C_IRQ_DMAC_2           (PIC32C_IRQ_EXTINT + 41) /* Priority 1 */
#define PIC32C_IRQ_DMAC_3           (PIC32C_IRQ_EXTINT + 42) /* Priority 0 */

#define PIC32C_IRQ_EVSYS_0          (PIC32C_IRQ_EXTINT + 43) /* Event Detected (EVD0) or Overrun (OVD0) */
#define PIC32C_IRQ_EVSYS_1          (PIC32C_IRQ_EXTINT + 44) /* Event Detected (EVD1) or Overrun (OVD1) */
#define PIC32C_IRQ_EVSYS_2          (PIC32C_IRQ_EXTINT + 45) /* Event Detected (EVD2) or Overrun (OVD2) */
#define PIC32C_IRQ_EVSYS_3          (PIC32C_IRQ_EXTINT + 46) /* Event Detected (EVD3) or Overrun (OVD3) */
#define PIC32C_IRQ_EVSYS_4          (PIC32C_IRQ_EXTINT + 47) /* Event Detected (EVD4) or Overrun (OVD4) */
#define PIC32C_IRQ_EVSYS_5          (PIC32C_IRQ_EXTINT + 48) /* Event Detected (EVD5) or Overrun (OVD5) */
#define PIC32C_IRQ_EVSYS_6          (PIC32C_IRQ_EXTINT + 49) /* Event Detected (EVD6) or Overrun (OVD6) */
#define PIC32C_IRQ_EVSYS_7          (PIC32C_IRQ_EXTINT + 50) /* Event Detected (EVD7) or Overrun (OVD7) */
#define PIC32C_IRQ_EVSYS_8          (PIC32C_IRQ_EXTINT + 51) /* Event Detected (EVD8) or Overrun (OVD8) */
#define PIC32C_IRQ_EVSYS_9          (PIC32C_IRQ_EXTINT + 52) /* Event Detected (EVD9) or Overrun (OVD9) */
#define PIC32C_IRQ_EVSYS_10         (PIC32C_IRQ_EXTINT + 53) /* Event Detected (EVD10) or Overrun (OVD10) */
#define PIC32C_IRQ_EVSYS_11         (PIC32C_IRQ_EXTINT + 54) /* Event Detected (EVD11) or Overrun (OVD11) */

#define PIC32C_SERCOM0_0            (PIC32C_IRQ_EXTINT + 55) /* ERROR */
#define PIC32C_SERCOM0_1            (PIC32C_IRQ_EXTINT + 56) /* RXBRK */
#define PIC32C_SERCOM0_2            (PIC32C_IRQ_EXTINT + 57) /* DRE/PREC */
#define PIC32C_SERCOM0_3            (PIC32C_IRQ_EXTINT + 58) /* TXC/AMATCH */
#define PIC32C_SERCOM0_4            (PIC32C_IRQ_EXTINT + 59) /* RXC/DRDY */
#define PIC32C_SERCOM0_5            (PIC32C_IRQ_EXTINT + 60) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM0_6            (PIC32C_IRQ_EXTINT + 61) /* CTSIC/RXFF */

#define PIC32C_SERCOM1_0            (PIC32C_IRQ_EXTINT + 62) /* ERROR */
#define PIC32C_SERCOM1_1            (PIC32C_IRQ_EXTINT + 63) /* RXBRK */
#define PIC32C_SERCOM1_2            (PIC32C_IRQ_EXTINT + 64) /* DRE/PREC */
#define PIC32C_SERCOM1_3            (PIC32C_IRQ_EXTINT + 65) /* TXC/AMATCH */
#define PIC32C_SERCOM1_4            (PIC32C_IRQ_EXTINT + 66) /* RXC/DRDY */
#define PIC32C_SERCOM1_5            (PIC32C_IRQ_EXTINT + 67) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM1_6            (PIC32C_IRQ_EXTINT + 68) /* CTSIC/RXFF */

#define PIC32C_SERCOM2_0            (PIC32C_IRQ_EXTINT + 69) /* ERROR */
#define PIC32C_SERCOM2_1            (PIC32C_IRQ_EXTINT + 70) /* RXBRK */
#define PIC32C_SERCOM2_2            (PIC32C_IRQ_EXTINT + 71) /* DRE/PREC */
#define PIC32C_SERCOM2_3            (PIC32C_IRQ_EXTINT + 72) /* TXC/AMATCH */
#define PIC32C_SERCOM2_4            (PIC32C_IRQ_EXTINT + 73) /* RXC/DRDY */
#define PIC32C_SERCOM2_5            (PIC32C_IRQ_EXTINT + 74) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM2_6            (PIC32C_IRQ_EXTINT + 75) /* CTSIC/RXFF */

#define PIC32C_SERCOM3_0            (PIC32C_IRQ_EXTINT + 76) /* ERROR */
#define PIC32C_SERCOM3_1            (PIC32C_IRQ_EXTINT + 77) /* RXBRK */
#define PIC32C_SERCOM3_2            (PIC32C_IRQ_EXTINT + 78) /* DRE/PREC */
#define PIC32C_SERCOM3_3            (PIC32C_IRQ_EXTINT + 79) /* TXC/AMATCH */
#define PIC32C_SERCOM3_4            (PIC32C_IRQ_EXTINT + 80) /* RXC/DRDY */
#define PIC32C_SERCOM3_5            (PIC32C_IRQ_EXTINT + 81) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM3_6            (PIC32C_IRQ_EXTINT + 82) /* CTSIC/RXFF */

#define PIC32C_SERCOM4_0            (PIC32C_IRQ_EXTINT + 83) /* ERROR */
#define PIC32C_SERCOM4_1            (PIC32C_IRQ_EXTINT + 84) /* RXBRK */
#define PIC32C_SERCOM4_2            (PIC32C_IRQ_EXTINT + 85) /* DRE/PREC */
#define PIC32C_SERCOM4_3            (PIC32C_IRQ_EXTINT + 86) /* TXC/AMATCH */
#define PIC32C_SERCOM4_4            (PIC32C_IRQ_EXTINT + 87) /* RXC/DRDY */
#define PIC32C_SERCOM4_5            (PIC32C_IRQ_EXTINT + 88) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM4_6            (PIC32C_IRQ_EXTINT + 89) /* CTSIC/RXFF */

#define PIC32C_SERCOM5_0            (PIC32C_IRQ_EXTINT + 90) /* ERROR */
#define PIC32C_SERCOM5_1            (PIC32C_IRQ_EXTINT + 91) /* RXBRK */
#define PIC32C_SERCOM5_2            (PIC32C_IRQ_EXTINT + 92) /* DRE/PREC */
#define PIC32C_SERCOM5_3            (PIC32C_IRQ_EXTINT + 93) /* TXC/AMATCH */
#define PIC32C_SERCOM5_4            (PIC32C_IRQ_EXTINT + 94) /* RXC/DRDY */
#define PIC32C_SERCOM5_5            (PIC32C_IRQ_EXTINT + 95) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM5_6            (PIC32C_IRQ_EXTINT + 96) /* CTSIC/RXFF */

#define PIC32C_SERCOM6_0            (PIC32C_IRQ_EXTINT + 97) /* ERROR */
#define PIC32C_SERCOM6_1            (PIC32C_IRQ_EXTINT + 98) /* RXBRK */
#define PIC32C_SERCOM6_2            (PIC32C_IRQ_EXTINT + 99) /* DRE/PREC */
#define PIC32C_SERCOM6_3            (PIC32C_IRQ_EXTINT + 100) /* TXC/AMATCH */
#define PIC32C_SERCOM6_4            (PIC32C_IRQ_EXTINT + 101) /* RXC/DRDY */
#define PIC32C_SERCOM6_5            (PIC32C_IRQ_EXTINT + 102) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM6_6            (PIC32C_IRQ_EXTINT + 103) /* CTSIC/RXFF */

#define PIC32C_SERCOM7_0            (PIC32C_IRQ_EXTINT + 104) /* ERROR */
#define PIC32C_SERCOM7_1            (PIC32C_IRQ_EXTINT + 105) /* RXBRK */
#define PIC32C_SERCOM7_2            (PIC32C_IRQ_EXTINT + 106) /* DRE/PREC */
#define PIC32C_SERCOM7_3            (PIC32C_IRQ_EXTINT + 107) /* TXC/AMATCH */
#define PIC32C_SERCOM7_4            (PIC32C_IRQ_EXTINT + 108) /* RXC/DRDY */
#define PIC32C_SERCOM7_5            (PIC32C_IRQ_EXTINT + 109) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM7_6            (PIC32C_IRQ_EXTINT + 110) /* CTSIC/RXFF */

#define PIC32C_SERCOM8_0            (PIC32C_IRQ_EXTINT + 111) /* ERROR */
#define PIC32C_SERCOM8_1            (PIC32C_IRQ_EXTINT + 112) /* RXBRK */
#define PIC32C_SERCOM8_2            (PIC32C_IRQ_EXTINT + 113) /* DRE/PREC */
#define PIC32C_SERCOM8_3            (PIC32C_IRQ_EXTINT + 114) /* TXC/AMATCH */
#define PIC32C_SERCOM8_4            (PIC32C_IRQ_EXTINT + 115) /* RXC/DRDY */
#define PIC32C_SERCOM8_5            (PIC32C_IRQ_EXTINT + 116) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM8_6            (PIC32C_IRQ_EXTINT + 117) /* CTSIC/RXFF */

#define PIC32C_SERCOM9_0            (PIC32C_IRQ_EXTINT + 118) /* ERROR */
#define PIC32C_SERCOM9_1            (PIC32C_IRQ_EXTINT + 119) /* RXBRK */
#define PIC32C_SERCOM9_2            (PIC32C_IRQ_EXTINT + 120) /* DRE/PREC */
#define PIC32C_SERCOM9_3            (PIC32C_IRQ_EXTINT + 121) /* TXC/AMATCH */
#define PIC32C_SERCOM9_4            (PIC32C_IRQ_EXTINT + 122) /* RXC/DRDY */
#define PIC32C_SERCOM9_5            (PIC32C_IRQ_EXTINT + 123) /* RXS/SSL/TXFE */
#define PIC32C_SERCOM9_6            (PIC32C_IRQ_EXTINT + 124) /* CTSIC/RXFF */

#define PIC32C_TCC0_0               (PIC32C_IRQ_EXTINT + 125) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC0_1               (PIC32C_IRQ_EXTINT + 126) /* CNT or TRIG */
#define PIC32C_TCC0_2               (PIC32C_IRQ_EXTINT + 127) /* MC0 */
#define PIC32C_TCC0_3               (PIC32C_IRQ_EXTINT + 128) /* MC1 */
#define PIC32C_TCC0_4               (PIC32C_IRQ_EXTINT + 129) /* MC2 */
#define PIC32C_TCC0_5               (PIC32C_IRQ_EXTINT + 130) /* MC3 */
#define PIC32C_TCC0_6               (PIC32C_IRQ_EXTINT + 131) /* MC4 */
#define PIC32C_TCC0_7               (PIC32C_IRQ_EXTINT + 132) /* MC5 */
#define PIC32C_TCC0_8               (PIC32C_IRQ_EXTINT + 133) /* MC6 */
#define PIC32C_TCC0_9               (PIC32C_IRQ_EXTINT + 134) /* MC7 */

#define PIC32C_TCC1_0               (PIC32C_IRQ_EXTINT + 135) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC1_1               (PIC32C_IRQ_EXTINT + 136) /* CNT or TRIG */
#define PIC32C_TCC1_2               (PIC32C_IRQ_EXTINT + 137) /* MC0 */
#define PIC32C_TCC1_3               (PIC32C_IRQ_EXTINT + 138) /* MC1 */
#define PIC32C_TCC1_4               (PIC32C_IRQ_EXTINT + 139) /* MC2 */
#define PIC32C_TCC1_5               (PIC32C_IRQ_EXTINT + 140) /* MC3 */
#define PIC32C_TCC1_6               (PIC32C_IRQ_EXTINT + 141) /* MC4 */
#define PIC32C_TCC1_7               (PIC32C_IRQ_EXTINT + 142) /* MC5 */
#define PIC32C_TCC1_8               (PIC32C_IRQ_EXTINT + 143) /* MC6 */
#define PIC32C_TCC1_9               (PIC32C_IRQ_EXTINT + 144) /* MC7 */

#define PIC32C_TCC2_0               (PIC32C_IRQ_EXTINT + 145) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC2_1               (PIC32C_IRQ_EXTINT + 146) /* CNT or TRIG */
#define PIC32C_TCC2_2               (PIC32C_IRQ_EXTINT + 147) /* MC0 */
#define PIC32C_TCC2_3               (PIC32C_IRQ_EXTINT + 148) /* MC1 */
#define PIC32C_TCC2_4               (PIC32C_IRQ_EXTINT + 149) /* MC2 */
#define PIC32C_TCC2_5               (PIC32C_IRQ_EXTINT + 150) /* MC3 */
#define PIC32C_TCC2_6               (PIC32C_IRQ_EXTINT + 151) /* MC4 */
#define PIC32C_TCC2_7               (PIC32C_IRQ_EXTINT + 152) /* MC5 */

#define PIC32C_TCC3_0               (PIC32C_IRQ_EXTINT + 153) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC3_1               (PIC32C_IRQ_EXTINT + 154) /* CNT or TRIG */
#define PIC32C_TCC3_2               (PIC32C_IRQ_EXTINT + 155) /* MC0 */
#define PIC32C_TCC3_3               (PIC32C_IRQ_EXTINT + 156) /* MC1 */

#define PIC32C_TCC4_0               (PIC32C_IRQ_EXTINT + 157) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC4_1               (PIC32C_IRQ_EXTINT + 158) /* CNT or TRIG */
#define PIC32C_TCC4_2               (PIC32C_IRQ_EXTINT + 159) /* MC0 */
#define PIC32C_TCC4_3               (PIC32C_IRQ_EXTINT + 160) /* MC1 */

#define PIC32C_TCC5_0               (PIC32C_IRQ_EXTINT + 161) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC5_1               (PIC32C_IRQ_EXTINT + 162) /* CNT or TRIG */
#define PIC32C_TCC5_2               (PIC32C_IRQ_EXTINT + 163) /* MC0 */
#define PIC32C_TCC5_3               (PIC32C_IRQ_EXTINT + 164) /* MC1 */

#define PIC32C_TCC6_0               (PIC32C_IRQ_EXTINT + 165) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC6_1               (PIC32C_IRQ_EXTINT + 166) /* CNT or TRIG */
#define PIC32C_TCC6_2               (PIC32C_IRQ_EXTINT + 167) /* MC0 */
#define PIC32C_TCC6_3               (PIC32C_IRQ_EXTINT + 168) /* MC1 */

#define PIC32C_TCC7_0               (PIC32C_IRQ_EXTINT + 169) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC7_1               (PIC32C_IRQ_EXTINT + 170) /* CNT or TRIG */
#define PIC32C_TCC7_2               (PIC32C_IRQ_EXTINT + 171) /* MC0 */
#define PIC32C_TCC7_3               (PIC32C_IRQ_EXTINT + 172) /* MC1 */

#define PIC32C_TCC8_0               (PIC32C_IRQ_EXTINT + 173) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC8_1               (PIC32C_IRQ_EXTINT + 174) /* CNT or TRIG */
#define PIC32C_TCC8_2               (PIC32C_IRQ_EXTINT + 175) /* MC0 */
#define PIC32C_TCC8_3               (PIC32C_IRQ_EXTINT + 176) /* MC1 */

#define PIC32C_TCC9_0               (PIC32C_IRQ_EXTINT + 177) /* DFS, ERR, FAULTA, FAULTB, FAULT0, FAULT1, OVF, or UFS */
#define PIC32C_TCC9_1               (PIC32C_IRQ_EXTINT + 178) /* CNT or TRIG */
#define PIC32C_TCC9_2               (PIC32C_IRQ_EXTINT + 179) /* MC0 */
#define PIC32C_TCC9_3               (PIC32C_IRQ_EXTINT + 180) /* MC1 */
#define PIC32C_TCC9_4               (PIC32C_IRQ_EXTINT + 181) /* MC2 */
#define PIC32C_TCC9_5               (PIC32C_IRQ_EXTINT + 182) /* MC3 */
#define PIC32C_TCC9_6               (PIC32C_IRQ_EXTINT + 183) /* MC4 */
#define PIC32C_TCC9_7               (PIC32C_IRQ_EXTINT + 184) /* MC5 */

#define PIC32C_ADC_0                (PIC32C_IRQ_EXTINT + 185) /* INTREQ0 */
#define PIC32C_ADC_1                (PIC32C_IRQ_EXTINT + 186) /* INTREQ1 */
#define PIC32C_ADC_2                (PIC32C_IRQ_EXTINT + 187) /* INTREQ2 */
#define PIC32C_ADC_3                (PIC32C_IRQ_EXTINT + 188) /* INTREQ3 */
#define PIC32C_ADC_4                (PIC32C_IRQ_EXTINT + 189) /* INTREQ4 */

#define PIC32C_IRQ_AC               (PIC32C_IRQ_EXTINT + 190) /* COMP_0, COMP_1, or WIN */

#define PIC32C_IRQ_PTC              (PIC32C_IRQ_EXTINT + 191) /* EOC, WCOMP, or ACRRDY */

#define PIC32C_IRQ_I2S0             (PIC32C_IRQ_EXTINT + 192) /* I2S */
#define PIC32C_IRQ_I2S1             (PIC32C_IRQ_EXTINT + 193) /* I2S */

#define PIC32C_IRQ_CAN0             (PIC32C_IRQ_EXTINT + 194) /* CAN0: LINE0, LINE1, or ERROR */
#define PIC32C_IRQ_CAN1             (PIC32C_IRQ_EXTINT + 195) /* CAN1: LINE0, LINE1, or ERROR */
#define PIC32C_IRQ_CAN2             (PIC32C_IRQ_EXTINT + 196) /* CAN2: LINE0, LINE1, or ERROR */
#define PIC32C_IRQ_CAN3             (PIC32C_IRQ_EXTINT + 197) /* CAN3: LINE0, LINE1, or ERROR */
#define PIC32C_IRQ_CAN4             (PIC32C_IRQ_EXTINT + 198) /* CAN4: LINE0, LINE1, or ERROR */
#define PIC32C_IRQ_CAN5             (PIC32C_IRQ_EXTINT + 199) /* CAN5: LINE0, LINE1, or ERROR */

#define PIC32C_IRQ_RSVD_0           (PIC32C_IRQ_EXTINT + 200) /* RSVD */
#define PIC32C_IRQ_RSVD_1           (PIC32C_IRQ_EXTINT + 201) /* RSVD */
#define PIC32C_IRQ_GMAC_0           (PIC32C_IRQ_EXTINT + 202) /* ETH0 (Ethernet Interrupts, Queue 0) */
#define PIC32C_IRQ_GMAC_1           (PIC32C_IRQ_EXTINT + 203) /* ETH1 (Queue 1) */
#define PIC32C_IRQ_GMAC_2           (PIC32C_IRQ_EXTINT + 204) /* ETH2 (Queue 2) */
#define PIC32C_IRQ_GMAC_3           (PIC32C_IRQ_EXTINT + 205) /* ETH3 (Queue 3) */
#define PIC32C_IRQ_GMAC_4           (PIC32C_IRQ_EXTINT + 206) /* ETH4 (Queue 4) */
#define PIC32C_IRQ_GMAC_5           (PIC32C_IRQ_EXTINT + 207) /* ETH5 (Queue 5) */

#define PIC32C_IRQ_SQI0             (PIC32C_IRQ_EXTINT + 208) /* SQI */
#define PIC32C_IRQ_SQI1             (PIC32C_IRQ_EXTINT + 209) /* SQI */

#define PIC32C_IRQ_TRNG             (PIC32C_IRQ_EXTINT + 210) /* DATARDY */

#define PIC32C_IRQ_SDHC0            (PIC32C_IRQ_EXTINT + 211) /* LINE or TIMER */
#define PIC32C_IRQ_SDHC1            (PIC32C_IRQ_EXTINT + 212) /* LINE or TIMER */

#define PIC32C_IRQ_HSUSB0           (PIC32C_IRQ_EXTINT + 213) /* INT */
#define PIC32C_IRQ_HSUSB1           (PIC32C_IRQ_EXTINT + 214) /* INT */

#define PIC32C_IRQ_MLB_0            (PIC32C_IRQ_EXTINT + 218)  /* INTMLB */
#define PIC32C_IRQ_MLB_1            (PIC32C_IRQ_EXTINT + 219)  /* INT0AHB or INT1AHB */


/* Total number of IRQ numbers */

#define NR_IRQS               (PIC32C_IRQ_EXTINT + 220)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__
#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif
#endif

#endif /* __ARCH_ARM_INCLUDE_PIC32C_PIC32CZ_IRQ_H */
