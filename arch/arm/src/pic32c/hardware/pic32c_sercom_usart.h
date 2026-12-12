/****************************************************************************
 * arch/arm/src/pic32c/hardware/pic32c_sercom_usart.h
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

#ifndef __ARCH_ARM_SRC_PIC32C_HARDWARE_PIC32C_SERCOM_USART_H
#define __ARCH_ARM_SRC_PIC32C_HARDWARE_PIC32C_SERCOM_USART_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/* USART register offsets ***************************************************/

#define SERCOM_USART_CTRLA_OFFSET       0x00 /* Control A register */
#define SERCOM_USART_CTRLB_OFFSET       0x04 /* Control B register */
#define SERCOM_USART_CTRLC_OFFSET       0x08 /* Control C register */
#define SERCOM_USART_BAUD_OFFSET        0x0c /* Baud rate register */
#define SERCOM_USART_RXPL_OFFSET        0x0e /* Receive Pulse Length register */
#define SERCOM_USART_INTENCLR_OFFSET    0x14 /* Interrupt Enable Clear register */
#define SERCOM_USART_INTENSET_OFFSET    0x16 /* Interrupt Enable Set register */
#define SERCOM_USART_INTFLAG_OFFSET     0x18 /* Interrupt Flag register */
#define SERCOM_USART_STATUS_OFFSET      0x1a /* Status register */
#define SERCOM_USART_SYNCBUSY_OFFSET    0x1c /* Synchronization Busy register */
#define SERCOM_USART_RXERRCNT_OFFSET    0x20 /* Receive Error Count register */
#define SERCOM_USART_LENGTH_OFFSET      0x22 /* Data Length register */
#define SERCOM_USART_DATA_OFFSET        0x28 /* Data register */
#define SERCOM_USART_DBGCTRL_OFFSET     0x30 /* Debug Control register */
#define SERCOM_USART_FIFOSPACE_OFFSET   0x34 /* FIFO Space register */

/* USART register bit definitions *******************************************/

/* Control Register A */

#define SERCOM_USART_CTRLA_SWRST            (1 << 0)  /* Bit 0: Software reset */
#define SERCOM_USART_CTRLA_ENABLE           (1 << 1)  /* Bit 1: Enable/disable peripheral */
#define SERCOM_USART_CTRLA_MODE_SHIFT       (2)       /* Bits 2-4: Operating mode */
#define SERCOM_USART_CTRLA_MODE_MASK        (0x7)
#  define SERCOM_USART_CTRLA_MODE_EXT_CLK   (0 << SERCOM_USART_CTRLA_MODE_SHIFT) /* USART with external clock */
#  define SERCOM_USART_CTRLA_MODE_INT_CLK   (1 << SERCOM_USART_CTRLA_MODE_SHIFT) /* USART with internal clock */

#define SERCOM_USART_CTRLA_RUNSTDBY         (1 << 7)  /* Bit 7: Run in standby */
#define SERCOM_USART_CTRLA_IBON             (1 << 8)  /* Bit 8: Immediate buffer overflow notification */
#define SERCOM_USART_CTRLA_TXINV            (1 << 9)  /* Bit 9: Transmit data invert */
#define SERCOM_USART_CTRLA_RXINV            (1 << 10) /* Bit 10: Receive data invert */
#define SERCOM_USART_CTRLA_SAMPR_SHIFT      (13       /* Bits 13-15: Sample rate */
#define SERCOM_USART_CTRLA_SAMPR_MASK       (0x7)
#define SERCOM_USART_CTRLA_SAMPR(n)         ((n & SERCOM_USART_CTRLA_SAMPR_MASK) << SERCOM_USART_CTRLA_SAMPR_SHIFT)
#define SERCOM_USART_CTRLA_TXPO_SHIFT       (16)      /* Bits 16-17: Transmit data pinout */
#define SERCOM_USART_CTRLA_TXPO_MASK        (0x3)
#define SERCOM_USART_CTRLA_TXPO(n)          ((n & SERCOM_USART_CTRLA_TXPO_MASK) << SERCOM_USART_CTRLA_TXPO_SHIFT)
#define SERCOM_USART_CTRLA_RXPO_SHIFT       (20)      /* Bits 20-21: Receive data pinout */
#define SERCOM_USART_CTRLA_RXPO_MASK        (0x3)
#define SERCOM_USART_CTRLA_RXPO(n)          ((n & SERCOM_USART_CTRLA_RXPO_MASK) << SERCOM_USART_CTRLA_RXPO_SHIFT)
#define SERCOM_USART_CTRLA_SAMPA_SHIFT      (22)      /* Bits 22-23: Sample adjustment */
#define SERCOM_USART_CTRLA_SAMPA_MASK       (0x3)
#define SERCOM_USART_CTRLA_SAMPA(n)         ((n & SERCOM_USART_CTRLA_SAMPA_MASK) << SERCOM_USART_CTRLA_SAMPA_SHIFT)
#define SERCOM_USART_CTRLA_FORM_SHIFT       (24)      /* Bits 24-27: Frame format */
#define SERCOM_USART_CTRLA_FORM_MASK        (0xf)
#  define SERCOM_USART_CTRLA_FORM_USART     (0 << SERCOM_USART_CTRLA_FORM_SHIFT) /* USART */
#  define SERCOM_USART_CTRLA_FORM_USART_PAR (1 << SERCOM_USART_CTRLA_FORM_SHIFT) /* USART with parity */
#  define SERCOM_USART_CTRLA_FORM_LIN_HOST  (2 << SERCOM_USART_CTRLA_FORM_SHIFT) /* LIN host */
#  define SERCOM_USART_CTRLA_FORM_LIN_CL    (4 << SERCOM_USART_CTRLA_FORM_SHIFT) /* Auto baud for LIN client */
#  define SERCOM_USART_CTRLA_FORM_AUTO_BAUD (5 << SERCOM_USART_CTRLA_FORM_SHIFT) /* Auto baud with parity */
#  define SERCOM_USART_CTRLA_FORM_ISO7816   (7 << SERCOM_USART_CTRLA_FORM_SHIFT) /* ISO 7816 with parity */

#define SERCOM_USART_CTRLA_CMODE            (1 << 28) /* Bit 28: Communication mode */
#define SERCOM_USART_CTRLA_CPOL             (1 << 29) /* Bit 29: Clock polarity */
#define SERCOM_USART_CTRLA_DORD             (1 << 30) /* Bit 30: Data order */

/* Control Register B */

#define SERCOM_USART_CTRLB_CHSIZE_SHIFT     (0)      /* Bits 0-2: Character size */
#define SERCOM_USART_CTRLB_CHSIZE_MASK      (0x7)
#  define SERCOM_USART_CTRLB_CHSIZE_8       (0 << SERCOM_USART_CTRLB_CHSIZE_SHIFT)
#  define SERCOM_USART_CTRLB_CHSIZE_9       (1 << SERCOM_USART_CTRLB_CHSIZE_SHIFT)
#  define SERCOM_USART_CTRLB_CHSIZE_5       (5 << SERCOM_USART_CTRLB_CHSIZE_SHIFT)
#  define SERCOM_USART_CTRLB_CHSIZE_6       (6 << SERCOM_USART_CTRLB_CHSIZE_SHIFT)
#  define SERCOM_USART_CTRLB_CHSIZE_7       (7 << SERCOM_USART_CTRLB_CHSIZE_SHIFT)
#define SERCOM_USART_CTRLB_SBMODE           (1 << 6)  /* Bit 6: Stop bit mode */
#define SERCOM_USART_CTRLB_COLDEN           (1 << 8)  /* Bit 8: Collision detection enable */
#define SERCOM_USART_CTRLB_SFDE             (1 << 9)  /* Bit 9: Start of frame detection enable */
#define SERCOM_USART_CTRLB_ENC              (1 << 10) /* Bit 10: Encoding format */
#define SERCOM_USART_CTRLB_PMODE            (1 << 13) /* Bit 13: Parity mode */
#define SERCOM_USART_CTRLB_TXEN             (1 << 16) /* Bit 16: Transmitter enable */
#define SERCOM_USART_CTRLB_RXEN             (1 << 17) /* Bit 17: Receiver enable */
#define SERCOM_USART_CTRLB_FIFOCLR_SHIFT    (22)      /* Bits 22-23: FIFO clear */
#define SERCOM_USART_CTRLB_FIFOCLR_MASK     (0x3)
#  define SERCOM_USART_CTRLB_FIFOCLR_NONE   (0 << SERCOM_USART_CTRLB_FIFOCLR_SHIFT)
#  define SERCOM_USART_CTRLB_FIFOCLR_TX     (1 << SERCOM_USART_CTRLB_FIFOCLR_SHIFT)
#  define SERCOM_USART_CTRLB_FIFOCLR_RX     (2 << SERCOM_USART_CTRLB_FIFOCLR_SHIFT)
#  define SERCOM_USART_CTRLB_FIFOCLR_BOTH   (3 << SERCOM_USART_CTRLB_FIFOCLR_SHIFT)
#define SERCOM_USART_CTRLB_LINCMD_SHIFT     (24)      /* Bits 24-25: LIN command */
#define SERCOM_USART_CTRLB_LINCMD_MASK      (0x3)
#  define SERCOM_USART_CTRLB_LINCMD_NORMAL  (0 << SERCOM_USART_CTRLB_LINCMD_SHIFT) /* Normal USART */
#  define SERCOM_USART_CTRLB_LINCMD_DATA_BR (1 << SERCOM_USART_CTRLB_LINCMD_SHIFT) /* Break transmitted when DATA is written */
#  define SERCOM_USART_CTRLB_LINCMD_DATA_ID (1 << SERCOM_USART_CTRLB_LINCMD_SHIFT) /* Break, sync and identifier transmitted when DATA is written with the identifier */

/* Control Register C */

#define SERCOM_USART_CTRLC_GTIME_SHIFT       (0)       /* Bits 0-2: Guard time */
#define SERCOM_USART_CTRLC_GTIME_MASK        (0x7)
#define SERCOM_USART_CTRLC_GTIME(n)          ((n & SERCOM_USART_CTRLC_GTIME_MASK) << SERCOM_USART_CTRLC_GTIME_SHIFT)
#define SERCOM_USART_CTRLC_BRKLEN_SHIFT      (8)       /* Bits 8-9: LIN break length */
#define SERCOM_USART_CTRLC_BRKLEN_MASK       (0x3)
#  define SERCOM_USART_CTRLC_BRKLEN_13       (0 << SERCOM_USART_CTRLC_BRKLEN_SHIFT) /* 13 bit times */
#  define SERCOM_USART_CTRLC_BRKLEN_17       (1 << SERCOM_USART_CTRLC_BRKLEN_SHIFT) /* 17 bit times */
#  define SERCOM_USART_CTRLC_BRKLEN_21       (2 << SERCOM_USART_CTRLC_BRKLEN_SHIFT) /* 21 bit times */
#  define SERCOM_USART_CTRLC_BRKLEN_26       (3 << SERCOM_USART_CTRLC_BRKLEN_SHIFT) /* 26 bit times */

#define SERCOM_USART_CTRLC_HDRDLY_SHIFT      (10)      /* Bits 10-11: LIN header delay */
#define SERCOM_USART_CTRLC_HDRDLY_MASK       (0x3)
#define SERCOM_USART_CTRLC_HDRDLY(n)         ((n & SERCOM_USART_CTRLC_HDRDLY_MASK) << SERCOM_USART_CTRLC_HDRDLY_SHIFT)
#define SERCOM_USART_CTRLC_INACK             (1 << 16) /* Bit 16: Inhibit not acknowledge */
#define SERCOM_USART_CTRLC_DSNACK            (1 << 17) /* Bit 17: Disable successive NACK */
#define SERCOM_USART_CTRLC_MAXITER_SHIFT     (20)      /* Bits 20-22: Maximum iterations */
#define SERCOM_USART_CTRLC_MAXITER_MASK      (0x7)
#define SERCOM_USART_CTRLC_MAXITER(n)        ((n & SERCOM_USART_CTRLC_MAXITER_MASK) << SERCOM_USART_CTRLC_MAXITER_SHIFT)
#define SERCOM_USART_CTRLC_DATA32B_SHIFT     (24)      /* Bits 24-25: Data 32-bit extension */
#define SERCOM_USART_CTRLC_DATA32B_MASK      (0x3)
#define SERCOM_USART_CTRLC_DATA32B(n)        ((n & SERCOM_USART_CTRLC_DATA32B_MASK) << SERCOM_USART_CTRLC_DATA32B_SHIFT)
#define SERCOM_USART_CTRLC_FIFOEN            (1 << 27) /* Bit 27: FIFO enable */
#define SERCOM_USART_CTRLC_RXTRHOLD_SHIFT    (28)      /* Bits 28-29: Receive FIFO threshold */
#define SERCOM_USART_CTRLC_RXTRHOLD_MASK     (0x3)
#  define SERCOM_USART_CTRLC_RXTRHOLD_DEF    (0 << SERCOM_USART_CTRLC_RXTRHOLD_SHIFT) /* Default */
#  define SERCOM_USART_CTRLC_RXTRHOLD_HALF   (1 << SERCOM_USART_CTRLC_RXTRHOLD_SHIFT) /* Half */
#  define SERCOM_USART_CTRLC_RXTRHOLD_EMPTY  (1 << SERCOM_USART_CTRLC_RXTRHOLD_SHIFT) /* Empty */

#define SERCOM_USART_CTRLC_TXTRHOLD_SHIFT    (30)      /* Bits 30-31: Transmit FIFO threshold */
#define SERCOM_USART_CTRLC_TXTRHOLD_MASK     (0x3)
#  define SERCOM_USART_CTRLC_TXTRHOLD_DEF    (0 << SERCOM_USART_CTRLC_TXTRHOLD_SHIFT) /* Default */
#  define SERCOM_USART_CTRLC_TXTRHOLD_HALF   (1 << SERCOM_USART_CTRLC_TXTRHOLD_SHIFT) /* Half */
#  define SERCOM_USART_CTRLC_TXTRHOLD_EMPTY  (1 << SERCOM_USART_CTRLC_TXTRHOLD_SHIFT) /* Empty */

/* Baud Rate Register */

#define SERCOM_USART_BAUD_SHIFT              (0)         /* Bits 0-15: Baud value */
#define SERCOM_USART_BAUD_MASK               (0xffff)

/* Receive Pulse Length Register */

#define SERCOM_USART_RXPL_SHIFT              (0)         /* Bits 0-7: Receive pulse length */
#define SERCOM_USART_RXPL_MASK               (0xff)

/* Interrupt Enable Clear, Interrupt Enable Set, Interrupt Flag Registers */

#define SERCOM_USART_INT_ERROR               (1 << 7)  /* Bit 7: Error */
#define SERCOM_USART_INT_RXBRK               (1 << 5)  /* Bit 5: Receive break */
#define SERCOM_USART_INT_CTSIC               (1 << 4)  /* Bit 4: Clear to send input change */
#define SERCOM_USART_INT_RXS                 (1 << 3)  /* Bit 3: Receive start */
#define SERCOM_USART_INT_RXC                 (1 << 2)  /* Bit 2: Receive complete */
#define SERCOM_USART_INT_TXC                 (1 << 1)  /* Bit 1: Transmit complete */
#define SERCOM_USART_INT_DRE                 (1 << 0)  /* Bit 0: Data register empty */

/* Status Register */

#define SERCOM_USART_STATUS_ITER             (1 << 7)  /* Bit 7: Maximum iterations reached */
#define SERCOM_USART_STATUS_TXE              (1 << 6)  /* Bit 6: Transmitter empty */
#define SERCOM_USART_STATUS_COLL             (1 << 5)  /* Bit 5: Collision detected */
#define SERCOM_USART_STATUS_ISF              (1 << 4)  /* Bit 4: Inconsistent sync field */
#define SERCOM_USART_STATUS_CTS              (1 << 3)  /* Bit 3: Clear to send */
#define SERCOM_USART_STATUS_BUFOVF           (1 << 2)  /* Bit 2: Buffer overflow */
#define SERCOM_USART_STATUS_FERR             (1 << 1)  /* Bit 1: Frame error */
#define SERCOM_USART_STATUS_PERR             (1 << 0)  /* Bit 0: Parity error */

/* Synchronization Busy Register */

#define SERCOM_USART_SYNCBUSY_SWRST          (1 << 0) /* Bit 0: Software Reset Synchronization Busy */
#define SERCOM_USART_SYNCBUSY_ENABLE         (1 << 1) /* Bit 1: Enable Synchronization Busy */
#define SERCOM_USART_SYNCBUSY_CTRLB          (1 << 2) /* Bit 2: CTRLB Synchronization Busy */
#define SERCOM_USART_SYNCBUSY_RXERRCNT       (1 << 3) /* Bit 3: RXERRCNT Synchronization Busy */
#define SERCOM_USART_SYNCBUSY_LENGTH         (1 << 4) /* Bit 4: LENGTH Synchronization Busy */

/* Receive Error Count Register */

#define SERCOM_USART_RXERRCNT_SHIFT          0         /* Bits 0-7: Receive error count */
#define SERCOM_USART_RXERRCNT_MASK           (0xff)

/* Length Register */

#define SERCOM_USART_LENGTH_LEN_SHIFT        (0)         /* Bits 0-7: Data length */
#define SERCOM_USART_LENGTH_LEN_MASK         (0xff)
#define SERCOM_USART_LENGTH_LEN(n)           ((n & SERCOM_USART_LENGTH_LEN_MASK) << SERCOM_USART_LENGTH_LEN_SHIFT)
#define SERCOM_USART_LENGTH_LENEN_SHIFT      (14)        /* Bits 14-15: Length enable */
#define SERCOM_USART_LENGTH_LENEN_MASK       (0x3)
#define SERCOM_USART_LENGTH_LENEN(n)         ((n & SERCOM_USART_LENGTH_LENEN_MASK) << SERCOM_USART_LENGTH_LENEN_SHIFT)

/* Data Register */

#define SERCOM_USART_DATA_SHIFT              0         /* Bits 0-31: Data */
#define SERCOM_USART_DATA_MASK               (0xffffffff)

/* Debug Control Register */

#define SERCOM_USART_DBGCTRL_DBGSTOP         (1 << 0)  /* Bit 0: Debug stop */

/* FIFO Space Register */

#define SERCOM_USART_FIFOSPACE_TXSPACE_SHIFT (0)      /* Bits 0-3: Transmit FIFO empty space */
#define SERCOM_USART_FIFOSPACE_TXSPACE_MASK  (0xf)
#define SERCOM_USART_FIFOSPACE_RXSPACE_SHIFT (12)     /* Bits 12-15: Receive FIFO filled space */
#define SERCOM_USART_FIFOSPACE_RXSPACE_MASK  (0xf)

#endif /* __ARCH_ARM_SRC_PIC32C_HARDWARE_PIC32C_SERCOM_USART_H */
