/****************************************************************************
 * arch/arm/src/pic32c/hardware/pic32cz_memorymap.h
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

#ifndef __ARCH_ARM_SRC_PIC32C_HARDWARE_PIC32CZ_MEMORYMAP_H
#define __ARCH_ARM_SRC_PIC32C_HARDWARE_PIC32CZ_MEMORYMAP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <arch/pic32c/chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Peripherals address region */

#define PIC32CZ_SERCOM0_BASE      0x46000000
#define PIC32CZ_SERCOM1_BASE      0x46002000
#define PIC32CZ_SERCOM2_BASE      0x45800000
#define PIC32CZ_SERCOM3_BASE      0x45802000
#define PIC32CZ_SERCOM4_BASE      0x46004000
#define PIC32CZ_SERCOM5_BASE      0x45804000
#define PIC32CZ_SERCOM6_BASE      0x45806000
#define PIC32CZ_SERCOM7_BASE      0x45000000
#define PIC32CZ_SERCOM8_BASE      0x45002000
#define PIC32CZ_SERCOM9_BASE      0x45004000
