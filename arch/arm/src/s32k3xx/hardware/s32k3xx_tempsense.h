/****************************************************************************
 * arch/arm/src/s32k3xx/hardware/s32k3xx_tempsense.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_TEMPSENSE_H
#define __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_TEMPSENSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <hardware/s32k3xx_memorymap.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* TempSense Registers ******************************************************/

#define S32K3XX_TEMPSENSE_ETSCTL  (S32K3XX_TMU_BASE + 0x0000)
#define S32K3XX_TEMPSENSE_TCA(n)  (S32K3XX_TMU_BASE + 0x0008 + ((n) << 2))

/* Control (ETSCTL) */

#define TEMPSENSE_ETSCTL_ETS_EN   (1 << 0)  /* Bit 0: Enable */
#define TEMPSENSE_ETSCTL_GNDSEL   (1 << 1)  /* Bit 1: Output the ground */

/* Coefficients (TCA0-TCA2): a sign and a magnitude in sixteenths */

#define TEMPSENSE_TCA_MASK        (0x7fff)  /* Bits 0-14: Magnitude */
#define TEMPSENSE_TCA_SIGN        (1 << 15) /* Bit 15: Negative */

#endif /* __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_TEMPSENSE_H */
