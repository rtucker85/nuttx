/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_fmu.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_FMU_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_FMU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stddef.h>
#include <stdint.h>

#include <nuttx/mtd/mtd.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define S32K3XX_FMU_SECTOR_SIZE   8192  /* Erased at once */
#define S32K3XX_FMU_PROGRAM_SIZE  128   /* At most this, and aligned to it */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_fmu_erase
 *
 * Description:
 *   Erase a sector of the code or data flash.  Meanwhile nothing may read
 *   the flash block (1 MB of code flash, or the data flash) that the sector
 *   is in, so the caller must not run from there, nor any interrupt handler.
 *
 * Input Parameters:
 *   address - An address in the sector
 *
 * Returned Value:
 *   OK on success; -EIO if the flash reports a failure, -EROFS if the sector
 *   is protected, -EFAULT if there is none, or -ETIMEDOUT.
 *
 ****************************************************************************/

int s32k3xx_fmu_erase(uint32_t address);

/****************************************************************************
 * Name: s32k3xx_fmu_program
 *
 * Description:
 *   Program erased flash.  Every 8 bytes can be programmed once after each
 *   erase.  See s32k3xx_fmu_erase() for what must not be done meanwhile.
 *
 * Input Parameters:
 *   address - Where to; a multiple of 4
 *   data    - What to write
 *   size    - Number of bytes, a multiple of 4.  The data must not cross a
 *             multiple of S32K3XX_FMU_PROGRAM_SIZE.
 *
 * Returned Value:
 *   As s32k3xx_fmu_erase(), and -EINVAL for a bad address or size.
 *
 ****************************************************************************/

int s32k3xx_fmu_program(uint32_t address, const void *data, size_t size);

/****************************************************************************
 * Name: s32k3xx_codeflash_initialize
 *
 * Description:
 *   Make a part of the code flash an MTD device, for example the space that
 *   a boot loader puts the application in.
 *
 * Input Parameters:
 *   address - Start of the part
 *   size    - Its size; both are multiples of S32K3XX_FMU_SECTOR_SIZE
 *
 * Returned Value:
 *   The device, or NULL if the part is not possible or there is no memory.
 *
 ****************************************************************************/

#ifdef CONFIG_S32K3XX_CODEFLASH
struct mtd_dev_s *s32k3xx_codeflash_initialize(uint32_t address,
                                               size_t size);
#endif

#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_FMU_H */
