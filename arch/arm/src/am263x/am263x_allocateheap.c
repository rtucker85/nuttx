/****************************************************************************
 * arch/arm/src/am263x/am263x_allocateheap.c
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

/* A second heap region, CONFIG_HEAP2_BASE and CONFIG_HEAP2_SIZE, for
 * CONFIG_MM_REGIONS > 1.  The usual one is OCRAM from the end of the
 * image to the end of CONFIG_RAM_START + CONFIG_RAM_SIZE.
 *
 * A board loaded by the TI SBL links its image above the OCRAM the SBL
 * runs from (0x70000000-0x7003ffff on the SDK's layout), and nothing uses
 * that OCRAM once NuttX is up: it can be the second region.  Leave out
 * anything the bootloader hands over there that is read after the heap
 * is set up, here in up_initialize().
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <stdint.h>

#include <nuttx/kmalloc.h>

#include "arm_internal.h"
#include "hardware/am263x_memorymap.h"

#if CONFIG_MM_REGIONS > 1

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if !defined(CONFIG_HEAP2_BASE) || CONFIG_HEAP2_SIZE <= 0
#  error "CONFIG_MM_REGIONS > 1 needs CONFIG_HEAP2_BASE and CONFIG_HEAP2_SIZE"
#endif

#if CONFIG_MM_REGIONS > 2
#  warning "Only one region is added: CONFIG_HEAP2_*"
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: arm_addregion
 *
 * Description:
 *   Add CONFIG_HEAP2_BASE, CONFIG_HEAP2_SIZE to the heap.  It must be in
 *   OCRAM, which the MPU maps as normal, cached memory, and must not
 *   overlap the image and the first region.
 *
 ****************************************************************************/

void arm_addregion(void)
{
  uintptr_t base = CONFIG_HEAP2_BASE;
  uintptr_t end  = base + CONFIG_HEAP2_SIZE;

  DEBUGASSERT(base >= AM263X_OCRAM_BASE &&
              end <= AM263X_OCRAM_BASE + AM263X_OCRAM_SIZE);
  DEBUGASSERT(end <= CONFIG_RAM_START ||
              base >= CONFIG_RAM_START + CONFIG_RAM_SIZE);

  kumm_addregion((FAR void *)base, CONFIG_HEAP2_SIZE);
}

#endif /* CONFIG_MM_REGIONS > 1 */
