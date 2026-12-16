/****************************************************************************
 * arch/arm/src/sam34/sam_adc.h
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

#ifndef __ARCH_ARM_SRC_SAM34_SAM_ADC_H
#define __ARCH_ARM_SRC_SAM34_SAM_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <nuttx/analog/adc.h>

#include "hardware/sam_adc.h"

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: sam_adc_initialize
 *
 * Description:
 *   Initialize the SAM3X/A ADC for the NuttX ADC upper half.  Each
 *   ANIOC_TRIGGER converts every channel in the list once; the results
 *   are reported with their channel numbers.  Channel 15 is the internal
 *   temperature sensor, which is switched on if it is in the list.
 *
 *   The caller configures the analog pins (as inputs without pull-ups);
 *   enabling a channel hands its pin to the ADC.
 *
 * Input Parameters:
 *   chanlist  - Channels to convert, 0..15
 *   nchannels - Number of entries in chanlist
 *
 * Returned Value:
 *   The ADC device to pass to adc_register(), or NULL on error.
 *
 ****************************************************************************/

#if defined(CONFIG_SAM34_ADC) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))
FAR struct adc_dev_s *sam_adc_initialize(FAR const uint8_t *chanlist,
                                         int nchannels);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_SAM34_SAM_ADC_H */
