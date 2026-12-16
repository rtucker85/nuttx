/****************************************************************************
 * arch/arm/src/sam34/sam_pwm.h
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

#ifndef __ARCH_ARM_SRC_SAM34_SAM_PWM_H
#define __ARCH_ARM_SRC_SAM34_SAM_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/timers/pwm.h>

#include "hardware/sam_pwm.h"

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: sam_pwm_initialize
 *
 * Description:
 *   Return the PWM lower half for the SAM3X/A PWM controller.  It drives
 *   every channel n whose pins board.h selects with GPIO_PWMn_H and/or
 *   GPIO_PWMn_L (for example "#define GPIO_PWM1_L GPIO_PWM1_L_3").
 *
 *   In struct pwm_chan_s, channel is the hardware channel plus one (1..8).
 *   Duty and polarity (cpol, default high during the duty cycle) refer to
 *   the H output if the board uses it, otherwise to the L output.  With
 *   both, L is the complement of H.  start() only changes the channels it
 *   is given, so separate users can share the controller.
 *
 ****************************************************************************/

#if defined(CONFIG_SAM34_PWM) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))
FAR struct pwm_lowerhalf_s *sam_pwm_initialize(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_SAM34_SAM_PWM_H */
