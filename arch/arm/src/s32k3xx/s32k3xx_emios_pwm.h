/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_emios_pwm.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_PWM_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/timers/pwm.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* One output of a time base */

struct s32k3xx_emios_pwm_chan_s
{
  uint8_t  channel;     /* eMIOS channel, 0-23 */
  uint8_t  phase;       /* Start of the pulse, in 1/256 of the period */
  uint32_t trigger_ns;  /* Trigger the BCTU this long before the end of the
                         * pulse, or 0 for no trigger.  A shorter pulse
                         * gives no trigger.
                         */
  uint32_t pincfg;      /* Applied when the device is opened, with the
                         * output low
                         */
};

/* One time base and the outputs that may use it.  Each is a PWM device of
 * its own.  A channel may be listed with several time bases, as counter
 * buses A and F reach all channels; it follows the device that last set it.
 */

struct s32k3xx_emios_pwm_config_s
{
  uint8_t emios;        /* eMIOS instance, 0-2 */
  uint8_t timebase;     /* Channel that counts: 23 (bus A), 22 (bus F), or
                         * 0, 8 or 16 for the channels above it (bus B-D)
                         */
  uint8_t nchannels;
  const struct s32k3xx_emios_pwm_chan_s *channels;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: s32k3xx_emios_pwminitialize
 *
 * Description:
 *   Get the PWM lower half of an eMIOS time base, to be registered with
 *   pwm_register().  In struct pwm_info_s, a channel number is the number of
 *   the eMIOS channel plus one.  Channels that are not listed there go low.
 *
 *   A new duty takes effect with the next pulse, and never cuts a pulse
 *   short or merges two.  A duty of 0 is different: the output goes low at
 *   once.  So it does when the frequency changes; the time base restarts.
 *
 *   While a pulse gets longer, its trigger keeps to the pulse in progress.
 *   It moves to its final place the next time the duty is set.
 *
 *   A pulse that runs on into the next period may give one trigger before
 *   the output first goes high.
 *
 * Input Parameters:
 *   config - The time base and its outputs; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *
s32k3xx_emios_pwminitialize(const struct s32k3xx_emios_pwm_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_PWM_H */
