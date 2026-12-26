/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_emios_capture.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_CAPTURE_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_CAPTURE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/timers/capture.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct s32k3xx_emios_capture_config_s
{
  uint8_t  emios;       /* eMIOS instance, 0-2.  Its channels 22 and 23 are
                         * used as time bases, so it can't make PWM too.
                         */
  uint8_t  channel;     /* 1-7 or 9-15 */
  uint16_t filter_ns;   /* Ignore pulses shorter than this, up to 6400 */
  uint32_t pincfg;      /* From the pinmux header */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: s32k3xx_emios_captureinitialize
 *
 * Description:
 *   Get the lower half of an input that measures the period between rising
 *   edges, to be registered with cap_register().
 *
 *   The hardware measures each period, in steps of 0.4 us with a 160 MHz
 *   clock, and the driver looks at the newest when it is asked.  An
 *   interrupt every 10 ms is enough for any signal, fast or slow.
 *
 *   When a signal slows down or stops, the period grows with the time since
 *   the last edge.  It is 0, for no signal, from about 4.3 s, and until
 *   there have been two edges.
 *
 *   The clock of the eMIOS must be on.
 *
 * Input Parameters:
 *   config - The input; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct cap_lowerhalf_s *s32k3xx_emios_captureinitialize(
  const struct s32k3xx_emios_capture_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_EMIOS_CAPTURE_H */
