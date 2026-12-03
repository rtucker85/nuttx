/****************************************************************************
 * arch/arm/src/am263x/am263x_pwm.h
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

#ifndef __ARCH_ARM_SRC_AM263X_AM263X_PWM_H
#define __ARCH_ARM_SRC_AM263X_AM263X_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <fixedmath.h>
#include <nuttx/timers/pwm.h>

#include <arch/chip/pwm.h>

#ifdef CONFIG_AM263X_EPWM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The SOC events, struct am263x_epwm_soc_s and the run-time ioctls are in
 * <arch/chip/pwm.h>.
 */

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: am263x_pwminitialize
 *
 * Description:
 *   Return the PWM lower half for EPWM<pwm> (0-31), for pwm_register().
 *   Channel 1 is output A, channel 2 output B.  The board sets up the
 *   pinmux of the outputs it uses; an ePWM used only to trigger the ADC
 *   needs none.
 *
 * Returned Value:
 *   The lower half, or NULL if pwm is out of range or memory ran out.
 *
 ****************************************************************************/

FAR struct pwm_lowerhalf_s *am263x_pwminitialize(int pwm);

/****************************************************************************
 * Name: am263x_pwm_socconfig
 *
 * Description:
 *   Set when the ePWM's SOCA or SOCB fires (enum am263x_epwm_socevent_e).
 *   The setting is kept and applied whenever the PWM starts, and at once
 *   if it is running.  An SOC fires only while the PWM runs.
 *   AM263X_PWMIOC_SETSOC does the same from an application.
 *
 * Returned Value:
 *   Zero on success, -EINVAL for a bad soc or config, -ERANGE for a DELAY
 *   past the period of a running PWM.
 *
 ****************************************************************************/

int am263x_pwm_socconfig(FAR struct pwm_lowerhalf_s *dev, int soc,
                         FAR const struct am263x_epwm_soc_s *config);

/****************************************************************************
 * Name: am263x_pwm_socinfo
 *
 * Description:
 *   Fill info (info->soc in) with that SOC's setting and where it lands
 *   with the current frequency and duty, as AM263X_PWMIOC_GETSOC does.
 *
 * Returned Value:
 *   Zero on success, -EINVAL for a bad soc.
 *
 ****************************************************************************/

int am263x_pwm_socinfo(FAR struct pwm_lowerhalf_s *dev,
                       FAR struct am263x_epwm_socioc_s *info);

#endif /* CONFIG_AM263X_EPWM */
#endif /* __ARCH_ARM_SRC_AM263X_AM263X_PWM_H */
