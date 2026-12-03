/****************************************************************************
 * arch/arm/include/am263x/pwm.h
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

/* User interface of the AM263x ePWMs' ADC start-of-conversion (SOC)
 * outputs: when in each PWM period SOCA or SOCB starts an ADC conversion,
 * set and read at run time through two chip-specific ioctls on a PWM
 * device (/dev/pwmN; the upper half passes them to the lower half), or on
 * any other device whose driver passes them on (such as a half-bridge
 * driver, for the PWM on its input):
 *
 *   AM263X_PWMIOC_SETSOC  Set an SOC.  arg: struct am263x_epwm_socioc_s *:
 *                         soc and config in; the rest out, as GETSOC.
 *   AM263X_PWMIOC_GETSOC  Read an SOC's setting and where it lands now.
 *                         arg: struct am263x_epwm_socioc_s *: soc in.
 *
 * Times are from counter zero, the start of the period, which is the
 * rising edge of an output with the default polarity (CPOL high); with
 * CPOL low it is that output's falling edge.
 */

#ifndef __ARCH_ARM_INCLUDE_AM263X_PWM_H
#define __ARCH_ARM_INCLUDE_AM263X_PWM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>

#include <fixedmath.h>
#include <nuttx/timers/pwm.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Far above the generic PWMIOC commands, so the upper half passes them on */

#define AM263X_PWMIOC_SETSOC    _PWMIOC(0x0f00)
#define AM263X_PWMIOC_GETSOC    _PWMIOC(0x0f01)

/* An ePWM's two ADC start-of-conversion outputs.  The ADC takes them as
 * AM263X_ADC_TRIG_EPWM_SOCA(n) and AM263X_ADC_TRIG_EPWM_SOCB(n).
 */

#define AM263X_EPWM_SOCA        0
#define AM263X_EPWM_SOCB        1

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* When in each period an SOC fires.  The counter counts up from 0 to the
 * period; output A (channel 1) is active from 0 to its duty, output B
 * (channel 2) likewise.
 *
 * POSITION, DELAY and MID_DUTY use a compare (CMPC for SOCA, CMPD for
 * SOCB), so their resolution is one time-base tick, which depends on the
 * frequency: 5 ns down to about 3.05 kHz, 20 ns at 1 kHz, 1.6 us at 10 Hz
 * (GETSOC's tick_ps).  They are worked out again whenever the frequency
 * changes, and MID_DUTY whenever output A's duty changes too.
 */

enum am263x_epwm_socevent_e
{
  AM263X_EPWM_SOC_DISABLED = 0,
  AM263X_EPWM_SOC_ZERO,         /* start of the period */
  AM263X_EPWM_SOC_PERIOD,       /* end of the period */
  AM263X_EPWM_SOC_ZERO_PERIOD,  /* both */
  AM263X_EPWM_SOC_DUTY_A,       /* end of output A's active part */
  AM263X_EPWM_SOC_DUTY_B,       /* end of output B's active part */
  AM263X_EPWM_SOC_POSITION,     /* at a fraction of the period */
  AM263X_EPWM_SOC_DELAY,        /* delay_ns after the start of the period:
                                 * SETSOC refuses one past the period
                                 * (-ERANGE) while the PWM runs; one that a
                                 * later frequency change puts past it fires
                                 * at the end of the period instead */
  AM263X_EPWM_SOC_MID_DUTY,     /* the middle of output A's active part;
                                 * the middle of the period at 0 or 100%;
                                 * with delay_ns, never earlier than that
                                 * (a sensor's settling time), even past
                                 * the active part */
};

struct am263x_epwm_soc_s
{
  uint8_t  event;               /* enum am263x_epwm_socevent_e */
  uint8_t  prescale;            /* every nth event, 1-15 */
  ub16_t   position;            /* POSITION: 0 to b16ONE */
  uint32_t delay_ns;            /* DELAY; MID_DUTY's floor (0: none) */
};

struct am263x_epwm_socioc_s
{
  uint8_t  soc;                 /* In: AM263X_EPWM_SOCA or SOCB */

  /* In for SETSOC, out for GETSOC */

  struct am263x_epwm_soc_s config;

  /* Out: where the SOC lands with the current frequency and duty */

  uint8_t  running;             /* The PWM runs (else the rest is 0) */
  uint32_t frequency;           /* Hz */
  uint32_t tick_ps;             /* One time-base tick, ps */
  uint16_t period;              /* Ticks per period (TBPRD + 1) */
  uint16_t compare;             /* The compare in ticks (CMPC or CMPD),
                                 * for POSITION, DELAY and MID_DUTY */
  uint32_t at_ns;               /* When it fires after counter zero, ns;
                                 * UINT32_MAX for ZERO_PERIOD and DISABLED
                                 */
};

#endif /* __ARCH_ARM_INCLUDE_AM263X_PWM_H */
