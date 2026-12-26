/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_adc.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_ADC_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ADC channel numbers.  The arguments are those of the pin names: P0-P7,
 * S8-S23 and X0-X31.
 */

#define S32K3XX_ADC_P(n)            (n)
#define S32K3XX_ADC_S(n)            (24 + (n))
#define S32K3XX_ADC_X(n)            (64 + (n))

/* BCTU trigger of an eMIOS channel, 0-22 */

#define S32K3XX_BCTU_EMIOS(emios, ch) ((emios) * 24 + (ch))

/* Synchronous ADC: convert channels now, without their hardware triggers.
 * The argument has bit n set for the channel at index n of the
 * configuration.  When it returns, the results are ready for ANIOC_TRIGGER.
 * A hardware trigger of these channels in the meantime may be lost.
 */

#define ANIOC_S32K3XX_CONVERT       _ANIOC(AN_S32K3XX_FIRST)

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct s32k3xx_adc_chan_s
{
  uint8_t channel;      /* ADC channel number, as above */
  uint8_t trigger;      /* BCTU trigger, if the ADC is a synchronous one */
};

struct s32k3xx_adc_config_s
{
  uint8_t  adc;         /* ADC instance, 0-2 */
  bool     synchronous; /* Hardware triggers instead of ANIOC_TRIGGER */
  uint8_t  nchannels;
  uint16_t sample_ns;   /* Sampling time; at least 275 ns */
  const struct s32k3xx_adc_chan_s *channels;
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: s32k3xx_adcinitialize
 *
 * Description:
 *   Get the lower half of an ADC, to be registered with adc_register().
 *   Results are 15 bits, 0 to 0x7fff, of which the upper 12 are measured.
 *
 *   By default, ANIOC_TRIGGER converts all channels once.
 *
 *   A synchronous ADC converts a channel each time its BCTU trigger fires,
 *   for example at a set point in a PWM pulse.  ANIOC_TRIGGER then doesn't
 *   start anything.  It collects the latest result of every channel that has
 *   a new one since the last time.  So the reader sets the pace, and the
 *   triggers cost no interrupts, however fast they are.  A channel whose
 *   trigger didn't fire gives no result.
 *
 *   The clocks of the ADC, and of the BCTU for a synchronous one, must be
 *   on.
 *
 * Input Parameters:
 *   config - The ADC and its channels; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct adc_dev_s *
s32k3xx_adcinitialize(const struct s32k3xx_adc_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_ADC_H */
