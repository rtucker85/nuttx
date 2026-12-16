/****************************************************************************
 * arch/arm/src/sam34/sam3x_pwm.c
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

/* SAM3X/A PWM lower half.  Each channel runs left aligned from its own
 * MCK/2^k prescaler, chosen per start() for the requested frequency.
 *
 * Without dead time PWMLx is the complement of the channel output OCx.
 * OCx is at the CPOL level during the duty cycle (CDTY counts).
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/timers/pwm.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "sam_gpio.h"
#include "hardware/sam_pinmap.h"
#include "sam_periphclks.h"
#include "sam_pwm.h"

#if defined(CONFIG_SAM34_PWM) && defined(CONFIG_PWM) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define SAM_PWM_NCHANNELS 8

#define PWMCH_MR(n)       (SAM_PWCH_BASE(n) + SAM_PWMCH_MR_OFFSET)
#define PWMCH_DTY(n)      (SAM_PWCH_BASE(n) + SAM_PWMCH_DTY_OFFSET)
#define PWMCH_DTYUPD(n)   (SAM_PWCH_BASE(n) + SAM_PWMCH_DTYUPD_OFFSET)
#define PWMCH_PRD(n)      (SAM_PWCH_BASE(n) + SAM_PWMCH_PRD_OFFSET)

/* Pins chosen by board.h: bit 0 = H used, bit 1 = L used */

#define PIN_H 1
#define PIN_L 2

#ifdef GPIO_PWM0_H
#  define PWM0_H PIN_H
#else
#  define PWM0_H 0
#endif
#ifdef GPIO_PWM0_L
#  define PWM0_L PIN_L
#else
#  define PWM0_L 0
#endif
#ifdef GPIO_PWM1_H
#  define PWM1_H PIN_H
#else
#  define PWM1_H 0
#endif
#ifdef GPIO_PWM1_L
#  define PWM1_L PIN_L
#else
#  define PWM1_L 0
#endif
#ifdef GPIO_PWM2_H
#  define PWM2_H PIN_H
#else
#  define PWM2_H 0
#endif
#ifdef GPIO_PWM2_L
#  define PWM2_L PIN_L
#else
#  define PWM2_L 0
#endif
#ifdef GPIO_PWM3_H
#  define PWM3_H PIN_H
#else
#  define PWM3_H 0
#endif
#ifdef GPIO_PWM3_L
#  define PWM3_L PIN_L
#else
#  define PWM3_L 0
#endif
#ifdef GPIO_PWM4_H
#  define PWM4_H PIN_H
#else
#  define PWM4_H 0
#endif
#ifdef GPIO_PWM4_L
#  define PWM4_L PIN_L
#else
#  define PWM4_L 0
#endif
#ifdef GPIO_PWM5_H
#  define PWM5_H PIN_H
#else
#  define PWM5_H 0
#endif
#ifdef GPIO_PWM5_L
#  define PWM5_L PIN_L
#else
#  define PWM5_L 0
#endif
#ifdef GPIO_PWM6_H
#  define PWM6_H PIN_H
#else
#  define PWM6_H 0
#endif
#ifdef GPIO_PWM6_L
#  define PWM6_L PIN_L
#else
#  define PWM6_L 0
#endif
#ifdef GPIO_PWM7_H
#  define PWM7_H PIN_H
#else
#  define PWM7_H 0
#endif
#ifdef GPIO_PWM7_L
#  define PWM7_L PIN_L
#else
#  define PWM7_L 0
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct sam_pwm_s
{
  FAR const struct pwm_ops_s *ops;   /* Must be first */
  uint8_t  enabled;                  /* Channels running */
  uint8_t  cpre[SAM_PWM_NCHANNELS];  /* Prescaler in use */
  uint16_t prd[SAM_PWM_NCHANNELS];   /* Period in use */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int pwm_setup(FAR struct pwm_lowerhalf_s *dev);
static int pwm_shutdown(FAR struct pwm_lowerhalf_s *dev);
static int pwm_start(FAR struct pwm_lowerhalf_s *dev,
                     FAR const struct pwm_info_s *info);
static int pwm_stop(FAR struct pwm_lowerhalf_s *dev);
static int pwm_ioctl(FAR struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint8_t g_pwmpins[SAM_PWM_NCHANNELS] =
{
  PWM0_H | PWM0_L, PWM1_H | PWM1_L, PWM2_H | PWM2_L, PWM3_H | PWM3_L,
  PWM4_H | PWM4_L, PWM5_H | PWM5_L, PWM6_H | PWM6_L, PWM7_H | PWM7_L,
};

static const struct pwm_ops_s g_pwmops =
{
  .setup    = pwm_setup,
  .shutdown = pwm_shutdown,
  .start    = pwm_start,
  .stop     = pwm_stop,
  .ioctl    = pwm_ioctl,
};

static struct sam_pwm_s g_pwm =
{
  .ops = &g_pwmops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void pwm_configpins(void)
{
#ifdef GPIO_PWM0_H
  sam_configgpio(GPIO_PWM0_H);
#endif
#ifdef GPIO_PWM0_L
  sam_configgpio(GPIO_PWM0_L);
#endif
#ifdef GPIO_PWM1_H
  sam_configgpio(GPIO_PWM1_H);
#endif
#ifdef GPIO_PWM1_L
  sam_configgpio(GPIO_PWM1_L);
#endif
#ifdef GPIO_PWM2_H
  sam_configgpio(GPIO_PWM2_H);
#endif
#ifdef GPIO_PWM2_L
  sam_configgpio(GPIO_PWM2_L);
#endif
#ifdef GPIO_PWM3_H
  sam_configgpio(GPIO_PWM3_H);
#endif
#ifdef GPIO_PWM3_L
  sam_configgpio(GPIO_PWM3_L);
#endif
#ifdef GPIO_PWM4_H
  sam_configgpio(GPIO_PWM4_H);
#endif
#ifdef GPIO_PWM4_L
  sam_configgpio(GPIO_PWM4_L);
#endif
#ifdef GPIO_PWM5_H
  sam_configgpio(GPIO_PWM5_H);
#endif
#ifdef GPIO_PWM5_L
  sam_configgpio(GPIO_PWM5_L);
#endif
#ifdef GPIO_PWM6_H
  sam_configgpio(GPIO_PWM6_H);
#endif
#ifdef GPIO_PWM6_L
  sam_configgpio(GPIO_PWM6_L);
#endif
#ifdef GPIO_PWM7_H
  sam_configgpio(GPIO_PWM7_H);
#endif
#ifdef GPIO_PWM7_L
  sam_configgpio(GPIO_PWM7_L);
#endif
}

static int pwm_setup(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct sam_pwm_s *priv = (FAR struct sam_pwm_s *)dev;

  sam_pwm_enableclk();
  putreg32(PWM_WPCR_WPKEY, SAM_PWM_WPCR);    /* WPCMD 0: unprotect */
  putreg32(0xff, SAM_PWM_DIS);
  priv->enabled = 0;

  pwm_configpins();
  return OK;
}

static int pwm_shutdown(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct sam_pwm_s *priv = (FAR struct sam_pwm_s *)dev;

  putreg32(0xff, SAM_PWM_DIS);
  priv->enabled = 0;
  sam_pwm_disableclk();
  return OK;
}

static int pwm_start_channel(FAR struct sam_pwm_s *priv, int ch,
                             uint32_t frequency,
                             FAR const struct pwm_chan_s *chan)
{
  uint32_t clk;
  uint32_t prd;
  uint32_t dty;
  uint32_t mr;
  bool hiduty;
  bool cpol;
  int cpre;

  if (frequency == 0)
    {
      return -EINVAL;
    }

  /* Smallest prescaler (best resolution) that fits the 16-bit period */

  for (cpre = 0; cpre <= 10; cpre++)
    {
      clk = BOARD_MCK_FREQUENCY >> cpre;
      prd = clk / frequency;
      if (prd <= 0xffff)
        {
          break;
        }
    }

  if (cpre > 10 || prd < 2)
    {
      return -ERANGE;
    }

  dty = (uint32_t)(((uint64_t)chan->duty * prd + 0x8000) >> 16);
  if (dty > prd)
    {
      dty = prd;
    }

  /* OCx is at the CPOL level for CDTY counts.  The PWMLx pin is the
   * inverse of OCx, so flip CPOL when the reference output is L.
   */

  hiduty = (chan->cpol != PWM_CPOL_LOW);
  cpol   = (g_pwmpins[ch] & PIN_H) ? hiduty : !hiduty;
  mr     = (uint32_t)cpre | (cpol ? PWMCH_MR_CPOL : 0);

  if ((priv->enabled & (1 << ch)) != 0 && priv->cpre[ch] == cpre &&
      priv->prd[ch] == prd && (getreg32(PWMCH_MR(ch)) == mr))
    {
      /* Same timing: update the duty cycle at the next period */

      putreg32(dty, PWMCH_DTYUPD(ch));
      return OK;
    }

  putreg32(1 << ch, SAM_PWM_DIS);
  while ((getreg32(SAM_PWM_SR) & (1 << ch)) != 0)
    {
    }

  putreg32(mr, PWMCH_MR(ch));
  putreg32(prd, PWMCH_PRD(ch));
  putreg32(dty, PWMCH_DTY(ch));
  putreg32(1 << ch, SAM_PWM_ENA);

  priv->cpre[ch] = cpre;
  priv->prd[ch]  = prd;
  priv->enabled |= 1 << ch;
  return OK;
}

static int pwm_start(FAR struct pwm_lowerhalf_s *dev,
                     FAR const struct pwm_info_s *info)
{
  FAR struct sam_pwm_s *priv = (FAR struct sam_pwm_s *)dev;
  int ret = OK;
  int i;
  int ch;

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      if (info->channels[i].channel < 0)
        {
          break;
        }

      if (info->channels[i].channel == 0)
        {
          continue;
        }

      ch = info->channels[i].channel - 1;
      if (ch >= SAM_PWM_NCHANNELS || g_pwmpins[ch] == 0)
        {
          pwmerr("ERROR: PWM channel %d has no pins\n", ch);
          ret = -EINVAL;
          continue;
        }

      int r = pwm_start_channel(priv, ch, info->frequency,
                                &info->channels[i]);
      if (r < 0)
        {
          ret = r;
        }
    }

  return ret;
}

static int pwm_stop(FAR struct pwm_lowerhalf_s *dev)
{
  FAR struct sam_pwm_s *priv = (FAR struct sam_pwm_s *)dev;

  putreg32(0xff, SAM_PWM_DIS);
  priv->enabled = 0;
  return OK;
}

static int pwm_ioctl(FAR struct pwm_lowerhalf_s *dev, int cmd,
                     unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

FAR struct pwm_lowerhalf_s *sam_pwm_initialize(void)
{
  return (FAR struct pwm_lowerhalf_s *)&g_pwm;
}

#endif /* CONFIG_SAM34_PWM && CONFIG_PWM && SAM3X/A */
