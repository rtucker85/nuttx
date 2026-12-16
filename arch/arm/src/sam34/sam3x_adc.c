/****************************************************************************
 * arch/arm/src/sam34/sam3x_adc.c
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

/* SAM3X/A ADC lower half for the NuttX ADC upper half.
 *
 * Software triggered: ANIOC_TRIGGER starts one conversion of every enabled
 * channel (in ascending channel order).  When the highest channel is done
 * all results are passed up.  The ADC clock is slow enough (about 2 MHz,
 * 8 us tracking) for sources of up to ~50 kOhm.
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
#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "sam_periphclks.h"
#include "sam_adc.h"

#if defined(CONFIG_SAM34_ADC) && defined(CONFIG_ADC) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ADCCLK = MCK / ((PRESCAL + 1) * 2), aim for 2 MHz */

#define SAM_ADC_CLOCK     2000000
#define SAM_ADC_PRESCAL   ((BOARD_MCK_FREQUENCY / (2 * SAM_ADC_CLOCK)) - 1)
#define SAM_ADC_TRACKTIM  15

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct sam_adc_s
{
  FAR const struct adc_callback_s *cb;
  uint16_t chmask;                 /* Enabled channels */
  uint8_t  lastch;                 /* Highest enabled channel */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  adc_bind(FAR struct adc_dev_s *dev,
                     FAR const struct adc_callback_s *callback);
static void adc_reset(FAR struct adc_dev_s *dev);
static int  adc_setup(FAR struct adc_dev_s *dev);
static void adc_shutdown(FAR struct adc_dev_s *dev);
static void adc_rxint(FAR struct adc_dev_s *dev, bool enable);
static int  adc_ioctl(FAR struct adc_dev_s *dev, int cmd,
                      unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_adcops =
{
  .ao_bind     = adc_bind,
  .ao_reset    = adc_reset,
  .ao_setup    = adc_setup,
  .ao_shutdown = adc_shutdown,
  .ao_rxint    = adc_rxint,
  .ao_ioctl    = adc_ioctl,
};

static struct sam_adc_s g_adcpriv;

static struct adc_dev_s g_adcdev =
{
  .ad_ops  = &g_adcops,
  .ad_priv = &g_adcpriv,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int adc_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct adc_dev_s *dev = (FAR struct adc_dev_s *)arg;
  FAR struct sam_adc_s *priv = dev->ad_priv;
  uint32_t isr = getreg32(SAM_ADC_ISR);
  int32_t data;
  int ch;

  if ((isr & ADC_INT_EOC(priv->lastch)) == 0)
    {
      return OK;
    }

  for (ch = 0; ch < SAM_ADC_NCHANNELS; ch++)
    {
      if ((priv->chmask & ADC_CH(ch)) == 0)
        {
          continue;
        }

      /* Reading CDR clears the channel's EOC flag */

      data = getreg32(SAM_ADC_CDR(ch)) & ADC_DATA_MASK;

      if (priv->cb != NULL && priv->cb->au_receive != NULL)
        {
          priv->cb->au_receive(dev, ch, data);
        }
    }

  return OK;
}

static int adc_bind(FAR struct adc_dev_s *dev,
                    FAR const struct adc_callback_s *callback)
{
  FAR struct sam_adc_s *priv = dev->ad_priv;

  priv->cb = callback;
  return OK;
}

static void adc_reset(FAR struct adc_dev_s *dev)
{
  FAR struct sam_adc_s *priv = dev->ad_priv;
  irqstate_t flags = enter_critical_section();
  int ch;

  sam_adc_enableclk();

  putreg32(ADC_WPMR_WPKEY, SAM_ADC_WPMR);
  putreg32(ADC_CR_SWRST, SAM_ADC_CR);
  putreg32(ADC_INT_ALL, SAM_ADC_IDR);

  putreg32(ADC_MR_PRESCAL(SAM_ADC_PRESCAL) | ADC_MR_STARTUP_SUT512 |
           ADC_MR_SETTLING_AST17 | ADC_MR_TRACKTIM(SAM_ADC_TRACKTIM) |
           ADC_MR_TRANSFER(1), SAM_ADC_MR);

  putreg32(ADC_ACR_IBCTL(1) |
           ((priv->chmask & ADC_CH(SAM_ADC_TEMP_CHANNEL)) ?
            ADC_ACR_TSON : 0), SAM_ADC_ACR);

  putreg32(~(uint32_t)priv->chmask & ADC_CH_ALL, SAM_ADC_CHDR);
  putreg32(priv->chmask, SAM_ADC_CHER);

  for (ch = 0; ch < SAM_ADC_NCHANNELS; ch++)
    {
      getreg32(SAM_ADC_CDR(ch));
    }

  getreg32(SAM_ADC_LCDR);
  leave_critical_section(flags);
}

static int adc_setup(FAR struct adc_dev_s *dev)
{
  int ret;

  ret = irq_attach(SAM_IRQ_ADC, adc_interrupt, dev);
  if (ret < 0)
    {
      return ret;
    }

  up_enable_irq(SAM_IRQ_ADC);
  return OK;
}

static void adc_shutdown(FAR struct adc_dev_s *dev)
{
  putreg32(ADC_INT_ALL, SAM_ADC_IDR);
  up_disable_irq(SAM_IRQ_ADC);
  irq_detach(SAM_IRQ_ADC);
}

static void adc_rxint(FAR struct adc_dev_s *dev, bool enable)
{
  FAR struct sam_adc_s *priv = dev->ad_priv;

  if (enable)
    {
      putreg32(ADC_INT_EOC(priv->lastch), SAM_ADC_IER);
    }
  else
    {
      putreg32(ADC_INT_ALL, SAM_ADC_IDR);
    }
}

static int adc_ioctl(FAR struct adc_dev_s *dev, int cmd, unsigned long arg)
{
  FAR struct sam_adc_s *priv = dev->ad_priv;
  int n = 0;
  int ch;

  switch (cmd)
    {
      case ANIOC_TRIGGER:
        putreg32(ADC_CR_START, SAM_ADC_CR);
        return OK;

      case ANIOC_GET_NCHANNELS:
        for (ch = 0; ch < SAM_ADC_NCHANNELS; ch++)
          {
            n += (priv->chmask & ADC_CH(ch)) ? 1 : 0;
          }

        return n;

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

FAR struct adc_dev_s *sam_adc_initialize(FAR const uint8_t *chanlist,
                                         int nchannels)
{
  FAR struct sam_adc_s *priv = &g_adcpriv;
  int i;

  priv->chmask = 0;
  priv->lastch = 0;

  for (i = 0; i < nchannels; i++)
    {
      if (chanlist[i] >= SAM_ADC_NCHANNELS)
        {
          aerr("ERROR: bad ADC channel %d\n", chanlist[i]);
          return NULL;
        }

      priv->chmask |= ADC_CH(chanlist[i]);
      if (chanlist[i] > priv->lastch)
        {
          priv->lastch = chanlist[i];
        }
    }

  if (priv->chmask == 0)
    {
      return NULL;
    }

  return &g_adcdev;
}

#endif /* CONFIG_SAM34_ADC && CONFIG_ADC && SAM3X/A */
