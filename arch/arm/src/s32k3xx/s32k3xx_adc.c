/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_adc.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_adc.h"
#include "hardware/s32k3xx_bctu.h"
#include "s32k3xx_adc.h"
#include "s32k3xx_clockconfig.h"
#include "s32k3xx_clocknames.h"

#ifdef CONFIG_S32K3XX_ADC

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ADC_NINSTANCES       3
#define ADC_NCHANNELS        96

/* The converter runs at up to 80 MHz, and at half of that to calibrate */

#define ADC_CLOCK_MAX        80000000
#define ADC_SAMPLE_NS_MIN    275
#define ADC_SAMPLE_CYC_MIN   8
#define ADC_SAMPLE_CYC_MAX   255

/* Calibration takes 0.7 ms with a 40 MHz clock */

#define ADC_TIMEOUT_USEC     20000
#define ADC_POLL_USEC        10

/* The data registers of all kinds of channels follow the channel numbers */

#define ADC_DATA_OFFSET(ch)  (S32K3XX_ADC_PCDR0_OFFSET + ((ch) << 2))
#define ADC_NCMR_OFFSET(n)   (S32K3XX_ADC_NCMR0_OFFSET + ((n) << 2))
#define ADC_CTR_OFFSET(n)    (S32K3XX_ADC_CTR0_OFFSET + ((n) << 2))
#define ADC_NGROUPS          3

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct s32k3xx_adc_s
{
  struct adc_dev_s dev;
  const struct s32k3xx_adc_config_s *config;
  const struct adc_callback_s *cb;
  uint32_t base;
  int irq;
  spinlock_t lock;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  s32k3xx_adc_bind(struct adc_dev_s *dev,
                             const struct adc_callback_s *callback);
static void s32k3xx_adc_reset(struct adc_dev_s *dev);
static int  s32k3xx_adc_setup(struct adc_dev_s *dev);
static void s32k3xx_adc_shutdown(struct adc_dev_s *dev);
static void s32k3xx_adc_rxint(struct adc_dev_s *dev, bool enable);
static int  s32k3xx_adc_ioctl(struct adc_dev_s *dev, int cmd,
                              unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_adc_ops =
{
  .ao_bind     = s32k3xx_adc_bind,
  .ao_reset    = s32k3xx_adc_reset,
  .ao_setup    = s32k3xx_adc_setup,
  .ao_shutdown = s32k3xx_adc_shutdown,
  .ao_rxint    = s32k3xx_adc_rxint,
  .ao_ioctl    = s32k3xx_adc_ioctl,
};

static const uint32_t g_adc_base[ADC_NINSTANCES] =
{
  S32K3XX_ADC0_BASE, S32K3XX_ADC1_BASE, S32K3XX_ADC2_BASE
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_adc_wait
 *
 * Description:
 *   Wait until bits of a register have a value.
 *
 * Input Parameters:
 *   address - The register
 *   mask    - The bits
 *   value   - The value to wait for
 *
 * Returned Value:
 *   OK or -ETIMEDOUT.
 *
 ****************************************************************************/

static int s32k3xx_adc_wait(uint32_t address, uint32_t mask, uint32_t value)
{
  int waited;

  for (waited = 0; waited < ADC_TIMEOUT_USEC; waited += ADC_POLL_USEC)
    {
      if ((getreg32(address) & mask) == value)
        {
          return OK;
        }

      up_udelay(ADC_POLL_USEC);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: s32k3xx_adc_collect
 *
 * Description:
 *   Pass new results to the upper half.
 *
 * Input Parameters:
 *   priv - The ADC
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_adc_collect(struct s32k3xx_adc_s *priv)
{
  uint32_t regval;
  uint8_t channel;
  int i;

  for (i = 0; i < priv->config->nchannels; i++)
    {
      channel = priv->config->channels[i].channel;

      /* Reading marks the result as read */

      regval = getreg32(priv->base + ADC_DATA_OFFSET(channel));
      if ((regval & ADC_PCDR_VALID) != 0 && priv->cb != NULL)
        {
          priv->cb->au_receive(&priv->dev, channel,
                               regval & ADC_PCDR_CDATA_MASK);
        }
    }
}

/****************************************************************************
 * Name: s32k3xx_adc_interrupt
 *
 * Description:
 *   All channels have been converted.
 *
 * Input Parameters:
 *   irq     - The IRQ number
 *   context - The interrupted register state
 *   arg     - The ADC
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int s32k3xx_adc_interrupt(int irq, void *context, void *arg)
{
  struct s32k3xx_adc_s *priv = arg;

  putreg32(ADC_ISR_ECH | ADC_ISR_EOC, priv->base + S32K3XX_ADC_ISR_OFFSET);
  s32k3xx_adc_collect(priv);
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_adc_calibrate
 *
 * Description:
 *   Calibrate the converter, which it needs after each reset.  Nothing may
 *   start a conversion meanwhile.
 *
 * Input Parameters:
 *   base  - The registers of the ADC, powered down
 *   clock - The frequency of the module clock
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_adc_calibrate(uint32_t base, uint32_t clock)
{
  uint32_t regval;
  int divider = 0;
  int ret;

  while ((clock >> divider) > ADC_CLOCK_MAX / 2)
    {
      divider++;
    }

  putreg32(ADC_MCR_PWDN | (divider << ADC_MCR_ADCLKSEL_SHIFT),
           base + S32K3XX_ADC_MCR_OFFSET);
  putreg32(divider << ADC_MCR_ADCLKSEL_SHIFT, base + S32K3XX_ADC_MCR_OFFSET);

  ret = s32k3xx_adc_wait(base + S32K3XX_ADC_MSR_OFFSET,
                         ADC_MSR_ADCSTATUS_MASK, ADC_MSR_ADCSTATUS_IDLE);
  if (ret < 0)
    {
      return ret;
    }

  modifyreg32(base + S32K3XX_ADC_CAL2_OFFSET, ADC_CAL2_ENX, 0);

  /* Some bits have to keep their values.  Writing one to TEST_FAIL clears an
   * earlier failure.
   */

  regval = getreg32(base + S32K3XX_ADC_CALBISTREG_OFFSET);
  regval &= ~(ADC_CALBISTREG_RESN_MASK | ADC_CALBISTREG_TSAMP_MASK);
  regval |= ADC_CALBISTREG_RESN_12BIT | ADC_CALBISTREG_TSAMP_22CYC |
            ADC_CALBISTREG_AVG_EN | ADC_CALBISTREG_NR_SMPL_32SMPL |
            ADC_CALBISTREG_TEST_FAIL;
  putreg32(regval, base + S32K3XX_ADC_CALBISTREG_OFFSET);
  regval &= ~ADC_CALBISTREG_TEST_FAIL;
  putreg32(regval | ADC_CALBISTREG_TEST_EN,
           base + S32K3XX_ADC_CALBISTREG_OFFSET);

  ret = s32k3xx_adc_wait(base + S32K3XX_ADC_CALBISTREG_OFFSET,
                         ADC_CALBISTREG_C_T_BUSY | ADC_CALBISTREG_TEST_EN,
                         0);
  if (ret < 0)
    {
      return ret;
    }

  if ((getreg32(base + S32K3XX_ADC_CALBISTREG_OFFSET) &
       ADC_CALBISTREG_TEST_FAIL) != 0 ||
      (getreg32(base + S32K3XX_ADC_MSR_OFFSET) & ADC_MSR_CALIBRTD) == 0)
    {
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: s32k3xx_adc_bind
 *
 * Description:
 *   Take the callbacks of the upper half.
 *
 * Input Parameters:
 *   dev      - The ADC device
 *   callback - The callbacks
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int s32k3xx_adc_bind(struct adc_dev_s *dev,
                            const struct adc_callback_s *callback)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;

  priv->cb = callback;
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_adc_untrigger
 *
 * Description:
 *   Disconnect the BCTU triggers of a synchronous ADC.
 *
 * Input Parameters:
 *   priv - The ADC
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_adc_untrigger(struct s32k3xx_adc_s *priv)
{
  uint32_t address;
  int i;

  for (i = 0; i < priv->config->nchannels; i++)
    {
      address = S32K3XX_BCTU_TRGCFG(priv->config->channels[i].trigger);
      putreg32(0, address);
      s32k3xx_adc_wait(address, BCTU_TRGCFG_FLAG, 0);

      /* Drop a trigger that came too late */

      putreg32(BCTU_TRGCFG_FLAG, address);
    }
}

/****************************************************************************
 * Name: s32k3xx_adc_reset
 *
 * Description:
 *   Stop the ADC and power it down.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_adc_reset(struct adc_dev_s *dev)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;

  putreg32(0, priv->base + S32K3XX_ADC_IMR_OFFSET);

  if (priv->config->synchronous)
    {
      s32k3xx_adc_untrigger(priv);
    }

  /* It can't power down while it still listens to the BCTU */

  modifyreg32(priv->base + S32K3XX_ADC_MCR_OFFSET,
              ADC_MCR_BCTUEN | ADC_MCR_NSTART, 0);
  modifyreg32(priv->base + S32K3XX_ADC_MCR_OFFSET, 0, ADC_MCR_PWDN);
  s32k3xx_adc_wait(priv->base + S32K3XX_ADC_MSR_OFFSET,
                   ADC_MSR_ADCSTATUS_MASK, ADC_MSR_ADCSTATUS_PWRDOWN);
}

/****************************************************************************
 * Name: s32k3xx_adc_setup
 *
 * Description:
 *   Calibrate the ADC and make it ready.  Called when the device is first
 *   opened, after s32k3xx_adc_reset().
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_adc_setup(struct adc_dev_s *dev)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;
  const struct s32k3xx_adc_config_s *config = priv->config;
  uint32_t selected[ADC_NGROUPS] =
    {
      0, 0, 0
    };

  uint32_t clock = s32k3xx_get_freq(CORE_CLK);
  uint32_t cycles;
  uint32_t regval;
  int divider = 0;
  int ret;
  int i;

  ret = s32k3xx_adc_calibrate(priv->base, clock);
  if (ret < 0)
    {
      aerr("ERROR: ADC%d calibration failed: %d\n", config->adc, ret);
      s32k3xx_adc_reset(dev);
      return ret;
    }

  while ((clock >> divider) > ADC_CLOCK_MAX)
    {
      divider++;
    }

  /* The clock and the trigger mode can only change while powered down.  With
   * OWREN, a new result replaces one that nobody has read.
   */

  regval = ADC_MCR_OWREN | (divider << ADC_MCR_ADCLKSEL_SHIFT);
  if (config->synchronous)
    {
      regval |= ADC_MCR_BCTUEN;  /* BCTU_MODE = 0: no other triggers */
    }

  modifyreg32(priv->base + S32K3XX_ADC_MCR_OFFSET, 0, ADC_MCR_PWDN);
  ret = s32k3xx_adc_wait(priv->base + S32K3XX_ADC_MSR_OFFSET,
                         ADC_MSR_ADCSTATUS_MASK, ADC_MSR_ADCSTATUS_PWRDOWN);
  if (ret < 0)
    {
      return ret;
    }

  putreg32(regval | ADC_MCR_PWDN, priv->base + S32K3XX_ADC_MCR_OFFSET);

  /* Round the sampling time up */

  cycles = ((uint64_t)config->sample_ns * (clock >> divider) + 999999999) /
           1000000000;
  cycles = cycles < ADC_SAMPLE_CYC_MIN ? ADC_SAMPLE_CYC_MIN :
           cycles > ADC_SAMPLE_CYC_MAX ? ADC_SAMPLE_CYC_MAX : cycles;

  if (!config->synchronous)
    {
      for (i = 0; i < config->nchannels; i++)
        {
          selected[config->channels[i].channel / 32] |=
            1u << (config->channels[i].channel % 32);
        }
    }

  for (i = 0; i < ADC_NGROUPS; i++)
    {
      putreg32(cycles, priv->base + ADC_CTR_OFFSET(i));
      putreg32(selected[i], priv->base + ADC_NCMR_OFFSET(i));
    }

  /* Drop what is left from an earlier use */

  for (i = 0; i < config->nchannels; i++)
    {
      getreg32(priv->base + ADC_DATA_OFFSET(config->channels[i].channel));
    }

  putreg32(ADC_ISR_ECH | ADC_ISR_EOC, priv->base + S32K3XX_ADC_ISR_OFFSET);

  putreg32(regval, priv->base + S32K3XX_ADC_MCR_OFFSET);

  if (!config->synchronous)
    {
      ret = irq_attach(priv->irq, s32k3xx_adc_interrupt, priv);
      if (ret == OK)
        {
          up_enable_irq(priv->irq);
        }

      return ret;
    }

  /* The BCTU could hang on a trigger while the ADC is off, so connect the
   * triggers last.  Without an interrupt or DMA it only starts conversions;
   * the results are in the data registers of the ADC as well.
   */

  modifyreg32(S32K3XX_BCTU_MCR, BCTU_MCR_MDIS | BCTU_MCR_FRZ,
              BCTU_MCR_GTRGEN);

  for (i = 0; i < config->nchannels; i++)
    {
      putreg32(BCTU_TRGCFG_CHANNEL(config->channels[i].channel) |
               BCTU_TRGCFG_ADC(config->adc) | BCTU_TRGCFG_DEST_ADCDR |
               BCTU_TRGCFG_TRIGEN,
               S32K3XX_BCTU_TRGCFG(config->channels[i].trigger));
    }

  return OK;
}

/****************************************************************************
 * Name: s32k3xx_adc_shutdown
 *
 * Description:
 *   Stop the ADC.  Called when the device is closed.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_adc_shutdown(struct adc_dev_s *dev)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;

  s32k3xx_adc_reset(dev);

  if (!priv->config->synchronous)
    {
      up_disable_irq(priv->irq);
      irq_detach(priv->irq);
    }
}

/****************************************************************************
 * Name: s32k3xx_adc_rxint
 *
 * Description:
 *   Enable or disable the interrupt at the end of the conversions.
 *
 * Input Parameters:
 *   dev    - The ADC device
 *   enable - true to enable
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_adc_rxint(struct adc_dev_s *dev, bool enable)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;

  if (!priv->config->synchronous)
    {
      putreg32(enable ? ADC_IMR_MSKECH : 0,
               priv->base + S32K3XX_ADC_IMR_OFFSET);
    }
}

/****************************************************************************
 * Name: s32k3xx_adc_convert
 *
 * Description:
 *   Convert channels of a synchronous ADC with software triggers.
 *
 * Input Parameters:
 *   priv - The ADC
 *   mask - Bit n for the channel at index n of the configuration
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_adc_convert(struct s32k3xx_adc_s *priv, uint32_t mask)
{
  const struct s32k3xx_adc_config_s *config = priv->config;
  irqstate_t flags;
  uint32_t address;
  uint32_t bit;
  uint32_t reg;
  int ret = OK;
  int i;

  if (!config->synchronous || (mask >> config->nchannels) != 0)
    {
      return -EINVAL;
    }

  for (i = 0; i < config->nchannels; i++)
    {
      if ((mask & (1u << i)) == 0)
        {
          continue;
        }

      /* The hardware trigger has to be off, and its conversion over */

      address = S32K3XX_BCTU_TRGCFG(config->channels[i].trigger);
      modifyreg32(address, BCTU_TRGCFG_TRIGEN | BCTU_TRGCFG_FLAG, 0);
      if (s32k3xx_adc_wait(address, BCTU_TRGCFG_FLAG, 0) < 0)
        {
          mask &= ~(1u << i);
          ret = -ETIMEDOUT;
          continue;
        }

      reg = S32K3XX_BCTU_SFTRGR(config->channels[i].trigger / 32);
      bit = 1u << (config->channels[i].trigger % 32);

      flags = spin_lock_irqsave(&priv->lock);
      putreg32(BCTU_WRPROT_ONCE, S32K3XX_BCTU_WRPROT);
      putreg32(bit, reg);
      spin_unlock_irqrestore(&priv->lock, flags);
    }

  for (i = 0; i < config->nchannels; i++)
    {
      if ((mask & (1u << i)) != 0)
        {
          address = S32K3XX_BCTU_TRGCFG(config->channels[i].trigger);
          reg = S32K3XX_BCTU_SFTRGR(config->channels[i].trigger / 32);
          bit = 1u << (config->channels[i].trigger % 32);

          if (s32k3xx_adc_wait(reg, bit, 0) < 0 ||
              s32k3xx_adc_wait(address, BCTU_TRGCFG_FLAG, 0) < 0)
            {
              ret = -ETIMEDOUT;
            }
        }
    }

  /* Reconnect all, also after a failure.  The current of an output that has
   * lost its trigger would go unseen.
   */

  for (i = 0; i < config->nchannels; i++)
    {
      modifyreg32(S32K3XX_BCTU_TRGCFG(config->channels[i].trigger),
                  BCTU_TRGCFG_FLAG, BCTU_TRGCFG_TRIGEN);
    }

  return ret;
}

/****************************************************************************
 * Name: s32k3xx_adc_ioctl
 *
 * Description:
 *   Handle the commands of the ADC.
 *
 * Input Parameters:
 *   dev - The ADC device
 *   cmd - ANIOC_TRIGGER, ANIOC_GET_NCHANNELS or ANIOC_S32K3XX_CONVERT
 *   arg - The channels for ANIOC_S32K3XX_CONVERT
 *
 * Returned Value:
 *   OK or the number of channels; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_adc_ioctl(struct adc_dev_s *dev, int cmd,
                             unsigned long arg)
{
  struct s32k3xx_adc_s *priv = dev->ad_priv;
  irqstate_t flags;
  int ret = OK;

  switch (cmd)
    {
      case ANIOC_TRIGGER:
        if (priv->config->synchronous)
          {
            s32k3xx_adc_collect(priv);
            break;
          }

        flags = spin_lock_irqsave(&priv->lock);
        if ((getreg32(priv->base + S32K3XX_ADC_MSR_OFFSET) &
             ADC_MSR_NSTART) != 0)
          {
            ret = -EBUSY;
          }
        else
          {
            modifyreg32(priv->base + S32K3XX_ADC_MCR_OFFSET, 0,
                        ADC_MCR_NSTART);
          }

        spin_unlock_irqrestore(&priv->lock, flags);
        break;

      case ANIOC_S32K3XX_CONVERT:
        ret = s32k3xx_adc_convert(priv, arg);
        break;

      case ANIOC_GET_NCHANNELS:
        ret = priv->config->nchannels;
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_adcinitialize
 *
 * Description:
 *   Get the lower half of an ADC, to be registered with adc_register().  See
 *   the header file.
 *
 * Input Parameters:
 *   config - The ADC and its channels; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct adc_dev_s *
s32k3xx_adcinitialize(const struct s32k3xx_adc_config_s *config)
{
  struct s32k3xx_adc_s *priv;
  int i;

  if (config->adc >= ADC_NINSTANCES ||
      config->sample_ns < ADC_SAMPLE_NS_MIN)
    {
      return NULL;
    }

  for (i = 0; i < config->nchannels; i++)
    {
      if (config->channels[i].channel >= ADC_NCHANNELS ||
          (config->synchronous &&
           config->channels[i].trigger >= S32K3XX_BCTU_NTRIGGERS))
        {
          return NULL;
        }
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->dev.ad_ops = &g_adc_ops;
  priv->dev.ad_priv = priv;
  priv->config = config;
  priv->base = g_adc_base[config->adc];
  priv->irq = S32K3XX_IRQ_ADC0 + config->adc;
  spin_lock_init(&priv->lock);
  return &priv->dev;
}

#endif /* CONFIG_S32K3XX_ADC */
