/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_emios_pwm.c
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
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/pwm.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_emios.h"
#include "s32k3xx_clockconfig.h"
#include "s32k3xx_clocknames.h"
#include "s32k3xx_emios_pwm.h"
#include "s32k3xx_pin.h"

#ifdef CONFIG_S32K3XX_EMIOS_PWM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define EMIOS_NINSTANCES     3
#define EMIOS_NCHANNELS      24

/* A time base counts either the module clock or the output of the global
 * prescaler, through its own prescaler.  With this ratio, a 160 MHz clock
 * gives 10 Hz to 1 MHz and more, always with the finest step that the 16-bit
 * counter allows.
 */

#define EMIOS_GLOBAL_DIV     16
#define EMIOS_LOCAL_DIV_MAX  16

/* The counter runs from 1 to the period */

#define EMIOS_PERIOD_MIN     4
#define EMIOS_PERIOD_MAX     0xfffe
#define EMIOS_NEVER          0       /* No match in modulus counter mode */
#define EMIOS_ALWAYS_ON      0xffff  /* Trailing edge beyond any period */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct s32k3xx_emios_pwm_s
{
  const struct pwm_ops_s *ops;       /* Must be first */
  const struct s32k3xx_emios_pwm_config_s *config;
  uint32_t base;                     /* Registers of the eMIOS instance */
  uint32_t frequency;                /* 0 while the time base is stopped */
  uint32_t period;                   /* In counts */
  uint32_t prescaler;                /* Bits for the UC control register */
  uint32_t prescaler2;               /* Bits for the UC control 2 register */
  uint32_t counts_per_ms;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int emios_pwm_setup(struct pwm_lowerhalf_s *dev);
static int emios_pwm_shutdown(struct pwm_lowerhalf_s *dev);
static int emios_pwm_start(struct pwm_lowerhalf_s *dev,
                           const struct pwm_info_s *info);
static int emios_pwm_stop(struct pwm_lowerhalf_s *dev);
static int emios_pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                           unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct pwm_ops_s g_emios_pwm_ops =
{
  .setup    = emios_pwm_setup,
  .shutdown = emios_pwm_shutdown,
  .start    = emios_pwm_start,
  .stop     = emios_pwm_stop,
  .ioctl    = emios_pwm_ioctl,
};

static const uint32_t g_emios_base[EMIOS_NINSTANCES] =
{
  S32K3XX_EMIOS0_BASE, S32K3XX_EMIOS1_BASE, S32K3XX_EMIOS2_BASE
};

/* The time base that drives each channel, or NULL if its output is low */

static struct s32k3xx_emios_pwm_s
  *g_emios_owner[EMIOS_NINSTANCES][EMIOS_NCHANNELS];

static bool g_emios_ready[EMIOS_NINSTANCES];
static spinlock_t g_emios_lock = SP_UNLOCKED;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: emios_pwm_bus
 *
 * Description:
 *   Find how a channel selects the counter bus of a time base.
 *
 * Input Parameters:
 *   timebase - The channel that counts
 *   channel  - The channel that uses the count
 *   bsl      - The location to return the bus select bits
 *
 * Returned Value:
 *   true if the channel can use the time base.
 *
 ****************************************************************************/

static bool emios_pwm_bus(uint8_t timebase, uint8_t channel, uint32_t *bsl)
{
  if (channel >= EMIOS_NCHANNELS || channel == timebase)
    {
      return false;
    }

  switch (timebase)
    {
      case 23:
        *bsl = EMIOS_C_BSL_BUSA;
        return true;

      case 22:
        *bsl = EMIOS_C_BSL_BUSF;
        return true;

      case 0:
      case 8:
      case 16:
        *bsl = EMIOS_C_BSL_BUSBCD;
        return channel / 8 == timebase / 8;

      default:
        return false;
    }
}

/****************************************************************************
 * Name: emios_pwm_divider
 *
 * Description:
 *   Find the smallest prescaler that makes the period fit the counter.
 *
 * Input Parameters:
 *   priv      - The time base
 *   frequency - The PWM frequency in Hz
 *   period    - The location to return the period in counts
 *
 * Returned Value:
 *   OK, or -ERANGE if the frequency is not possible.
 *
 ****************************************************************************/

static int emios_pwm_divider(struct s32k3xx_emios_pwm_s *priv,
                             uint32_t frequency, uint32_t *period)
{
  uint32_t clock = s32k3xx_get_freq(CORE_CLK);
  uint32_t global = 1;
  uint32_t local = 1;
  uint64_t divisor;
  uint64_t counts;

  if (frequency == 0 || clock == 0)
    {
      return -ERANGE;
    }

  for (; ; )
    {
      divisor = (uint64_t)global * local * frequency;
      counts = (clock + divisor / 2) / divisor;
      if (counts <= EMIOS_PERIOD_MAX)
        {
          break;
        }

      if (++local > EMIOS_LOCAL_DIV_MAX)
        {
          if (global != 1)
            {
              return -ERANGE;
            }

          global = EMIOS_GLOBAL_DIV;
          local = 1;
        }
    }

  if (counts < EMIOS_PERIOD_MIN)
    {
      return -ERANGE;
    }

  *period = counts;
  priv->counts_per_ms = clock / global / local / 1000;

  /* The two low bits of the prescaler appear in both control registers */

  priv->prescaler = ((local - 1) << EMIOS_C_UCPRE_SHIFT) &
                    EMIOS_C_UCPRE_MASK;
  priv->prescaler2 = EMIOS_C2_UCEXTPRE(local - 1);
  if (global == 1)
    {
      priv->prescaler2 |= EMIOS_C2_UCPRECLK;
    }

  return OK;
}

/****************************************************************************
 * Name: emios_pwm_wrap
 *
 * Description:
 *   Bring a position that is up to one period too large back into 1..period.
 *
 * Input Parameters:
 *   priv     - The time base
 *   position - The position in counts
 *
 * Returned Value:
 *   The position in the period.
 *
 ****************************************************************************/

static uint32_t emios_pwm_wrap(struct s32k3xx_emios_pwm_s *priv,
                               uint32_t position)
{
  return position > priv->period ? position - priv->period : position;
}

/****************************************************************************
 * Name: emios_pwm_width
 *
 * Description:
 *   Convert a duty cycle to counts.
 *
 * Input Parameters:
 *   priv - The time base
 *   duty - The duty cycle; 0xffff, the largest 16-bit fraction, is always on
 *
 * Returned Value:
 *   The length of the pulse in counts, up to the period.
 *
 ****************************************************************************/

static uint32_t emios_pwm_width(struct s32k3xx_emios_pwm_s *priv,
                                ub16_t duty)
{
  if (duty >= 0xffff)
    {
      return priv->period;
    }

  return ((uint64_t)duty * priv->period + b16HALF) >> 16;
}

/****************************************************************************
 * Name: emios_pwm_low
 *
 * Description:
 *   Drive an output low, now.
 *
 * Input Parameters:
 *   priv    - Any time base of the eMIOS instance
 *   channel - The eMIOS channel
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void emios_pwm_low(struct s32k3xx_emios_pwm_s *priv, uint8_t channel)
{
  putreg32(EMIOS_C_MODE_GPOUT,
           priv->base + S32K3XX_EMIOS_C_OFFSET(channel));
  g_emios_owner[priv->config->emios][channel] = NULL;
}

/****************************************************************************
 * Name: emios_pwm_duty
 *
 * Description:
 *   Set the duty cycle of an output.
 *
 * Input Parameters:
 *   priv  - The time base, running
 *   chan  - The output
 *   width - The length of the pulse in counts, up to the period
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void emios_pwm_duty(struct s32k3xx_emios_pwm_s *priv,
                           const struct s32k3xx_emios_pwm_chan_s *chan,
                           uint32_t width)
{
  struct s32k3xx_emios_pwm_s **owner =
    &g_emios_owner[priv->config->emios][chan->channel];
  uint32_t base = priv->base;
  uint32_t lead = 1 + chan->phase * priv->period / 256;
  uint32_t active = width;
  uint32_t trail;
  uint32_t trigger = EMIOS_NEVER;
  uint32_t early;
  uint32_t regval;

  if (width == 0)
    {
      emios_pwm_low(priv, chan->channel);
      return;
    }

  if (*owner == priv)
    {
      /* Reading gives the trailing edge of the pulse in progress */

      trail = getreg32(base + S32K3XX_EMIOS_B_OFFSET(chan->channel)) &
              EMIOS_B_MASK;
      active = trail > priv->period ? priv->period :
               trail > lead ? trail - lead : trail + priv->period - lead;
    }

  trail = width == priv->period ? EMIOS_ALWAYS_ON :
          emios_pwm_wrap(priv, lead + width);

  /* The trigger moves at once, the trailing edge with the next pulse.  Keep
   * the trigger inside the shorter of the two pulses.
   */

  if (chan->trigger_ns != 0)
    {
      early = (uint64_t)chan->trigger_ns * priv->counts_per_ms / 1000000 + 1;
      active = active < width ? active : width;
      if (active > early)
        {
          trigger = emios_pwm_wrap(priv, lead + active - early);
        }
    }

  if (*owner == priv)
    {
      putreg32(trigger, base + S32K3XX_EMIOS_ALTA_OFFSET(chan->channel));
      putreg32(trail, base + S32K3XX_EMIOS_B_OFFSET(chan->channel));
      return;
    }

  /* The registers have to be right before the PWM mode starts.  A write to A
   * sets the trigger as well, so that comes last.  The output stays low
   * until the first leading edge.
   */

  emios_pwm_low(priv, chan->channel);
  putreg32(priv->prescaler2,
           base + S32K3XX_EMIOS_C2_OFFSET(chan->channel));
  putreg32(lead, base + S32K3XX_EMIOS_A_OFFSET(chan->channel));
  putreg32(trail, base + S32K3XX_EMIOS_B_OFFSET(chan->channel));
  putreg32(trigger, base + S32K3XX_EMIOS_ALTA_OFFSET(chan->channel));
  putreg32(EMIOS_S_FLAG | EMIOS_S_OVR,
           base + S32K3XX_EMIOS_S_OFFSET(chan->channel));

  emios_pwm_bus(priv->config->timebase, chan->channel, &regval);
  regval |= EMIOS_C_MODE_OPWMT | EMIOS_C_EDPOL | priv->prescaler |
            EMIOS_C_UCPREN;
  if (chan->trigger_ns != 0)
    {
      /* Hand the flag to the hardware: the BCTU clears it */

      regval |= EMIOS_C_FEN | EMIOS_C_DMA;
    }

  putreg32(regval, base + S32K3XX_EMIOS_C_OFFSET(chan->channel));
  *owner = priv;
}

/****************************************************************************
 * Name: emios_pwm_halt
 *
 * Description:
 *   Drive all outputs of a time base low and stop it.
 *
 * Input Parameters:
 *   priv - The time base
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void emios_pwm_halt(struct s32k3xx_emios_pwm_s *priv)
{
  int i;

  for (i = 0; i < EMIOS_NCHANNELS; i++)
    {
      if (g_emios_owner[priv->config->emios][i] == priv)
        {
          emios_pwm_low(priv, i);
        }
    }

  putreg32(EMIOS_C_MODE_GPIN,
           priv->base + S32K3XX_EMIOS_C_OFFSET(priv->config->timebase));
  priv->frequency = 0;
}

/****************************************************************************
 * Name: emios_pwm_run
 *
 * Description:
 *   Start the time base.
 *
 * Input Parameters:
 *   priv - The time base, halted, with its prescalers and period set
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void emios_pwm_run(struct s32k3xx_emios_pwm_s *priv)
{
  uint8_t timebase = priv->config->timebase;

  putreg32(priv->prescaler2,
           priv->base + S32K3XX_EMIOS_C2_OFFSET(timebase));
  putreg32(1, priv->base + S32K3XX_EMIOS_CNT_OFFSET(timebase));
  putreg32(priv->period, priv->base + S32K3XX_EMIOS_A_OFFSET(timebase));
  putreg32(EMIOS_C_MODE_MCB_UPCNT_INTCLK | EMIOS_C_BSL_INTCNT |
           priv->prescaler | EMIOS_C_UCPREN,
           priv->base + S32K3XX_EMIOS_C_OFFSET(timebase));
}

/****************************************************************************
 * Name: emios_pwm_find
 *
 * Description:
 *   Find the configuration of an output.
 *
 * Input Parameters:
 *   priv    - The time base
 *   channel - The eMIOS channel
 *
 * Returned Value:
 *   The configuration, or NULL if this time base doesn't have the output.
 *
 ****************************************************************************/

static const struct s32k3xx_emios_pwm_chan_s *
emios_pwm_find(struct s32k3xx_emios_pwm_s *priv, int channel)
{
  int i;

  for (i = 0; i < priv->config->nchannels; i++)
    {
      if (priv->config->channels[i].channel == channel)
        {
          return &priv->config->channels[i];
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: emios_pwm_setup
 *
 * Description:
 *   Make the pins outputs of the eMIOS, low.  Called when the device is
 *   opened.
 *
 * Input Parameters:
 *   dev - The PWM lower half
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_pwm_setup(struct pwm_lowerhalf_s *dev)
{
  struct s32k3xx_emios_pwm_s *priv = (struct s32k3xx_emios_pwm_s *)dev;
  const struct s32k3xx_emios_pwm_config_s *config = priv->config;
  irqstate_t flags;
  int i;

  flags = spin_lock_irqsave(&g_emios_lock);

  if (!g_emios_ready[config->emios])
    {
      /* No freeze for a debugger: it would hold an output on */

      putreg32(0, priv->base + S32K3XX_EMIOS_MCR_OFFSET);
      putreg32(0, priv->base + S32K3XX_EMIOS_OUDIS_OFFSET);
      putreg32(0, priv->base + S32K3XX_EMIOS_UCDIS_OFFSET);
      putreg32(EMIOS_MCR_GPRE(EMIOS_GLOBAL_DIV - 1) | EMIOS_MCR_GPREN |
               EMIOS_MCR_GTBE, priv->base + S32K3XX_EMIOS_MCR_OFFSET);
      g_emios_ready[config->emios] = true;
    }

  for (i = 0; i < config->nchannels; i++)
    {
      /* Another time base may already be driving it */

      if (g_emios_owner[config->emios][config->channels[i].channel] == NULL)
        {
          emios_pwm_low(priv, config->channels[i].channel);
        }
    }

  spin_unlock_irqrestore(&g_emios_lock, flags);

  for (i = 0; i < config->nchannels; i++)
    {
      s32k3xx_pinconfig(config->channels[i].pincfg);
    }

  return OK;
}

/****************************************************************************
 * Name: emios_pwm_shutdown
 *
 * Description:
 *   Drive the outputs low.  Called when the device is closed.
 *
 * Input Parameters:
 *   dev - The PWM lower half
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_pwm_shutdown(struct pwm_lowerhalf_s *dev)
{
  return emios_pwm_stop(dev);
}

/****************************************************************************
 * Name: emios_pwm_start
 *
 * Description:
 *   Start the outputs, or change them while they run.
 *
 * Input Parameters:
 *   dev  - The PWM lower half
 *   info - The frequency, and the duty of each output
 *
 * Returned Value:
 *   OK, or a negated errno value; then nothing has changed.
 *
 ****************************************************************************/

static int emios_pwm_start(struct pwm_lowerhalf_s *dev,
                           const struct pwm_info_s *info)
{
  struct s32k3xx_emios_pwm_s *priv = (struct s32k3xx_emios_pwm_s *)dev;
  struct s32k3xx_emios_pwm_s next = *priv;
  uint32_t listed = 0;
  irqstate_t flags;
  int channel;
  int ret;
  int i;

  /* Check everything first */

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      channel = info->channels[i].channel;
      if (channel < 0)
        {
          break;
        }

      if (channel > 0 && emios_pwm_find(priv, channel - 1) == NULL)
        {
          pwmerr("ERROR: no channel %d\n", channel);
          return -EINVAL;
        }
    }

  if (info->frequency != priv->frequency)
    {
      ret = emios_pwm_divider(&next, info->frequency, &next.period);
      if (ret < 0)
        {
          pwmerr("ERROR: %" PRIu32 " Hz is not possible\n",
                 (uint32_t)info->frequency);
          return ret;
        }
    }

  flags = spin_lock_irqsave(&g_emios_lock);

  if (info->frequency != priv->frequency)
    {
      emios_pwm_halt(priv);
      *priv = next;
      priv->frequency = info->frequency;
      emios_pwm_run(priv);
    }

  for (i = 0; i < CONFIG_PWM_NCHANNELS; i++)
    {
      channel = info->channels[i].channel - 1;
      if (channel < -1)
        {
          break;
        }

      if (channel >= 0)
        {
          emios_pwm_duty(priv, emios_pwm_find(priv, channel),
                         emios_pwm_width(priv, info->channels[i].duty));
          listed |= 1u << channel;
        }
    }

  for (i = 0; i < EMIOS_NCHANNELS; i++)
    {
      if (g_emios_owner[priv->config->emios][i] == priv &&
          (listed & (1u << i)) == 0)
        {
          emios_pwm_low(priv, i);
        }
    }

  spin_unlock_irqrestore(&g_emios_lock, flags);
  return OK;
}

/****************************************************************************
 * Name: emios_pwm_stop
 *
 * Description:
 *   Drive the outputs low and stop the time base.
 *
 * Input Parameters:
 *   dev - The PWM lower half
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_pwm_stop(struct pwm_lowerhalf_s *dev)
{
  irqstate_t flags;

  flags = spin_lock_irqsave(&g_emios_lock);
  emios_pwm_halt((struct s32k3xx_emios_pwm_s *)dev);
  spin_unlock_irqrestore(&g_emios_lock, flags);
  return OK;
}

/****************************************************************************
 * Name: emios_pwm_ioctl
 *
 * Description:
 *   There are no commands beyond those of the upper half.
 *
 * Input Parameters:
 *   dev - The PWM lower half
 *   cmd - The command
 *   arg - Its argument
 *
 * Returned Value:
 *   -ENOTTY
 *
 ****************************************************************************/

static int emios_pwm_ioctl(struct pwm_lowerhalf_s *dev, int cmd,
                           unsigned long arg)
{
  return -ENOTTY;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_emios_pwminitialize
 *
 * Description:
 *   Get the PWM lower half of an eMIOS time base, to be registered with
 *   pwm_register().  See the header file.
 *
 * Input Parameters:
 *   config - The time base and its outputs; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct pwm_lowerhalf_s *
s32k3xx_emios_pwminitialize(const struct s32k3xx_emios_pwm_config_s *config)
{
  struct s32k3xx_emios_pwm_s *priv;
  uint32_t bsl;
  int i;

  if (config->emios >= EMIOS_NINSTANCES)
    {
      return NULL;
    }

  for (i = 0; i < config->nchannels; i++)
    {
      if (!emios_pwm_bus(config->timebase, config->channels[i].channel,
                         &bsl))
        {
          pwmerr("ERROR: channel %d can't use time base %d\n",
                 config->channels[i].channel, config->timebase);
          return NULL;
        }
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv != NULL)
    {
      priv->ops = &g_emios_pwm_ops;
      priv->config = config;
      priv->base = g_emios_base[config->emios];
    }

  return (struct pwm_lowerhalf_s *)priv;
}

#endif /* CONFIG_S32K3XX_EMIOS_PWM */
