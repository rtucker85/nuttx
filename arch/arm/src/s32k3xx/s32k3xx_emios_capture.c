/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_emios_capture.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/capture.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_emios.h"
#include "s32k3xx_clockconfig.h"
#include "s32k3xx_clocknames.h"
#include "s32k3xx_emios_capture.h"
#include "s32k3xx_pin.h"

#ifdef CONFIG_S32K3XX_EMIOS_CAPTURE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define EMIOS_NINSTANCES     3
#define EMIOS_NCHANNELS      16

/* All inputs of an instance share counter bus A, which is channel 23.  With
 * a 160 MHz clock it counts at 2.5 MHz, and starts again after 20 ms.
 */

#define EMIOS_GLOBAL_DIV     16
#define EMIOS_LOCAL_DIV      4
#define EMIOS_DIV            (EMIOS_GLOBAL_DIV * EMIOS_LOCAL_DIV)
#define EMIOS_TIMEBASE       23
#define EMIOS_WRAP           50000

/* Channel 22 interrupts twice as often, so that no time or edge is missed */

#define EMIOS_TICK           22

#define EMIOS_PRESCALER      (((EMIOS_LOCAL_DIV - 1) << \
                               EMIOS_C_UCPRE_SHIFT) & EMIOS_C_UCPRE_MASK)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct s32k3xx_emios_capture_s
{
  const struct cap_ops_s *ops;  /* Must be first */
  const struct s32k3xx_emios_capture_config_s *config;
  uint32_t base;
  bool seen;                    /* There has been an edge */
  uint64_t edge;                /* Time of the last edge */
  uint64_t period;              /* Of the last pulse; 0 if not known yet */
};

/* The time bases of an eMIOS instance */

struct s32k3xx_emios_time_s
{
  bool running;
  uint32_t last;                /* Last reading of the counter */
  uint64_t now;                 /* Time of that reading, in counts */
  struct s32k3xx_emios_capture_s *inputs[EMIOS_NCHANNELS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int emios_capture_start(struct cap_lowerhalf_s *lower);
static int emios_capture_stop(struct cap_lowerhalf_s *lower);
static int emios_capture_getduty(struct cap_lowerhalf_s *lower,
                                 uint8_t *duty);
static int emios_capture_getfreq(struct cap_lowerhalf_s *lower,
                                 uint32_t *freq);
static int emios_capture_getperiod(struct cap_lowerhalf_s *lower,
                                   uint32_t *period);
static int emios_capture_getstate(struct cap_lowerhalf_s *lower,
                                  uint8_t *state);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct cap_ops_s g_emios_capture_ops =
{
  .start           = emios_capture_start,
  .stop            = emios_capture_stop,
  .getduty         = emios_capture_getduty,
  .getfreq         = emios_capture_getfreq,
  .getperiod       = emios_capture_getperiod,
  .start_capture   = emios_capture_start,
  .stop_capture    = emios_capture_stop,
  .get_input_state = emios_capture_getstate,
};

static const uint32_t g_emios_base[EMIOS_NINSTANCES] =
{
  S32K3XX_EMIOS0_BASE, S32K3XX_EMIOS1_BASE, S32K3XX_EMIOS2_BASE
};

static const int g_emios_irq[EMIOS_NINSTANCES] =
{
  S32K3XX_IRQ_EMIOS0_20_23, S32K3XX_IRQ_EMIOS1_20_23,
  S32K3XX_IRQ_EMIOS2_20_23
};

static struct s32k3xx_emios_time_s g_emios_time[EMIOS_NINSTANCES];
static spinlock_t g_emios_capture_lock = SP_UNLOCKED;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: emios_capture_now
 *
 * Description:
 *   Get the time.  This has to be called at least once per turn of the
 *   counter.
 *
 * Input Parameters:
 *   emios - The eMIOS instance
 *
 * Returned Value:
 *   The time in counts.
 *
 ****************************************************************************/

static uint64_t emios_capture_now(int emios)
{
  struct s32k3xx_emios_time_s *time = &g_emios_time[emios];
  uint32_t count = getreg32(g_emios_base[emios] +
                            S32K3XX_EMIOS_CNT_OFFSET(EMIOS_TIMEBASE));

  time->now += (count + EMIOS_WRAP - time->last) % EMIOS_WRAP;
  time->last = count;
  return time->now;
}

/****************************************************************************
 * Name: emios_capture_update
 *
 * Description:
 *   Look for new edges on an input.
 *
 * Input Parameters:
 *   priv - The input
 *
 * Returned Value:
 *   The time in counts.
 *
 ****************************************************************************/

static uint64_t emios_capture_update(struct s32k3xx_emios_capture_s *priv)
{
  uint32_t status = priv->base +
                    S32K3XX_EMIOS_S_OFFSET(priv->config->channel);
  uint32_t newest;
  uint32_t before;
  uint32_t period;
  uint64_t elapsed;
  uint64_t edge;
  uint64_t now;

  if ((getreg32(status) & EMIOS_S_FLAG) == 0)
    {
      return emios_capture_now(priv->config->emios);
    }

  /* Clear the flag first: an edge from here on sets it again.  Reading A
   * holds the matching B until that has been read as well.
   */

  putreg32(EMIOS_S_FLAG | EMIOS_S_OVR, status);
  newest = getreg32(priv->base +
                    S32K3XX_EMIOS_A_OFFSET(priv->config->channel));
  before = getreg32(priv->base +
                    S32K3XX_EMIOS_B_OFFSET(priv->config->channel));
  now    = emios_capture_now(priv->config->emios);

  /* The flag was clear less than one turn of the counter ago, so the edge
   * is no older than that.
   */

  edge   = now - (g_emios_time[priv->config->emios].last + EMIOS_WRAP -
                  newest) % EMIOS_WRAP;
  period = (newest + EMIOS_WRAP - before) % EMIOS_WRAP;

  if (priv->seen && edge != priv->edge)
    {
      /* The two captured edges may be several turns apart.  That is so if
       * the earlier one is the last edge that was seen here.
       */

      elapsed = edge - priv->edge;
      if (elapsed % EMIOS_WRAP == period)
        {
          priv->period = elapsed;
        }
      else
        {
          priv->period = period == 0 ? EMIOS_WRAP : period;
        }
    }

  priv->seen = true;
  priv->edge = edge;
  return now;
}

/****************************************************************************
 * Name: emios_capture_interrupt
 *
 * Description:
 *   Keep the time, and look at all inputs of an eMIOS instance.
 *
 * Input Parameters:
 *   irq     - The IRQ number
 *   context - The interrupted register state
 *   arg     - The number of the eMIOS instance
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_capture_interrupt(int irq, void *context, void *arg)
{
  int emios = (int)(uintptr_t)arg;
  irqstate_t flags;
  int i;

  flags = spin_lock_irqsave(&g_emios_capture_lock);

  putreg32(EMIOS_S_FLAG | EMIOS_S_OVR,
           g_emios_base[emios] + S32K3XX_EMIOS_S_OFFSET(EMIOS_TICK));
  emios_capture_now(emios);

  for (i = 0; i < EMIOS_NCHANNELS; i++)
    {
      if (g_emios_time[emios].inputs[i] != NULL)
        {
          emios_capture_update(g_emios_time[emios].inputs[i]);
        }
    }

  spin_unlock_irqrestore(&g_emios_capture_lock, flags);
  return OK;
}

/****************************************************************************
 * Name: emios_capture_counter
 *
 * Description:
 *   Start a time base.
 *
 * Input Parameters:
 *   base    - The registers of the eMIOS instance
 *   channel - The eMIOS channel
 *   period  - The counts per turn
 *   control - More bits for its control register
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void emios_capture_counter(uint32_t base, int channel,
                                  uint32_t period, uint32_t control)
{
  putreg32(EMIOS_C_MODE_GPIN, base + S32K3XX_EMIOS_C_OFFSET(channel));
  putreg32(1, base + S32K3XX_EMIOS_CNT_OFFSET(channel));
  putreg32(period, base + S32K3XX_EMIOS_A_OFFSET(channel));
  putreg32(EMIOS_C2_UCEXTPRE(EMIOS_LOCAL_DIV - 1),
           base + S32K3XX_EMIOS_C2_OFFSET(channel));
  putreg32(EMIOS_C_MODE_MCB_UPCNT_INTCLK | EMIOS_C_UCPREN |
           EMIOS_PRESCALER | control,
           base + S32K3XX_EMIOS_C_OFFSET(channel));
}

/****************************************************************************
 * Name: emios_capture_filter
 *
 * Description:
 *   Get the control bits for an input filter.
 *
 * Input Parameters:
 *   filter_ns - Length of the pulses to ignore
 *
 * Returned Value:
 *   The bits.
 *
 ****************************************************************************/

static uint32_t emios_capture_filter(uint32_t filter_ns)
{
  uint32_t clock = s32k3xx_get_freq(CORE_CLK);
  uint32_t source = EMIOS_C_FCK;
  uint32_t cycles;
  uint32_t n;

  if (filter_ns == 0)
    {
      return EMIOS_C_IF_BYPASS;
    }

  /* Up to 16 module clocks, or else up to 16 counts of the prescaler */

  cycles = ((uint64_t)clock * filter_ns + 999999999) / 1000000000;
  if (cycles > 16)
    {
      source = 0;
      cycles = (cycles + EMIOS_DIV - 1) / EMIOS_DIV;
    }

  for (n = 1; n < 8 && n * 2 < cycles; n *= 2);

  return source | (n << EMIOS_C_IF_SHIFT);
}

/****************************************************************************
 * Name: emios_capture_start
 *
 * Description:
 *   Start to measure.
 *
 * Input Parameters:
 *   lower - The input
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int emios_capture_start(struct cap_lowerhalf_s *lower)
{
  struct s32k3xx_emios_capture_s *priv =
    (struct s32k3xx_emios_capture_s *)lower;
  const struct s32k3xx_emios_capture_config_s *config = priv->config;
  struct s32k3xx_emios_time_s *time = &g_emios_time[config->emios];
  uint32_t control = priv->base + S32K3XX_EMIOS_C_OFFSET(config->channel);
  irqstate_t flags;
  int irq = g_emios_irq[config->emios];
  int ret;

  /* Not as an output: the pin is driven from outside */

  s32k3xx_pinconfig(config->pincfg &
                    ~(_PIN_OUTPUT_MODE_MASK | _PIN_OUTPUT_BUFFER_MASK));

  flags = spin_lock_irqsave(&g_emios_capture_lock);

  if (!time->running)
    {
      ret = irq_attach(irq, emios_capture_interrupt,
                       (void *)(uintptr_t)config->emios);
      if (ret < 0)
        {
          spin_unlock_irqrestore(&g_emios_capture_lock, flags);
          return ret;
        }

      putreg32(0, priv->base + S32K3XX_EMIOS_MCR_OFFSET);
      emios_capture_counter(priv->base, EMIOS_TIMEBASE, EMIOS_WRAP, 0);
      emios_capture_counter(priv->base, EMIOS_TICK, EMIOS_WRAP / 2,
                            EMIOS_C_FEN);
      putreg32(EMIOS_MCR_GPRE(EMIOS_GLOBAL_DIV - 1) | EMIOS_MCR_GPREN |
               EMIOS_MCR_GTBE, priv->base + S32K3XX_EMIOS_MCR_OFFSET);

      time->last    = 1;
      time->running = true;
      up_enable_irq(irq);
    }

  if (time->inputs[config->channel] == NULL)
    {
      priv->seen   = false;
      priv->period = 0;

      putreg32(EMIOS_C_MODE_GPIN, control);
      putreg32(EMIOS_S_FLAG | EMIOS_S_OVR,
               priv->base + S32K3XX_EMIOS_S_OFFSET(config->channel));
      putreg32(EMIOS_C2_UCEXTPRE(EMIOS_LOCAL_DIV - 1),
               priv->base + S32K3XX_EMIOS_C2_OFFSET(config->channel));
      putreg32(EMIOS_C_MODE_IPM | EMIOS_C_BSL_BUSA | EMIOS_C_EDPOL |
               EMIOS_C_UCPREN | EMIOS_PRESCALER |
               emios_capture_filter(config->filter_ns), control);
      time->inputs[config->channel] = priv;
    }

  spin_unlock_irqrestore(&g_emios_capture_lock, flags);
  return OK;
}

/****************************************************************************
 * Name: emios_capture_stop
 *
 * Description:
 *   Stop to measure.
 *
 * Input Parameters:
 *   lower - The input
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_capture_stop(struct cap_lowerhalf_s *lower)
{
  struct s32k3xx_emios_capture_s *priv =
    (struct s32k3xx_emios_capture_s *)lower;
  const struct s32k3xx_emios_capture_config_s *config = priv->config;
  irqstate_t flags;

  flags = spin_lock_irqsave(&g_emios_capture_lock);
  g_emios_time[config->emios].inputs[config->channel] = NULL;
  putreg32(EMIOS_C_MODE_GPIN,
           priv->base + S32K3XX_EMIOS_C_OFFSET(config->channel));
  priv->seen   = false;
  priv->period = 0;
  spin_unlock_irqrestore(&g_emios_capture_lock, flags);
  return OK;
}

/****************************************************************************
 * Name: emios_capture_getduty
 *
 * Description:
 *   Not possible: the hardware measures either periods or pulses.
 *
 * Input Parameters:
 *   lower - The input
 *   duty  - Not used
 *
 * Returned Value:
 *   -ENOTSUP
 *
 ****************************************************************************/

static int emios_capture_getduty(struct cap_lowerhalf_s *lower,
                                 uint8_t *duty)
{
  return -ENOTSUP;
}

/****************************************************************************
 * Name: emios_capture_getperiod
 *
 * Description:
 *   Get the period.
 *
 * Input Parameters:
 *   lower  - The input
 *   period - Location for the period in ns; 0 without a signal
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_capture_getperiod(struct cap_lowerhalf_s *lower,
                                   uint32_t *period)
{
  struct s32k3xx_emios_capture_s *priv =
    (struct s32k3xx_emios_capture_s *)lower;
  uint32_t clock = s32k3xx_get_freq(CORE_CLK);
  irqstate_t flags;
  uint64_t counts = 0;
  uint64_t now;

  flags = spin_lock_irqsave(&g_emios_capture_lock);

  if (g_emios_time[priv->config->emios].inputs[priv->config->channel] ==
      priv)
    {
      now = emios_capture_update(priv);
      if (priv->period != 0)
        {
          counts = now - priv->edge > priv->period ? now - priv->edge :
                                                     priv->period;
        }
    }

  spin_unlock_irqrestore(&g_emios_capture_lock, flags);

  /* 5 s, to stay clear of an overflow below */

  if (counts > 5ull * clock / EMIOS_DIV)
    {
      counts = 0;
    }

  counts  = counts * EMIOS_DIV * 1000 / (clock / 1000000);
  *period = counts > UINT32_MAX ? 0 : counts;
  return OK;
}

/****************************************************************************
 * Name: emios_capture_getfreq
 *
 * Description:
 *   Get the frequency.
 *
 * Input Parameters:
 *   lower - The input
 *   freq  - Location for the frequency in Hz; 0 without a signal
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_capture_getfreq(struct cap_lowerhalf_s *lower,
                                 uint32_t *freq)
{
  uint32_t period;

  emios_capture_getperiod(lower, &period);
  *freq = period == 0 ? 0 : (1000000000 + period / 2) / period;
  return OK;
}

/****************************************************************************
 * Name: emios_capture_getstate
 *
 * Description:
 *   Get the level of the pin, after the filter.
 *
 * Input Parameters:
 *   lower - The input, started
 *   state - Location for the level
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int emios_capture_getstate(struct cap_lowerhalf_s *lower,
                                  uint8_t *state)
{
  struct s32k3xx_emios_capture_s *priv =
    (struct s32k3xx_emios_capture_s *)lower;

  *state = (getreg32(priv->base +
                     S32K3XX_EMIOS_S_OFFSET(priv->config->channel)) &
            EMIOS_S_UCIN) != 0 ? CAP_STATE_ACTIVE : CAP_STATE_IDLE;
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_emios_captureinitialize
 *
 * Description:
 *   Get the lower half of an input that measures the period between rising
 *   edges.  See the header file.
 *
 * Input Parameters:
 *   config - The input; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the configuration is not possible.
 *
 ****************************************************************************/

struct cap_lowerhalf_s *s32k3xx_emios_captureinitialize(
  const struct s32k3xx_emios_capture_config_s *config)
{
  struct s32k3xx_emios_capture_s *priv;

  if (config->emios >= EMIOS_NINSTANCES ||
      config->channel >= EMIOS_NCHANNELS ||
      config->channel == 0 || config->channel == 8 ||
      config->filter_ns > 6400)
    {
      return NULL;
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->ops    = &g_emios_capture_ops;
  priv->config = config;
  priv->base   = g_emios_base[config->emios];
  return (struct cap_lowerhalf_s *)priv;
}

#endif /* CONFIG_S32K3XX_EMIOS_CAPTURE */
