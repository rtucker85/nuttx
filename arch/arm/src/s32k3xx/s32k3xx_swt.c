/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_swt.c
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

#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/watchdog.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_swt.h"
#include "s32k3xx_swt.h"

#ifdef CONFIG_S32K3XX_SWT0

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The counter runs from the 32 kHz slow internal oscillator, so it does not
 * depend on the clock tree that it supervises.
 */

#define SWT_TICKS_PER_MSEC   32
#define SWT_MSEC_MIN         1
#define SWT_MSEC_MAX         (UINT32_MAX / SWT_TICKS_PER_MSEC)
#define SWT_MSEC_DEFAULT     1000

/* Service Register sequences */

#define SWT_SERVICE_KEY1     0xa602
#define SWT_SERVICE_KEY2     0xb480
#define SWT_UNLOCK_KEY1      0xc520
#define SWT_UNLOCK_KEY2      0xd928

/* The watchdog takes up to seven cycles of its slow clock, about 220 us, to
 * recognize a sequence or a new setting.
 */

#define SWT_UNLOCK_USEC      500
#define SWT_UNLOCK_STEP_USEC 10

#define SWT_CR_MAP_ALL       (SWT_CR_MAP0 | SWT_CR_MAP1 | SWT_CR_MAP2 | \
                              SWT_CR_MAP3 | SWT_CR_MAP4 | SWT_CR_MAP5 | \
                              SWT_CR_MAP6 | SWT_CR_MAP7)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct s32k3xx_swt_s
{
  const struct watchdog_ops_s *ops; /* Must be first */
  spinlock_t lock;
  uint32_t   timeout;               /* Milliseconds */
  clock_t    serviced;              /* Time of the last service */
  xcpt_t     handler;               /* Called on the first time-out */
  bool       started;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int s32k3xx_swt_start(struct watchdog_lowerhalf_s *lower);
static int s32k3xx_swt_stop(struct watchdog_lowerhalf_s *lower);
static int s32k3xx_swt_keepalive(struct watchdog_lowerhalf_s *lower);
static int s32k3xx_swt_getstatus(struct watchdog_lowerhalf_s *lower,
                                 struct watchdog_status_s *status);
static int s32k3xx_swt_settimeout(struct watchdog_lowerhalf_s *lower,
                                  uint32_t timeout);
static xcpt_t s32k3xx_swt_capture(struct watchdog_lowerhalf_s *lower,
                                  xcpt_t handler);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct watchdog_ops_s g_swt_ops =
{
  .start      = s32k3xx_swt_start,
  .stop       = s32k3xx_swt_stop,
  .keepalive  = s32k3xx_swt_keepalive,
  .getstatus  = s32k3xx_swt_getstatus,
  .settimeout = s32k3xx_swt_settimeout,
  .capture    = s32k3xx_swt_capture,
};

static struct s32k3xx_swt_s g_swt0 =
{
  .ops     = &g_swt_ops,
  .lock    = SP_UNLOCKED,
  .timeout = SWT_MSEC_DEFAULT,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_swt_unlock
 *
 * Description:
 *   Open the soft lock so that the control and time-out registers can be
 *   written.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   OK, -EPERM if the watchdog is locked until reset, or -ETIMEDOUT.
 *
 ****************************************************************************/

static int s32k3xx_swt_unlock(void)
{
  uint32_t regval = getreg32(S32K3XX_SWT0_CR);
  int waited;

  if ((regval & SWT_CR_HLK) != 0)
    {
      return -EPERM;
    }

  if ((regval & SWT_CR_SLK) == 0)
    {
      return OK;
    }

  putreg32(SWT_UNLOCK_KEY1, S32K3XX_SWT0_SR);
  putreg32(SWT_UNLOCK_KEY2, S32K3XX_SWT0_SR);

  for (waited = 0; waited < SWT_UNLOCK_USEC; waited += SWT_UNLOCK_STEP_USEC)
    {
      if ((getreg32(S32K3XX_SWT0_CR) & SWT_CR_SLK) == 0)
        {
          return OK;
        }

      up_udelay(SWT_UNLOCK_STEP_USEC);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: s32k3xx_swt_apply
 *
 * Description:
 *   Write the time-out and mode, and leave the watchdog running with the
 *   soft lock closed.  The counter restarts from the full time-out.
 *
 * Input Parameters:
 *   priv - The driver state; its lock is held
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_swt_apply(struct s32k3xx_swt_s *priv)
{
  uint32_t regval;
  int ret;

  ret = s32k3xx_swt_unlock();
  if (ret < 0)
    {
      return ret;
    }

  regval = SWT_CR_MAP_ALL | SWT_CR_SMD_FIXED;

#ifdef CONFIG_S32K3XX_SWT_DEBUG_FREEZE
  regval |= SWT_CR_FRZ;
#endif

  if (priv->handler != NULL)
    {
      regval |= SWT_CR_ITR;
    }

  /* Everything is to be set before the watchdog is enabled */

  putreg32(regval, S32K3XX_SWT0_CR);
  putreg32(SWT_IR_TIF, S32K3XX_SWT0_IR);
  putreg32(priv->timeout * SWT_TICKS_PER_MSEC, S32K3XX_SWT0_TO);
  putreg32(regval | SWT_CR_WEN, S32K3XX_SWT0_CR);

  /* A running counter may not have seen the short off time.  A service loads
   * the new time-out in any case.
   */

  putreg32(SWT_SERVICE_KEY1, S32K3XX_SWT0_SR);
  putreg32(SWT_SERVICE_KEY2, S32K3XX_SWT0_SR);
  putreg32(regval | SWT_CR_WEN | SWT_CR_SLK, S32K3XX_SWT0_CR);

  priv->serviced = clock_systime_ticks();
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_swt_interrupt
 *
 * Description:
 *   First time-out with a handler attached.  Unless the watchdog is
 *   serviced, the second time-out resets the chip.
 *
 * Input Parameters:
 *   irq     - The IRQ number
 *   context - The interrupted register state
 *   arg     - The driver state
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int s32k3xx_swt_interrupt(int irq, void *context, void *arg)
{
  struct s32k3xx_swt_s *priv = arg;
  xcpt_t handler = priv->handler;

  putreg32(SWT_IR_TIF, S32K3XX_SWT0_IR);

  if (handler != NULL)
    {
      handler(irq, context, priv);
    }

  return OK;
}

/****************************************************************************
 * Name: s32k3xx_swt_start
 *
 * Description:
 *   Start the watchdog.
 *
 * Input Parameters:
 *   lower - The driver state
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_swt_start(struct watchdog_lowerhalf_s *lower)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;
  int ret;

  flags = spin_lock_irqsave(&priv->lock);
  ret = s32k3xx_swt_apply(priv);
  if (ret == OK)
    {
      priv->started = true;
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return ret;
}

/****************************************************************************
 * Name: s32k3xx_swt_stop
 *
 * Description:
 *   Stop the watchdog.
 *
 * Input Parameters:
 *   lower - The driver state
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_swt_stop(struct watchdog_lowerhalf_s *lower)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;
  int ret;

  flags = spin_lock_irqsave(&priv->lock);
  ret = s32k3xx_swt_unlock();
  if (ret == OK)
    {
      putreg32(SWT_CR_MAP_ALL, S32K3XX_SWT0_CR);
      putreg32(SWT_IR_TIF, S32K3XX_SWT0_IR);
      priv->started = false;
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return ret;
}

/****************************************************************************
 * Name: s32k3xx_swt_keepalive
 *
 * Description:
 *   Restart the count from the full time-out.
 *
 * Input Parameters:
 *   lower - The driver state
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int s32k3xx_swt_keepalive(struct watchdog_lowerhalf_s *lower)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&priv->lock);
  putreg32(SWT_SERVICE_KEY1, S32K3XX_SWT0_SR);
  putreg32(SWT_SERVICE_KEY2, S32K3XX_SWT0_SR);
  priv->serviced = clock_systime_ticks();
  spin_unlock_irqrestore(&priv->lock, flags);
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_swt_getstatus
 *
 * Description:
 *   Report the state of the watchdog.  The hardware counter can only be
 *   read while the watchdog is off, so the time left is worked out from
 *   the time of the last service.
 *
 * Input Parameters:
 *   lower  - The driver state
 *   status - The location to return the status
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int s32k3xx_swt_getstatus(struct watchdog_lowerhalf_s *lower,
                                 struct watchdog_status_s *status)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;
  uint32_t elapsed;

  flags = spin_lock_irqsave(&priv->lock);

  status->flags = priv->handler != NULL ? WDFLAGS_CAPTURE : WDFLAGS_RESET;
  status->timeout = priv->timeout;
  status->timeleft = priv->timeout;

  if (priv->started)
    {
      status->flags |= WDFLAGS_ACTIVE;
      elapsed = TICK2MSEC(clock_systime_ticks() - priv->serviced);
      status->timeleft = elapsed < priv->timeout ?
                         priv->timeout - elapsed : 0;
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_swt_settimeout
 *
 * Description:
 *   Set a new time-out.  A running watchdog restarts with it.
 *
 * Input Parameters:
 *   lower   - The driver state
 *   timeout - The time-out in milliseconds
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_swt_settimeout(struct watchdog_lowerhalf_s *lower,
                                  uint32_t timeout)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;
  uint32_t previous;
  int ret = OK;

  if (timeout < SWT_MSEC_MIN || timeout > SWT_MSEC_MAX)
    {
      wderr("ERROR: %" PRIu32 " ms is out of range\n", timeout);
      return -ERANGE;
    }

  flags = spin_lock_irqsave(&priv->lock);
  previous = priv->timeout;
  priv->timeout = timeout;

  if (priv->started)
    {
      ret = s32k3xx_swt_apply(priv);
      if (ret < 0)
        {
          priv->timeout = previous;
        }
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return ret;
}

/****************************************************************************
 * Name: s32k3xx_swt_capture
 *
 * Description:
 *   Attach a handler for the first time-out.  The chip then resets after a
 *   second time-out in a row; without a handler the first one resets it.
 *
 * Input Parameters:
 *   lower   - The driver state
 *   handler - The new handler, or NULL to detach
 *
 * Returned Value:
 *   The previous handler.
 *
 ****************************************************************************/

static xcpt_t s32k3xx_swt_capture(struct watchdog_lowerhalf_s *lower,
                                  xcpt_t handler)
{
  struct s32k3xx_swt_s *priv = (struct s32k3xx_swt_s *)lower;
  irqstate_t flags;
  xcpt_t previous;

  flags = spin_lock_irqsave(&priv->lock);
  previous = priv->handler;
  priv->handler = handler;

  if (priv->started && s32k3xx_swt_apply(priv) < 0)
    {
      priv->handler = previous;
    }

  if (priv->handler != NULL)
    {
      up_enable_irq(S32K3XX_IRQ_SWT0);
    }
  else
    {
      up_disable_irq(S32K3XX_IRQ_SWT0);
    }

  spin_unlock_irqrestore(&priv->lock, flags);
  return previous;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_swt_initialize
 *
 * Description:
 *   Register software watchdog 0.  It is not started.
 *
 * Input Parameters:
 *   devpath - The path of the new device, such as "/dev/watchdog0"
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int s32k3xx_swt_initialize(const char *devpath)
{
  struct s32k3xx_swt_s *priv = &g_swt0;
  void *handle;
  int ret;

  /* A boot loader may have left the watchdog running */

  priv->started = (getreg32(S32K3XX_SWT0_CR) & SWT_CR_WEN) != 0;
  if (priv->started)
    {
      priv->timeout = getreg32(S32K3XX_SWT0_TO) / SWT_TICKS_PER_MSEC;
      s32k3xx_swt_keepalive((struct watchdog_lowerhalf_s *)priv);
    }

  ret = irq_attach(S32K3XX_IRQ_SWT0, s32k3xx_swt_interrupt, priv);
  if (ret < 0)
    {
      return ret;
    }

  handle = watchdog_register(devpath, (struct watchdog_lowerhalf_s *)priv);
  return handle != NULL ? OK : -EEXIST;
}

#endif /* CONFIG_S32K3XX_SWT0 */
