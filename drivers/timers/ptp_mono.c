/****************************************************************************
 * drivers/timers/ptp_mono.c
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

/* Software PTP clock on CLOCK_MONOTONIC.
 *
 * The clock is a linear function of the system's monotonic clock:
 *
 *   t(mono) = base_ns + d + (d * ppb + base_frac) / 10^9
 *
 * where d = mono - base_mono, all in nanoseconds.
 *
 * Setting, stepping and frequency adjusting it (clock_settime(),
 * clock_adjtime() through /dev/ptpX) only change base_ns and ppb: the
 * system clocks are never stepped or slewed.  A PTP client such as ptpd
 * can discipline it to a remote master while everything else keeps running
 * on CLOCK_MONOTONIC, and the time of the master for any CLOCK_MONOTONIC
 * time stamp follows from PTP_SYS_OFFSET_PRECISE (the clock and
 * CLOCK_MONOTONIC read at the same instant) and the frequency offset that
 * clock_adjtime() with modes 0 returns.
 *
 * Frequency changes re-base the clock first, so they are phase continuous.
 * The remainder of the frequency correction is kept in base_frac, so no
 * time is lost when the clock is re-based.  The difference d is 64-bit
 * nanoseconds and is split into seconds and nanoseconds before it is
 * multiplied, so no periodic re-base is needed.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <inttypes.h>
#include <stdint.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/spinlock.h>
#include <nuttx/timers/ptp_clock.h>
#include <nuttx/timers/ptp_mono.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ptp_mono_s
{
  struct ptp_lowerhalf_s ptp;       /* Must be first */
  spinlock_t             lock;      /* Protects the time base */
  int64_t                base_ns;   /* Time of the clock at base_mono */
  int64_t                base_mono; /* CLOCK_MONOTONIC (ns) of the base */
  int64_t                base_frac; /* Remainder, in units of 10^-9 ns */
  long                   ppb;       /* Frequency offset */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ptp_mono_adjfine(FAR struct ptp_lowerhalf_s *lower, long ppb);
static int ptp_mono_adjtime(FAR struct ptp_lowerhalf_s *lower,
                            int64_t delta);
static int ptp_mono_gettime(FAR struct ptp_lowerhalf_s *lower,
                            FAR struct timespec *ts,
                            FAR struct ptp_system_timestamp *sts);
static int
ptp_mono_getcrosststamp(FAR struct ptp_lowerhalf_s *lower,
                        FAR struct system_device_crosststamp *cts);
static int ptp_mono_settime(FAR struct ptp_lowerhalf_s *lower,
                            FAR const struct timespec *ts);
static int ptp_mono_getres(FAR struct ptp_lowerhalf_s *lower,
                           FAR struct timespec *res);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ptp_ops_s g_ptp_mono_ops =
{
  ptp_mono_adjfine,        /* adjfine */
  NULL,                    /* adjphase */
  ptp_mono_adjtime,        /* adjtime */
  ptp_mono_gettime,        /* gettime */
  ptp_mono_getcrosststamp, /* getcrosststamp */
  ptp_mono_settime,        /* settime */
  ptp_mono_getres,         /* getres */
  NULL,                    /* control */
  NULL,                    /* enable */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ptp_mono_ns2ts
 ****************************************************************************/

static inline void ptp_mono_ns2ts(int64_t ns, FAR struct timespec *ts)
{
  ts->tv_sec  = ns / NSEC_PER_SEC;
  ts->tv_nsec = ns % NSEC_PER_SEC;

  if (ts->tv_nsec < 0)
    {
      ts->tv_nsec += NSEC_PER_SEC;
      ts->tv_sec--;
    }
}

/****************************************************************************
 * Name: ptp_mono_now
 *
 * Description:
 *   CLOCK_MONOTONIC in nanoseconds, and optionally as a timespec.
 *
 ****************************************************************************/

static inline int64_t ptp_mono_now(FAR struct timespec *ts)
{
  struct timespec now;

  nxclock_gettime(CLOCK_MONOTONIC, &now);
  if (ts != NULL)
    {
      *ts = now;
    }

  return (int64_t)now.tv_sec * NSEC_PER_SEC + now.tv_nsec;
}

/****************************************************************************
 * Name: ptp_mono_corr
 *
 * Description:
 *   The frequency correction accumulated over d nanoseconds since the time
 *   base, in units of 10^-9 ns (whole ns in *ns, the rest returned).  d is
 *   split so that the products stay within 64 bits for any d.  Must be
 *   called with the lock held.
 *
 ****************************************************************************/

static int64_t ptp_mono_corr(FAR struct ptp_mono_s *dev, int64_t d,
                             FAR int64_t *ns)
{
  int64_t sec  = d / NSEC_PER_SEC;
  int64_t rem  = d % NSEC_PER_SEC;
  int64_t frac = rem * dev->ppb + dev->base_frac;

  *ns   = sec * dev->ppb + frac / NSEC_PER_SEC;
  frac %= NSEC_PER_SEC;
  if (frac < 0)
    {
      frac += NSEC_PER_SEC;
      (*ns)--;
    }

  return frac;
}

/****************************************************************************
 * Name: ptp_mono_time
 *
 * Description:
 *   The time of the clock at the monotonic time mono (ns).  Must be called
 *   with the lock held.
 *
 ****************************************************************************/

static int64_t ptp_mono_time(FAR struct ptp_mono_s *dev, int64_t mono)
{
  int64_t d = mono - dev->base_mono;
  int64_t corr;

  ptp_mono_corr(dev, d, &corr);
  return dev->base_ns + d + corr;
}

/****************************************************************************
 * Name: ptp_mono_rebase
 *
 * Description:
 *   Move the time base to the current monotonic time.  Must be called with
 *   the lock held.
 *
 ****************************************************************************/

static void ptp_mono_rebase(FAR struct ptp_mono_s *dev)
{
  int64_t mono = ptp_mono_now(NULL);
  int64_t d = mono - dev->base_mono;
  int64_t corr;

  dev->base_frac  = ptp_mono_corr(dev, d, &corr);
  dev->base_ns   += d + corr;
  dev->base_mono  = mono;
}

/****************************************************************************
 * Name: ptp_mono_adjfine
 *
 * Description:
 *   Set the frequency offset of the clock, in ppb, relative to
 *   CLOCK_MONOTONIC.  Positive values make the clock run faster.
 *
 ****************************************************************************/

static int ptp_mono_adjfine(FAR struct ptp_lowerhalf_s *lower, long ppb)
{
  FAR struct ptp_mono_s *dev = (FAR struct ptp_mono_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&dev->lock);
  ptp_mono_rebase(dev);
  dev->ppb = ppb;
  spin_unlock_irqrestore(&dev->lock, flags);

  ptpinfo("adjfine %ld ppb\n", ppb);
  return OK;
}

/****************************************************************************
 * Name: ptp_mono_adjtime
 ****************************************************************************/

static int ptp_mono_adjtime(FAR struct ptp_lowerhalf_s *lower, int64_t delta)
{
  FAR struct ptp_mono_s *dev = (FAR struct ptp_mono_s *)lower;
  irqstate_t flags;

  flags = spin_lock_irqsave(&dev->lock);
  dev->base_ns += delta;
  spin_unlock_irqrestore(&dev->lock, flags);

  ptpinfo("adjtime %" PRId64 " ns\n", delta);
  return OK;
}

/****************************************************************************
 * Name: ptp_mono_gettime
 ****************************************************************************/

static int ptp_mono_gettime(FAR struct ptp_lowerhalf_s *lower,
                            FAR struct timespec *ts,
                            FAR struct ptp_system_timestamp *sts)
{
  FAR struct ptp_mono_s *dev = (FAR struct ptp_mono_s *)lower;
  irqstate_t flags;
  int64_t ns;

  flags = spin_lock_irqsave(&dev->lock);

  if (sts != NULL)
    {
      nxclock_gettime(CLOCK_REALTIME, &sts->pre_ts);
    }

  ns = ptp_mono_time(dev, ptp_mono_now(NULL));

  if (sts != NULL)
    {
      nxclock_gettime(CLOCK_REALTIME, &sts->post_ts);
    }

  spin_unlock_irqrestore(&dev->lock, flags);

  ptp_mono_ns2ts(ns, ts);
  return OK;
}

/****************************************************************************
 * Name: ptp_mono_getcrosststamp
 *
 * Description:
 *   The clock is computed from the CLOCK_MONOTONIC reading it returns, so
 *   the pair is exact.  CLOCK_REALTIME is read right after it.
 *
 ****************************************************************************/

static int ptp_mono_getcrosststamp(FAR struct ptp_lowerhalf_s *lower,
                                   FAR struct system_device_crosststamp *cts)
{
  FAR struct ptp_mono_s *dev = (FAR struct ptp_mono_s *)lower;
  irqstate_t flags;
  int64_t ns;

  flags = spin_lock_irqsave(&dev->lock);
  ns = ptp_mono_time(dev, ptp_mono_now(&cts->monoraw));
  nxclock_gettime(CLOCK_REALTIME, &cts->realtime);
  spin_unlock_irqrestore(&dev->lock, flags);

  ptp_mono_ns2ts(ns, &cts->device);
  return OK;
}

/****************************************************************************
 * Name: ptp_mono_settime
 ****************************************************************************/

static int ptp_mono_settime(FAR struct ptp_lowerhalf_s *lower,
                            FAR const struct timespec *ts)
{
  FAR struct ptp_mono_s *dev = (FAR struct ptp_mono_s *)lower;
  irqstate_t flags;
  int64_t ns;

  if (ts->tv_nsec < 0 || ts->tv_nsec >= NSEC_PER_SEC)
    {
      return -EINVAL;
    }

  /* tv_sec may be 32-bit, do the multiplication in 64-bit */

  ns = ts->tv_sec;
  ns = ns * NSEC_PER_SEC + ts->tv_nsec;

  flags = spin_lock_irqsave(&dev->lock);
  dev->base_mono = ptp_mono_now(NULL);
  dev->base_ns   = ns;
  dev->base_frac = 0;
  spin_unlock_irqrestore(&dev->lock, flags);

  return OK;
}

/****************************************************************************
 * Name: ptp_mono_getres
 ****************************************************************************/

static int ptp_mono_getres(FAR struct ptp_lowerhalf_s *lower,
                           FAR struct timespec *res)
{
  return clock_getres(CLOCK_MONOTONIC, res);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ptp_mono_register
 *
 * Description:
 *   Create a software PTP clock on CLOCK_MONOTONIC and register it as
 *   /dev/ptp<devno>.  See include/nuttx/timers/ptp_mono.h.
 *
 ****************************************************************************/

int ptp_mono_register(int devno)
{
  FAR struct ptp_mono_s *dev;
  int ret;

  dev = kmm_zalloc(sizeof(struct ptp_mono_s));
  if (dev == NULL)
    {
      ptperr("ERROR: Allocation failed\n");
      return -ENOMEM;
    }

  dev->ptp.ops   = &g_ptp_mono_ops;
  dev->base_mono = ptp_mono_now(NULL);
  spin_lock_init(&dev->lock);

  ret = ptp_clock_register(&dev->ptp, CONFIG_PTP_MONO_MAX_ADJ, devno);
  if (ret < 0)
    {
      ptperr("ERROR: ptp_clock_register failed: %d\n", ret);
      kmm_free(dev);
      return ret;
    }

  return OK;
}
