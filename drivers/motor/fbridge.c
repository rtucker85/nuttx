/****************************************************************************
 * drivers/motor/fbridge.c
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

/* Full bridge over two half-bridges: the generic upper half.  See
 * include/nuttx/motor/fbridge.h for the interface and the drive scheme.
 *
 * Everything that runs per loop tick (the current estimate, the PI loop,
 * limits, reversal, slew, the watchdog, the sample ring) is in
 * fbridge_tick(), called by the lower half from its ADC interrupt.  It
 * uses integer arithmetic only.  The ioctls change set-points and
 * configuration under the same spinlock.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <time.h>

#include <nuttx/clock.h>
#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/motor/fbridge.h>

#ifdef CONFIG_MOTOR_FBRIDGE

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define FB_NSAMPLES       CONFIG_FBRIDGE_NSAMPLES
#define FB_NPOLLWAITERS   CONFIG_FBRIDGE_NPOLLWAITERS

/* A sample is usable if the on-time is this much longer than settle_ns:
 * room for the ADC's sample window and the compare's rounding.
 */

#define FB_SAMPLE_MARGIN_NS  1000

/* The integrator is kept in units of 1e-12 mV, so that the smallest
 * error times ki times dt still counts.
 */

#define FB_INTEG_SCALE    1000000000000ll

/* Autozero: the offsets follow the idle side by 1/256 per tick */

#define FB_ZERO_SHIFT     8

#define FB_ABS(x)         ((x) < 0 ? -(x) : (x))
#define FB_SIGN(x)        ((x) > 0 ? 1 : (x) < 0 ? -1 : 0)
#define FB_WRITABLE(f)    (((f)->f_oflags & O_ACCMODE) != O_RDONLY)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct fbridge_dev_s
{
  FAR struct fbridge_lowerhalf_s *lower;
  mutex_t        lock;              /* Open, close, ioctl */
  spinlock_t     slock;             /* Against fbridge_tick() */
  uint8_t        crefs;             /* Open files */
  bool           running;           /* Lower half set up, ticks coming */
  FAR struct file *writer;          /* The one file that may set */

  struct fbridge_config_s cfg;
  struct fbridge_cal_s    cal;

  /* Set-points */

  uint8_t        mode;
  b16_t          duty_set;
  int32_t        voltage_set;
  int32_t        current_set;
  uint32_t       lastcmd;           /* ticks at the last set-point */

  /* Loop state */

  uint8_t        faults;
  uint8_t        flags;
  b16_t          duty;              /* Applied */
  int8_t         lastsign;          /* Sign of the last non-zero duty */
  uint32_t       zeroticks;         /* Ticks at duty 0 since then */
  int32_t        vbat;              /* mV, filtered */
  int32_t        current;           /* mA, average estimate, filtered */
  int32_t        current_avg;       /* mA, average estimate, this tick */
  int32_t        current_on;        /* mA, last usable on-time sample */
  int64_t        integ;             /* 1e-12 mV */
  uint32_t       overus;            /* Time over ilimit_ma */
  int32_t        offset[2];         /* mA << FB_ZERO_SHIFT */
  uint32_t       ticks;
  uint32_t       invalid;
  uint32_t       decim;

  /* Derived from cfg */

  uint32_t       period_ns;         /* PWM period */
  uint32_t       dt_ns;             /* Loop tick */
  uint32_t       revticks;          /* reverse_us in ticks */
  uint32_t       wdticks;           /* timeout_ms in ticks; 0 none */
  b16_t          slewstep;          /* Max duty increase per tick */
  int32_t        alpha;             /* Current filter, Q16 */

  /* Sample stream */

  struct fbridge_sample_s ring[FB_NSAMPLES];
  uint16_t       head;
  uint16_t       tail;
  uint8_t        nwait;
  sem_t          rsem;
  FAR struct pollfd_s *fds[FB_NPOLLWAITERS];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     fbridge_open(FAR struct file *filep);
static int     fbridge_close(FAR struct file *filep);
static ssize_t fbridge_read(FAR struct file *filep, FAR char *buffer,
                            size_t buflen);
static int     fbridge_ioctl(FAR struct file *filep, int cmd,
                             unsigned long arg);
static int     fbridge_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                            bool setup);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_fbridge_fops =
{
  .open  = fbridge_open,
  .close = fbridge_close,
  .read  = fbridge_read,
  .ioctl = fbridge_ioctl,
  .poll  = fbridge_poll,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fbridge_defaults
 ****************************************************************************/

static void fbridge_defaults(FAR struct fbridge_dev_s *dev)
{
  FAR struct fbridge_config_s *cfg = &dev->cfg;

  cfg->frequency  = CONFIG_FBRIDGE_FREQUENCY;
  cfg->loop_div   = CONFIG_FBRIDGE_LOOP_DIV;
  cfg->load       = FBRIDGE_LOAD_INDUCTIVE;
  cfg->decimate   = CONFIG_FBRIDGE_DECIMATE;
  cfg->max_duty   = b16divi(b16ONE * CONFIG_FBRIDGE_MAX_DUTY, 100);
  cfg->slew       = 0;
  cfg->settle_ns  = CONFIG_FBRIDGE_SETTLE_NS;
  cfg->reverse_us = CONFIG_FBRIDGE_REVERSE_US;
  cfg->timeout_ms = CONFIG_FBRIDGE_TIMEOUT_MS;
  cfg->ilimit_ma  = CONFIG_FBRIDGE_ILIMIT_MA;
  cfg->ilimit_us  = CONFIG_FBRIDGE_ILIMIT_US;
  cfg->filter_hz  = CONFIG_FBRIDGE_FILTER_HZ;
  cfg->kp         = CONFIG_FBRIDGE_KP;
  cfg->ki         = CONFIG_FBRIDGE_KI;
  cfg->vmin_mv    = CONFIG_FBRIDGE_VMIN_MV;

  dev->cal.gain[0]  = b16ONE;
  dev->cal.gain[1]  = b16ONE;
  dev->cal.autozero = 1;
}

/****************************************************************************
 * Name: fbridge_derive
 *
 * Description:
 *   Work out the per-tick values from cfg.  Caller holds slock or the
 *   bridge is not running.
 *
 ****************************************************************************/

static void fbridge_derive(FAR struct fbridge_dev_s *dev)
{
  FAR const struct fbridge_config_s *cfg = &dev->cfg;
  uint64_t a;

  dev->period_ns = 1000000000u / cfg->frequency;
  dev->dt_ns     = dev->period_ns * cfg->loop_div;
  dev->revticks  = (uint32_t)(((uint64_t)cfg->reverse_us * 1000 +
                               dev->dt_ns - 1) / dev->dt_ns);
  dev->wdticks   = cfg->timeout_ms == 0 ? 0 :
                   (uint32_t)(((uint64_t)cfg->timeout_ms * 1000000 +
                               dev->dt_ns - 1) / dev->dt_ns);
  dev->slewstep  = cfg->slew == 0 ? 0 :
                   (b16_t)(((uint64_t)cfg->slew * dev->dt_ns) / 1000000);
  if (cfg->slew != 0 && dev->slewstep == 0)
    {
      dev->slewstep = 1;
    }

  /* First-order low-pass: alpha = 2 pi f dt, at most 1 */

  if (cfg->filter_hz == 0)
    {
      dev->alpha = b16ONE;
    }
  else
    {
      a = (uint64_t)cfg->filter_hz * dev->dt_ns * 411775 / 1000000000;
      dev->alpha = a >= b16ONE ? b16ONE : (a == 0 ? 1 : (int32_t)a);
    }
}

/****************************************************************************
 * Name: fbridge_check
 ****************************************************************************/

static int fbridge_check(FAR const struct fbridge_config_s *cfg)
{
  if (cfg->frequency < 100 || cfg->frequency > 100000 ||
      cfg->loop_div < 1 || cfg->loop_div > 15 ||
      cfg->load > FBRIDGE_LOAD_RESISTIVE || cfg->decimate < 1 ||
      cfg->max_duty <= 0 || cfg->max_duty > b16ONE || cfg->slew < 0 ||
      cfg->ilimit_ma < 0 || cfg->kp < 0 || cfg->ki < 0 ||
      cfg->vmin_mv < 0)
    {
      return -EINVAL;
    }

  return OK;
}

/****************************************************************************
 * Name: fbridge_reset
 *
 * Description:
 *   Back to brake with no set-points.  Caller holds slock.
 *
 ****************************************************************************/

static void fbridge_reset(FAR struct fbridge_dev_s *dev)
{
  dev->mode        = FBRIDGE_MODE_BRAKE;
  dev->duty_set    = 0;
  dev->voltage_set = 0;
  dev->current_set = 0;
  dev->integ       = 0;
}

/****************************************************************************
 * Name: fbridge_push
 *
 * Description:
 *   Add a sample to the ring, dropping the oldest if it is full.  Caller
 *   holds slock.  True if a reader should be woken.
 *
 ****************************************************************************/

static bool fbridge_push(FAR struct fbridge_dev_s *dev, b16_t duty,
                         int32_t avg, int32_t on)
{
  FAR struct fbridge_sample_s *s = &dev->ring[dev->head];
  struct timespec ts;

  clock_systime_timespec(&ts);
  s->timestamp  = (uint64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
  s->duty       = duty;
  s->current    = avg;
  s->current_on = on;
  s->vbat       = dev->vbat;
  s->mode       = dev->mode;
  s->flags      = dev->flags;

  dev->head = (dev->head + 1) % FB_NSAMPLES;
  if (dev->head == dev->tail)
    {
      dev->tail = (dev->tail + 1) % FB_NSAMPLES;
    }

  return true;
}

/****************************************************************************
 * Name: fbridge_target
 *
 * Description:
 *   The duty the mode asks for this tick, before limits.  Caller holds
 *   slock.
 *
 ****************************************************************************/

static b16_t fbridge_target(FAR struct fbridge_dev_s *dev)
{
  FAR const struct fbridge_config_s *cfg = &dev->cfg;
  int64_t vmax;
  int64_t v;
  int32_t err;

  switch (dev->mode)
    {
      case FBRIDGE_MODE_DUTY:
        return dev->duty_set;

      case FBRIDGE_MODE_VOLTAGE:
        if (dev->vbat < cfg->vmin_mv || dev->vbat <= 0)
          {
            dev->flags |= FBRIDGE_FLAG_LOWVBAT;
            return 0;
          }

        return (b16_t)(((int64_t)dev->voltage_set << 16) / dev->vbat);

      case FBRIDGE_MODE_CURRENT:
        if (dev->vbat < cfg->vmin_mv || dev->vbat <= 0)
          {
            dev->flags |= FBRIDGE_FLAG_LOWVBAT;
            dev->integ = 0;
            return 0;
          }

        /* PI in volts on the average current: v = kp e + ki int(e) */

        err  = dev->current_set - dev->current_avg;
        vmax = (int64_t)dev->vbat * cfg->max_duty >> 16;

        dev->integ += (int64_t)cfg->ki * err * dev->dt_ns;
        if (dev->integ > vmax * FB_INTEG_SCALE)
          {
            dev->integ = vmax * FB_INTEG_SCALE;
          }
        else if (dev->integ < -vmax * FB_INTEG_SCALE)
          {
            dev->integ = -vmax * FB_INTEG_SCALE;
          }

        v = (int64_t)cfg->kp * err / 1000 + dev->integ / FB_INTEG_SCALE;
        return (b16_t)((v << 16) / dev->vbat);

      default:
        return 0;
    }
}

/****************************************************************************
 * Name: fbridge_notify
 ****************************************************************************/

static void fbridge_notify(FAR struct fbridge_dev_s *dev)
{
  irqstate_t flags = spin_lock_irqsave(&dev->slock);
  bool wake = dev->nwait > 0;

  if (wake)
    {
      dev->nwait--;
    }

  spin_unlock_irqrestore(&dev->slock, flags);

  if (wake)
    {
      nxsem_post(&dev->rsem);
    }

  poll_notify(dev->fds, FB_NPOLLWAITERS, POLLIN);
}

/****************************************************************************
 * Name: fbridge_open
 ****************************************************************************/

static int fbridge_open(FAR struct file *filep)
{
  FAR struct fbridge_dev_s *dev = filep->f_inode->i_private;
  struct fbridge_hwcfg_s hw;
  irqstate_t flags;
  int ret;

  ret = nxmutex_lock(&dev->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (FB_WRITABLE(filep) && dev->writer != NULL)
    {
      ret = -EBUSY;
      goto out;
    }

  if (dev->crefs == 0)
    {
      /* Faults stay latched until FBRIDGEIOC_CLEARFAULT */

      flags = spin_lock_irqsave(&dev->slock);
      fbridge_reset(dev);
      dev->overus  = 0;
      dev->flags   = 0;
      dev->duty    = 0;
      dev->current = 0;
      dev->vbat    = 0;
      dev->head    = 0;
      dev->tail    = 0;
      fbridge_derive(dev);
      spin_unlock_irqrestore(&dev->slock, flags);

      hw.frequency = dev->cfg.frequency;
      hw.loop_div  = dev->cfg.loop_div;
      hw.settle_ns = dev->cfg.settle_ns;

      dev->running = true;
      ret = dev->lower->ops->setup(dev->lower, &hw);
      if (ret < 0)
        {
          dev->running = false;
          goto out;
        }
    }

  dev->crefs++;
  if (FB_WRITABLE(filep))
    {
      dev->writer = filep;
    }

out:
  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: fbridge_close
 ****************************************************************************/

static int fbridge_close(FAR struct file *filep)
{
  FAR struct fbridge_dev_s *dev = filep->f_inode->i_private;
  irqstate_t flags;

  nxmutex_lock(&dev->lock);

  /* The writer gone: the safe state */

  if (dev->writer == filep)
    {
      flags = spin_lock_irqsave(&dev->slock);
      dev->writer = NULL;
      if ((dev->faults & FBRIDGE_FAULT_NFAULT) == 0)
        {
          if (dev->mode == FBRIDGE_MODE_COAST)
            {
              dev->lower->ops->coast(dev->lower, false);
            }

          fbridge_reset(dev);
        }

      spin_unlock_irqrestore(&dev->slock, flags);
    }

  if (dev->crefs > 0 && --dev->crefs == 0)
    {
      flags = spin_lock_irqsave(&dev->slock);
      dev->running = false;
      dev->lower->ops->drive(dev->lower, 0);
      spin_unlock_irqrestore(&dev->slock, flags);

      dev->lower->ops->shutdown(dev->lower);
    }

  nxmutex_unlock(&dev->lock);
  return OK;
}

/****************************************************************************
 * Name: fbridge_read
 ****************************************************************************/

static ssize_t fbridge_read(FAR struct file *filep, FAR char *buffer,
                            size_t buflen)
{
  FAR struct fbridge_dev_s *dev = filep->f_inode->i_private;
  FAR struct fbridge_sample_s *out = (FAR struct fbridge_sample_s *)buffer;
  size_t max = buflen / sizeof(struct fbridge_sample_s);
  irqstate_t flags;
  size_t n = 0;
  int ret;

  if (max == 0)
    {
      return -EINVAL;
    }

  for (; ; )
    {
      flags = spin_lock_irqsave(&dev->slock);
      while (n < max && dev->tail != dev->head)
        {
          out[n++]  = dev->ring[dev->tail];
          dev->tail = (dev->tail + 1) % FB_NSAMPLES;
        }

      if (n > 0 || !dev->running)
        {
          spin_unlock_irqrestore(&dev->slock, flags);
          break;
        }

      if ((filep->f_oflags & O_NONBLOCK) != 0)
        {
          spin_unlock_irqrestore(&dev->slock, flags);
          return -EAGAIN;
        }

      dev->nwait++;
      spin_unlock_irqrestore(&dev->slock, flags);

      ret = nxsem_wait(&dev->rsem);
      if (ret < 0)
        {
          flags = spin_lock_irqsave(&dev->slock);
          if (dev->nwait > 0)
            {
              dev->nwait--;
            }

          spin_unlock_irqrestore(&dev->slock, flags);
          return ret;
        }
    }

  return n * sizeof(struct fbridge_sample_s);
}

/****************************************************************************
 * Name: fbridge_poll
 ****************************************************************************/

static int fbridge_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup)
{
  FAR struct fbridge_dev_s *dev = filep->f_inode->i_private;
  irqstate_t flags;
  int ret = OK;
  int i;

  nxmutex_lock(&dev->lock);
  if (setup)
    {
      for (i = 0; i < FB_NPOLLWAITERS; i++)
        {
          if (dev->fds[i] == NULL)
            {
              dev->fds[i] = fds;
              fds->priv   = &dev->fds[i];
              break;
            }
        }

      if (i >= FB_NPOLLWAITERS)
        {
          ret = -EBUSY;
        }
      else
        {
          flags = spin_lock_irqsave(&dev->slock);
          i = dev->head != dev->tail;
          spin_unlock_irqrestore(&dev->slock, flags);
          if (i)
            {
              poll_notify(&fds, 1, POLLIN);
            }
        }
    }
  else if (fds->priv != NULL)
    {
      *(FAR struct pollfd_s **)fds->priv = NULL;
      fds->priv = NULL;
    }

  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Name: fbridge_setmode
 *
 * Description:
 *   Change mode and set-point.  Caller holds lock.
 *
 ****************************************************************************/

static int fbridge_setmode(FAR struct fbridge_dev_s *dev, uint8_t mode,
                           int32_t value)
{
  irqstate_t flags;

  if (mode > FBRIDGE_MODE_CURRENT)
    {
      return -EINVAL;
    }

  if (dev->faults != 0 && mode != FBRIDGE_MODE_BRAKE &&
      mode != FBRIDGE_MODE_COAST)
    {
      return -EIO;
    }

  flags = spin_lock_irqsave(&dev->slock);

  if (dev->mode == FBRIDGE_MODE_COAST && mode != FBRIDGE_MODE_COAST)
    {
      if ((dev->faults & FBRIDGE_FAULT_NFAULT) != 0)
        {
          spin_unlock_irqrestore(&dev->slock, flags);
          return -EIO;
        }

      dev->lower->ops->coast(dev->lower, false);
    }
  else if (mode == FBRIDGE_MODE_COAST && dev->mode != FBRIDGE_MODE_COAST)
    {
      dev->lower->ops->drive(dev->lower, 0);
      dev->duty = 0;
      dev->lower->ops->coast(dev->lower, true);
    }

  if (mode != dev->mode)
    {
      dev->integ = 0;
    }

  dev->mode = mode;
  switch (mode)
    {
      case FBRIDGE_MODE_DUTY:
        dev->duty_set = value < -b16ONE ? -b16ONE :
                        value > b16ONE ? b16ONE : value;
        break;

      case FBRIDGE_MODE_VOLTAGE:
        dev->voltage_set = value;
        break;

      case FBRIDGE_MODE_CURRENT:
        dev->current_set = value;
        break;

      default:
        break;
    }

  dev->lastcmd = dev->ticks;
  dev->flags  &= ~FBRIDGE_FLAG_TIMEOUT;
  spin_unlock_irqrestore(&dev->slock, flags);
  return OK;
}

/****************************************************************************
 * Name: fbridge_ioctl
 ****************************************************************************/

static int fbridge_ioctl(FAR struct file *filep, int cmd,
                         unsigned long arg)
{
  FAR struct fbridge_dev_s *dev = filep->f_inode->i_private;
  irqstate_t flags;
  int ret;

  ret = nxmutex_lock(&dev->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (cmd != FBRIDGEIOC_GETCONFIG && cmd != FBRIDGEIOC_GETSTATE &&
      cmd != FBRIDGEIOC_GETCAL && filep != dev->writer)
    {
      ret = -EPERM;
      goto out;
    }

  switch (cmd)
    {
      case FBRIDGEIOC_SETMODE:

        /* A mode alone starts from a zero set-point */

        ret = fbridge_setmode(dev, (uint8_t)arg, 0);
        break;

      case FBRIDGEIOC_SETDUTY:
        ret = fbridge_setmode(dev, FBRIDGE_MODE_DUTY, (int32_t)arg);
        break;

      case FBRIDGEIOC_SETVOLTAGE:
        ret = fbridge_setmode(dev, FBRIDGE_MODE_VOLTAGE, (int32_t)arg);
        break;

      case FBRIDGEIOC_SETCURRENT:
        ret = fbridge_setmode(dev, FBRIDGE_MODE_CURRENT, (int32_t)arg);
        break;

      case FBRIDGEIOC_KEEPALIVE:
        flags = spin_lock_irqsave(&dev->slock);
        dev->lastcmd = dev->ticks;
        spin_unlock_irqrestore(&dev->slock, flags);
        break;

      case FBRIDGEIOC_GETCONFIG:
        if (arg == 0)
          {
            ret = -EINVAL;
            break;
          }

        memcpy((FAR void *)arg, &dev->cfg, sizeof(dev->cfg));
        break;

      case FBRIDGEIOC_SETCONFIG:
        {
          FAR const struct fbridge_config_s *cfg =
            (FAR const struct fbridge_config_s *)arg;
          struct fbridge_hwcfg_s hw;
          bool hwchange;

          if (cfg == NULL || fbridge_check(cfg) < 0)
            {
              ret = -EINVAL;
              break;
            }

          hwchange = cfg->frequency != dev->cfg.frequency ||
                     cfg->loop_div != dev->cfg.loop_div ||
                     cfg->settle_ns != dev->cfg.settle_ns;
          if (hwchange && dev->running && dev->mode != FBRIDGE_MODE_BRAKE &&
              dev->mode != FBRIDGE_MODE_COAST)
            {
              ret = -EBUSY;
              break;
            }

          flags = spin_lock_irqsave(&dev->slock);
          dev->cfg = *cfg;
          fbridge_derive(dev);
          spin_unlock_irqrestore(&dev->slock, flags);

          if (hwchange && dev->running)
            {
              hw.frequency = cfg->frequency;
              hw.loop_div  = cfg->loop_div;
              hw.settle_ns = cfg->settle_ns;
              ret = dev->lower->ops->setup(dev->lower, &hw);
            }
        }
        break;

      case FBRIDGEIOC_GETSTATE:
        {
          FAR struct fbridge_state_s *st =
            (FAR struct fbridge_state_s *)arg;
          uint8_t hwf[2] =
            {
              0, 0
            };

          if (st == NULL)
            {
              ret = -EINVAL;
              break;
            }

          if (dev->running)
            {
              dev->lower->ops->status(dev->lower, hwf);
            }

          flags = spin_lock_irqsave(&dev->slock);
          st->mode         = dev->mode;
          st->faults       = dev->faults;
          st->flags        = dev->flags;
          st->duty_set     = dev->duty_set;
          st->voltage_set  = dev->voltage_set;
          st->current_set  = dev->current_set;
          st->duty         = dev->duty;
          st->voltage      = (int32_t)(((int64_t)dev->duty * dev->vbat) >>
                                       16);
          st->current      = dev->current;
          st->current_on   = dev->current_on;
          st->vbat         = dev->vbat;
          st->offset_ma[0] = dev->offset[0] >> FB_ZERO_SHIFT;
          st->offset_ma[1] = dev->offset[1] >> FB_ZERO_SHIFT;
          st->ticks        = dev->ticks;
          st->invalid      = dev->invalid;
          st->loop_hz      = dev->cfg.frequency / dev->cfg.loop_div;
          st->hw_fault[0]  = hwf[0];
          st->hw_fault[1]  = hwf[1];
          spin_unlock_irqrestore(&dev->slock, flags);
        }
        break;

      case FBRIDGEIOC_CLEARFAULT:
        ret = dev->running ? dev->lower->ops->clearfault(dev->lower) : OK;
        flags = spin_lock_irqsave(&dev->slock);
        if (dev->mode == FBRIDGE_MODE_COAST)
          {
            dev->lower->ops->coast(dev->lower, false);
          }

        dev->faults = 0;
        dev->overus = 0;
        fbridge_reset(dev);
        spin_unlock_irqrestore(&dev->slock, flags);
        break;

      case FBRIDGEIOC_GETCAL:
        if (arg == 0)
          {
            ret = -EINVAL;
            break;
          }

        flags = spin_lock_irqsave(&dev->slock);
        dev->cal.offset_ma[0] = dev->offset[0] >> FB_ZERO_SHIFT;
        dev->cal.offset_ma[1] = dev->offset[1] >> FB_ZERO_SHIFT;
        memcpy((FAR void *)arg, &dev->cal, sizeof(dev->cal));
        spin_unlock_irqrestore(&dev->slock, flags);
        break;

      case FBRIDGEIOC_SETCAL:
        {
          FAR const struct fbridge_cal_s *cal =
            (FAR const struct fbridge_cal_s *)arg;

          if (cal == NULL || cal->gain[0] <= 0 || cal->gain[1] <= 0)
            {
              ret = -EINVAL;
              break;
            }

          flags = spin_lock_irqsave(&dev->slock);
          dev->cal       = *cal;
          dev->offset[0] = cal->offset_ma[0] << FB_ZERO_SHIFT;
          dev->offset[1] = cal->offset_ma[1] << FB_ZERO_SHIFT;
          spin_unlock_irqrestore(&dev->slock, flags);
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

out:
  nxmutex_unlock(&dev->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fbridge_tick
 ****************************************************************************/

void fbridge_tick(FAR struct fbridge_lowerhalf_s *lower, int32_t ma_a,
                  int32_t ma_b, int32_t vbat_mv)
{
  FAR struct fbridge_dev_s *dev = lower->upper;
  FAR const struct fbridge_config_s *cfg;
  irqstate_t flags;
  int32_t side[2];
  int32_t on = 0;
  int32_t avg;
  uint32_t onns;
  b16_t prev;
  b16_t target;
  b16_t mag;
  bool valid;
  bool wake = false;
  int sgn;
  int i;

  if (dev == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&dev->slock);
  if (!dev->running)
    {
      spin_unlock_irqrestore(&dev->slock, flags);
      return;
    }

  cfg = &dev->cfg;
  dev->ticks++;
  dev->flags &= FBRIDGE_FLAG_TIMEOUT;

  /* VBAT, lightly filtered: it carries the switching ripple */

  if (vbat_mv > 0)
    {
      dev->vbat = dev->vbat == 0 ? vbat_mv :
                  dev->vbat + (vbat_mv - dev->vbat) / 4;
    }

  /* Each side's current, calibrated.  The duty in effect for this
   * sample is the one applied at the previous tick.
   */

  prev = dev->duty;
  side[0] = ma_a;
  side[1] = ma_b;
  for (i = 0; i < 2; i++)
    {
      bool idle = i == 0 ? prev <= 0 : prev >= 0;

      if (idle && dev->cal.autozero)
        {
          dev->offset[i] += side[i] - (dev->offset[i] >> FB_ZERO_SHIFT);
        }

      side[i] = (int32_t)(((int64_t)(side[i] -
                                     (dev->offset[i] >> FB_ZERO_SHIFT)) *
                           dev->cal.gain[i]) >> 16);
    }

  /* Usable if the sample point (mid on-time, at least settle_ns) fell
   * inside the on-time
   */

  mag   = FB_ABS(prev);
  onns  = (uint32_t)(((uint64_t)mag * dev->period_ns) >> 16);
  valid = prev != 0 && dev->mode != FBRIDGE_MODE_COAST &&
          onns >= cfg->settle_ns + FB_SAMPLE_MARGIN_NS;

  if (prev > 0)
    {
      on = side[0];
    }
  else if (prev < 0)
    {
      on = -side[1];
    }

  if (valid)
    {
      dev->current_on = on;
      dev->flags |= FBRIDGE_FLAG_VALID;
    }
  else if (prev != 0)
    {
      dev->invalid++;
    }

  /* The average current */

  if (prev == 0)
    {
      avg = 0;
    }
  else if (cfg->load == FBRIDGE_LOAD_RESISTIVE)
    {
      int32_t ion = FB_SIGN(prev) * FB_ABS(dev->current_on);

      avg = (int32_t)(((int64_t)(valid ? on : ion) * mag) >> 16);
    }
  else
    {
      avg = valid ? on : dev->current_avg;
    }

  dev->current_avg = avg;
  dev->current += (int32_t)(((int64_t)(avg - dev->current) * dev->alpha) >>
                            16);

  /* Current limit: cut the duty at once, fault if it lasts */

  if (cfg->ilimit_ma > 0 && valid && FB_ABS(on) > cfg->ilimit_ma)
    {
      dev->flags  |= FBRIDGE_FLAG_LIMITED;
      dev->overus += dev->dt_ns / 1000;
      if (dev->overus >= cfg->ilimit_us)
        {
          dev->faults |= FBRIDGE_FAULT_ILIMIT;
          fbridge_reset(dev);
        }
    }
  else if (valid)
    {
      /* Only a measured current under the limit clears it: an on-time
       * cut too short to sample says nothing
       */

      dev->overus = 0;
    }

  /* Watchdog: a writer that stopped sending */

  if (dev->wdticks != 0 && dev->mode >= FBRIDGE_MODE_DUTY &&
      dev->ticks - dev->lastcmd > dev->wdticks)
    {
      fbridge_reset(dev);
      dev->flags |= FBRIDGE_FLAG_TIMEOUT;
    }

  /* The duty */

  target = fbridge_target(dev);
  if (target > cfg->max_duty)
    {
      target = cfg->max_duty;
      dev->flags |= FBRIDGE_FLAG_SATURATED;
    }
  else if (target < -cfg->max_duty)
    {
      target = -cfg->max_duty;
      dev->flags |= FBRIDGE_FLAG_SATURATED;
    }

  if ((dev->flags & FBRIDGE_FLAG_LIMITED) != 0)
    {
      target = prev / 2;
    }

  /* A sign change brakes for reverse_us first */

  sgn = FB_SIGN(target);
  if (sgn != 0 && dev->lastsign != 0 && sgn != dev->lastsign &&
      dev->zeroticks < dev->revticks)
    {
      target = 0;
      sgn    = 0;
      dev->flags |= FBRIDGE_FLAG_REVERSING;
    }

  /* Slew: only rises in magnitude are limited; the way down is at once */

  if (dev->slewstep != 0 && FB_ABS(target) > FB_ABS(prev))
    {
      b16_t from = FB_SIGN(prev) == sgn ? prev : 0;

      if (target > from + dev->slewstep)
        {
          target = from + dev->slewstep;
        }
      else if (target < from - dev->slewstep)
        {
          target = from - dev->slewstep;
        }
    }

  if (target == 0)
    {
      if (dev->zeroticks < UINT32_MAX)
        {
          dev->zeroticks++;
        }
    }
  else
    {
      dev->zeroticks = 0;
      dev->lastsign  = FB_SIGN(target);
    }

  if (target != prev)
    {
      dev->lower->ops->drive(dev->lower, target);
      dev->duty = target;
    }

  /* The sample stream */

  if (++dev->decim >= cfg->decimate)
    {
      dev->decim = 0;
      wake = fbridge_push(dev, prev, avg, valid ? on : 0);
    }

  spin_unlock_irqrestore(&dev->slock, flags);

  if (wake)
    {
      fbridge_notify(dev);
    }
}

/****************************************************************************
 * Name: fbridge_hwfault
 ****************************************************************************/

void fbridge_hwfault(FAR struct fbridge_lowerhalf_s *lower)
{
  FAR struct fbridge_dev_s *dev = lower->upper;
  irqstate_t flags;

  if (dev == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&dev->slock);
  if (dev->running)
    {
      lower->ops->coast(lower, true);
      lower->ops->drive(lower, 0);
      dev->duty    = 0;
      dev->faults |= FBRIDGE_FAULT_NFAULT;
      fbridge_reset(dev);
      dev->mode    = FBRIDGE_MODE_COAST;
    }

  spin_unlock_irqrestore(&dev->slock, flags);
}

/****************************************************************************
 * Name: fbridge_register
 ****************************************************************************/

int fbridge_register(FAR const char *path,
                     FAR struct fbridge_lowerhalf_s *lower)
{
  FAR struct fbridge_dev_s *dev;
  int ret;

  DEBUGASSERT(path != NULL && lower != NULL && lower->ops != NULL);

  dev = kmm_zalloc(sizeof(struct fbridge_dev_s));
  if (dev == NULL)
    {
      return -ENOMEM;
    }

  dev->lower = lower;
  nxmutex_init(&dev->lock);
  spin_lock_init(&dev->slock);
  nxsem_init(&dev->rsem, 0, 0);
  fbridge_defaults(dev);
  fbridge_derive(dev);
  lower->upper = dev;

  ret = register_driver(path, &g_fbridge_fops, 0666, dev);
  if (ret < 0)
    {
      lower->upper = NULL;
      nxsem_destroy(&dev->rsem);
      nxmutex_destroy(&dev->lock);
      kmm_free(dev);
    }

  return ret;
}

#endif /* CONFIG_MOTOR_FBRIDGE */
