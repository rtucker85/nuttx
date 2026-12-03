/****************************************************************************
 * include/nuttx/motor/fbridge.h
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

#ifndef __INCLUDE_NUTTX_MOTOR_FBRIDGE_H
#define __INCLUDE_NUTTX_MOTOR_FBRIDGE_H

/* A full bridge (H-bridge) made of two half-bridges, with a load across
 * their outputs: one character device with a signed duty, a signed
 * voltage, or a signed current held by a PI loop, and signed current
 * feedback.
 *
 * Drive is sign-magnitude with slow decay: for +d side A switches with
 * duty d and side B's low side is on; for -d the other way round; at 0
 * both low sides are on (brake).  Each side senses the current through
 * its own high-side FET, sampled by the lower half once every loop tick
 * in the middle of the on-time (never earlier than settle_ns after the
 * edge), so the side that is switching gives the current and its sign.
 * In the off-time the current recirculates through the low sides and is
 * not seen: with FBRIDGE_LOAD_INDUCTIVE the on-time sample is taken as
 * the average current (continuous conduction: motors, solenoids); with
 * FBRIDGE_LOAD_RESISTIVE the average is the sample times |duty|.
 *
 * The safe state is brake.  It is where the bridge starts, where it goes
 * when the writer closes the device, and when the writer stops sending
 * set-points or keep-alives for timeout_ms.  A hardware fault (the
 * half-bridges' nFAULT) coasts instead (both outputs Hi-Z), and the
 * bridge stays there until FBRIDGEIOC_CLEARFAULT.
 *
 * Only one open file may write (O_WRONLY or O_RDWR); others may read the
 * state and the sample stream.  read() returns struct fbridge_sample_s,
 * one per `decimate` loop ticks, from a ring buffer; poll() is supported.
 *
 * ioctls (arg in brackets):
 *
 *   FBRIDGEIOC_SETMODE     (int) FBRIDGE_MODE_*, with a zero set-point
 *   FBRIDGEIOC_SETDUTY     (long, b16_t) -1..1, and mode DUTY
 *   FBRIDGEIOC_SETVOLTAGE  (long) mV, and mode VOLTAGE: duty = V / VBAT
 *   FBRIDGEIOC_SETCURRENT  (long) mA, and mode CURRENT
 *   FBRIDGEIOC_KEEPALIVE   (none) the watchdog only
 *   FBRIDGEIOC_GETCONFIG   (struct fbridge_config_s *)
 *   FBRIDGEIOC_SETCONFIG   (const struct fbridge_config_s *); frequency,
 *                          loop_div and settle_ns only while braking or
 *                          coasting (-EBUSY otherwise)
 *   FBRIDGEIOC_GETSTATE    (struct fbridge_state_s *)
 *   FBRIDGEIOC_CLEARFAULT  (none) back to brake
 *   FBRIDGEIOC_GETCAL      (struct fbridge_cal_s *)
 *   FBRIDGEIOC_SETCAL      (const struct fbridge_cal_s *)
 *
 * The SET ioctls (all but GET*) need the writer's file: -EPERM otherwise.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <fixedmath.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define FBRIDGEIOC_SETMODE      _FBRIDGEIOC(1)
#define FBRIDGEIOC_SETDUTY      _FBRIDGEIOC(2)
#define FBRIDGEIOC_SETVOLTAGE   _FBRIDGEIOC(3)
#define FBRIDGEIOC_SETCURRENT   _FBRIDGEIOC(4)
#define FBRIDGEIOC_KEEPALIVE    _FBRIDGEIOC(5)
#define FBRIDGEIOC_GETCONFIG    _FBRIDGEIOC(6)
#define FBRIDGEIOC_SETCONFIG    _FBRIDGEIOC(7)
#define FBRIDGEIOC_GETSTATE     _FBRIDGEIOC(8)
#define FBRIDGEIOC_CLEARFAULT   _FBRIDGEIOC(9)
#define FBRIDGEIOC_GETCAL       _FBRIDGEIOC(10)
#define FBRIDGEIOC_SETCAL       _FBRIDGEIOC(11)

/* Modes */

#define FBRIDGE_MODE_BRAKE      0   /* both low sides on: the safe state */
#define FBRIDGE_MODE_COAST      1   /* both outputs Hi-Z */
#define FBRIDGE_MODE_DUTY       2   /* signed duty, open loop */
#define FBRIDGE_MODE_VOLTAGE    3   /* signed voltage, duty = V / VBAT */
#define FBRIDGE_MODE_CURRENT    4   /* signed current, PI in volts */

/* Load types (struct fbridge_config_s load) */

#define FBRIDGE_LOAD_INDUCTIVE  0   /* average = on-time sample */
#define FBRIDGE_LOAD_RESISTIVE  1   /* average = on-time sample x |duty| */

/* struct fbridge_state_s faults: latched until FBRIDGEIOC_CLEARFAULT */

#define FBRIDGE_FAULT_NFAULT    (1 << 0)  /* half-bridge nFAULT: coasting */
#define FBRIDGE_FAULT_ILIMIT    (1 << 1)  /* over ilimit_ma for ilimit_us */
#define FBRIDGE_FAULT_HW        (1 << 2)  /* the lower half failed */

/* struct fbridge_state_s flags: as of the last loop tick */

#define FBRIDGE_FLAG_VALID      (1 << 0)  /* the last sample was usable */
#define FBRIDGE_FLAG_TIMEOUT    (1 << 1)  /* watchdog: braked; cleared by
                                           * the next set-point */
#define FBRIDGE_FLAG_REVERSING  (1 << 2)  /* braking before a sign change */
#define FBRIDGE_FLAG_LIMITED    (1 << 3)  /* duty cut: over ilimit_ma */
#define FBRIDGE_FLAG_SATURATED  (1 << 4)  /* duty at max_duty */
#define FBRIDGE_FLAG_LOWVBAT    (1 << 5)  /* VBAT under vmin_mv: voltage and
                                           * current modes brake */

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct fbridge_config_s
{
  uint32_t frequency;     /* PWM, Hz (default CONFIG_FBRIDGE_FREQUENCY) */
  uint8_t  loop_div;      /* Sample and loop every n periods, 1-15 */
  uint8_t  load;          /* FBRIDGE_LOAD_* */
  uint16_t decimate;      /* read(): one sample per n loop ticks, >= 1 */
  b16_t    max_duty;      /* |duty| cap, 0-1 */
  b16_t    slew;          /* Max duty change per ms; 0 = none */
  uint32_t settle_ns;     /* Earliest usable sample after the edge */
  uint16_t reverse_us;    /* Brake held before a sign change */
  uint16_t timeout_ms;    /* Watchdog; 0 = none */
  int32_t  ilimit_ma;     /* |on-time current| limit; 0 = none */
  uint16_t ilimit_us;     /* Over the limit this long: FAULT_ILIMIT */
  uint16_t filter_hz;     /* Low-pass of the reported current; 0 = none */
  int32_t  kp;            /* Current loop: mV per A of error */
  int32_t  ki;            /* Current loop: mV per A of error per s */
  int32_t  vmin_mv;       /* VBAT below this: voltage/current modes brake */
};

/* Calibration of each side's current: mA = (raw - offset) x gain.  The
 * offset also follows the idle side's reading at run time (its high side
 * is off), unless autozero is 0.
 */

struct fbridge_cal_s
{
  int32_t  offset_ma[2];  /* Side A, side B */
  b16_t    gain[2];       /* 1.0 = the lower half's nominal scaling */
  uint8_t  autozero;      /* Track the offsets from the idle side */
};

struct fbridge_state_s
{
  uint8_t  mode;          /* FBRIDGE_MODE_* */
  uint8_t  faults;        /* FBRIDGE_FAULT_*, latched */
  uint8_t  flags;         /* FBRIDGE_FLAG_* */
  b16_t    duty_set;      /* Mode DUTY's set-point */
  int32_t  voltage_set;   /* Mode VOLTAGE's set-point, mV */
  int32_t  current_set;   /* Mode CURRENT's set-point, mA */
  b16_t    duty;          /* Applied, signed */
  int32_t  voltage;       /* Applied: duty x VBAT, mV */
  int32_t  current;       /* Average estimate, filtered, signed, mA */
  int32_t  current_on;    /* Last usable on-time sample, signed, mA */
  int32_t  vbat;          /* mV, filtered */
  int32_t  offset_ma[2];  /* Offsets in use */
  uint32_t ticks;         /* Loop ticks since set-up */
  uint32_t invalid;       /* Ticks whose sample was not usable */
  uint32_t loop_hz;       /* Loop rate */
  uint8_t  hw_fault[2];   /* Lower half's per-side fault bits (DRV8145:
                           * FAULT_SUMMARY), read now */
};

struct fbridge_sample_s
{
  uint64_t timestamp;     /* us */
  b16_t    duty;          /* Applied, signed */
  int32_t  current;       /* Average estimate, signed, mA (unfiltered) */
  int32_t  current_on;    /* On-time sample, signed, mA */
  int32_t  vbat;          /* mV */
  uint8_t  mode;
  uint8_t  flags;
};

/* The lower half: the two half-bridges, the PWM, the current sense */

struct fbridge_lowerhalf_s;

struct fbridge_hwcfg_s
{
  uint32_t frequency;     /* PWM, Hz */
  uint8_t  loop_div;      /* Sample every n periods */
  uint32_t settle_ns;     /* Sample no earlier than this after the edge */
};

struct fbridge_ops_s
{
  /* Take the half-bridges, run both PWMs at duty 0 (brake) and start
   * calling fbridge_tick(); or with the bridge already set up, change the
   * PWM and sampling only.  Thread context.
   */

  CODE int (*setup)(FAR struct fbridge_lowerhalf_s *lower,
                    FAR const struct fbridge_hwcfg_s *cfg);

  /* Stop the ticks and leave both half-bridges braking (low), released.
   * Thread context.
   */

  CODE int (*shutdown)(FAR struct fbridge_lowerhalf_s *lower);

  /* Signed duty: + switches side A, - side B, 0 brakes.  Takes effect at
   * the next PWM period.  Interrupt-safe.
   */

  CODE void (*drive)(FAR struct fbridge_lowerhalf_s *lower, b16_t duty);

  /* Both outputs Hi-Z (true) or back under drive() (false).
   * Interrupt-safe.
   */

  CODE void (*coast)(FAR struct fbridge_lowerhalf_s *lower, bool coast);

  /* Per-side fault bits (0: none), and clearing them.  Thread context. */

  CODE int (*status)(FAR struct fbridge_lowerhalf_s *lower,
                     FAR uint8_t fault[2]);
  CODE int (*clearfault)(FAR struct fbridge_lowerhalf_s *lower);
};

struct fbridge_lowerhalf_s
{
  FAR const struct fbridge_ops_s *ops;
  FAR void *upper;        /* Set by fbridge_register() */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: fbridge_register
 *
 * Description:
 *   Register a full bridge as path (e.g. /dev/fbridge0).  The lower half
 *   is set up at the first open and shut down at the last close.
 *
 ****************************************************************************/

int fbridge_register(FAR const char *path,
                     FAR struct fbridge_lowerhalf_s *lower);

/****************************************************************************
 * Name: fbridge_tick
 *
 * Description:
 *   From the lower half, once every loop_div PWM periods, usually from
 *   the ADC interrupt: each side's current through its high-side FET
 *   (mA, nominal scaling, sampled in that period's on-time) and VBAT
 *   (mV, 0 if unknown).  Runs the loop and calls drive().
 *
 ****************************************************************************/

void fbridge_tick(FAR struct fbridge_lowerhalf_s *lower, int32_t ma_a,
                  int32_t ma_b, int32_t vbat_mv);

/****************************************************************************
 * Name: fbridge_hwfault
 *
 * Description:
 *   From the lower half, possibly from an interrupt: a half-bridge
 *   reported a fault.  Coasts at once and latches FBRIDGE_FAULT_NFAULT.
 *
 ****************************************************************************/

void fbridge_hwfault(FAR struct fbridge_lowerhalf_s *lower);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_MOTOR_FBRIDGE_H */
