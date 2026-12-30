/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_fccu.c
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

/* The two Cortex-M7 cores of some S32K3 run in lockstep: the second does the
 * same as the first, two cycles later, and the hardware compares them.  A
 * difference, or a lockup of a core, is a fault on channel 0 of the Fault
 * Collection and Control Unit (FCCU).  That channel is off after a power-on.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_dcm.h"
#include "hardware/s32k3xx_eim.h"
#include "hardware/s32k3xx_fccu.h"
#include "hardware/s32k3xx_mc_me.h"
#include "hardware/s32k3xx_mc_rgm.h"
#include "s32k3xx_clocknames.h"
#include "s32k3xx_fccu.h"
#include "s32k3xx_periphclocks.h"

#ifdef CONFIG_S32K3XX_FCCU

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define FCCU_LOCKSTEP      (DCM_GPR_DCMROD3_CM7_RCCU1_ALARM | \
                            DCM_GPR_DCMROD3_CM7_RCCU2_ALARM)
#define FCCU_FAULTS        (DCM_GPR_DCMROD3_CM7_0_LOCKUP | \
                            DCM_GPR_DCMROD3_CM7_1_LOCKUP | FCCU_LOCKSTEP)
#define FCCU_CORE          FCCU_NCF(FCCU_NCF_CORE)

/* Reads of a register before giving up: a few milliseconds.  An operation
 * takes some cycles of the 48 MHz internal oscillator.
 */

#define FCCU_POLLS         50000
#define FCCU_CLEAR_TRIES   3

/* The FCCU wants a second reaction next to a reset.  This is the ALARM
 * state, whose interrupt stays disabled in the NVIC.  An NMI could not be
 * masked, and it could still be pending after the reset, in a boot loader
 * that has no handler for it.
 *
 * The reset comes when the ALARM state ends, after 10 us of the 48 MHz
 * oscillator.  That has to be less than the 9 ms after which the FCCU's
 * supervisor makes a destructive reset.
 */

#define FCCU_ALARM_TICKS   480

#define EIM_LOCKSTEP       27        /* Error injection channel */

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct s32k3xx_fccu_status_s g_fccu;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_fccu_wait
 *
 * Description:
 *   Wait for an operation of the FCCU to end.
 *
 ****************************************************************************/

static int s32k3xx_fccu_wait(void)
{
  uint32_t ops;
  int i;

  for (i = 0; i < FCCU_POLLS; i++)
    {
      ops = getreg32(S32K3XX_FCCU_CTRL) & FCCU_CTRL_OPS_MASK;
      if (ops == FCCU_CTRL_OPS_SUCCESSFUL)
        {
          return OK;
        }
      else if (ops == FCCU_CTRL_OPS_ABORTED)
        {
          return -EIO;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: s32k3xx_fccu_idle
 *
 * Description:
 *   Forget the result of the last operation, so that it is not taken for
 *   that of the next one.
 *
 ****************************************************************************/

static int s32k3xx_fccu_idle(void)
{
  int i;

  for (i = 0; i < FCCU_POLLS; i++)
    {
      if ((getreg32(S32K3XX_FCCU_CTRL) & FCCU_CTRL_OPS_MASK) !=
          FCCU_CTRL_OPS_PROGRESS)
        {
          break;
        }
    }

  putreg32(FCCU_CTRL_OPR_IDLE, S32K3XX_FCCU_CTRL);

  for (i = 0; i < FCCU_POLLS; i++)
    {
      if ((getreg32(S32K3XX_FCCU_CTRL) & FCCU_CTRL_OPS_MASK) ==
          FCCU_CTRL_OPS_IDLE)
        {
          return OK;
        }
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: s32k3xx_fccu_clear
 *
 * Description:
 *   Clear the fault of the cores, here and in the DCM.  -EBUSY if it is
 *   still there.
 *
 ****************************************************************************/

static int s32k3xx_fccu_clear(void)
{
  irqstate_t flags;
  int ret = -EBUSY;
  int i;

  for (i = 0; i < FCCU_CLEAR_TRIES; i++)
    {
      ret = s32k3xx_fccu_idle();
      if (ret < 0)
        {
          return ret;
        }

      /* Nothing may come between the key and the write */

      flags = up_irq_save();
      putreg32(FCCU_NCFK_KEY, S32K3XX_FCCU_NCFK);
      putreg32(FCCU_CORE, S32K3XX_FCCU_NCF_S0);
      up_irq_restore(flags);

      ret = s32k3xx_fccu_wait();
      if (ret == OK)
        {
          if ((getreg32(S32K3XX_FCCU_NCF_S0) & FCCU_CORE) == 0)
            {
              return OK;
            }

          ret = -EBUSY;
        }
    }

  return ret;
}

#ifdef CONFIG_S32K3XX_FCCU_RESET

/****************************************************************************
 * Name: s32k3xx_fccu_operation
 *
 * Description:
 *   Run an operation that needs a key.
 *
 ****************************************************************************/

static int s32k3xx_fccu_operation(uint32_t key, uint32_t operation)
{
  irqstate_t flags;
  int ret;

  ret = s32k3xx_fccu_idle();
  if (ret < 0)
    {
      return ret;
    }

  flags = up_irq_save();
  putreg32(key, S32K3XX_FCCU_CTRLK);
  putreg32(operation, S32K3XX_FCCU_CTRL);
  up_irq_restore(flags);

  return s32k3xx_fccu_wait();
}

/****************************************************************************
 * Name: s32k3xx_fccu_arm
 *
 * Description:
 *   Make a fault of the cores reset the chip.  The FCCU keeps this through
 *   functional resets.
 *
 ****************************************************************************/

static int s32k3xx_fccu_arm(void)
{
  int ret;

  if ((getreg32(S32K3XX_FCCU_STAT) & FCCU_STAT_STATUS_MASK) !=
      FCCU_STAT_STATUS_NORMAL)
    {
      return -EBUSY;
    }

  putreg32(FCCU_TRANS_LOCK_UNLOCK, S32K3XX_FCCU_TRANS_LOCK);

  ret = s32k3xx_fccu_operation(FCCU_CTRLK_OP1, FCCU_CTRL_OPR_CONFIG);
  if (ret == OK)
    {
      /* The FCCU goes back to its defaults if this takes over 5 ms */

      modifyreg32(S32K3XX_FCCU_NCF_CFG0, 0, FCCU_CORE);
      modifyreg32(S32K3XX_FCCU_NCFS_CFG0,
                  FCCU_NCFS_CFG0_MASK(FCCU_NCF_CORE),
                  FCCU_NCFS_CFG0_RESET(FCCU_NCF_CORE));
      modifyreg32(S32K3XX_FCCU_NMI_EN0, FCCU_CORE, 0);
      putreg32(FCCU_ALARM_TICKS, S32K3XX_FCCU_NCF_TO);
      modifyreg32(S32K3XX_FCCU_NCF_TOE0, 0, FCCU_CORE);
      modifyreg32(S32K3XX_FCCU_IRQ_ALARM_EN0, 0, FCCU_CORE);
      modifyreg32(S32K3XX_FCCU_NCF_E0, 0, FCCU_CORE);

      ret = s32k3xx_fccu_operation(FCCU_CTRLK_OP2, FCCU_CTRL_OPR_NORMAL);
    }

  putreg32(0, S32K3XX_FCCU_TRANS_LOCK);

  if (ret == OK &&
      ((getreg32(S32K3XX_FCCU_NCF_E0) & FCCU_CORE) == 0 ||
       (getreg32(S32K3XX_FCCU_NCFS_CFG0) &
        FCCU_NCFS_CFG0_MASK(FCCU_NCF_CORE)) !=
       FCCU_NCFS_CFG0_RESET(FCCU_NCF_CORE) ||
       getreg32(S32K3XX_FCCU_NCF_TO) != FCCU_ALARM_TICKS))
    {
      ret = -EIO;
    }

  return ret;
}

/****************************************************************************
 * Name: s32k3xx_fccu_destructive_reset
 *
 * Description:
 *   Reset everything, including the FCCU and what the cores keep through a
 *   functional reset.
 *
 ****************************************************************************/

static void s32k3xx_fccu_destructive_reset(void)
{
  putreg32(MC_ME_MODE_CONF_DEST_RST, S32K3XX_MC_ME_MODE_CONF);
  putreg32(MC_ME_MODE_UPD, S32K3XX_MC_ME_MODE_UPD);
  putreg32(MC_ME_CTL_KEY(0x5af0), S32K3XX_MC_ME_CTL_KEY);
  putreg32(MC_ME_CTL_KEY(~0x5af0), S32K3XX_MC_ME_CTL_KEY);
}

#endif /* CONFIG_S32K3XX_FCCU_RESET */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_fccu_initialize
 *
 * Description:
 *   Note and clear the faults of the cores from before this start.  With
 *   CONFIG_S32K3XX_FCCU_RESET, make the next one reset the chip.  Called
 *   early in start-up, before the reset flags are cleared.
 *
 ****************************************************************************/

void s32k3xx_fccu_initialize(void)
{
  g_fccu.lockstep = (getreg32(S32K3XX_DCM_GPR_DCMROF19) &
                     DCM_GPR_DCMROF19_LOCKSTEP_EN) != 0;
  g_fccu.reset    = (getreg32(S32K3XX_MC_RGM_FES) &
                     MC_RGM_FES_FCCU_RST) != 0;
  g_fccu.before   = getreg32(S32K3XX_DCM_GPR_DCMROD3) & FCCU_FAULTS;
  g_fccu.armed    = false;
  g_fccu.error    = s32k3xx_fccu_clear();

#ifdef CONFIG_S32K3XX_FCCU_RESET
  if (g_fccu.error == -EBUSY && g_fccu.reset)
    {
      /* The cores still differ after the reset that this made.  A
       * destructive one makes them the same.  It clears the flag of the
       * functional reset, so this does not repeat without a new fault.
       */

      s32k3xx_fccu_destructive_reset();
      for (; ; );
    }

  if (g_fccu.error == OK)
    {
      g_fccu.error = s32k3xx_fccu_arm();
      g_fccu.armed = g_fccu.error == OK;
    }
#endif
}

/****************************************************************************
 * Name: s32k3xx_fccu_getstatus
 *
 * Description:
 *   Tell what the FCCU is set up for and which faults there were.
 *
 ****************************************************************************/

void s32k3xx_fccu_getstatus(struct s32k3xx_fccu_status_s *status)
{
  *status = g_fccu;
  status->now = getreg32(S32K3XX_DCM_GPR_DCMROD3) & FCCU_FAULTS;
}

/****************************************************************************
 * Name: s32k3xx_fccu_fake
 *
 * Description:
 *   Report a fault of the cores to the FCCU that is none, to test the
 *   reaction.  It does not return if that is a reset.
 *
 *   Returned Value:
 *     OK if the FCCU saw the fault, which is cleared again; a negated errno
 *     value if not.
 *
 ****************************************************************************/

int s32k3xx_fccu_fake(void)
{
  int i;

  /* The number of the channel */

  putreg32(FCCU_NCF_CORE, S32K3XX_FCCU_NCFF);

  for (i = 0; i < FCCU_POLLS; i++)
    {
      if ((getreg32(S32K3XX_FCCU_NCF_S0) & FCCU_CORE) != 0)
        {
          /* A reset would come before all of the polls are done */

          for (; g_fccu.armed && i < FCCU_POLLS; i++)
            {
              getreg32(S32K3XX_FCCU_NCF_S0);
            }

          return s32k3xx_fccu_clear();
        }
    }

  return -ENODATA;
}

/****************************************************************************
 * Name: s32k3xx_fccu_inject
 *
 * Description:
 *   Make the lockstep comparators see a difference between the cores, to
 *   test them and the reaction.  It does not return if that is a reset.
 *
 *   Input Parameters:
 *     mask   - Which of the 30 injection bits to use
 *     faults - The faults that were reported, which are cleared again
 *
 *   Returned Value:
 *     OK if there was a lockstep fault; a negated errno value if not.
 *
 ****************************************************************************/

int s32k3xx_fccu_inject(uint32_t mask, uint32_t *faults)
{
  const struct peripheral_clock_config_s clock =
  {
    .clkname = EIM_CLK,
    .clkgate = true
  };

  uint32_t seen = 0;
  int ret;
  int i;

  *faults = 0;
  if (!g_fccu.lockstep)
    {
      return -ENOTSUP;
    }

  if ((mask & EIM_EICHD27_WORD1_B0_3DATA_MASK) == 0 ||
      (mask & ~EIM_EICHD27_WORD1_B0_3DATA_MASK) != 0)
    {
      return -EINVAL;
    }

  s32k3xx_periphclocks(1, &clock);
  for (i = 0; (getreg32(S32K3XX_MC_ME_PRTN1_COFB0_STAT) &
               MC_ME_PRTN1_COFB0_STAT_EIM) == 0; i++)
    {
      if (i == FCCU_POLLS)
        {
          return -ETIMEDOUT;
        }
    }

  /* A write of the mask turns the channel off, so the mask comes first */

  putreg32(mask, S32K3XX_EIM_EICHD_WORD1(EIM_LOCKSTEP));
  putreg32(EIM_EICHEN_EICH27EN, S32K3XX_EIM_EICHEN);
  putreg32(EIM_EIMCR_GEIEN, S32K3XX_EIM_EIMCR);

  for (i = 0; i < FCCU_POLLS && (seen == 0 || g_fccu.armed); i++)
    {
      seen |= getreg32(S32K3XX_DCM_GPR_DCMROD3) & FCCU_FAULTS;
    }

  putreg32(0, S32K3XX_EIM_EIMCR);
  putreg32(0, S32K3XX_EIM_EICHEN);

  *faults = seen;
  ret = s32k3xx_fccu_clear();
  if ((seen & FCCU_LOCKSTEP) == 0)
    {
      return -ENODATA;
    }

  return ret;
}

#endif /* CONFIG_S32K3XX_FCCU */
