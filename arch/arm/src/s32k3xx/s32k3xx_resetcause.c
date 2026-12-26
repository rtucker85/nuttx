/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_resetcause.c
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

#include <stdint.h>

#include <sys/boardctl.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_mc_rgm.h"
#include "s32k3xx_resetcause.h"

#ifdef CONFIG_BOARDCTL_RESET_CAUSE

/****************************************************************************
 * Private Data
 ****************************************************************************/

static uint32_t g_reset_des;
static uint32_t g_reset_fes;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_resetcause_initialize
 *
 * Description:
 *   Take the reset flags and clear them, as they otherwise add up over
 *   resets.  Call once, early in start-up.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void s32k3xx_resetcause_initialize(void)
{
  g_reset_des = getreg32(S32K3XX_MC_RGM_DES);
  g_reset_fes = getreg32(S32K3XX_MC_RGM_FES);

  /* The flags are cleared by writing one */

  putreg32(g_reset_des, S32K3XX_MC_RGM_DES);
  putreg32(g_reset_fes, S32K3XX_MC_RGM_FES);
}

/****************************************************************************
 * Name: s32k3xx_resetcause
 *
 * Description:
 *   Report why the chip was last reset.
 *
 * Input Parameters:
 *   cause - The location to return the cause.  For a watchdog, flag is the
 *           number of the watchdog; for an unknown cause it is the raw
 *           flags.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void s32k3xx_resetcause(struct boardioc_reset_cause_s *cause)
{
  cause->flag = 0;

  /* A destructive reset also resets the functional flags, so it comes
   * first.
   */

  if ((g_reset_des & MC_RGM_DES_F_POR) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_SYS_CHIPPOR;
    }
  else if ((g_reset_des & (MC_RGM_DES_SW_DEST |
                           MC_RGM_DES_DEBUG_DEST)) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CORE_SOFT;
    }
  else if (g_reset_des != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_UNKOWN;
      cause->flag  = g_reset_des;
    }
  else if ((g_reset_fes & MC_RGM_FES_SWT0_RST) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CORE_MWDT;
      cause->flag  = 0;
    }
  else if ((g_reset_fes & MC_RGM_FES_SWT1_RST) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CORE_MWDT;
      cause->flag  = 1;
    }
  else if ((g_reset_fes & (MC_RGM_FES_SW_FUNC | MC_RGM_FES_DEBUG_FUNC |
                           MC_RGM_FES_JTAG_RST)) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_CPU_SOFT;
    }
  else if ((g_reset_fes & MC_RGM_FES_F_EXR) != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_PIN;
    }
  else if (g_reset_fes != 0)
    {
      cause->cause = BOARDIOC_RESETCAUSE_UNKOWN;
      cause->flag  = g_reset_fes;
    }
  else
    {
      cause->cause = BOARDIOC_RESETCAUSE_NONE;
    }
}

#endif /* CONFIG_BOARDCTL_RESET_CAUSE */
