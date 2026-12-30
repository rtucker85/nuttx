/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_fccu.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_FCCU_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_FCCU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#ifdef CONFIG_S32K3XX_FCCU

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* The faults are the bits DCM_GPR_DCMROD3_CM7_* for lockup and lockstep */

struct s32k3xx_fccu_status_s
{
  bool     lockstep;  /* The two cores run in lockstep */
  bool     armed;     /* A fault of the cores resets the chip */
  bool     reset;     /* The FCCU made the last reset */
  int      error;     /* Why the set-up at start-up failed, or OK */
  uint32_t before;    /* Faults that start-up found, and cleared */
  uint32_t now;       /* Faults since then */
};

/****************************************************************************
 * Public Function Prototypes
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

void s32k3xx_fccu_initialize(void);

/****************************************************************************
 * Name: s32k3xx_fccu_getstatus
 *
 * Description:
 *   Tell what the FCCU is set up for and which faults there were.
 *
 ****************************************************************************/

void s32k3xx_fccu_getstatus(struct s32k3xx_fccu_status_s *status);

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

int s32k3xx_fccu_fake(void);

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

int s32k3xx_fccu_inject(uint32_t mask, uint32_t *faults);

#endif /* CONFIG_S32K3XX_FCCU */
#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_FCCU_H */
