/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_resetcause.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_RESETCAUSE_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_RESETCAUSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/boardctl.h>

#ifdef CONFIG_BOARDCTL_RESET_CAUSE

/****************************************************************************
 * Public Function Prototypes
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

void s32k3xx_resetcause_initialize(void);

/****************************************************************************
 * Name: s32k3xx_resetcause
 *
 * Description:
 *   Report why the chip was last reset.
 *
 * Input Parameters:
 *   cause - The location to return the cause
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void s32k3xx_resetcause(struct boardioc_reset_cause_s *cause);

#endif /* CONFIG_BOARDCTL_RESET_CAUSE */
#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_RESETCAUSE_H */
