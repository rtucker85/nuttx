/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_tempsense.c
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

#include "arm_internal.h"
#include "hardware/s32k3xx_tempsense.h"
#include "s32k3xx_tempsense.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_tempsense_coefficient
 *
 * Description:
 *   Read a coefficient.
 *
 * Input Parameters:
 *   n - The coefficient, 0-2
 *
 * Returned Value:
 *   Its value in sixteenths.
 *
 ****************************************************************************/

static int32_t s32k3xx_tempsense_coefficient(int n)
{
  uint32_t regval = getreg32(S32K3XX_TEMPSENSE_TCA(n));
  int32_t value = regval & TEMPSENSE_TCA_MASK;

  return (regval & TEMPSENSE_TCA_SIGN) != 0 ? -value : value;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_tempsense_enable
 *
 * Description:
 *   Switch the die temperature sensor on.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void s32k3xx_tempsense_enable(void)
{
  putreg32(TEMPSENSE_ETSCTL_ETS_EN, S32K3XX_TEMPSENSE_ETSCTL);
}

/****************************************************************************
 * Name: s32k3xx_tempsense_convert
 *
 * Description:
 *   Convert the voltage of the sensor to a temperature.
 *
 * Input Parameters:
 *   microvolts - The voltage
 *
 * Returned Value:
 *   The temperature in 1/1000 degree Celsius.
 *
 ****************************************************************************/

int32_t s32k3xx_tempsense_convert(uint32_t microvolts)
{
  int64_t v = microvolts;
  int64_t sum;

  /* TCA0 + TCA1 * V + TCA2 * V^2, in millionths of a sixteenth */

  sum = (int64_t)s32k3xx_tempsense_coefficient(0) * 1000000 +
        s32k3xx_tempsense_coefficient(1) * v +
        s32k3xx_tempsense_coefficient(2) * (v * v / 1000000);

  return sum / 16000;
}
