/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_tempsense.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_S32K3XX_TEMPSENSE_H
#define __ARCH_ARM_SRC_S32K3XX_S32K3XX_TEMPSENSE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The channel of the sensor on each ADC, and the sampling time it needs */

#define S32K3XX_ADC_TEMPSENSE        49
#define S32K3XX_TEMPSENSE_SAMPLE_NS  1200

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_tempsense_enable
 *
 * Description:
 *   Switch the die temperature sensor on.  Its clock must be on.  The
 *   output is valid after 30 us.
 *
 * Input Parameters:
 *   None
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void s32k3xx_tempsense_enable(void);

/****************************************************************************
 * Name: s32k3xx_tempsense_convert
 *
 * Description:
 *   Convert the voltage of the sensor to a temperature, with the
 *   coefficients that the chip was given in production.
 *
 * Input Parameters:
 *   microvolts - The voltage
 *
 * Returned Value:
 *   The temperature in 1/1000 degree Celsius.
 *
 ****************************************************************************/

int32_t s32k3xx_tempsense_convert(uint32_t microvolts);

#endif /* __ARCH_ARM_SRC_S32K3XX_S32K3XX_TEMPSENSE_H */
