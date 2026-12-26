/****************************************************************************
 * include/nuttx/analog/ads131m02.h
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

#ifndef __INCLUDE_NUTTX_ANALOG_ADS131M02_H
#define __INCLUDE_NUTTX_ANALOG_ADS131M02_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <nuttx/spi/spi.h>

#ifdef CONFIG_ADC_ADS131M02

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IOCTL Commands ***********************************************************/

/* Cmd: ANIOC_ADS131M02_GAIN    Arg: ADS131M02_ARG(channel, gain), with a
 *                                   gain of 1, 2, 4, 8, 16, 32, 64 or 128.
 *                                   Full scale is 1.2 V / gain.
 * Cmd: ANIOC_ADS131M02_INPUT   Arg: ADS131M02_ARG(channel, input), with an
 *                                   input from enum ads131m02_input_e
 *
 * With a gain of 8 or more, neither pin may be above AVDD - 1.8 V.
 */

#define ANIOC_ADS131M02_GAIN    _ANIOC(AN_ADS131M02_FIRST + 0)
#define ANIOC_ADS131M02_INPUT   _ANIOC(AN_ADS131M02_FIRST + 1)

#define ADS131M02_ARG(ch, v)    (((unsigned long)(ch) << 8) | (v))

#define ADS131M02_NCHANNELS     2

/****************************************************************************
 * Public Types
 ****************************************************************************/

enum ads131m02_input_e
{
  ADS131M02_INPUT_PINS = 0,     /* The pins of the channel */
  ADS131M02_INPUT_SHORTED,      /* Inputs shorted, to measure the offset */
  ADS131M02_INPUT_POSITIVE,     /* Test signal, 2/15 of full scale */
  ADS131M02_INPUT_NEGATIVE      /* Test signal, -2/15 of full scale */
};

struct ads131m02_config_s
{
  uint8_t  devno;       /* Number of the SPI device */
  uint8_t  gain[ADS131M02_NCHANNELS];
  uint16_t osr;         /* 128, 256, 512 ... 16384: the data rate is that of
                         * CLKIN / 2 / osr
                         */
  bool     chop;        /* Swap the inputs all the time to cancel the offset.
                         * The data rate is about a third.
                         */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: ads131m02_initialize
 *
 * Description:
 *   Get the lower half of a TI ADS131M02, to be registered with
 *   adc_register().
 *
 *   ANIOC_TRIGGER reads the results the converter has ready, up to two of
 *   each channel.  Older ones are lost.  Without any, nothing is received
 *   and the command succeeds.  Results are signed, 24 bits.
 *
 *   CLKIN must be running from before the device is opened.
 *
 * Input Parameters:
 *   spi    - The SPI bus
 *   config - The settings; must stay valid
 *
 * Returned Value:
 *   The lower half, or NULL if the settings are not possible.
 *
 ****************************************************************************/

FAR struct adc_dev_s *
ads131m02_initialize(FAR struct spi_dev_s *spi,
                     FAR const struct ads131m02_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_ADC_ADS131M02 */
#endif /* __INCLUDE_NUTTX_ANALOG_ADS131M02_H */
