/****************************************************************************
 * drivers/analog/ads131m02.c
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

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/analog/adc.h>
#include <nuttx/analog/ads131m02.h>
#include <nuttx/analog/ioctl.h>
#include <nuttx/crc16.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/spi/spi.h>

#ifdef CONFIG_ADC_ADS131M02

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Commands */

#define ADS131M02_NULL            0x0000
#define ADS131M02_RESET           0x0011
#define ADS131M02_STANDBY         0x0022
#define ADS131M02_RREG(a, n)      (0xa000 | ((a) << 7) | ((n) - 1))
#define ADS131M02_WREG(a, n)      (0x6000 | ((a) << 7) | ((n) - 1))

/* Responses */

#define ADS131M02_RESET_DONE      0xff22
#define ADS131M02_RREG_ACK(a, n)  (0xe000 | ((a) << 7) | ((n) - 1))

/* Registers */

#define ADS131M02_REG_ID          0x00
#define ADS131M02_REG_MODE        0x02  /* CLOCK, GAIN1, a reserved one and
                                         * CFG follow
                                         */
#define ADS131M02_REG_CH0_CFG     0x09
#define ADS131M02_REG_CH1_CFG     0x0e

#define ID_MASK                   0xff00
#define ID_VALUE                  0x2200

#define STATUS_DRDY               0x0003
#define STATUS_RESET              0x0400

#define MODE_TIMEOUT              0x0010
#define MODE_WLENGTH_24           0x0100

#define CLOCK_PWR_HIGH            0x0002
#define CLOCK_OSR_SHIFT           2
#define CLOCK_CH_EN               0x0300

#define GAIN_SHIFT(ch)            ((ch) * 4)

#define CFG_GC_DLY_16             0x0600
#define CFG_GC_EN                 0x0100

/* Every frame has a command or response, both channels, and a checksum */

#define WORD                      3
#define FRAME_WORDS               4
#define NREGS                     5
#define MAX_WORDS                 (NREGS + 2)

/* After a change of the settings, skip what is still in the two-deep FIFO,
 * and three results until the filter has settled.
 */

#define SETTLE_RESULTS            5

#define RESET_USEC                1000

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ads131m02_dev_s
{
  struct adc_dev_s dev;
  FAR const struct ads131m02_config_s *config;
  FAR const struct adc_callback_s *cb;
  FAR struct spi_dev_s *spi;
  mutex_t lock;
  bool ready;                           /* The converter has its settings */
  uint8_t gain[ADS131M02_NCHANNELS];    /* Power of two */
  uint8_t input[ADS131M02_NCHANNELS];
  uint8_t skip[ADS131M02_NCHANNELS];    /* Results still to skip */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  ads131m02_bind(FAR struct adc_dev_s *dev,
                           FAR const struct adc_callback_s *callback);
static void ads131m02_reset(FAR struct adc_dev_s *dev);
static int  ads131m02_setup(FAR struct adc_dev_s *dev);
static void ads131m02_shutdown(FAR struct adc_dev_s *dev);
static void ads131m02_rxint(FAR struct adc_dev_s *dev, bool enable);
static int  ads131m02_ioctl(FAR struct adc_dev_s *dev, int cmd,
                            unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_ads131m02_ops =
{
  .ao_bind     = ads131m02_bind,
  .ao_reset    = ads131m02_reset,
  .ao_setup    = ads131m02_setup,
  .ao_shutdown = ads131m02_shutdown,
  .ao_rxint    = ads131m02_rxint,
  .ao_ioctl    = ads131m02_ioctl,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ads131m02_log2
 *
 * Description:
 *   Get the exponent of a power of two.
 *
 * Input Parameters:
 *   value - The number
 *   max   - The largest exponent allowed
 *
 * Returned Value:
 *   The exponent, or -EINVAL.
 *
 ****************************************************************************/

static int ads131m02_log2(unsigned int value, int max)
{
  int i;

  for (i = 0; i <= max; i++)
    {
      if (value == 1u << i)
        {
          return i;
        }
    }

  return -EINVAL;
}

/****************************************************************************
 * Name: ads131m02_frame
 *
 * Description:
 *   Exchange one frame, and check the checksum of what was received.
 *
 * Input Parameters:
 *   priv   - The converter
 *   tx     - Words to send, the first being the command
 *   ntx    - Number of words to send; zeros follow
 *   rx     - Received frame, without the checksum
 *   nwords - Length of the frame that the converter sends, with the checksum
 *
 * Returned Value:
 *   OK on success; -EIO if the checksum is wrong.
 *
 ****************************************************************************/

static int ads131m02_frame(FAR struct ads131m02_dev_s *priv,
                           FAR const uint16_t *tx, int ntx,
                           FAR uint8_t *rx, int nwords)
{
  FAR struct spi_dev_s *spi = priv->spi;
  uint8_t out[MAX_WORDS * WORD];
  int total = ntx > nwords ? ntx : nwords;
  int crc = (nwords - 1) * WORD;
  int i;

  memset(out, 0, sizeof(out));
  for (i = 0; i < ntx; i++)
    {
      out[i * WORD]     = tx[i] >> 8;
      out[i * WORD + 1] = tx[i] & 0xff;
    }

  SPI_LOCK(spi, true);
  SPI_SETMODE(spi, SPIDEV_MODE1);
  SPI_SETBITS(spi, 8);
  SPI_HWFEATURES(spi, 0);
  SPI_SETFREQUENCY(spi, CONFIG_ADS131M02_FREQUENCY);
  SPI_SELECT(spi, SPIDEV_ADC(priv->config->devno), true);
  SPI_EXCHANGE(spi, out, rx, total * WORD);
  SPI_SELECT(spi, SPIDEV_ADC(priv->config->devno), false);
  SPI_LOCK(spi, false);

  if (crc16xmodempart(rx, crc, 0xffff) != ((rx[crc] << 8) | rx[crc + 1]))
    {
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: ads131m02_command
 *
 * Description:
 *   Send a command in a frame of its own.
 *
 * Input Parameters:
 *   priv - The converter
 *   tx   - The command and its data
 *   ntx  - Number of words
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_command(FAR struct ads131m02_dev_s *priv,
                             FAR const uint16_t *tx, int ntx)
{
  uint8_t rx[MAX_WORDS * WORD];

  return ads131m02_frame(priv, tx, ntx, rx, FRAME_WORDS);
}

/****************************************************************************
 * Name: ads131m02_verify
 *
 * Description:
 *   Read registers back and compare them.
 *
 * Input Parameters:
 *   priv  - The converter
 *   first - Address of the first register
 *   regs  - The expected values
 *   n     - Number of registers, 2 or more
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_verify(FAR struct ads131m02_dev_s *priv, int first,
                            FAR const uint16_t *regs, int n)
{
  uint16_t tx = ADS131M02_RREG(first, n);
  uint8_t rx[MAX_WORDS * WORD];
  int ret;
  int i;

  ret = ads131m02_command(priv, &tx, 1);
  if (ret < 0)
    {
      return ret;
    }

  tx = ADS131M02_NULL;
  ret = ads131m02_frame(priv, &tx, 1, rx, n + 2);
  if (ret < 0)
    {
      return ret;
    }

  if (((rx[0] << 8) | rx[1]) != ADS131M02_RREG_ACK(first, n))
    {
      return -EIO;
    }

  for (i = 0; i < n; i++)
    {
      if (((rx[(i + 1) * WORD] << 8) | rx[(i + 1) * WORD + 1]) != regs[i])
        {
          return -EIO;
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ads131m02_configure
 *
 * Description:
 *   Write all settings and check that they have arrived.  An input that has
 *   not would give results of the wrong signal.
 *
 * Input Parameters:
 *   priv - The converter
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_configure(FAR struct ads131m02_dev_s *priv)
{
  uint16_t tx[NREGS + 1];
  int ret;
  int ch;

  tx[0] = ADS131M02_WREG(ADS131M02_REG_MODE, NREGS);
  tx[1] = MODE_TIMEOUT | MODE_WLENGTH_24;   /* Also clears the reset flag */
  tx[2] = CLOCK_CH_EN | CLOCK_PWR_HIGH |
          (ads131m02_log2(priv->config->osr / 128, 7) << CLOCK_OSR_SHIFT);
  tx[3] = 0;
  tx[4] = 0;
  tx[5] = CFG_GC_DLY_16 | (priv->config->chop ? CFG_GC_EN : 0);

  for (ch = 0; ch < ADS131M02_NCHANNELS; ch++)
    {
      tx[3] |= priv->gain[ch] << GAIN_SHIFT(ch);
      priv->skip[ch] = SETTLE_RESULTS;
    }

  priv->ready = false;
  ret = ads131m02_command(priv, tx, NREGS + 1);
  if (ret == OK)
    {
      ret = ads131m02_verify(priv, ADS131M02_REG_MODE, &tx[1], NREGS);
    }

  for (ch = 0; ch < ADS131M02_NCHANNELS && ret == OK; ch++)
    {
      tx[0] = ADS131M02_WREG(ch == 0 ? ADS131M02_REG_CH0_CFG :
                             ADS131M02_REG_CH1_CFG, 1);
      tx[1] = priv->input[ch];
      ret = ads131m02_command(priv, tx, 2);
      if (ret == OK)
        {
          /* With the next register, the offset calibration.  It is not used
           * and stays zero.
           */

          tx[2] = 0;
          ret = ads131m02_verify(priv, ch == 0 ? ADS131M02_REG_CH0_CFG :
                                 ADS131M02_REG_CH1_CFG, &tx[1], 2);
        }
    }

  priv->ready = ret == OK;
  return ret;
}

/****************************************************************************
 * Name: ads131m02_start
 *
 * Description:
 *   Reset the converter and write its settings.
 *
 * Input Parameters:
 *   priv - The converter
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_start(FAR struct ads131m02_dev_s *priv)
{
  uint16_t tx = ADS131M02_RESET;
  uint8_t rx[MAX_WORDS * WORD];
  int ret;

  /* The settings are not known yet, so the response may be anything */

  priv->ready = false;
  ads131m02_command(priv, &tx, 1);
  nxsig_usleep(RESET_USEC);

  tx = ADS131M02_RREG(ADS131M02_REG_ID, 1);
  ret = ads131m02_frame(priv, &tx, 1, rx, FRAME_WORDS);
  if (ret < 0)
    {
      return ret;
    }

  if (((rx[0] << 8) | rx[1]) != ADS131M02_RESET_DONE)
    {
      return -ENODEV;
    }

  tx = ADS131M02_NULL;
  ret = ads131m02_frame(priv, &tx, 1, rx, FRAME_WORDS);
  if (ret < 0)
    {
      return ret;
    }

  if ((((rx[0] << 8) | rx[1]) & ID_MASK) != ID_VALUE)
    {
      return -ENODEV;
    }

  return ads131m02_configure(priv);
}

/****************************************************************************
 * Name: ads131m02_read
 *
 * Description:
 *   Read the results that are ready and pass them to the upper half.
 *
 * Input Parameters:
 *   priv - The converter
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_read(FAR struct ads131m02_dev_s *priv)
{
  const uint16_t tx = ADS131M02_NULL;
  uint8_t rx[MAX_WORDS * WORD];
  uint16_t status;
  int32_t value;
  int ret;
  int ch;
  int i;

  /* A converter that has lost its settings gets them again.  It has no
   * results until a later call.
   */

  if (!priv->ready)
    {
      return ads131m02_start(priv);
    }

  for (i = 0; i < 2; i++)
    {
      ret = ads131m02_frame(priv, &tx, 1, rx, FRAME_WORDS);
      if (ret < 0)
        {
          return ret;
        }

      /* The response to the previous frame, which had no command either */

      status = (rx[0] << 8) | rx[1];
      if ((status & STATUS_RESET) != 0)
        {
          awarn("WARNING: ADS131M02 %d was reset\n", priv->config->devno);
          priv->ready = false;
          return -EIO;
        }

      if ((status & STATUS_DRDY) == 0)
        {
          break;
        }

      for (ch = 0; ch < ADS131M02_NCHANNELS; ch++)
        {
          if ((status & (1 << ch)) == 0)
            {
              continue;
            }

          if (priv->skip[ch] > 0)
            {
              priv->skip[ch]--;
              continue;
            }

          value = (rx[(ch + 1) * WORD] << 16) |
                  (rx[(ch + 1) * WORD + 1] << 8) |
                  rx[(ch + 1) * WORD + 2];
          value = (value ^ 0x800000) - 0x800000;
          if (priv->cb != NULL)
            {
              priv->cb->au_receive(&priv->dev, ch, value);
            }
        }
    }

  return OK;
}

/****************************************************************************
 * Name: ads131m02_bind
 *
 * Description:
 *   Take the callbacks of the upper half.
 *
 * Input Parameters:
 *   dev      - The ADC device
 *   callback - The callbacks
 *
 * Returned Value:
 *   OK
 *
 ****************************************************************************/

static int ads131m02_bind(FAR struct adc_dev_s *dev,
                          FAR const struct adc_callback_s *callback)
{
  FAR struct ads131m02_dev_s *priv = dev->ad_priv;

  priv->cb = callback;
  return OK;
}

/****************************************************************************
 * Name: ads131m02_reset
 *
 * Description:
 *   Nothing to do: ads131m02_setup() resets the converter.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void ads131m02_reset(FAR struct adc_dev_s *dev)
{
}

/****************************************************************************
 * Name: ads131m02_setup
 *
 * Description:
 *   Find the converter and start it.  Called when the device is first
 *   opened.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_setup(FAR struct adc_dev_s *dev)
{
  FAR struct ads131m02_dev_s *priv = dev->ad_priv;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret == OK)
    {
      ret = ads131m02_start(priv);
      nxmutex_unlock(&priv->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: ads131m02_shutdown
 *
 * Description:
 *   Put the converter in standby.  Called when the device is closed.
 *
 * Input Parameters:
 *   dev - The ADC device
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void ads131m02_shutdown(FAR struct adc_dev_s *dev)
{
  FAR struct ads131m02_dev_s *priv = dev->ad_priv;
  const uint16_t tx = ADS131M02_STANDBY;

  nxmutex_lock(&priv->lock);
  ads131m02_command(priv, &tx, 1);
  priv->ready = false;
  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: ads131m02_rxint
 *
 * Description:
 *   Not used: the converter is read on ANIOC_TRIGGER.
 *
 * Input Parameters:
 *   dev    - The ADC device
 *   enable - true to enable
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void ads131m02_rxint(FAR struct adc_dev_s *dev, bool enable)
{
}

/****************************************************************************
 * Name: ads131m02_ioctl
 *
 * Description:
 *   Handle the commands of the converter.
 *
 * Input Parameters:
 *   dev - The ADC device
 *   cmd - ANIOC_TRIGGER, ANIOC_GET_NCHANNELS or ANIOC_ADS131M02_*
 *   arg - Depends on the command
 *
 * Returned Value:
 *   OK or the number of channels; a negated errno value on failure.
 *
 ****************************************************************************/

static int ads131m02_ioctl(FAR struct adc_dev_s *dev, int cmd,
                           unsigned long arg)
{
  FAR struct ads131m02_dev_s *priv = dev->ad_priv;
  unsigned int value = arg & 0xff;
  unsigned long ch = arg >> 8;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case ANIOC_TRIGGER:
        ret = ads131m02_read(priv);
        break;

      case ANIOC_GET_NCHANNELS:
        ret = ADS131M02_NCHANNELS;
        break;

      case ANIOC_ADS131M02_GAIN:
        ret = ads131m02_log2(value, 7);
        if (ch >= ADS131M02_NCHANNELS || ret < 0)
          {
            ret = -EINVAL;
            break;
          }

        priv->gain[ch] = ret;
        ret = ads131m02_configure(priv);
        break;

      case ANIOC_ADS131M02_INPUT:
        if (ch >= ADS131M02_NCHANNELS || value > ADS131M02_INPUT_NEGATIVE)
          {
            ret = -EINVAL;
            break;
          }

        priv->input[ch] = value;
        ret = ads131m02_configure(priv);
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ads131m02_initialize
 *
 * Description:
 *   Get the lower half of a TI ADS131M02, to be registered with
 *   adc_register().  See the header file.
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
                     FAR const struct ads131m02_config_s *config)
{
  FAR struct ads131m02_dev_s *priv;
  int gain;
  int ch;

  if (config->osr % 128 != 0 || ads131m02_log2(config->osr / 128, 7) < 0)
    {
      return NULL;
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  for (ch = 0; ch < ADS131M02_NCHANNELS; ch++)
    {
      gain = ads131m02_log2(config->gain[ch], 7);
      if (gain < 0)
        {
          kmm_free(priv);
          return NULL;
        }

      priv->gain[ch] = gain;
    }

  priv->dev.ad_ops  = &g_ads131m02_ops;
  priv->dev.ad_priv = priv;
  priv->config      = config;
  priv->spi         = spi;
  nxmutex_init(&priv->lock);
  return &priv->dev;
}

#endif /* CONFIG_ADC_ADS131M02 */
