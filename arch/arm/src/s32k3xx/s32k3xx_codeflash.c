/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_codeflash.c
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

#include <nuttx/fs/ioctl.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/nuttx.h>

#include "s32k3xx_fmu.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CODE_START  0x00400000
#define CODE_END    0x00800000

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct s32k3xx_codeflash_s
{
  struct mtd_dev_s mtd;
  uint32_t address;
  size_t size;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_codeflash_inside
 *
 * Description:
 *   Check that a range of blocks is in the device.
 *
 * Input Parameters:
 *   priv      - The device
 *   start     - The first block
 *   n         - Number of blocks
 *   blocksize - The size of a block
 *
 * Returned Value:
 *   true if it is.
 *
 ****************************************************************************/

static bool s32k3xx_codeflash_inside(struct s32k3xx_codeflash_s *priv,
                                     off_t start, size_t n,
                                     size_t blocksize)
{
  size_t total = priv->size / blocksize;

  return start >= 0 && (size_t)start <= total && n <= total - start;
}

/****************************************************************************
 * Name: s32k3xx_codeflash_erase
 *
 * Description:
 *   Erase sectors.
 *
 * Input Parameters:
 *   dev        - The device
 *   startblock - The first sector
 *   nblocks    - Number of sectors
 *
 * Returned Value:
 *   The number of sectors; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_codeflash_erase(struct mtd_dev_s *dev, off_t startblock,
                                   size_t nblocks)
{
  struct s32k3xx_codeflash_s *priv =
    container_of(dev, struct s32k3xx_codeflash_s, mtd);
  size_t i;
  int ret;

  if (!s32k3xx_codeflash_inside(priv, startblock, nblocks,
                                S32K3XX_FMU_SECTOR_SIZE))
    {
      return -EINVAL;
    }

  for (i = 0; i < nblocks; i++)
    {
      ret = s32k3xx_fmu_erase(priv->address +
                              (startblock + i) * S32K3XX_FMU_SECTOR_SIZE);
      if (ret < 0)
        {
          return ret;
        }
    }

  return nblocks;
}

/****************************************************************************
 * Name: s32k3xx_codeflash_bread
 *
 * Description:
 *   Read blocks.
 *
 * Input Parameters:
 *   dev        - The device
 *   startblock - The first block
 *   nblocks    - Number of blocks
 *   buffer     - Where to
 *
 * Returned Value:
 *   The number of blocks; a negated errno value on failure.
 *
 ****************************************************************************/

static ssize_t s32k3xx_codeflash_bread(struct mtd_dev_s *dev,
                                       off_t startblock, size_t nblocks,
                                       uint8_t *buffer)
{
  struct s32k3xx_codeflash_s *priv =
    container_of(dev, struct s32k3xx_codeflash_s, mtd);

  if (!s32k3xx_codeflash_inside(priv, startblock, nblocks,
                                S32K3XX_FMU_PROGRAM_SIZE))
    {
      return -EINVAL;
    }

  memcpy(buffer, (const void *)(uintptr_t)
         (priv->address + startblock * S32K3XX_FMU_PROGRAM_SIZE),
         nblocks * S32K3XX_FMU_PROGRAM_SIZE);
  return nblocks;
}

/****************************************************************************
 * Name: s32k3xx_codeflash_bwrite
 *
 * Description:
 *   Program blocks, which must be erased.
 *
 * Input Parameters:
 *   dev        - The device
 *   startblock - The first block
 *   nblocks    - Number of blocks
 *   buffer     - What to write
 *
 * Returned Value:
 *   The number of blocks; a negated errno value on failure.
 *
 ****************************************************************************/

static ssize_t s32k3xx_codeflash_bwrite(struct mtd_dev_s *dev,
                                        off_t startblock, size_t nblocks,
                                        const uint8_t *buffer)
{
  struct s32k3xx_codeflash_s *priv =
    container_of(dev, struct s32k3xx_codeflash_s, mtd);
  size_t i;
  int ret;

  if (!s32k3xx_codeflash_inside(priv, startblock, nblocks,
                                S32K3XX_FMU_PROGRAM_SIZE))
    {
      return -EINVAL;
    }

  for (i = 0; i < nblocks; i++)
    {
      ret = s32k3xx_fmu_program(priv->address +
                                (startblock + i) * S32K3XX_FMU_PROGRAM_SIZE,
                                buffer + i * S32K3XX_FMU_PROGRAM_SIZE,
                                S32K3XX_FMU_PROGRAM_SIZE);
      if (ret < 0)
        {
          return ret;
        }
    }

  return nblocks;
}

/****************************************************************************
 * Name: s32k3xx_codeflash_read
 *
 * Description:
 *   Read bytes.
 *
 * Input Parameters:
 *   dev    - The device
 *   offset - The first byte
 *   nbytes - Number of bytes
 *   buffer - Where to
 *
 * Returned Value:
 *   The number of bytes; a negated errno value on failure.
 *
 ****************************************************************************/

static ssize_t s32k3xx_codeflash_read(struct mtd_dev_s *dev, off_t offset,
                                      size_t nbytes, uint8_t *buffer)
{
  struct s32k3xx_codeflash_s *priv =
    container_of(dev, struct s32k3xx_codeflash_s, mtd);

  if (!s32k3xx_codeflash_inside(priv, offset, nbytes, 1))
    {
      return -EINVAL;
    }

  memcpy(buffer, (const void *)(uintptr_t)(priv->address + offset), nbytes);
  return nbytes;
}

/****************************************************************************
 * Name: s32k3xx_codeflash_ioctl
 *
 * Description:
 *   Handle the commands of the device.
 *
 * Input Parameters:
 *   dev - The device
 *   cmd - The command
 *   arg - Its argument
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_codeflash_ioctl(struct mtd_dev_s *dev, int cmd,
                                   unsigned long arg)
{
  struct s32k3xx_codeflash_s *priv =
    container_of(dev, struct s32k3xx_codeflash_s, mtd);
  struct mtd_geometry_s *geo = (struct mtd_geometry_s *)arg;
  int ret;

  switch (cmd)
    {
      case MTDIOC_GEOMETRY:
        if (geo == NULL)
          {
            return -EINVAL;
          }

        memset(geo, 0, sizeof(*geo));
        geo->blocksize    = S32K3XX_FMU_PROGRAM_SIZE;
        geo->erasesize    = S32K3XX_FMU_SECTOR_SIZE;
        geo->neraseblocks = priv->size / S32K3XX_FMU_SECTOR_SIZE;
        return OK;

      case MTDIOC_ERASESTATE:
        if (arg == 0)
          {
            return -EINVAL;
          }

        *(uint8_t *)arg = 0xff;
        return OK;

      case MTDIOC_BULKERASE:
        ret = s32k3xx_codeflash_erase(dev, 0,
                                      priv->size / S32K3XX_FMU_SECTOR_SIZE);
        return ret < 0 ? ret : OK;

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_codeflash_initialize
 *
 * Description:
 *   Make a part of the code flash an MTD device.  See the header file.
 *
 * Input Parameters:
 *   address - Start of the part
 *   size    - Size of the part
 *
 * Returned Value:
 *   The device, or NULL if the part is not possible or there is no memory.
 *
 ****************************************************************************/

struct mtd_dev_s *s32k3xx_codeflash_initialize(uint32_t address, size_t size)
{
  struct s32k3xx_codeflash_s *priv;

  if (address % S32K3XX_FMU_SECTOR_SIZE != 0 || size == 0 ||
      size % S32K3XX_FMU_SECTOR_SIZE != 0 || address < CODE_START ||
      address >= CODE_END || size > CODE_END - address)
    {
      return NULL;
    }

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->mtd.erase  = s32k3xx_codeflash_erase;
  priv->mtd.bread  = s32k3xx_codeflash_bread;
  priv->mtd.bwrite = s32k3xx_codeflash_bwrite;
  priv->mtd.read   = s32k3xx_codeflash_read;
  priv->mtd.ioctl  = s32k3xx_codeflash_ioctl;
  priv->mtd.name   = "codeflash";
  priv->address    = address;
  priv->size       = size;
  return &priv->mtd;
}
