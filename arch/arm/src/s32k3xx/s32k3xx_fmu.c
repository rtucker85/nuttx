/****************************************************************************
 * arch/arm/src/s32k3xx/s32k3xx_fmu.c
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

/* Reference manual: chapter 21, Embedded Flash Memory, and chapter 22, Flash
 * Memory Controller
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "hardware/s32k3xx_pflash.h"
#include "hardware/s32k3xx_xrdc.h"
#include "s32k3xx_fmu.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define CODE_START          0x00400000
#define CODE_END            0x00800000
#define CODE_BLOCK_SIZE     0x00100000
#define DATA_START          0x10000000
#define DATA_END            0x10020000
#define DATA_BLOCK          4

/* The first 768 KB of a code flash block are locked in units of 64 KB, and
 * the rest in sectors, as is all of the data flash.
 */

#define SUPER_SECTOR_SIZE   0x00010000
#define SUPER_SECTORS_END   0x000c0000

#define SPELOCK(block)      (S32K3XX_PFLASH_PFCBLK0_SPELOCK + ((block) << 2))
#define SSPELOCK(block)     (S32K3XX_PFLASH_PFCBLK0_SSPELOCK + ((block) << 2))

#define WORDS               (S32K3XX_FMU_PROGRAM_SIZE / 4)

/* The data sheet allows 30 ms for a sector and 0.2 ms for 256 bits */

#define TIMEOUT_US          100000

/* The flash controller keeps up to four lines for each bus master */

#define LINE_SIZE           32
#define NLINES              8

/****************************************************************************
 * Private Data
 ****************************************************************************/

static mutex_t g_lock = NXMUTEX_INITIALIZER;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_fmu_wait
 *
 * Description:
 *   Wait until bits of a register have a value.
 *
 * Input Parameters:
 *   address - The register
 *   mask    - The bits
 *   value   - The value to wait for
 *
 * Returned Value:
 *   OK or -ETIMEDOUT.
 *
 ****************************************************************************/

static int s32k3xx_fmu_wait(uint32_t address, uint32_t mask, uint32_t value)
{
  int us;

  for (us = 0; us < TIMEOUT_US; us += 5)
    {
      if ((getreg32(address) & mask) == value)
        {
          return OK;
        }

      up_udelay(5);
    }

  return -ETIMEDOUT;
}

/****************************************************************************
 * Name: s32k3xx_fmu_protect
 *
 * Description:
 *   Lock or unlock the sector or super sector of an address.
 *
 * Input Parameters:
 *   address - The address
 *   lock    - true to lock
 *
 * Returned Value:
 *   OK, or -EFAULT if there is no flash at the address.
 *
 ****************************************************************************/

static int s32k3xx_fmu_protect(uint32_t address, bool lock)
{
  uint32_t offset;
  uint32_t reg;
  uint32_t bit;
  int block;

  if (address >= CODE_START && address < CODE_END)
    {
      block  = (address - CODE_START) / CODE_BLOCK_SIZE;
      offset = (address - CODE_START) % CODE_BLOCK_SIZE;
      if (offset < SUPER_SECTORS_END)
        {
          reg = SSPELOCK(block);
          bit = 1u << (offset / SUPER_SECTOR_SIZE);
        }
      else
        {
          reg = SPELOCK(block);
          bit = 1u << ((offset - SUPER_SECTORS_END) /
                       S32K3XX_FMU_SECTOR_SIZE);
        }
    }
  else if (address >= DATA_START && address < DATA_END)
    {
      reg = SPELOCK(DATA_BLOCK);
      bit = 1u << ((address - DATA_START) / S32K3XX_FMU_SECTOR_SIZE);
    }
  else
    {
      return -EFAULT;
    }

  modifyreg32(reg, lock ? 0 : bit, lock ? bit : 0);
  return OK;
}

/****************************************************************************
 * Name: s32k3xx_fmu_forget
 *
 * Description:
 *   Make sure that the next reads see the flash, not a copy from before.
 *
 * Input Parameters:
 *   address - Start of what has changed
 *   size    - Its size
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void s32k3xx_fmu_forget(uint32_t address, size_t size)
{
  uint32_t other;
  int i;

  up_invalidate_dcache(address, address + size);

  /* The line buffers of the flash controller can't be cleared, but reading
   * other lines pushes the old ones out.  Take them from the other half of
   * the sector, which is as readable as this one.
   */

  other = (address ^ (S32K3XX_FMU_SECTOR_SIZE / 2)) &
          ~(S32K3XX_FMU_SECTOR_SIZE / 2 - 1);

  up_invalidate_dcache(other, other + NLINES * LINE_SIZE);
  for (i = 0; i < NLINES; i++)
    {
      getreg32(other + i * LINE_SIZE);
    }
}

/****************************************************************************
 * Name: s32k3xx_fmu_run
 *
 * Description:
 *   Carry out a program or erase operation.  The caller has the lock.
 *
 * Input Parameters:
 *   operation - FMU_MCR_PGM_MASK or FMU_MCR_ERS_MASK
 *   address   - The address
 *   data      - What to program, or NULL
 *   size      - Its size; for erasing, the size of a sector
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

static int s32k3xx_fmu_run(uint32_t operation, uint32_t address,
                           const uint8_t *data, size_t size)
{
  uint32_t status;
  uint32_t word;
  size_t first;
  size_t n;
  int ret;
  int i;

  /* An operation can't start with these set from an earlier one */

  putreg32(FMU_MCRS_PES_MASK | FMU_MCRS_PEP_MASK, S32K3XX_FMU_MCRS);

  ret = s32k3xx_fmu_protect(address, false);
  if (ret < 0)
    {
      return ret;
    }

  /* This also latches the locks.  It is ignored while another bus master has
   * the flash; the flash shows who does.
   */

  for (i = 0; ; i++)
    {
      putreg32(address & ~(S32K3XX_FMU_PROGRAM_SIZE - 1),
               S32K3XX_PFLASH_PFCPGM_PEADR_L);
      if (FMU_MCR_PEID(getreg32(S32K3XX_FMU_MCR)) ==
          getreg8(S32K3XX_XRDC_HWCFG1))
        {
          break;
        }

      if (i >= TIMEOUT_US)
        {
          s32k3xx_fmu_protect(address, true);
          return -EBUSY;
        }

      up_udelay(1);
    }

  /* Words that aren't written are not programmed.  An erase needs one write
   * and ignores its value.
   */

  if (data == NULL)
    {
      putreg32(0xffffffff, S32K3XX_FMU_PD(0));
    }
  else
    {
      first = (address % S32K3XX_FMU_PROGRAM_SIZE) / 4;
      for (n = 0; n < size / 4; n++)
        {
          memcpy(&word, data + n * 4, 4);
          putreg32(word, S32K3XX_FMU_PD(first + n));
        }
    }

  modifyreg32(S32K3XX_FMU_MCR, 0, operation);
  modifyreg32(S32K3XX_FMU_MCR, 0, FMU_MCR_EHV_MASK);

  ret = s32k3xx_fmu_wait(S32K3XX_FMU_MCRS, FMU_MCRS_DONE_MASK,
                         FMU_MCRS_DONE_MASK);
  status = getreg32(S32K3XX_FMU_MCRS);

  /* If it isn't done, this aborts it */

  modifyreg32(S32K3XX_FMU_MCR, FMU_MCR_EHV_MASK, 0);
  if (ret < 0)
    {
      s32k3xx_fmu_wait(S32K3XX_FMU_MCRS, FMU_MCRS_DONE_MASK,
                       FMU_MCRS_DONE_MASK);
    }

  modifyreg32(S32K3XX_FMU_MCR, operation, 0);
  s32k3xx_fmu_protect(address, true);

  if (ret == OK && (status & FMU_MCRS_PEP_MASK) != 0)
    {
      ret = -EROFS;
    }
  else if (ret == OK && ((status & FMU_MCRS_PES_MASK) != 0 ||
                         (status & FMU_MCRS_PEG_MASK) == 0))
    {
      ret = -EIO;
    }

  /* After a failure the flash may not even be readable */

  if (ret == OK)
    {
      s32k3xx_fmu_forget(address, size);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: s32k3xx_fmu_erase
 *
 * Description:
 *   Erase a sector of the code or data flash.  See the header file.
 *
 * Input Parameters:
 *   address - An address in the sector
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int s32k3xx_fmu_erase(uint32_t address)
{
  int ret;

  address &= ~(S32K3XX_FMU_SECTOR_SIZE - 1);

  nxmutex_lock(&g_lock);
  ret = s32k3xx_fmu_run(FMU_MCR_ERS_MASK, address, NULL,
                        S32K3XX_FMU_SECTOR_SIZE);
  nxmutex_unlock(&g_lock);
  return ret;
}

/****************************************************************************
 * Name: s32k3xx_fmu_program
 *
 * Description:
 *   Program erased flash.  See the header file.
 *
 * Input Parameters:
 *   address - Where to
 *   data    - What to write
 *   size    - Number of bytes
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure.
 *
 ****************************************************************************/

int s32k3xx_fmu_program(uint32_t address, const void *data, size_t size)
{
  int ret;

  if (size == 0 || size % 4 != 0 || address % 4 != 0 ||
      address % S32K3XX_FMU_PROGRAM_SIZE + size > S32K3XX_FMU_PROGRAM_SIZE)
    {
      return -EINVAL;
    }

  nxmutex_lock(&g_lock);
  ret = s32k3xx_fmu_run(FMU_MCR_PGM_MASK, address, data, size);
  nxmutex_unlock(&g_lock);
  return ret;
}
