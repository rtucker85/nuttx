/****************************************************************************
 * arch/arm/src/s32k3xx/hardware/s32k3xx_fccu.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_FCCU_H
#define __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_FCCU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <hardware/s32k3xx_memorymap.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* FCCU Register Offsets ****************************************************/

#define S32K3XX_FCCU_CTRL_OFFSET            (0x0000) /* Control */
#define S32K3XX_FCCU_CTRLK_OFFSET           (0x0004) /* Control Key */
#define S32K3XX_FCCU_CFG_OFFSET             (0x0008) /* Configuration */
#define S32K3XX_FCCU_NCF_CFG0_OFFSET        (0x001c) /* Non-critical Fault Configuration */
#define S32K3XX_FCCU_NCFS_CFG0_OFFSET       (0x004c) /* Non-critical Fault-State Configuration */
#define S32K3XX_FCCU_NCF_S0_OFFSET          (0x0080) /* Non-critical Fault Status */
#define S32K3XX_FCCU_NCFK_OFFSET            (0x0090) /* Non-critical Fault Key */
#define S32K3XX_FCCU_NCF_E0_OFFSET          (0x0094) /* Non-critical Fault Enable */
#define S32K3XX_FCCU_NCF_TOE0_OFFSET        (0x00a4) /* Alarm-State Timeout Enable */
#define S32K3XX_FCCU_NCF_TO_OFFSET          (0x00b4) /* Alarm-State Timeout Interval */
#define S32K3XX_FCCU_CFG_TO_OFFSET          (0x00b8) /* Configuration-State Timeout Interval */
#define S32K3XX_FCCU_STAT_OFFSET            (0x00c0) /* Status */
#define S32K3XX_FCCU_NCFF_OFFSET            (0x00dc) /* Non-critical Fault Fake */
#define S32K3XX_FCCU_IRQ_STAT_OFFSET        (0x00e0) /* IRQ Status */
#define S32K3XX_FCCU_IRQ_EN_OFFSET          (0x00e4) /* IRQ Enable */
#define S32K3XX_FCCU_TRANS_LOCK_OFFSET      (0x00f0) /* Transient Configuration Lock */
#define S32K3XX_FCCU_PERMNT_LOCK_OFFSET     (0x00f4) /* Permanent Configuration Lock */
#define S32K3XX_FCCU_IRQ_ALARM_EN0_OFFSET   (0x00fc) /* Alarm-State Interrupt Request Enable */
#define S32K3XX_FCCU_NMI_EN0_OFFSET         (0x010c) /* Fault-State NMI Enable */
#define S32K3XX_FCCU_EOUT_SIG_EN0_OFFSET    (0x011c) /* Fault-State EOUT Signaling Enable */

/* FCCU Register Addresses **************************************************/

#define S32K3XX_FCCU_CTRL            (S32K3XX_FCCU_BASE + S32K3XX_FCCU_CTRL_OFFSET)
#define S32K3XX_FCCU_CTRLK           (S32K3XX_FCCU_BASE + S32K3XX_FCCU_CTRLK_OFFSET)
#define S32K3XX_FCCU_CFG             (S32K3XX_FCCU_BASE + S32K3XX_FCCU_CFG_OFFSET)
#define S32K3XX_FCCU_NCF_CFG0        (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCF_CFG0_OFFSET)
#define S32K3XX_FCCU_NCFS_CFG0       (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCFS_CFG0_OFFSET)
#define S32K3XX_FCCU_NCF_S0          (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCF_S0_OFFSET)
#define S32K3XX_FCCU_NCFK            (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCFK_OFFSET)
#define S32K3XX_FCCU_NCF_E0          (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCF_E0_OFFSET)
#define S32K3XX_FCCU_NCF_TOE0        (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCF_TOE0_OFFSET)
#define S32K3XX_FCCU_NCF_TO          (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCF_TO_OFFSET)
#define S32K3XX_FCCU_CFG_TO          (S32K3XX_FCCU_BASE + S32K3XX_FCCU_CFG_TO_OFFSET)
#define S32K3XX_FCCU_STAT            (S32K3XX_FCCU_BASE + S32K3XX_FCCU_STAT_OFFSET)
#define S32K3XX_FCCU_NCFF            (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NCFF_OFFSET)
#define S32K3XX_FCCU_IRQ_STAT        (S32K3XX_FCCU_BASE + S32K3XX_FCCU_IRQ_STAT_OFFSET)
#define S32K3XX_FCCU_IRQ_EN          (S32K3XX_FCCU_BASE + S32K3XX_FCCU_IRQ_EN_OFFSET)
#define S32K3XX_FCCU_TRANS_LOCK      (S32K3XX_FCCU_BASE + S32K3XX_FCCU_TRANS_LOCK_OFFSET)
#define S32K3XX_FCCU_PERMNT_LOCK     (S32K3XX_FCCU_BASE + S32K3XX_FCCU_PERMNT_LOCK_OFFSET)
#define S32K3XX_FCCU_IRQ_ALARM_EN0   (S32K3XX_FCCU_BASE + S32K3XX_FCCU_IRQ_ALARM_EN0_OFFSET)
#define S32K3XX_FCCU_NMI_EN0         (S32K3XX_FCCU_BASE + S32K3XX_FCCU_NMI_EN0_OFFSET)
#define S32K3XX_FCCU_EOUT_SIG_EN0    (S32K3XX_FCCU_BASE + S32K3XX_FCCU_EOUT_SIG_EN0_OFFSET)

/* FCCU Register Bitfield Definitions ***************************************/

/* Control (CTRL) */

#define FCCU_CTRL_OPR_SHIFT          (0)       /* Bits 0-4: Operation Run (OPR) */
#define FCCU_CTRL_OPR_MASK           (0x1f << FCCU_CTRL_OPR_SHIFT)
#  define FCCU_CTRL_OPR_CONFIG       (1 << FCCU_CTRL_OPR_SHIFT)  /* OP1: to the CONFIG state */
#  define FCCU_CTRL_OPR_NORMAL       (2 << FCCU_CTRL_OPR_SHIFT)  /* OP2: to the NORMAL state */
#  define FCCU_CTRL_OPR_IDLE         (15 << FCCU_CTRL_OPR_SHIFT) /* OP15: OPS to idle */
#define FCCU_CTRL_OPS_SHIFT          (6)       /* Bits 6-7: Operation Status (OPS) */
#define FCCU_CTRL_OPS_MASK           (3 << FCCU_CTRL_OPS_SHIFT)
#  define FCCU_CTRL_OPS_IDLE         (0 << FCCU_CTRL_OPS_SHIFT)
#  define FCCU_CTRL_OPS_PROGRESS     (1 << FCCU_CTRL_OPS_SHIFT)
#  define FCCU_CTRL_OPS_ABORTED      (2 << FCCU_CTRL_OPS_SHIFT)
#  define FCCU_CTRL_OPS_SUCCESSFUL   (3 << FCCU_CTRL_OPS_SHIFT)
#define FCCU_CTRL_DEBUG              (1 << 9)  /* Bit 9: Debug Mode Enable (DEBUG) */

/* Control Key (CTRLK).  The operation has to be the next register access. */

#define FCCU_CTRLK_OP1               (0x913756af)
#define FCCU_CTRLK_OP2               (0x825a132b)

/* Non-critical fault channels.  All registers of one bit for each channel:
 * NCF_CFG0, NCF_S0, NCF_E0, NCF_TOE0, IRQ_ALARM_EN0, NMI_EN0, EOUT_SIG_EN0
 */

#define FCCU_NCF(n)                  (1 << (n))
#define FCCU_NCF_CORE                (0)       /* Core lockstep and lockup */
#define FCCU_NCF_INTERCONNECT        (1)       /* Bus gaskets and crossbars */
#define FCCU_NCF_ECC                 (2)       /* RAM, TCM, cache and eDMA */
#define FCCU_NCF_FLASH               (3)       /* Flash memory */
#define FCCU_NCF_VOLTAGE             (4)       /* Supplies */
#define FCCU_NCF_TEST                (5)       /* Debug, test and STCU */
#define FCCU_NCF_INTM                (6)       /* Interrupt monitor */
#define FCCU_NCF_SOFTWARE            (7)       /* Software notification */

/* Non-critical Fault-State Configuration (NCFS_CFG0) */

#define FCCU_NCFS_CFG0_SHIFT(n)      ((n) * 2)
#define FCCU_NCFS_CFG0_MASK(n)       (3 << FCCU_NCFS_CFG0_SHIFT(n))
                                               /* A functional reset: */
#define FCCU_NCFS_CFG0_RESET(n)      (1 << FCCU_NCFS_CFG0_SHIFT(n))

/* Non-critical Fault Key (NCFK).  The write of NCF_S0 has to be next. */

#define FCCU_NCFK_KEY                (0xab3498fe)

/* Status (STAT) */

#define FCCU_STAT_STATUS_SHIFT       (0)       /* Bits 0-2: FCCU State (STATUS) */
#define FCCU_STAT_STATUS_MASK        (7 << FCCU_STAT_STATUS_SHIFT)
#  define FCCU_STAT_STATUS_NORMAL    (0 << FCCU_STAT_STATUS_SHIFT)
#  define FCCU_STAT_STATUS_CONFIG    (1 << FCCU_STAT_STATUS_SHIFT)
#  define FCCU_STAT_STATUS_ALARM     (2 << FCCU_STAT_STATUS_SHIFT)
#  define FCCU_STAT_STATUS_FAULT     (3 << FCCU_STAT_STATUS_SHIFT)
#define FCCU_STAT_ESTAT              (1 << 3)  /* Bit 3: Faulty Condition (ESTAT) */

/* Transient Configuration Lock (TRANS_LOCK).  Any other value locks. */

#define FCCU_TRANS_LOCK_UNLOCK       (0xbc)

#endif /* __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_FCCU_H */
