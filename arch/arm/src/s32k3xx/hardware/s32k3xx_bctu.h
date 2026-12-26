/****************************************************************************
 * arch/arm/src/s32k3xx/hardware/s32k3xx_bctu.h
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

#ifndef __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_BCTU_H
#define __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_BCTU_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <hardware/s32k3xx_memorymap.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* BCTU Register Offsets ****************************************************/

#define S32K3XX_BCTU_MCR_OFFSET          (0x0000)              /* Module Configuration */
#define S32K3XX_BCTU_MSR_OFFSET          (0x0008)              /* Module Status */
#define S32K3XX_BCTU_TRGCFG_OFFSET(n)    (0x0018 + ((n) << 2)) /* Trigger Configuration n */
#define S32K3XX_BCTU_WRPROT_OFFSET       (0x0228)              /* Write Protection */
#define S32K3XX_BCTU_SFTRGR_OFFSET(n)    (0x022c + ((n) << 2)) /* Software Trigger n+1 */
#define S32K3XX_BCTU_ADCDR_OFFSET(n)     (0x023c + ((n) << 2)) /* ADCn Result Data */
#define S32K3XX_BCTU_LISTSTAR_OFFSET     (0x024c)              /* List Size Status */
#define S32K3XX_BCTU_LISTCHR_OFFSET(n)   (0x0250 + ((n) << 2)) /* List Channel Address n */
#define S32K3XX_BCTU_FIFODR_OFFSET(n)    (0x0450 + ((n) << 2)) /* FIFO n+1 Result Data */
#define S32K3XX_BCTU_FIFOCR_OFFSET       (0x0460)              /* FIFO Control */
#define S32K3XX_BCTU_FIFOWM_OFFSET       (0x0464)              /* FIFO Watermark */
#define S32K3XX_BCTU_FIFOERR_OFFSET      (0x0468)              /* FIFO Error/Status */
#define S32K3XX_BCTU_FIFOSR_OFFSET       (0x046c)              /* FIFO Status */
#define S32K3XX_BCTU_FIFOCNTR_OFFSET     (0x0470)              /* FIFO Counter */

#define S32K3XX_BCTU_NTRIGGERS           72

/* BCTU Register Addresses **************************************************/

#define S32K3XX_BCTU_MCR          (S32K3XX_BCTU_BASE + S32K3XX_BCTU_MCR_OFFSET)
#define S32K3XX_BCTU_MSR          (S32K3XX_BCTU_BASE + S32K3XX_BCTU_MSR_OFFSET)
#define S32K3XX_BCTU_TRGCFG(n)    (S32K3XX_BCTU_BASE + S32K3XX_BCTU_TRGCFG_OFFSET(n))
#define S32K3XX_BCTU_WRPROT       (S32K3XX_BCTU_BASE + S32K3XX_BCTU_WRPROT_OFFSET)
#define S32K3XX_BCTU_SFTRGR(n)    (S32K3XX_BCTU_BASE + S32K3XX_BCTU_SFTRGR_OFFSET(n))
#define S32K3XX_BCTU_ADCDR(n)     (S32K3XX_BCTU_BASE + S32K3XX_BCTU_ADCDR_OFFSET(n))
#define S32K3XX_BCTU_LISTSTAR     (S32K3XX_BCTU_BASE + S32K3XX_BCTU_LISTSTAR_OFFSET)
#define S32K3XX_BCTU_LISTCHR(n)   (S32K3XX_BCTU_BASE + S32K3XX_BCTU_LISTCHR_OFFSET(n))
#define S32K3XX_BCTU_FIFODR(n)    (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFODR_OFFSET(n))
#define S32K3XX_BCTU_FIFOCR       (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFOCR_OFFSET)
#define S32K3XX_BCTU_FIFOWM       (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFOWM_OFFSET)
#define S32K3XX_BCTU_FIFOERR      (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFOERR_OFFSET)
#define S32K3XX_BCTU_FIFOSR       (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFOSR_OFFSET)
#define S32K3XX_BCTU_FIFOCNTR     (S32K3XX_BCTU_BASE + S32K3XX_BCTU_FIFOCNTR_OFFSET)

/* BCTU Register Bitfield Definitions ***************************************/

/* Module Configuration (MCR) */

#define BCTU_MCR_IEN(n)             (1 << (n))        /* Bits 0-2: Interrupt for ADCn result */
#define BCTU_MCR_LIST_IEN           (1 << 5)          /* Bit 5: Interrupt at end of a list */
#define BCTU_MCR_TRGEN              (1 << 7)          /* Bit 7: Interrupt on a trigger */
#define BCTU_MCR_DMA(n)             (1 << (16 + (n))) /* Bits 16-18: DMA for ADCn result */
#define BCTU_MCR_GTRGEN             (1 << 26)         /* Bit 26: Global Trigger Enable */
#define BCTU_MCR_FRZ                (1 << 29)         /* Bit 29: Ignore hardware triggers */
#define BCTU_MCR_MDIS               (1 << 30)         /* Bit 30: Module Disable */
#define BCTU_MCR_SWRESET            (1 << 31)         /* Bit 31: Software Reset */

/* Module Status (MSR) */

#define BCTU_MSR_NDATA(n)           (1 << (n))        /* Bits 0-2: New ADCn result */
#define BCTU_MSR_DATAOVR(n)         (1 << (4 + (n)))  /* Bits 4-6: ADCn result overwritten */
#define BCTU_MSR_TRGF               (1 << 15)         /* Bit 15: An ADC was triggered */
#define BCTU_MSR_NDATA_CLR(n)       (1 << (16 + (n))) /* Bits 16-18: Clear NDATAn */
#define BCTU_MSR_DATAOVR_CLR(n)     (1 << (20 + (n))) /* Bits 20-22: Clear DATAOVRn */
#define BCTU_MSR_TRGF_CLR           (1 << 31)         /* Bit 31: Clear TRGF */

/* Trigger Configuration (TRGCFG) */

#define BCTU_TRGCFG_CHANNEL_SHIFT   (0) /* Bits 0-6: ADC channel, or list address */
#define BCTU_TRGCFG_CHANNEL_MASK    (0x7f << BCTU_TRGCFG_CHANNEL_SHIFT)
#define BCTU_TRGCFG_CHANNEL(n)      (((n) << BCTU_TRGCFG_CHANNEL_SHIFT) & \
                                     BCTU_TRGCFG_CHANNEL_MASK)
#define BCTU_TRGCFG_ADC(n)          (1 << (8 + (n))) /* Bits 8-10: Convert on ADCn */
#define BCTU_TRGCFG_LIST            (1 << 13)        /* Bit 13: Convert a list */
#define BCTU_TRGCFG_FLAG            (1 << 14)        /* Bit 14: Conversion in progress */
#define BCTU_TRGCFG_TRIGEN          (1 << 15)        /* Bit 15: Hardware Trigger Enable */
#define BCTU_TRGCFG_DEST_SHIFT      (28)             /* Bits 28-30: Data Destination */
#define BCTU_TRGCFG_DEST_MASK       (0x07 << BCTU_TRGCFG_DEST_SHIFT)
#  define BCTU_TRGCFG_DEST_ADCDR    (0 << BCTU_TRGCFG_DEST_SHIFT)
#  define BCTU_TRGCFG_DEST_FIFO1    (1 << BCTU_TRGCFG_DEST_SHIFT)
#  define BCTU_TRGCFG_DEST_FIFO2    (2 << BCTU_TRGCFG_DEST_SHIFT)
#define BCTU_TRGCFG_LOOP            (1 << 31)        /* Bit 31: Repeat */

/* Write Protection (WRPROT) */

#define BCTU_WRPROT_ENABLE          (0x0) /* Software triggers are protected */
#define BCTU_WRPROT_ONCE            (0x9) /* Allow one write */
#define BCTU_WRPROT_DISABLE         (0xa) /* Allow all writes */

#endif /* __ARCH_ARM_SRC_S32K3XX_HARDWARE_S32K3XX_BCTU_H */
