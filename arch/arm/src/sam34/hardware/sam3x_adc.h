/****************************************************************************
 * arch/arm/src/sam34/hardware/sam3x_adc.h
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

#ifndef __ARCH_ARM_SRC_SAM34_HARDWARE_SAM3X_ADC_H
#define __ARCH_ARM_SRC_SAM34_HARDWARE_SAM3X_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "chip.h"
#include "hardware/sam_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SAM3X/A 12-bit, 16 channel ADC (SAM3X/SAM3A datasheet, section 43) */

#define SAM_ADC_NCHANNELS          16
#define SAM_ADC_TEMP_CHANNEL       15    /* Internal temperature sensor */

/* ADC register offsets *****************************************************/

#define SAM_ADC_CR_OFFSET          0x00  /* Control Register */
#define SAM_ADC_MR_OFFSET          0x04  /* Mode Register */
#define SAM_ADC_SEQR1_OFFSET       0x08  /* Channel Sequence Register 1 */
#define SAM_ADC_SEQR2_OFFSET       0x0c  /* Channel Sequence Register 2 */
#define SAM_ADC_CHER_OFFSET        0x10  /* Channel Enable Register */
#define SAM_ADC_CHDR_OFFSET        0x14  /* Channel Disable Register */
#define SAM_ADC_CHSR_OFFSET        0x18  /* Channel Status Register */
#define SAM_ADC_LCDR_OFFSET        0x20  /* Last Converted Data Register */
#define SAM_ADC_IER_OFFSET         0x24  /* Interrupt Enable Register */
#define SAM_ADC_IDR_OFFSET         0x28  /* Interrupt Disable Register */
#define SAM_ADC_IMR_OFFSET         0x2c  /* Interrupt Mask Register */
#define SAM_ADC_ISR_OFFSET         0x30  /* Interrupt Status Register */
#define SAM_ADC_OVER_OFFSET        0x3c  /* Overrun Status Register */
#define SAM_ADC_EMR_OFFSET         0x40  /* Extended Mode Register */
#define SAM_ADC_CWR_OFFSET         0x44  /* Compare Window Register */
#define SAM_ADC_CGR_OFFSET         0x48  /* Channel Gain Register */
#define SAM_ADC_COR_OFFSET         0x4c  /* Channel Offset Register */
#define SAM_ADC_CDR_OFFSET(n)      (0x50 + ((n) << 2)) /* Channel Data */
#define SAM_ADC_ACR_OFFSET         0x94  /* Analog Control Register */
#define SAM_ADC_WPMR_OFFSET        0xe4  /* Write Protect Mode Register */
#define SAM_ADC_WPSR_OFFSET        0xe8  /* Write Protect Status Register */

/* ADC register addresses ***************************************************/

#define SAM_ADC_CR                 (SAM_ADC_BASE + SAM_ADC_CR_OFFSET)
#define SAM_ADC_MR                 (SAM_ADC_BASE + SAM_ADC_MR_OFFSET)
#define SAM_ADC_SEQR1              (SAM_ADC_BASE + SAM_ADC_SEQR1_OFFSET)
#define SAM_ADC_SEQR2              (SAM_ADC_BASE + SAM_ADC_SEQR2_OFFSET)
#define SAM_ADC_CHER               (SAM_ADC_BASE + SAM_ADC_CHER_OFFSET)
#define SAM_ADC_CHDR               (SAM_ADC_BASE + SAM_ADC_CHDR_OFFSET)
#define SAM_ADC_CHSR               (SAM_ADC_BASE + SAM_ADC_CHSR_OFFSET)
#define SAM_ADC_LCDR               (SAM_ADC_BASE + SAM_ADC_LCDR_OFFSET)
#define SAM_ADC_IER                (SAM_ADC_BASE + SAM_ADC_IER_OFFSET)
#define SAM_ADC_IDR                (SAM_ADC_BASE + SAM_ADC_IDR_OFFSET)
#define SAM_ADC_IMR                (SAM_ADC_BASE + SAM_ADC_IMR_OFFSET)
#define SAM_ADC_ISR                (SAM_ADC_BASE + SAM_ADC_ISR_OFFSET)
#define SAM_ADC_OVER               (SAM_ADC_BASE + SAM_ADC_OVER_OFFSET)
#define SAM_ADC_EMR                (SAM_ADC_BASE + SAM_ADC_EMR_OFFSET)
#define SAM_ADC_CWR                (SAM_ADC_BASE + SAM_ADC_CWR_OFFSET)
#define SAM_ADC_CGR                (SAM_ADC_BASE + SAM_ADC_CGR_OFFSET)
#define SAM_ADC_COR                (SAM_ADC_BASE + SAM_ADC_COR_OFFSET)
#define SAM_ADC_CDR(n)             (SAM_ADC_BASE + SAM_ADC_CDR_OFFSET(n))
#define SAM_ADC_ACR                (SAM_ADC_BASE + SAM_ADC_ACR_OFFSET)
#define SAM_ADC_WPMR               (SAM_ADC_BASE + SAM_ADC_WPMR_OFFSET)
#define SAM_ADC_WPSR               (SAM_ADC_BASE + SAM_ADC_WPSR_OFFSET)

/* ADC register bit definitions *********************************************/

/* Control Register */

#define ADC_CR_SWRST               (1 << 0)  /* Bit 0:  Software Reset */
#define ADC_CR_START               (1 << 1)  /* Bit 1:  Start Conversion */

/* Mode Register */

#define ADC_MR_TRGEN               (1 << 0)  /* Bit 0:  Trigger Enable */
#define ADC_MR_TRGSEL_SHIFT        (1)       /* Bits 1-3: Trigger Selection */
#define ADC_MR_TRGSEL_MASK         (7 << ADC_MR_TRGSEL_SHIFT)
#define ADC_MR_LOWRES              (1 << 4)  /* Bit 4:  10-bit resolution */
#define ADC_MR_SLEEP               (1 << 5)  /* Bit 5:  Sleep Mode */
#define ADC_MR_FWUP                (1 << 6)  /* Bit 6:  Fast Wake Up */
#define ADC_MR_FREERUN             (1 << 7)  /* Bit 7:  Free Run Mode */
#define ADC_MR_PRESCAL_SHIFT       (8)       /* Bits 8-15: Prescaler */
#define ADC_MR_PRESCAL_MASK        (0xff << ADC_MR_PRESCAL_SHIFT)
#  define ADC_MR_PRESCAL(n)        ((uint32_t)(n) << ADC_MR_PRESCAL_SHIFT)
#define ADC_MR_STARTUP_SHIFT       (16)      /* Bits 16-19: Start Up Time */
#define ADC_MR_STARTUP_MASK        (15 << ADC_MR_STARTUP_SHIFT)
#  define ADC_MR_STARTUP_SUT512    (8 << ADC_MR_STARTUP_SHIFT)
#define ADC_MR_SETTLING_SHIFT      (20)      /* Bits 20-21: Analog Settling */
#define ADC_MR_SETTLING_MASK       (3 << ADC_MR_SETTLING_SHIFT)
#  define ADC_MR_SETTLING_AST17    (3 << ADC_MR_SETTLING_SHIFT)
#define ADC_MR_ANACH               (1 << 23) /* Bit 23: Analog Change */
#define ADC_MR_TRACKTIM_SHIFT      (24)      /* Bits 24-27: Tracking Time */
#define ADC_MR_TRACKTIM_MASK       (15 << ADC_MR_TRACKTIM_SHIFT)
#  define ADC_MR_TRACKTIM(n)       ((uint32_t)(n) << ADC_MR_TRACKTIM_SHIFT)
#define ADC_MR_TRANSFER_SHIFT      (28)      /* Bits 28-29: Transfer Period */
#define ADC_MR_TRANSFER_MASK       (3 << ADC_MR_TRANSFER_SHIFT)
#  define ADC_MR_TRANSFER(n)       ((uint32_t)(n) << ADC_MR_TRANSFER_SHIFT)
#define ADC_MR_USEQ                (1 << 31) /* Bit 31: Use Sequence */

/* Channel Enable, Disable, Status Registers */

#define ADC_CH(n)                  (1 << (n))
#define ADC_CH_ALL                 0xffff

/* Interrupt Enable, Disable, Mask and Status Registers */

#define ADC_INT_EOC(n)             (1 << (n))  /* Bits 0-15: End of Conversion */
#define ADC_INT_DRDY               (1 << 24)   /* Data Ready */
#define ADC_INT_GOVRE              (1 << 25)   /* General Overrun Error */
#define ADC_INT_COMPE              (1 << 26)   /* Comparison Event */
#define ADC_INT_ENDRX              (1 << 27)   /* End of RX Buffer */
#define ADC_INT_RXBUFF             (1 << 28)   /* RX Buffer Full */
#define ADC_INT_ALL                0x1f00ffff

/* Last Converted Data and Channel Data Registers */

#define ADC_DATA_MASK              0x0fff

/* Analog Control Register */

#define ADC_ACR_TSON               (1 << 4)    /* Temperature sensor on */
#define ADC_ACR_IBCTL_SHIFT        (8)         /* Bits 8-9: Bias current */
#define ADC_ACR_IBCTL_MASK         (3 << ADC_ACR_IBCTL_SHIFT)
#  define ADC_ACR_IBCTL(n)         ((uint32_t)(n) << ADC_ACR_IBCTL_SHIFT)

/* Write Protect Mode Register */

#define ADC_WPMR_WPEN              (1 << 0)
#define ADC_WPMR_WPKEY             (0x414443 << 8)  /* "ADC" */

#endif /* __ARCH_ARM_SRC_SAM34_HARDWARE_SAM3X_ADC_H */
