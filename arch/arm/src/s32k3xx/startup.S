/****************************************************************************
 * arch/arm/src/s32k3xx/startup.S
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

/* Copyright 2022 NXP */

#include <nuttx/config.h>

    .syntax unified
    .arch armv7-m
	.text
	.global	__start
	.type	__start, function
__start:
    cpsid i
    mov   r0, #0
    mov   r1, #0
    mov   r2, #0
    mov   r3, #0
    mov   r4, #0
    mov   r5, #0
    mov   r6, #0
    mov   r7, #0
    mov   r8, #0
    mov   r9, #0
    mov   r10, #0
    mov   r11, #0
    mov   r12, #0
    mov   lr, r0
    msr   psp, r0

#ifdef CONFIG_ARCH_FPU
    /* All registers, as cores in lockstep must not differ in any that gets
     * saved.  arm_fpuconfig() sets up the FPU later, and wants it disabled.
     */

    .fpu  fpv5-d16
    ldr   r1, =0xe000ed88    /* CPACR */
    ldr   r2, [r1]
    orr   r3, r2, #(0xf << 20)
    str   r3, [r1]
    dsb
    isb
    .irp  n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15
    vmov  d\n, r0, r0
    .endr
    vmsr  fpscr, r0
    str   r2, [r1]
    msr   control, r0
    dsb
    isb
#endif

    /* Initialize SRAM ECC */
    ldr r1, =SRAM_BASE_ADDR
    ldr r2, =SRAM_INIT_END_ADDR

    subs    r2, r1
    subs    r2, #1
    ble SRAM_LOOP_END

    movs    r0, 0
    movs    r3, 0
SRAM_LOOP:
    stm r1!, {r0,r3}
    subs r2, 8
    bge SRAM_LOOP
SRAM_LOOP_END:
    b s32k3xx_start

.align 4
.ltorg
