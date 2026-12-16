/****************************************************************************
 * arch/arm/src/sam34/sam_can.h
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

#ifndef __ARCH_ARM_SRC_SAM34_SAM_CAN_H
#define __ARCH_ARM_SRC_SAM34_SAM_CAN_H

#include <nuttx/config.h>

#include "hardware/sam_can.h"

#ifndef __ASSEMBLY__

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: sam_cansockinitialize
 *
 * Description:
 *   Register CAN<port> (only 0 is supported) as a SocketCAN network
 *   interface ("can0").  The interface starts down: bring it up with
 *   "ifup can0" or SIOCSIFFLAGS.  Transceiver enable pins are the board's
 *   business.
 *
 ****************************************************************************/

#if defined(CONFIG_SAM34_CAN0) && defined(CONFIG_NET_CAN) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))
int sam_cansockinitialize(int port);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __ARCH_ARM_SRC_SAM34_SAM_CAN_H */
