/****************************************************************************
 * include/nuttx/timers/ptp_mono.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_PTP_MONO_H
#define __INCLUDE_NUTTX_TIMERS_PTP_MONO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_PTP_MONO

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: ptp_mono_register
 *
 * Description:
 *   Create a software PTP clock on CLOCK_MONOTONIC and register it as
 *   /dev/ptp<devno>.
 *
 *   The clock is a linear function of CLOCK_MONOTONIC whose offset and
 *   rate are changed by clock_settime() and clock_adjtime() (ADJ_SETOFFSET,
 *   ADJ_FREQUENCY).  These never step or slew the system clocks, so a PTP
 *   client can discipline the clock to a remote master while the rest of
 *   the system keeps running on CLOCK_MONOTONIC.  PTP_SYS_OFFSET_PRECISE
 *   returns the clock with the exact CLOCK_MONOTONIC time it was computed
 *   from, and clock_adjtime() with modes 0 its frequency offset, which
 *   together convert any CLOCK_MONOTONIC time stamp to the time of the
 *   clock.
 *
 *   The clock starts at the time of CLOCK_MONOTONIC.
 *
 * Input Parameters:
 *   devno - The device number, the device is registered as /dev/ptp<devno>
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int ptp_mono_register(int devno);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_PTP_MONO */
#endif /* __INCLUDE_NUTTX_TIMERS_PTP_MONO_H */
