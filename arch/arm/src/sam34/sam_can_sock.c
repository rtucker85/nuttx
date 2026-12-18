/****************************************************************************
 * arch/arm/src/sam34/sam_can_sock.c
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

/* SocketCAN driver for the SAM3X/A CAN0 controller.
 *
 * Mailboxes 0..CONFIG_SAM34_CAN0_NRXMB-1 receive every identifier (with
 * CONFIG_NET_CAN_EXTID the upper half of them take extended frames).  The
 * last mailbox transmits; a single transmit mailbox keeps frames in the
 * order the network stack hands them over.
 *
 * The interrupt handler masks what fired and defers to the low priority
 * work queue, where received frames go to the stack with can_input() and
 * the stack is polled for more frames to send.
 *
 * Bit timing: 12 time quanta of MCK / (BRP + 1): sync 1, propagation 3,
 * phase 1 5, phase 2 3, SJW 2, sample point 75 %.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <net/if.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/can.h>
#include <nuttx/wqueue.h>
#include <nuttx/net/netdev.h>
#include <nuttx/net/can.h>
#include <nuttx/net/ioctl.h>
#include <arch/board/board.h>

#include "arm_internal.h"
#include "sam_gpio.h"
#include "sam_periphclks.h"
#include "hardware/sam_pinmap.h"
#include "sam_can.h"

#if defined(CONFIG_SAM34_CAN0) && defined(CONFIG_NET_CAN) && \
    (defined(CONFIG_ARCH_CHIP_SAM3X) || defined(CONFIG_ARCH_CHIP_SAM3A))

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The high-priority queue: a non-blocking send waits for the poll with no
 * timeout, so the poll must run before the sender gets the CPU back.  On
 * LPWORK, at the sender's own priority, it never did and every frame from
 * an O_NONBLOCK socket was dropped.
 */

#define CANWORK         HPWORK

#define CAN_NMB         8
#define CAN_TQ          12
#define CAN_NRXMB       CONFIG_SAM34_CAN0_NRXMB
#define CAN_TXMB        (CAN_NMB - 1)
#define CAN_RXMASK      ((1 << CAN_NRXMB) - 1)
#define CAN_TXMASK      CAN_INT_MB(CAN_TXMB)
#define CAN_ERRMASK     (CAN_INT_ERRP | CAN_INT_BOFF)

#if CAN_NRXMB >= CAN_NMB
#  error "CONFIG_SAM34_CAN0_NRXMB leaves no transmit mailbox"
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct sam_can_s
{
  struct net_driver_s dev;       /* Network interface (must be first) */
  struct work_s       rxwork;    /* Receive / error deferral */
  struct work_s       pollwork;  /* Transmit poll deferral */
  uint32_t            bitrate;
  uint32_t            errstat;   /* SR error bits seen by the ISR */
  bool                bifup;
  struct can_frame    txframe;   /* devif_poll staging buffer */
  struct can_frame    rxframe;   /* can_input buffer */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  sam_can_ifup(FAR struct net_driver_s *dev);
static int  sam_can_ifdown(FAR struct net_driver_s *dev);
static int  sam_can_txavail(FAR struct net_driver_s *dev);
#ifdef CONFIG_NETDEV_IOCTL
static int  sam_can_ioctl(FAR struct net_driver_s *dev, int cmd,
                          unsigned long arg);
#endif
static void sam_can_rxwork(FAR void *arg);
static void sam_can_pollwork(FAR void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct sam_can_s g_can0;

/****************************************************************************
 * Private Functions: hardware
 ****************************************************************************/

static int sam_can_setbitrate(uint32_t bitrate)
{
  uint32_t brp;

  if (bitrate == 0 || (BOARD_MCK_FREQUENCY % (bitrate * CAN_TQ)) != 0)
    {
      return -EINVAL;
    }

  brp = BOARD_MCK_FREQUENCY / (bitrate * CAN_TQ) - 1;
  if (brp < 1 || brp > 127)
    {
      return -ERANGE;
    }

  putreg32(CAN_BR_BRP(brp) | CAN_BR_SJW(1) | CAN_BR_PROPAG(2) |
           CAN_BR_PHASE1(4) | CAN_BR_PHASE2(2), SAM_CAN0_BR);
  return OK;
}

static void sam_can_rxmailbox(int mb)
{
  uint32_t mid = 0;

#ifdef CONFIG_NET_CAN_EXTID
  if (mb >= CAN_NRXMB / 2)
    {
      mid = CAN_MID_MIDE;
    }
#endif

  /* Compare only the IDE bit: every identifier of that format matches */

  putreg32(CAN_MMR_MOT_DISABLED, SAM_CAN0_MMR(mb));
  putreg32(CAN_MAM_MIDE, SAM_CAN0_MAM(mb));
  putreg32(mid, SAM_CAN0_MID(mb));
  putreg32(CAN_MMR_MOT_RX, SAM_CAN0_MMR(mb));
  putreg32(CAN_MCR_MTCR, SAM_CAN0_MCR(mb));
}

static int sam_can_hwstart(FAR struct sam_can_s *priv)
{
  int ret;
  int mb;

  sam_can0_enableclk();
  sam_configgpio(GPIO_CAN0_TX);
  sam_configgpio(GPIO_CAN0_RX);

  putreg32(CAN_WPMR_WPKEY, SAM_CAN0_WPMR);
  putreg32(0, SAM_CAN0_MR);
  putreg32(0xffffffff, SAM_CAN0_IDR);

  ret = sam_can_setbitrate(priv->bitrate);
  if (ret < 0)
    {
      return ret;
    }

  for (mb = 0; mb < CAN_NMB; mb++)
    {
      if (mb < CAN_NRXMB)
        {
          sam_can_rxmailbox(mb);
        }
      else
        {
          putreg32(CAN_MMR_MOT_DISABLED, SAM_CAN0_MMR(mb));
        }
    }

  putreg32(CAN_MMR_MOT_TX, SAM_CAN0_MMR(CAN_TXMB));

  putreg32(CAN_MR_CANEN, SAM_CAN0_MR);
  putreg32(CAN_RXMASK | CAN_ERRMASK, SAM_CAN0_IER);
  up_enable_irq(SAM_IRQ_CAN0);
  return OK;
}

static void sam_can_hwstop(FAR struct sam_can_s *priv)
{
  up_disable_irq(SAM_IRQ_CAN0);
  putreg32(0xffffffff, SAM_CAN0_IDR);
  putreg32(0, SAM_CAN0_MR);
  sam_can0_disableclk();
}

static bool sam_can_txready(void)
{
  return (getreg32(SAM_CAN0_MSR(CAN_TXMB)) & CAN_MSR_MRDY) != 0;
}

static int sam_can_send(FAR const struct can_frame *frame)
{
  uint32_t mid;
  uint32_t mdl = 0;
  uint32_t mdh = 0;
  uint32_t mcr;
  int dlc = frame->can_dlc > 8 ? 8 : frame->can_dlc;

  if (!sam_can_txready())
    {
      return -EBUSY;
    }

#ifdef CONFIG_NET_CAN_EXTID
  if ((frame->can_id & CAN_EFF_FLAG) != 0)
    {
      mid = (frame->can_id & CAN_EFF_MASK) | CAN_MID_MIDE;
    }
  else
#endif
    {
      mid = CAN_MID_MIDvA(frame->can_id & CAN_SFF_MASK);
    }

  memcpy(&mdl, &frame->data[0], dlc > 4 ? 4 : dlc);
  if (dlc > 4)
    {
      memcpy(&mdh, &frame->data[4], dlc - 4);
    }

  mcr = CAN_MCR_MDLC(dlc) | CAN_MCR_MTCR;
  if ((frame->can_id & CAN_RTR_FLAG) != 0)
    {
      mcr |= CAN_MCR_MRTR;
    }

  putreg32(mid, SAM_CAN0_MID(CAN_TXMB));
  putreg32(mdl, SAM_CAN0_MDL(CAN_TXMB));
  putreg32(mdh, SAM_CAN0_MDH(CAN_TXMB));
  putreg32(mcr, SAM_CAN0_MCR(CAN_TXMB));
  putreg32(CAN_TXMASK, SAM_CAN0_IER);
  return OK;
}

/****************************************************************************
 * Private Functions: interrupt and work
 ****************************************************************************/

static int sam_can_interrupt(int irq, FAR void *context, FAR void *arg)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)arg;
  uint32_t sr = getreg32(SAM_CAN0_SR);
  uint32_t pending = sr & getreg32(SAM_CAN0_IMR);

  if ((pending & (CAN_RXMASK | CAN_ERRMASK)) != 0)
    {
      /* Re-enabled by sam_can_rxwork() */

      putreg32(CAN_RXMASK | CAN_ERRMASK, SAM_CAN0_IDR);
      priv->errstat |= pending & CAN_ERRMASK;
      work_queue(CANWORK, &priv->rxwork, sam_can_rxwork, priv, 0);
    }

  if ((pending & CAN_TXMASK) != 0)
    {
      putreg32(CAN_TXMASK, SAM_CAN0_IDR);
      NETDEV_TXDONE(&priv->dev);

      if (work_available(&priv->pollwork))
        {
          work_queue(CANWORK, &priv->pollwork, sam_can_pollwork, priv, 0);
        }
    }

  return OK;
}

static void sam_can_input(FAR struct sam_can_s *priv)
{
  priv->dev.d_len = sizeof(struct can_frame);
  priv->dev.d_buf = (FAR uint8_t *)&priv->rxframe;
  can_input(&priv->dev);
  priv->dev.d_buf = (FAR uint8_t *)&priv->txframe;
}

static void sam_can_rxwork(FAR void *arg)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)arg;
  FAR struct can_frame *frame = &priv->rxframe;
  irqstate_t flags;
  uint32_t errstat;
  uint32_t msr;
  uint32_t mid;
  uint32_t mdl;
  uint32_t mdh;
  int mb;

  net_lock();

  for (mb = 0; mb < CAN_NRXMB; mb++)
    {
      msr = getreg32(SAM_CAN0_MSR(mb));
      if ((msr & CAN_MSR_MRDY) == 0)
        {
          continue;
        }

      mid = getreg32(SAM_CAN0_MID(mb));
      mdl = getreg32(SAM_CAN0_MDL(mb));
      mdh = getreg32(SAM_CAN0_MDH(mb));

      /* Re-arm the mailbox for the next frame */

      putreg32(CAN_MCR_MTCR, SAM_CAN0_MCR(mb));

      if (!priv->bifup)
        {
          continue;
        }

      memset(frame, 0, sizeof(*frame));

#ifdef CONFIG_NET_CAN_EXTID
      if ((mid & CAN_MID_MIDE) != 0)
        {
          frame->can_id = (mid & CAN_EFF_MASK) | CAN_EFF_FLAG;
        }
      else
#endif
        {
          frame->can_id = (mid & CAN_MID_MIDvA_MASK) >> CAN_MID_MIDvA_SHIFT;
        }

      if ((msr & CAN_MSR_MRTR) != 0)
        {
          frame->can_id |= CAN_RTR_FLAG;
        }

      frame->can_dlc = (msr & CAN_MSR_MDLC_MASK) >> CAN_MSR_MDLC_SHIFT;
      if (frame->can_dlc > 8)
        {
          frame->can_dlc = 8;
        }

      memcpy(&frame->data[0], &mdl, 4);
      memcpy(&frame->data[4], &mdh, 4);

      NETDEV_RXPACKETS(&priv->dev);
      sam_can_input(priv);
    }

  flags = enter_critical_section();
  errstat = priv->errstat;
  priv->errstat = 0;
  leave_critical_section(flags);

#ifdef CONFIG_NET_CAN_ERRORS
  if (priv->bifup && errstat != 0)
    {
      uint32_t ecr = getreg32(SAM_CAN0_ECR);

      memset(frame, 0, sizeof(*frame));
      frame->can_dlc = CAN_ERR_DLC;

      if ((errstat & CAN_INT_BOFF) != 0)
        {
          frame->can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
        }
      else
        {
          frame->can_id = CAN_ERR_FLAG | CAN_ERR_CRTL;
          frame->data[1] =
            (((ecr & CAN_ECR_TEC_MASK) >> CAN_ECR_TEC_SHIFT) >= 128) ?
            CAN_ERR_CRTL_TX_PASSIVE : CAN_ERR_CRTL_RX_PASSIVE;
        }

      NETDEV_RXERRORS(&priv->dev);
      sam_can_input(priv);
    }
#else
  UNUSED(errstat);
#endif

  /* The error interrupts are level-like (they stay set while the state
   * persists), so only re-enable those that are not active.
   */

  if (priv->bifup)
    {
      putreg32(CAN_RXMASK |
               (CAN_ERRMASK & ~getreg32(SAM_CAN0_SR)), SAM_CAN0_IER);
    }

  net_unlock();
}

static int sam_can_txpoll(FAR struct net_driver_s *dev)
{
  if (dev->d_len > 0)
    {
      if (sam_can_send((FAR struct can_frame *)dev->d_buf) < 0)
        {
          NETDEV_TXERRORS(dev);
          return -EBUSY;
        }

      NETDEV_TXPACKETS(dev);
      dev->d_len = 0;

      /* One transmit mailbox: stop polling until it is free again */

      return -EBUSY;
    }

  return 0;
}

static void sam_can_pollwork(FAR void *arg)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)arg;

  net_lock();

  if (priv->bifup && sam_can_txready())
    {
      devif_poll(&priv->dev, sam_can_txpoll);
    }

  net_unlock();
}

/****************************************************************************
 * Private Functions: network device
 ****************************************************************************/

static int sam_can_ifup(FAR struct net_driver_s *dev)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)dev->d_private;
  int ret;

  ret = sam_can_hwstart(priv);
  if (ret < 0)
    {
      nerr("ERROR: CAN0 start failed: %d\n", ret);
      return ret;
    }

  priv->bifup = true;
  dev->d_buf  = (FAR uint8_t *)&priv->txframe;
  netdev_carrier_on(dev);
  return OK;
}

static int sam_can_ifdown(FAR struct net_driver_s *dev)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)dev->d_private;

  netdev_carrier_off(dev);
  sam_can_hwstop(priv);
  priv->bifup = false;
  return OK;
}

static int sam_can_txavail(FAR struct net_driver_s *dev)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)dev->d_private;

  if (priv->bifup && work_available(&priv->pollwork))
    {
      work_queue(CANWORK, &priv->pollwork, sam_can_pollwork, priv, 0);
    }

  return OK;
}

#ifdef CONFIG_NETDEV_IOCTL
static int sam_can_ioctl(FAR struct net_driver_s *dev, int cmd,
                         unsigned long arg)
{
  FAR struct sam_can_s *priv = (FAR struct sam_can_s *)dev->d_private;

  switch (cmd)
    {
      case SIOCGCANBITRATE:
        {
          FAR struct can_ioctl_data_s *req =
            (FAR struct can_ioctl_data_s *)((uintptr_t)arg);

          req->arbi_bitrate = priv->bitrate;
          req->arbi_samplep = 75;
          req->data_bitrate = 0;
          req->data_samplep = 0;
          return OK;
        }

      case SIOCSCANBITRATE:
        {
          FAR const struct can_ioctl_data_s *req =
            (FAR const struct can_ioctl_data_s *)((uintptr_t)arg);
          uint32_t bitrate = req->arbi_bitrate;

          if (bitrate == 0 ||
              (BOARD_MCK_FREQUENCY % (bitrate * CAN_TQ)) != 0)
            {
              return -EINVAL;
            }

          priv->bitrate = bitrate;
          if (priv->bifup)
            {
              sam_can_hwstop(priv);
              return sam_can_hwstart(priv);
            }

          return OK;
        }

      default:
        return -ENOTTY;
    }
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int sam_cansockinitialize(int port)
{
  FAR struct sam_can_s *priv = &g_can0;
  int ret;

  if (port != 0)
    {
      return -ENODEV;
    }

  memset(priv, 0, sizeof(*priv));
  priv->bitrate       = CONFIG_SAM34_CAN0_BITRATE;
  priv->dev.d_ifup    = sam_can_ifup;
  priv->dev.d_ifdown  = sam_can_ifdown;
  priv->dev.d_txavail = sam_can_txavail;
#ifdef CONFIG_NETDEV_IOCTL
  priv->dev.d_ioctl   = sam_can_ioctl;
#endif
  priv->dev.d_private = priv;
  priv->dev.d_buf     = (FAR uint8_t *)&priv->txframe;

  ret = irq_attach(SAM_IRQ_CAN0, sam_can_interrupt, priv);
  if (ret < 0)
    {
      return ret;
    }

  sam_can_ifdown(&priv->dev);

  return netdev_register(&priv->dev, NET_LL_CAN);
}

#endif /* CONFIG_SAM34_CAN0 && CONFIG_NET_CAN && SAM3X/A */
