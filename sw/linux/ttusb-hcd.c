// SPDX-License-Identifier: GPL-2.0
/*
 * ttusb-hcd: USB 1.1 full-speed host controller driver for the
 * tt_um_rhgndf_usb_hcd Tiny Tapeout chip, attached over SPI.
 *
 * The chip does the timing-critical work (NRZI, bit stuffing, CRC, token
 * and handshake generation, turnaround timeout, SOF) and runs one
 * transaction per CMD write; this driver does everything else: root-hub
 * port emulation, bus reset, URB scheduling, data toggles, NAK retries.
 * Register map: docs/info.md in the chip repository.
 *
 * Structure follows max3421-hcd: all SPI I/O happens in one kthread, the
 * HCD callbacks (atomic context) only queue work and wake it.
 * Isochronous transfers and low-speed devices are not supported.
 */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/usb.h>
#include <linux/usb/hcd.h>
#include <linux/usb/ch11.h>

#define DRIVER_DESC	"Tiny Tapeout USB FS host controller (SPI)"

/* registers */
#define TT_ID		0x0
#define TT_CTRL		0x1
#define TT_STATUS	0x2
#define TT_IRQ		0x3
#define TT_IRQ_EN	0x4
#define TT_ADDR		0x5
#define TT_CMD		0x6
#define TT_RESULT	0x7
#define TT_TOKEN	0x8
#define TT_LEN		0x9
#define TT_DATA		0xa
#define TT_FRAME_L	0xb
#define TT_FRAME_H	0xc
#define TT_BUF		0xd
#define TT_HBUF		0xe
#define TT_SPI_READ	0x80

#define TT_ID_VALUE	0x5b

#define CTRL_HOST	BIT(0)
#define CTRL_SOF_EN	BIT(2)
#define CTRL_FORCE_SE0	BIT(3)
#define CTRL_VBUS_EN	BIT(5)

#define ST_DM		BIT(0)
#define ST_DP		BIT(1)
#define ST_SE0_LONG	BIT(2)
#define ST_BUSY		BIT(3)

#define IRQ_DONE	BIT(0)
#define IRQ_SOF		BIT(1)
#define IRQ_LINE	BIT(2)

#define CMD_OP_SETUP	(0 << 4)
#define CMD_OP_OUT	(1 << 4)
#define CMD_OP_IN	(2 << 4)
#define CMD_DATA1	BIT(6)

#define RES_PID(r)	((r) & 0xf)
#define RES_ERR(r)	(((r) >> 4) & 0x7)
#define ERR_OK		0
#define ERR_TIMEOUT	1
#define ERR_BAD		2
#define ERR_OVERFLOW	3

#define PID_ACK		0x2
#define PID_DATA0	0x3
#define PID_NAK		0xa
#define PID_DATA1	0xb
#define PID_STALL	0xe

#define TT_MAXP		64		/* packet buffer size */
#define TT_ERR_RETRIES	3

static unsigned int nak_fast = 16;
module_param(nak_fast, uint, 0644);
MODULE_PARM_DESC(nak_fast, "NAKs retried at once before waiting a frame");

static unsigned int poll_ms = 1;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "poll period when the chip has no interrupt");

static unsigned int reset_ms = 20;
module_param(reset_ms, uint, 0644);
MODULE_PARM_DESC(reset_ms, "bus reset (SE0) duration");

enum {
	TODO_IRQ,		/* interrupt pin fired */
	TODO_URB,		/* an URB was queued */
	TODO_LINE,		/* re-evaluate the port from STATUS */
	TODO_CTRL,		/* port power/enable changed: rewrite CTRL */
	TODO_PORT_RESET,	/* hub asked for a bus reset */
	TODO_UNLINK,		/* an URB was dequeued */
};

enum ttusb_stage { STAGE_SETUP, STAGE_DATA, STAGE_STATUS };

struct ttusb_ep {
	struct usb_host_endpoint *ep;
	struct list_head ep_list;
	struct urb *urb;		/* URB whose stages are in progress */
	enum ttusb_stage stage;
	u32 wait_frame;			/* don't retry before this frame */
	int status;			/* control: data stage result */
	u8 naks;
	u8 retries;
};

struct ttusb {
	spinlock_t lock;		/* ep_list, port_status, port_power */
	struct spi_device *spi;
	struct task_struct *thread;
	unsigned long todo;
	struct list_head ep_list;
	u32 port_status;		/* wPortStatus | wPortChange << 16 */
	bool port_power;

	/* owned by the thread */
	struct urb *curr_urb;		/* packet in flight on the chip */
	unsigned int curr_len;		/* bytes in the OUT packet in flight */
	bool in_reset;
	u8 ctrl, ien;
	u32 frame;			/* extended frame counter */
	u16 hw_frame;
	u8 *txbuf;			/* DMA-safe SPI transmit buffer */
};

static inline struct ttusb *hcd_to_tt(struct usb_hcd *hcd)
{
	return (struct ttusb *)hcd->hcd_priv;
}

static inline struct usb_hcd *tt_to_hcd(struct ttusb *tt)
{
	return container_of((void *)tt, struct usb_hcd, hcd_priv);
}

/* ---------------------------------------------------------------------- */
/* register access: {RW, A[6:0]} then data, auto-increment except DATA     */

static int tt_write(struct ttusb *tt, u8 reg, const u8 *val, size_t n)
{
	tt->txbuf[0] = reg;
	memcpy(tt->txbuf + 1, val, n);
	return spi_write(tt->spi, tt->txbuf, n + 1);
}

static int tt_write8(struct ttusb *tt, u8 reg, u8 val)
{
	return tt_write(tt, reg, &val, 1);
}

static int tt_read(struct ttusb *tt, u8 reg, u8 *val, size_t n)
{
	u8 cmd = TT_SPI_READ | reg;

	return spi_write_then_read(tt->spi, &cmd, 1, val, n);
}

/* Fill the packet buffer: LEN and DATA are adjacent, so one burst sets
 * the length (which rewinds the pointer) and streams the bytes. */
static int tt_load_packet(struct ttusb *tt, const u8 *data, unsigned int len)
{
	tt->txbuf[0] = TT_LEN;
	tt->txbuf[1] = len;
	if (len)
		memcpy(tt->txbuf + 2, data, len);
	return spi_write(tt->spi, tt->txbuf, len + 2);
}

static u8 tt_compose_ctrl(struct ttusb *tt)
{
	u8 ctrl = CTRL_HOST;

	if (tt->port_power)
		ctrl |= CTRL_VBUS_EN;
	if (tt->in_reset)
		ctrl |= CTRL_FORCE_SE0;
	else if (tt->port_status & USB_PORT_STAT_ENABLE)
		ctrl |= CTRL_SOF_EN;
	return ctrl;
}

static int tt_sync_ctrl(struct ttusb *tt)
{
	unsigned long flags;
	u8 ctrl;

	spin_lock_irqsave(&tt->lock, flags);
	ctrl = tt_compose_ctrl(tt);
	spin_unlock_irqrestore(&tt->lock, flags);
	if (ctrl == tt->ctrl)
		return 0;
	tt->ctrl = ctrl;
	return tt_write8(tt, TT_CTRL, ctrl);
}

/* ---------------------------------------------------------------------- */
/* URB completion and scheduling                                          */

static void ttusb_giveback(struct usb_hcd *hcd, struct urb *urb, int status)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep = urb->ep->hcpriv;
	unsigned long flags;

	spin_lock_irqsave(&tt->lock, flags);
	if (tep && tep->urb == urb)
		tep->urb = NULL;
	if (tt->curr_urb == urb)
		tt->curr_urb = NULL;
	usb_hcd_unlink_urb_from_ep(hcd, urb);
	spin_unlock_irqrestore(&tt->lock, flags);
	/* an unlinked URB completes with its unlink status */
	usb_hcd_giveback_urb(hcd, urb, status);
}

/* Is any endpoint waiting for a later frame (needs SOF interrupts)? */
static bool ttusb_need_sof(struct ttusb *tt)
{
	struct ttusb_ep *tep;

	list_for_each_entry(tep, &tt->ep_list, ep_list)
		if (!list_empty(&tep->ep->urb_list) &&
		    (s32)(tep->wait_frame - tt->frame) > 0)
			return true;
	return false;
}

/* Pick the next URB to work on (round robin over endpoints). */
static struct urb *ttusb_pick(struct ttusb *tt)
{
	struct ttusb_ep *tep;
	struct urb *urb;

	list_for_each_entry(tep, &tt->ep_list, ep_list) {
		if (list_empty(&tep->ep->urb_list))
			continue;
		urb = list_first_entry(&tep->ep->urb_list, struct urb,
				       urb_list);
		if (!urb->unlinked && (s32)(tep->wait_frame - tt->frame) > 0)
			continue;
		list_move_tail(&tep->ep_list, &tt->ep_list);
		return urb;
	}
	return NULL;
}

/* Send one packet of the URB's current stage. */
static int ttusb_start_packet(struct usb_hcd *hcd, struct urb *urb)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep = urb->ep->hcpriv;
	int epnum = usb_pipeendpoint(urb->pipe);
	unsigned int maxp = usb_endpoint_maxp(&urb->ep->desc);
	bool out = usb_urb_dir_out(urb);
	u8 cmd = epnum, ac[2];
	int ret = 0;

	switch (tep->stage) {
	case STAGE_SETUP:
		ret = tt_load_packet(tt, urb->setup_packet, 8);
		cmd |= CMD_OP_SETUP;
		tt->curr_len = 8;
		break;
	case STAGE_DATA:
		if (usb_gettoggle(urb->dev, epnum, out))
			cmd |= CMD_DATA1;
		if (out) {
			unsigned int len = min(maxp, urb->transfer_buffer_length -
						     urb->actual_length);

			ret = tt_load_packet(tt, (u8 *)urb->transfer_buffer +
					     urb->actual_length, len);
			cmd |= CMD_OP_OUT;
			tt->curr_len = len;
		} else {
			cmd |= CMD_OP_IN;
		}
		break;
	case STAGE_STATUS:
		/* zero-length DATA1 in the direction opposite the data */
		cmd |= CMD_DATA1;
		if (urb->transfer_buffer_length && usb_urb_dir_in(urb)) {
			ret = tt_load_packet(tt, NULL, 0);
			cmd |= CMD_OP_OUT;
			tt->curr_len = 0;
		} else {
			cmd |= CMD_OP_IN;
		}
		break;
	}
	if (ret)
		return ret;
	ac[0] = usb_pipedevice(urb->pipe);
	ac[1] = cmd;
	return tt_write(tt, TT_ADDR, ac, 2);	/* ADDR, CMD: starts it */
}

static int ttusb_select_and_start(struct usb_hcd *hcd)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep;
	unsigned long flags;
	struct urb *urb;
	int ret;

	spin_lock_irqsave(&tt->lock, flags);
	urb = ttusb_pick(tt);
	if (!urb || urb->unlinked) {
		spin_unlock_irqrestore(&tt->lock, flags);
		if (urb)
			ttusb_giveback(hcd, urb, 0);
		return !!urb;
	}
	tep = urb->ep->hcpriv;
	if (tep->urb != urb) {
		/* new URB on this endpoint */
		tep->urb = urb;
		tep->naks = 0;
		tep->retries = 0;
		tep->status = 0;
		tep->stage = usb_pipecontrol(urb->pipe) ? STAGE_SETUP
							: STAGE_DATA;
	}
	tt->curr_urb = urb;
	spin_unlock_irqrestore(&tt->lock, flags);

	ret = ttusb_start_packet(hcd, urb);
	if (ret) {
		dev_err_ratelimited(&tt->spi->dev, "SPI error %d\n", ret);
		ttusb_giveback(hcd, urb, -EPROTO);
	}
	return 1;
}

#define TT_MORE		1	/* the URB needs more packets */

/* The URB's data stage is complete: finish it or go to the status stage
 * (which a control transfer runs even after a short read). */
static int ttusb_data_done(struct urb *urb, int status)
{
	struct ttusb_ep *tep = urb->ep->hcpriv;

	if (!usb_pipecontrol(urb->pipe))
		return status;
	tep->status = status;
	tep->stage = STAGE_STATUS;
	return TT_MORE;
}

/* Account for a finished transaction (RESULT and the received LEN) and
 * return TT_MORE or the URB's completion status. */
static int ttusb_packet_done(struct ttusb *tt, struct urb *urb, u8 result,
			     u8 rxlen)
{
	struct ttusb_ep *tep = urb->ep->hcpriv;
	int epnum = usb_pipeendpoint(urb->pipe);
	unsigned int maxp = usb_endpoint_maxp(&urb->ep->desc);
	u8 pid = RES_PID(result), err = RES_ERR(result);
	unsigned int room;

	if (err) {
		dev_dbg(&tt->spi->dev, "ep%d%s err %d pid %x\n", epnum,
			usb_urb_dir_out(urb) ? "out" : "in", err, pid);
		if (err == ERR_OVERFLOW)
			return -EOVERFLOW;
		if (++tep->retries >= TT_ERR_RETRIES)
			return err == ERR_TIMEOUT ? -ETIME : -EPROTO;
		/* retry in the next frame: a device that is still
		 * re-arming can miss a SETUP several times in a row */
		tep->wait_frame = tt->frame + 1;
		return TT_MORE;
	}

	switch (pid) {
	case PID_NAK:
		if (usb_pipeint(urb->pipe))
			tep->wait_frame = tt->frame + max(urb->interval, 1);
		else if (++tep->naks > nak_fast)
			tep->wait_frame = tt->frame + 1;
		return TT_MORE;

	case PID_STALL:
		return -EPIPE;

	case PID_ACK:		/* to our SETUP or OUT */
		tep->naks = 0;
		tep->retries = 0;
		if (tep->stage == STAGE_SETUP) {
			usb_settoggle(urb->dev, epnum, 0, 1);
			usb_settoggle(urb->dev, epnum, 1, 1);
			tep->stage = urb->transfer_buffer_length ? STAGE_DATA
								 : STAGE_STATUS;
			return TT_MORE;
		}
		if (tep->stage == STAGE_STATUS)
			return tep->status;
		usb_dotoggle(urb->dev, epnum, 1);
		urb->actual_length += tt->curr_len;
		/* a full last packet is followed by a ZLP if asked for */
		if (urb->actual_length < urb->transfer_buffer_length ||
		    (tt->curr_len == maxp &&
		     (urb->transfer_flags & URB_ZERO_PACKET)))
			return TT_MORE;
		return ttusb_data_done(urb, 0);

	case PID_DATA0:
	case PID_DATA1:		/* IN data (already ACKed by the chip) */
		tep->naks = 0;
		tep->retries = 0;
		if (tep->stage == STAGE_STATUS)
			return tep->status;
		if ((pid == PID_DATA1) != usb_gettoggle(urb->dev, epnum, 0))
			return TT_MORE;	/* retransmission (our ACK was lost) */
		usb_dotoggle(urb->dev, epnum, 0);
		room = urb->transfer_buffer_length - urb->actual_length;
		if (rxlen > room || rxlen > maxp)
			return -EOVERFLOW;	/* babble */
		if (rxlen) {
			if (tt_read(tt, TT_DATA, (u8 *)urb->transfer_buffer +
				    urb->actual_length, rxlen))
				return -EPROTO;
			urb->actual_length += rxlen;
		}
		if (rxlen == maxp && rxlen < room)
			return TT_MORE;
		return ttusb_data_done(urb, rxlen < room &&
				       (urb->transfer_flags & URB_SHORT_NOT_OK)
				       ? -EREMOTEIO : 0);

	default:		/* not possible with ERR=OK */
		dev_warn(&tt->spi->dev, "unexpected result %02x\n", result);
		return -EPROTO;
	}
}

/* A transaction finished (IRQ.DONE). Its result is accounted for even if
 * the URB was unlinked meanwhile, so the data toggles stay in step with
 * the device. */
static void ttusb_xfer_done(struct usb_hcd *hcd, u8 result, u8 rxlen)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct urb *urb = tt->curr_urb;
	int status;

	tt->curr_urb = NULL;
	status = ttusb_packet_done(tt, urb, result, rxlen);
	if (status != TT_MORE || urb->unlinked)
		ttusb_giveback(hcd, urb, status);	/* unlink status wins */
}

/* Give back unlinked URBs that are not on the wire. */
static int ttusb_check_unlink(struct usb_hcd *hcd)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep;
	unsigned long flags;
	struct urb *urb;
	int worked = 0;

again:
	spin_lock_irqsave(&tt->lock, flags);
	list_for_each_entry(tep, &tt->ep_list, ep_list) {
		list_for_each_entry(urb, &tep->ep->urb_list, urb_list) {
			if (urb->unlinked && urb != tt->curr_urb) {
				spin_unlock_irqrestore(&tt->lock, flags);
				ttusb_giveback(hcd, urb, 0);
				worked = 1;
				goto again;	/* lists may have changed */
			}
		}
	}
	spin_unlock_irqrestore(&tt->lock, flags);
	return worked;
}

/* ---------------------------------------------------------------------- */
/* root hub port                                                          */

static bool tt_attached(u8 st)
{
	return !(st & ST_SE0_LONG) && (st & (ST_DP | ST_DM));
}

/* Update the port from the line state (STATUS). */
static void ttusb_line(struct usb_hcd *hcd, u8 st)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	unsigned long flags;
	bool changed = false;

	if (tt->in_reset)
		return;		/* our own SE0 */
	spin_lock_irqsave(&tt->lock, flags);
	if (tt_attached(st) && !(tt->port_status & USB_PORT_STAT_CONNECTION)) {
		tt->port_status |= USB_PORT_STAT_CONNECTION |
				   (USB_PORT_STAT_C_CONNECTION << 16);
		if (st & ST_DM)
			tt->port_status |= USB_PORT_STAT_LOW_SPEED;
		else
			tt->port_status &= ~USB_PORT_STAT_LOW_SPEED;
		changed = true;
	} else if (!tt_attached(st) &&
		   (tt->port_status & USB_PORT_STAT_CONNECTION)) {
		tt->port_status &= ~(USB_PORT_STAT_CONNECTION |
				     USB_PORT_STAT_ENABLE |
				     USB_PORT_STAT_LOW_SPEED);
		tt->port_status |= USB_PORT_STAT_C_CONNECTION << 16;
		changed = true;
	}
	spin_unlock_irqrestore(&tt->lock, flags);
	if (changed) {
		dev_dbg(&tt->spi->dev, "port %s (status %02x)\n",
			tt_attached(st) ? "connect" : "disconnect", st);
		if (st & ST_DM)
			dev_warn(&tt->spi->dev, "low-speed devices are not supported\n");
		tt_sync_ctrl(tt);
		usb_hcd_poll_rh_status(hcd);
	}
}

static void ttusb_port_reset(struct usb_hcd *hcd)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	unsigned long flags;
	u8 st = 0;

	tt->in_reset = true;
	tt_sync_ctrl(tt);			/* SOF off, drive SE0 */
	msleep(reset_ms);
	tt->in_reset = false;
	spin_lock_irqsave(&tt->lock, flags);
	tt->port_status |= USB_PORT_STAT_ENABLE;
	spin_unlock_irqrestore(&tt->lock, flags);
	tt_sync_ctrl(tt);			/* release SE0, SOF on */
	usleep_range(100, 200);
	tt_write8(tt, TT_IRQ, IRQ_LINE);	/* drop our own SE0 events */
	tt_read(tt, TT_STATUS, &st, 1);

	spin_lock_irqsave(&tt->lock, flags);
	tt->port_status &= ~USB_PORT_STAT_RESET;
	tt->port_status |= USB_PORT_STAT_C_RESET << 16;
	if (!tt_attached(st))
		tt->port_status &= ~USB_PORT_STAT_ENABLE;
	spin_unlock_irqrestore(&tt->lock, flags);
	ttusb_line(hcd, st);			/* catches a detach */
	tt_sync_ctrl(tt);
	usb_hcd_poll_rh_status(hcd);
}

/* ---------------------------------------------------------------------- */
/* the SPI thread                                                         */

/* Read and clear the chip's events; returns 1 if there were any. */
static int ttusb_service(struct usb_hcd *hcd)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	u8 r[8];	/* STATUS IRQ IRQ_EN ADDR CMD RESULT TOKEN LEN */
	u8 irq;

	if (tt_read(tt, TT_STATUS, r, sizeof(r)))
		return 0;
	irq = r[1];
	if (!irq)
		return 0;
	tt_write8(tt, TT_IRQ, irq);		/* W1C; new events win */

	if (irq & IRQ_SOF) {
		u8 f[2];

		if (!tt_read(tt, TT_FRAME_L, f, 2)) {
			u16 hw = f[0] | ((f[1] & 7) << 8);

			tt->frame += (hw - tt->hw_frame) & 0x7ff;
			tt->hw_frame = hw;
		}
	}
	if (irq & IRQ_LINE)
		ttusb_line(hcd, r[0]);
	if ((irq & IRQ_DONE) && tt->curr_urb)
		ttusb_xfer_done(hcd, r[5], r[7]);
	return 1;
}

static void ttusb_update_ien(struct ttusb *tt)
{
	unsigned long flags;
	u8 ien = IRQ_DONE | IRQ_LINE;

	spin_lock_irqsave(&tt->lock, flags);
	if (ttusb_need_sof(tt))
		ien |= IRQ_SOF;
	spin_unlock_irqrestore(&tt->lock, flags);
	if (ien != tt->ien && !tt_write8(tt, TT_IRQ_EN, ien))
		tt->ien = ien;
}

static int ttusb_thread(void *data)
{
	struct usb_hcd *hcd = data;
	struct ttusb *tt = hcd_to_tt(hcd);
	bool use_irq = tt->spi->irq > 0;
	int worked;

	while (!kthread_should_stop()) {
		worked = 0;
		clear_bit(TODO_IRQ, &tt->todo);
		clear_bit(TODO_URB, &tt->todo);

		if (test_and_clear_bit(TODO_CTRL, &tt->todo))
			tt_sync_ctrl(tt);
		if (test_and_clear_bit(TODO_PORT_RESET, &tt->todo))
			ttusb_port_reset(hcd);
		if (test_and_clear_bit(TODO_LINE, &tt->todo)) {
			u8 st;

			if (!tt_read(tt, TT_STATUS, &st, 1))
				ttusb_line(hcd, st);
		}
		worked |= ttusb_service(hcd);
		if (test_and_clear_bit(TODO_UNLINK, &tt->todo))
			worked |= ttusb_check_unlink(hcd);
		if (!tt->curr_urb && !tt->in_reset)
			worked |= ttusb_select_and_start(hcd);
		if (worked)
			continue;

		/* idle or waiting for the chip: sleep until the next event */
		ttusb_update_ien(tt);
		set_current_state(TASK_INTERRUPTIBLE);
		if (!READ_ONCE(tt->todo) && !kthread_should_stop())
			schedule_timeout(use_irq ? HZ / 10
						 : msecs_to_jiffies(poll_ms));
		__set_current_state(TASK_RUNNING);
	}
	return 0;
}

static irqreturn_t ttusb_irq(int irq, void *data)
{
	struct ttusb *tt = hcd_to_tt(data);

	set_bit(TODO_IRQ, &tt->todo);
	wake_up_process(tt->thread);
	return IRQ_HANDLED;
}

static void ttusb_kick(struct ttusb *tt, int what)
{
	set_bit(what, &tt->todo);
	wake_up_process(tt->thread);
}

/* ---------------------------------------------------------------------- */
/* hc_driver                                                              */

static int ttusb_reset(struct usb_hcd *hcd)
{
	hcd->self.sg_tablesize = 0;
	hcd->self.root_hub->speed = USB_SPEED_FULL;
	return 0;
}

static int ttusb_start(struct usb_hcd *hcd)
{
	hcd->power_budget = 500;
	hcd->state = HC_STATE_RUNNING;
	hcd->uses_new_polling = 1;
	return 0;
}

static void ttusb_stop(struct usb_hcd *hcd)
{
}

static int ttusb_urb_enqueue(struct usb_hcd *hcd, struct urb *urb,
			     gfp_t mem_flags)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep;
	unsigned long flags;
	int ret;

	if (usb_pipeisoc(urb->pipe))
		return -ENOSYS;
	if (usb_endpoint_maxp(&urb->ep->desc) > TT_MAXP)
		return -EMSGSIZE;
	if (urb->transfer_buffer_length && !urb->transfer_buffer)
		return -EINVAL;		/* PIO only */

	spin_lock_irqsave(&tt->lock, flags);
	tep = urb->ep->hcpriv;
	if (!tep) {
		tep = kzalloc(sizeof(*tep), GFP_ATOMIC);
		if (!tep) {
			ret = -ENOMEM;
			goto out;
		}
		tep->ep = urb->ep;
		tep->wait_frame = tt->frame;
		urb->ep->hcpriv = tep;
		list_add_tail(&tep->ep_list, &tt->ep_list);
	}
	ret = usb_hcd_link_urb_to_ep(hcd, urb);
out:
	spin_unlock_irqrestore(&tt->lock, flags);
	if (!ret)
		ttusb_kick(tt, TODO_URB);
	return ret;
}

static int ttusb_urb_dequeue(struct usb_hcd *hcd, struct urb *urb, int status)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&tt->lock, flags);
	ret = usb_hcd_check_unlink_urb(hcd, urb, status);
	spin_unlock_irqrestore(&tt->lock, flags);
	if (!ret)
		ttusb_kick(tt, TODO_UNLINK);
	return ret;
}

static void ttusb_endpoint_disable(struct usb_hcd *hcd,
				   struct usb_host_endpoint *ep)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	struct ttusb_ep *tep;
	unsigned long flags;

	spin_lock_irqsave(&tt->lock, flags);
	tep = ep->hcpriv;
	if (tep) {
		list_del(&tep->ep_list);
		ep->hcpriv = NULL;
	}
	spin_unlock_irqrestore(&tt->lock, flags);
	kfree(tep);
}

static int ttusb_get_frame_number(struct usb_hcd *hcd)
{
	return hcd_to_tt(hcd)->hw_frame;
}

static int ttusb_hub_status_data(struct usb_hcd *hcd, char *buf)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&tt->lock, flags);
	*buf = 0;
	if (tt->port_status >> 16) {
		*buf = BIT(1);		/* port 1 changed */
		ret = 1;
	}
	spin_unlock_irqrestore(&tt->lock, flags);
	return ret;
}

static void ttusb_hub_descriptor(struct usb_hub_descriptor *desc)
{
	memset(desc, 0, sizeof(*desc));
	desc->bDescriptorType = USB_DT_HUB;
	desc->bDescLength = 9;
	desc->wHubCharacteristics = cpu_to_le16(HUB_CHAR_INDV_PORT_LPSM |
						HUB_CHAR_NO_OCPM);
	desc->bNbrPorts = 1;
	desc->u.hs.DeviceRemovable[0] = 0;
	desc->u.hs.DeviceRemovable[1] = 0xff;
}

static int ttusb_hub_control(struct usb_hcd *hcd, u16 type_req, u16 value,
			     u16 index, char *buf, u16 length)
{
	struct ttusb *tt = hcd_to_tt(hcd);
	unsigned long flags;
	int ret = 0, todo = -1;

	spin_lock_irqsave(&tt->lock, flags);
	switch (type_req) {
	case ClearHubFeature:
		break;
	case GetHubDescriptor:
		ttusb_hub_descriptor((struct usb_hub_descriptor *)buf);
		break;
	case GetHubStatus:
		*(__le32 *)buf = cpu_to_le32(0);
		break;
	case GetPortStatus:
		if (index != 1)
			goto error;
		((__le16 *)buf)[0] = cpu_to_le16(tt->port_status);
		((__le16 *)buf)[1] = cpu_to_le16(tt->port_status >> 16);
		break;
	case ClearPortFeature:
		if (index != 1)
			goto error;
		switch (value) {
		case USB_PORT_FEAT_POWER:
			tt->port_power = false;
			tt->port_status &= ~(USB_PORT_STAT_POWER |
					     USB_PORT_STAT_ENABLE);
			todo = TODO_CTRL;
			break;
		case USB_PORT_FEAT_ENABLE:
			tt->port_status &= ~USB_PORT_STAT_ENABLE;
			todo = TODO_CTRL;
			break;
		case USB_PORT_FEAT_SUSPEND:
			break;
		case USB_PORT_FEAT_C_CONNECTION:
		case USB_PORT_FEAT_C_ENABLE:
		case USB_PORT_FEAT_C_SUSPEND:
		case USB_PORT_FEAT_C_OVER_CURRENT:
		case USB_PORT_FEAT_C_RESET:
			tt->port_status &= ~BIT(value);
			break;
		default:
			goto error;
		}
		break;
	case SetPortFeature:
		if (index != 1)
			goto error;
		switch (value) {
		case USB_PORT_FEAT_POWER:
			tt->port_power = true;
			tt->port_status |= USB_PORT_STAT_POWER;
			todo = TODO_CTRL;
			break;
		case USB_PORT_FEAT_RESET:
			if (!(tt->port_status & USB_PORT_STAT_CONNECTION))
				break;
			tt->port_status |= USB_PORT_STAT_RESET;
			tt->port_status &= ~USB_PORT_STAT_ENABLE;
			todo = TODO_PORT_RESET;
			break;
		default:
			goto error;	/* no suspend support */
		}
		break;
	default:
error:
		ret = -EPIPE;
	}
	spin_unlock_irqrestore(&tt->lock, flags);
	if (todo >= 0)
		ttusb_kick(tt, todo);
	return ret;
}

static int ttusb_bus_suspend(struct usb_hcd *hcd)
{
	return -EBUSY;		/* host-initiated suspend is not supported */
}

static int ttusb_bus_resume(struct usb_hcd *hcd)
{
	return 0;
}

static const struct hc_driver ttusb_hc_driver = {
	.description		= "ttusb-hcd",
	.product_desc		= DRIVER_DESC,
	.hcd_priv_size		= sizeof(struct ttusb),
	.flags			= HCD_USB11,
	.reset			= ttusb_reset,
	.start			= ttusb_start,
	.stop			= ttusb_stop,
	.get_frame_number	= ttusb_get_frame_number,
	.urb_enqueue		= ttusb_urb_enqueue,
	.urb_dequeue		= ttusb_urb_dequeue,
	.endpoint_disable	= ttusb_endpoint_disable,
	.hub_status_data	= ttusb_hub_status_data,
	.hub_control		= ttusb_hub_control,
	.bus_suspend		= ttusb_bus_suspend,
	.bus_resume		= ttusb_bus_resume,
};

/* ---------------------------------------------------------------------- */

static int ttusb_chip_init(struct ttusb *tt)
{
	static const u8 buf_regs[2] = { 0, 0 };		/* BUF, HBUF */
	u8 id = 0;
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = tt_read(tt, TT_ID, &id, 1);
		if (!ret && id == TT_ID_VALUE)
			break;
	}
	if (id != TT_ID_VALUE) {
		dev_err(&tt->spi->dev, "no chip: ID %02x (ret %d)\n", id, ret);
		return ret ?: -ENODEV;
	}
	tt->ctrl = CTRL_HOST;
	tt->ien = IRQ_DONE | IRQ_LINE;
	ret = tt_write8(tt, TT_CTRL, tt->ctrl) ?:
	      tt_write(tt, TT_BUF, buf_regs, 2) ?:
	      tt_write8(tt, TT_IRQ, 0x0f) ?:	/* drop stale events */
	      tt_write8(tt, TT_IRQ_EN, tt->ien);
	return ret;
}

static int ttusb_probe(struct spi_device *spi)
{
	struct usb_hcd *hcd;
	struct ttusb *tt;
	int ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	if (!spi->max_speed_hz || spi->max_speed_hz > 4000000)
		spi->max_speed_hz = 4000000;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	hcd = usb_create_hcd(&ttusb_hc_driver, &spi->dev, dev_name(&spi->dev));
	if (!hcd)
		return -ENOMEM;
	set_bit(HCD_FLAG_POLL_RH, &hcd->flags);
	tt = hcd_to_tt(hcd);
	spin_lock_init(&tt->lock);
	INIT_LIST_HEAD(&tt->ep_list);
	tt->spi = spi;
	spi_set_drvdata(spi, hcd);

	tt->txbuf = kmalloc(TT_MAXP + 2, GFP_KERNEL);
	if (!tt->txbuf) {
		ret = -ENOMEM;
		goto err_put;
	}
	ret = ttusb_chip_init(tt);
	if (ret)
		goto err_free;

	tt->thread = kthread_create(ttusb_thread, hcd, "ttusb/%s",
				    dev_name(&spi->dev));
	if (IS_ERR(tt->thread)) {
		ret = PTR_ERR(tt->thread);
		goto err_free;
	}
	if (spi->irq > 0) {
		ret = request_irq(spi->irq, ttusb_irq, 0, "ttusb-hcd", hcd);
		if (ret)
			goto err_thread;
	}

	ret = usb_add_hcd(hcd, 0, 0);
	if (ret)
		goto err_irq;
	ttusb_kick(tt, TODO_LINE);	/* a device may already be attached */
	dev_info(&spi->dev, "%s, %s\n", DRIVER_DESC,
		 spi->irq > 0 ? "interrupt driven" : "polled");
	return 0;

err_irq:
	if (spi->irq > 0)
		free_irq(spi->irq, hcd);
err_thread:
	kthread_stop(tt->thread);
err_free:
	kfree(tt->txbuf);
err_put:
	usb_put_hcd(hcd);
	return ret;
}

static void ttusb_remove(struct spi_device *spi)
{
	struct usb_hcd *hcd = spi_get_drvdata(spi);
	struct ttusb *tt = hcd_to_tt(hcd);

	usb_remove_hcd(hcd);		/* needs the thread to give back URBs */
	if (spi->irq > 0)
		free_irq(spi->irq, hcd);
	kthread_stop(tt->thread);
	tt_write8(tt, TT_CTRL, 0);	/* back to device mode, all released */
	kfree(tt->txbuf);
	usb_put_hcd(hcd);
}

static const struct spi_device_id ttusb_ids[] = {
	{ "ttusb-hcd" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ttusb_ids);

static const struct of_device_id ttusb_of_match[] = {
	{ .compatible = "rhgndf,ttusb-hcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, ttusb_of_match);

static struct spi_driver ttusb_driver = {
	.driver = {
		.name		= "ttusb-hcd",
		.of_match_table	= ttusb_of_match,
	},
	.id_table	= ttusb_ids,
	.probe		= ttusb_probe,
	.remove		= ttusb_remove,
};
module_spi_driver(ttusb_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
