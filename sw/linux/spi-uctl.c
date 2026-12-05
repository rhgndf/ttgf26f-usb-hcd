// SPDX-License-Identifier: GPL-2.0
/*
 * spi-uctl: an SPI controller whose bus is implemented by a userspace
 * process, for testing SPI device drivers against a simulation model.
 *
 * Every spi_message is flattened into one chip-select-framed byte stream
 * and handed to userspace through the misc device /dev/spi-uctl:
 *
 *   read():  one request  { __le32 len; __le32 seq; u8 tx[len]; }
 *   write(): one response { __le32 type; __le32 seq; ... }
 *              type 0 (UCTL_RSP_SPI): followed by exactly len rx bytes
 *              type 1 (UCTL_RSP_IRQ): raise the device's interrupt (edge)
 *
 * Receive-only transfers contribute 0x00 tx bytes.  At most one message
 * is outstanding.  On load the module also instantiates one SPI device
 * (modalias "ttusb-hcd" by default) whose interrupt is an irq_sim line
 * fired by UCTL_RSP_IRQ, so drivers can use their normal IRQ path.
 */
#include <linux/completion.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irq_sim.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif

#define UCTL_MAX_LEN	4096
#define UCTL_HDR	8
#define UCTL_RSP_SPI	0
#define UCTL_RSP_IRQ	1

static char *modalias = "ttusb-hcd";
module_param(modalias, charp, 0444);
MODULE_PARM_DESC(modalias, "SPI device to instantiate on the bus");

static bool use_irq = true;
module_param(use_irq, bool, 0444);
MODULE_PARM_DESC(use_irq, "give the device an irq_sim interrupt line");

static unsigned int timeout_ms = 10000;
module_param(timeout_ms, uint, 0644);
MODULE_PARM_DESC(timeout_ms, "how long a message waits for userspace");

struct uctl {
	struct platform_device *pdev;
	struct spi_controller *ctlr;
	struct spi_device *spi;
	struct miscdevice misc;
	struct irq_domain *irq_domain;
	int virq;

	struct mutex lock;		/* protects the fields below */
	wait_queue_head_t wait;		/* readers: a request is pending */
	struct completion done;		/* the response arrived */
	bool pending;			/* request ready to be read */
	bool inflight;			/* request read, response awaited */
	int status;			/* result for the waiting message */
	u32 len, seq;
	u8 tx[UCTL_HDR + UCTL_MAX_LEN];
	u8 rx[UCTL_MAX_LEN];
};

static struct uctl *the_uctl;

static int uctl_transfer_one_message(struct spi_controller *ctlr,
				     struct spi_message *msg)
{
	struct uctl *u = spi_controller_get_devdata(ctlr);
	struct spi_transfer *xfer;
	unsigned int len = 0, off;
	long left;
	int ret;

	list_for_each_entry(xfer, &msg->transfers, transfer_list)
		len += xfer->len;
	if (len > UCTL_MAX_LEN) {
		ret = -EMSGSIZE;
		goto out;
	}

	mutex_lock(&u->lock);
	off = UCTL_HDR;
	list_for_each_entry(xfer, &msg->transfers, transfer_list) {
		if (xfer->tx_buf)
			memcpy(u->tx + off, xfer->tx_buf, xfer->len);
		else
			memset(u->tx + off, 0, xfer->len);
		off += xfer->len;
	}
	u->len = len;
	u->seq++;
	put_unaligned_le32(len, u->tx);
	put_unaligned_le32(u->seq, u->tx + 4);
	u->status = -EIO;
	reinit_completion(&u->done);
	u->pending = true;
	mutex_unlock(&u->lock);
	wake_up_interruptible(&u->wait);

	left = wait_for_completion_timeout(&u->done,
					   msecs_to_jiffies(timeout_ms));
	mutex_lock(&u->lock);
	if (!left) {
		u->pending = false;
		u->inflight = false;
		ret = -ETIMEDOUT;
	} else {
		ret = u->status;
	}
	if (!ret) {
		off = 0;
		list_for_each_entry(xfer, &msg->transfers, transfer_list) {
			if (xfer->rx_buf)
				memcpy(xfer->rx_buf, u->rx + off, xfer->len);
			off += xfer->len;
		}
		msg->actual_length = len;
	}
	mutex_unlock(&u->lock);
out:
	if (ret)
		dev_dbg(&ctlr->dev, "message failed: %d\n", ret);
	msg->status = ret;
	spi_finalize_current_message(ctlr);
	return ret;
}

static ssize_t uctl_read(struct file *f, char __user *buf, size_t count,
			 loff_t *ppos)
{
	struct uctl *u = the_uctl;
	size_t n;
	int ret;

	for (;;) {
		mutex_lock(&u->lock);
		if (u->pending)
			break;
		mutex_unlock(&u->lock);
		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(u->wait, READ_ONCE(u->pending));
		if (ret)
			return ret;
	}
	n = UCTL_HDR + u->len;
	if (count < n) {
		ret = -EINVAL;
	} else if (copy_to_user(buf, u->tx, n)) {
		ret = -EFAULT;
	} else {
		u->pending = false;
		u->inflight = true;
		ret = n;
	}
	mutex_unlock(&u->lock);
	return ret;
}

static ssize_t uctl_write(struct file *f, const char __user *buf,
			  size_t count, loff_t *ppos)
{
	struct uctl *u = the_uctl;
	u8 hdr[UCTL_HDR];
	u32 type, seq;
	int ret;

	if (count < UCTL_HDR || copy_from_user(hdr, buf, UCTL_HDR))
		return -EINVAL;
	type = get_unaligned_le32(hdr);
	seq = get_unaligned_le32(hdr + 4);

	if (type == UCTL_RSP_IRQ) {
		if (u->virq > 0)
			irq_set_irqchip_state(u->virq, IRQCHIP_STATE_PENDING,
					      true);
		return count;
	}
	if (type != UCTL_RSP_SPI)
		return -EINVAL;

	mutex_lock(&u->lock);
	if (!u->inflight || seq != u->seq || count != UCTL_HDR + u->len) {
		ret = -EINVAL;		/* stale or malformed response */
	} else if (copy_from_user(u->rx, buf + UCTL_HDR, u->len)) {
		ret = -EFAULT;
	} else {
		u->inflight = false;
		u->status = 0;
		complete(&u->done);
		ret = count;
	}
	mutex_unlock(&u->lock);
	return ret;
}

static __poll_t uctl_poll(struct file *f, struct poll_table_struct *wait)
{
	struct uctl *u = the_uctl;

	poll_wait(f, &u->wait, wait);
	return (READ_ONCE(u->pending) ? EPOLLIN | EPOLLRDNORM : 0) |
	       EPOLLOUT | EPOLLWRNORM;
}

static int uctl_release(struct inode *inode, struct file *f)
{
	struct uctl *u = the_uctl;

	/* the simulator went away: fail the message it was serving */
	mutex_lock(&u->lock);
	if (u->inflight) {
		u->inflight = false;
		u->status = -EIO;
		complete(&u->done);
	}
	mutex_unlock(&u->lock);
	return 0;
}

static const struct file_operations uctl_fops = {
	.owner		= THIS_MODULE,
	.read		= uctl_read,
	.write		= uctl_write,
	.poll		= uctl_poll,
	.release	= uctl_release,
	.llseek		= noop_llseek,
};

static int __init uctl_init(void)
{
	struct spi_board_info bi = {
		.max_speed_hz	= 4000000,
		.mode		= SPI_MODE_0,
	};
	struct spi_controller *ctlr;
	struct irq_domain *dom;
	struct uctl *u;
	int ret, virq;

	struct platform_device *pdev =
		platform_device_register_simple("spi-uctl", -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	ctlr = spi_alloc_host(&pdev->dev, sizeof(*u));
	if (!ctlr) {
		ret = -ENOMEM;
		goto err_pdev;
	}
	u = spi_controller_get_devdata(ctlr);
	u->pdev = pdev;
	u->ctlr = ctlr;
	mutex_init(&u->lock);
	init_waitqueue_head(&u->wait);
	init_completion(&u->done);
	the_uctl = u;

	ctlr->bus_num = -1;
	ctlr->num_chipselect = 1;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->max_speed_hz = 4000000;
	ctlr->transfer_one_message = uctl_transfer_one_message;

	u->misc.minor = MISC_DYNAMIC_MINOR;
	u->misc.name = "spi-uctl";
	u->misc.fops = &uctl_fops;
	ret = misc_register(&u->misc);
	if (ret)
		goto err_ctlr;

	if (use_irq) {
		u->irq_domain = irq_domain_create_sim(NULL, 1);
		if (IS_ERR(u->irq_domain)) {
			ret = PTR_ERR(u->irq_domain);
			u->irq_domain = NULL;
			goto err_misc;
		}
		u->virq = irq_create_mapping(u->irq_domain, 0);
		if (!u->virq) {
			ret = -ENXIO;
			goto err_dom;
		}
	}

	ret = spi_register_controller(ctlr);
	if (ret)
		goto err_map;

	strscpy(bi.modalias, modalias, sizeof(bi.modalias));
	bi.bus_num = ctlr->bus_num;
	bi.irq = u->virq;
	u->spi = spi_new_device(ctlr, &bi);
	if (!u->spi) {
		ret = -ENODEV;
		goto err_reg;
	}
	dev_info(&pdev->dev, "spi%d.0 \"%s\" irq %d, bus served via /dev/%s\n",
		 ctlr->bus_num, modalias, u->virq, u->misc.name);
	return 0;

err_reg:
	misc_deregister(&u->misc);
	virq = u->virq;
	dom = u->irq_domain;
	spi_unregister_controller(ctlr);	/* drops the last ref: frees u */
	if (virq)
		irq_dispose_mapping(virq);
	if (dom)
		irq_domain_remove_sim(dom);
	goto err_pdev;
err_map:
	if (u->virq)
		irq_dispose_mapping(u->virq);
err_dom:
	if (u->irq_domain)
		irq_domain_remove_sim(u->irq_domain);
err_misc:
	misc_deregister(&u->misc);
err_ctlr:
	spi_controller_put(ctlr);
err_pdev:
	platform_device_unregister(pdev);
	return ret;
}

static void __exit uctl_exit(void)
{
	struct uctl *u = the_uctl;
	struct platform_device *pdev = u->pdev;
	struct irq_domain *dom = u->irq_domain;
	int virq = u->virq;

	misc_deregister(&u->misc);
	spi_unregister_device(u->spi);
	spi_unregister_controller(u->ctlr);	/* frees u */
	if (virq)
		irq_dispose_mapping(virq);
	if (dom)
		irq_domain_remove_sim(dom);
	platform_device_unregister(pdev);
}

module_init(uctl_init);
module_exit(uctl_exit);
MODULE_DESCRIPTION("SPI controller served by a userspace simulator");
MODULE_LICENSE("GPL");
