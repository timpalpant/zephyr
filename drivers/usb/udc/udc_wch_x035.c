/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief WCH CH32X035 USB full-speed device controller (USBFS) driver
 *
 * Each endpoint has one DMA address and one control register shared by both
 * directions. With RX and TX both enabled, the buffer holds the OUT packet in
 * its first 64 bytes and the IN packet in the next 64. Two endpoints differ:
 *
 *  - endpoint 0 uses a single 64-byte buffer for SETUP, OUT and IN;
 *  - endpoint 4 has no DMA address, its buffers follow the one of endpoint 0.
 *
 * Both directions of every endpoint are enabled in the mode registers from the
 * start, so the buffer layout never changes, and endpoints which are not in
 * use respond with STALL.
 *
 * The controller responds with NAK for as long as the transfer interrupt flag
 * is set (UC_INT_BUSY), so the interrupt handler owns the packet buffers and
 * can update the control register without racing against the bus. It does all
 * the data handling. Only SETUP is passed on to a work item, because
 * udc_setup_received() has to run in a thread.
 */

#include "udc_common.h"

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <hal_ch32fun.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(udc_wch_x035, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define DT_DRV_COMPAT wch_ch32x035_usbfs

/* Register offsets */
#define X035_BASE_CTRL 0x00
#define X035_UDEV_CTRL 0x01
#define X035_INT_EN    0x02
#define X035_DEV_ADDR  0x03
#define X035_MIS_ST    0x05
#define X035_INT_FG    0x06
#define X035_INT_ST    0x07
#define X035_RX_LEN    0x08
#define X035_UEP4_1_MOD 0x0c
#define X035_UEP2_3_MOD 0x0d
#define X035_UEP567_MOD 0x0e

/* The registers of endpoints 5 to 7 are 0x30 further on. */
#define X035_UEP_BANK(n)   ((n) > 4 ? 0x30 : 0)
#define X035_UEP_DMA(n)    (0x10 + X035_UEP_BANK(n) + 4 * (n))
#define X035_UEP_TX_LEN(n) (0x20 + X035_UEP_BANK(n) + 4 * (n))
#define X035_UEP_CTRL(n)   (0x22 + X035_UEP_BANK(n) + 4 * (n))

/* BASE_CTRL */
#define X035_UC_DMA_EN    BIT(0)
#define X035_UC_CLR_ALL   BIT(1)
#define X035_UC_RESET_SIE BIT(2)
#define X035_UC_INT_BUSY  BIT(3)
#define X035_UC_DEV_PU_EN BIT(5)

/* UDEV_CTRL */
#define X035_UD_PORT_EN BIT(0)
#define X035_UD_PD_DIS  BIT(7)

/* INT_EN and INT_FG */
#define X035_INT_BUS_RST  BIT(0)
#define X035_INT_TRANSFER BIT(1)
#define X035_INT_SUSPEND  BIT(2)
#define X035_INT_EN_SOF   BIT(7)

/* DEV_ADDR */
#define X035_ADDR_MASK BIT_MASK(7)

/* MIS_ST */
#define X035_MIS_SUSPEND BIT(2)

/* INT_ST */
#define X035_IS_ENDP_MASK   BIT_MASK(4)
#define X035_IS_TOKEN_MASK  (BIT(4) | BIT(5))
#define X035_IS_TOKEN_OUT   0x00
#define X035_IS_TOKEN_SOF   0x10
#define X035_IS_TOKEN_IN    0x20
#define X035_IS_TOKEN_SETUP 0x30
#define X035_IS_TOG_OK      BIT(6)

/* UEPn_CTRL: response and expected or transmitted data toggle */
#define X035_T_RES_MASK  0x03
#define X035_T_RES_ACK   0x00
#define X035_T_RES_NAK   0x02
#define X035_T_RES_STALL 0x03
#define X035_R_RES_MASK  0x0c
#define X035_R_RES_ACK   0x00
#define X035_R_RES_NAK   0x08
#define X035_R_RES_STALL 0x0c
#define X035_T_TOG       BIT(6)
#define X035_R_TOG       BIT(7)

#define X035_MPS     64U
#define X035_MAX_EPS 8U

/* D- is a floating input and D+ an input with pull-up, both in CFGXR. */
#define X035_CFGXR_USB_MASK 0x000000ffU
#define X035_CFGXR_USB      0x00000084U
#define X035_BSXR_DP_HIGH   BIT(1)

struct udc_wch_x035_config {
	mem_addr_t base;
	const struct device *clock_dev;
	const uint8_t *clock_ids;
	size_t num_clocks;
	size_t num_of_eps;
	struct udc_ep_config *ep_cfg_in;
	struct udc_ep_config *ep_cfg_out;
	/* Endpoint 0, then both directions of endpoint 4 */
	uint8_t *ep0_buf;
	/* Both directions of the endpoints 1, 2, 3, 5, 6 and 7 */
	uint8_t *ep_buf;
	void (*irq_enable_func)(const struct device *dev);
	void (*irq_disable_func)(const struct device *dev);
	bool vdd_5v;
};

struct udc_wch_x035_data {
	const struct device *dev;
	struct k_work setup_work;
	uint8_t setup[8];
	/* Length of the IN packet each endpoint is sending */
	uint8_t tx_len[X035_MAX_EPS];
	/*
	 * A SETUP packet is waiting for the work item. Control transfers
	 * queued until then belong to the previous request and must not start.
	 */
	bool setup_pending;
};

static uint8_t *x035_ep_buf(const struct udc_wch_x035_config *config, const uint8_t ep_idx)
{
	if (ep_idx == 0U) {
		return config->ep0_buf;
	}

	if (ep_idx == 4U) {
		return config->ep0_buf + X035_MPS;
	}

	return config->ep_buf + (ep_idx - (ep_idx < 4U ? 1U : 2U)) * 2U * X035_MPS;
}

static uint8_t *x035_ep_tx_buf(const struct udc_wch_x035_config *config, const uint8_t ep_idx)
{
	return x035_ep_buf(config, ep_idx) + (ep_idx == 0U ? 0U : X035_MPS);
}

/* Interrupts must be locked, the register is shared by both directions. */
static void x035_ep_ctrl(const struct device *dev, const uint8_t ep_idx,
			 const uint16_t mask, const uint16_t value)
{
	const struct udc_wch_x035_config *config = dev->config;
	const mem_addr_t reg = config->base + X035_UEP_CTRL(ep_idx);

	sys_write16((sys_read16(reg) & ~mask) | value, reg);
}

static void x035_ep_respond_nak(const struct device *dev, const struct udc_ep_config *const cfg)
{
	const uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		x035_ep_ctrl(dev, ep_idx, X035_T_RES_MASK, X035_T_RES_NAK);
	} else {
		x035_ep_ctrl(dev, ep_idx, X035_R_RES_MASK, X035_R_RES_NAK);
	}
}

static void x035_ep_respond_stall(const struct device *dev, const struct udc_ep_config *const cfg)
{
	const uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		x035_ep_ctrl(dev, ep_idx, X035_T_RES_MASK, X035_T_RES_STALL);
	} else {
		x035_ep_ctrl(dev, ep_idx, X035_R_RES_MASK, X035_R_RES_STALL);
	}
}

static void x035_ep_reset_toggle(const struct device *dev, const struct udc_ep_config *const cfg)
{
	x035_ep_ctrl(dev, USB_EP_GET_IDX(cfg->addr),
		     USB_EP_DIR_IS_IN(cfg->addr) ? X035_T_TOG : X035_R_TOG, 0);
}

static void x035_ep_flip_toggle(const struct device *dev, const struct udc_ep_config *const cfg)
{
	const struct udc_wch_x035_config *config = dev->config;
	const mem_addr_t reg = config->base + X035_UEP_CTRL(USB_EP_GET_IDX(cfg->addr));

	sys_write16(sys_read16(reg) ^ (USB_EP_DIR_IS_IN(cfg->addr) ? X035_T_TOG : X035_R_TOG), reg);
}

/* Load the next packet of an IN transfer and let the host fetch it. */
static void x035_tx_packet(const struct device *dev, struct udc_ep_config *const cfg,
			   struct net_buf *const buf)
{
	const struct udc_wch_x035_config *config = dev->config;
	struct udc_wch_x035_data *priv = udc_get_private(dev);
	const uint8_t ep_idx = USB_EP_GET_IDX(cfg->addr);
	const uint16_t len = MIN(buf->len, udc_mps_ep_size(cfg));

	memcpy(x035_ep_tx_buf(config, ep_idx), buf->data, len);
	priv->tx_len[ep_idx] = len;
	sys_write16(len, config->base + X035_UEP_TX_LEN(ep_idx));
	/* The packet must be in memory before the controller may send it. */
	barrier_dmem_fence_full();
	x035_ep_ctrl(dev, ep_idx, X035_T_RES_MASK, X035_T_RES_ACK);
}

/* Start the transfer at the head of the queue. Interrupts must be locked. */
static void x035_xfer_start(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_wch_x035_data *priv = udc_get_private(dev);
	struct net_buf *buf;

	if (udc_ep_is_busy(cfg) || cfg->stat.halted) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		return;
	}

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		if (priv->setup_pending) {
			return;
		}

		/* SETUP is always accepted and needs no preparation. */
		if (USB_EP_DIR_IS_OUT(cfg->addr) && udc_get_buf_info(buf)->setup) {
			return;
		}
	}

	udc_ep_set_busy(cfg, true);

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		x035_tx_packet(dev, cfg, buf);
	} else {
		x035_ep_ctrl(dev, USB_EP_GET_IDX(cfg->addr), X035_R_RES_MASK, X035_R_RES_ACK);
	}
}

/* Hand the finished transfer over and start the next one. */
static void x035_xfer_done(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct net_buf *buf;

	x035_ep_respond_nak(dev, cfg);
	udc_ep_set_busy(cfg, false);

	buf = udc_buf_get(cfg);
	if (buf != NULL) {
		if (USB_EP_GET_IDX(cfg->addr) == 0U && udc_get_buf_info(buf)->status) {
			/*
			 * The control transfer is over. Leave endpoint 0 ready
			 * to receive, as it is after a bus reset.
			 */
			x035_ep_ctrl(dev, 0, X035_R_RES_MASK, X035_R_RES_ACK);
		}

		udc_submit_ep_event(dev, buf, 0);
	}

	x035_xfer_start(dev, cfg);
}

static void x035_isr_setup(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	struct udc_wch_x035_data *priv = udc_get_private(dev);

	memcpy(priv->setup, config->ep0_buf, sizeof(priv->setup));
	priv->setup_pending = true;

	/* Data and status stages both begin with DATA1. */
	x035_ep_ctrl(dev, 0, X035_T_RES_MASK | X035_R_RES_MASK,
		     X035_T_TOG | X035_T_RES_NAK | X035_R_TOG | X035_R_RES_NAK);

	k_work_submit_to_queue(udc_get_work_q(), &priv->setup_work);
}

static void x035_isr_in(const struct device *dev, const uint8_t ep_idx)
{
	struct udc_wch_x035_data *priv = udc_get_private(dev);
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_EP_DIR_IN | ep_idx);
	struct net_buf *buf;

	if (cfg == NULL || !udc_ep_is_busy(cfg)) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		x035_ep_respond_nak(dev, cfg);
		udc_ep_set_busy(cfg, false);
		return;
	}

	x035_ep_flip_toggle(dev, cfg);
	net_buf_pull(buf, priv->tx_len[ep_idx]);

	if (buf->len > 0U) {
		x035_tx_packet(dev, cfg, buf);
		return;
	}

	if (udc_ep_buf_has_zlp(buf)) {
		udc_ep_buf_clear_zlp(buf);
		x035_tx_packet(dev, cfg, buf);
		return;
	}

	x035_xfer_done(dev, cfg);
}

static void x035_isr_out(const struct device *dev, const uint8_t ep_idx, const bool toggle_ok)
{
	const struct udc_wch_x035_config *config = dev->config;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, USB_EP_DIR_OUT | ep_idx);
	const uint16_t mps = cfg != NULL ? udc_mps_ep_size(cfg) : 0U;
	struct net_buf *buf;
	uint16_t len;

	/* Without the expected toggle this is a repeat of the last packet. */
	if (cfg == NULL || !udc_ep_is_busy(cfg) || !toggle_ok) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		x035_ep_respond_nak(dev, cfg);
		udc_ep_set_busy(cfg, false);
		return;
	}

	x035_ep_flip_toggle(dev, cfg);

	len = MIN(sys_read16(config->base + X035_RX_LEN), X035_MPS);
	net_buf_add_mem(buf, x035_ep_buf(config, ep_idx), MIN(len, net_buf_tailroom(buf)));

	/* A short packet or a full buffer ends the transfer. */
	if (len < mps || net_buf_tailroom(buf) < mps) {
		x035_xfer_done(dev, cfg);
	}
}

static void x035_isr_transfer(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	const uint8_t status = sys_read8(config->base + X035_INT_ST);
	const uint8_t ep_idx = status & X035_IS_ENDP_MASK;

	switch (status & X035_IS_TOKEN_MASK) {
	case X035_IS_TOKEN_SETUP:
		x035_isr_setup(dev);
		break;
	case X035_IS_TOKEN_IN:
		x035_isr_in(dev, ep_idx);
		break;
	case X035_IS_TOKEN_OUT:
		x035_isr_out(dev, ep_idx, (status & X035_IS_TOG_OK) != 0U);
		break;
	case X035_IS_TOKEN_SOF:
		udc_submit_sof_event(dev);
		break;
	default:
		break;
	}
}

/* Back to address 0, with only endpoint 0 responding. */
static void x035_bus_reset(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	struct udc_wch_x035_data *priv = udc_get_private(dev);

	sys_write8(0, config->base + X035_DEV_ADDR);
	priv->setup_pending = false;

	for (uint8_t i = 0U; i < config->num_of_eps; i++) {
		udc_ep_set_busy(&config->ep_cfg_in[i], false);
		udc_ep_set_busy(&config->ep_cfg_out[i], false);
		sys_write16(i == 0U ? X035_T_RES_NAK | X035_R_RES_ACK
				    : X035_T_RES_STALL | X035_R_RES_STALL,
			    config->base + X035_UEP_CTRL(i));
	}
}

static void udc_wch_x035_isr(const void *arg)
{
	const struct device *dev = arg;
	const struct udc_wch_x035_config *config = dev->config;
	const uint8_t flags = sys_read8(config->base + X035_INT_FG);

	if ((flags & X035_INT_TRANSFER) != 0U) {
		x035_isr_transfer(dev);
	}

	if ((flags & X035_INT_BUS_RST) != 0U) {
		x035_bus_reset(dev);
		udc_submit_event(dev, UDC_EVT_RESET, 0);
	}

	/* Write 1 to clear. This also ends the automatic NAK. */
	sys_write8(flags, config->base + X035_INT_FG);

	if ((flags & X035_INT_SUSPEND) != 0U) {
		/* Raised on suspend and on resume, the status tells which. */
		const bool suspended =
			(sys_read8(config->base + X035_MIS_ST) & X035_MIS_SUSPEND) != 0U;

		if (suspended != udc_is_suspended(dev)) {
			udc_set_suspended(dev, suspended);
			udc_submit_event(dev, suspended ? UDC_EVT_SUSPEND : UDC_EVT_RESUME, 0);
		}
	}
}

static void x035_setup_work_handler(struct k_work *work)
{
	struct udc_wch_x035_data *priv = CONTAINER_OF(work, struct udc_wch_x035_data, setup_work);
	const struct device *dev = priv->dev;
	uint8_t setup[sizeof(priv->setup)];
	unsigned int key;
	bool pending;

	/* Holding the lock keeps stale control transfers from being queued. */
	udc_lock_internal(dev, K_FOREVER);

	key = irq_lock();
	pending = priv->setup_pending;
	memcpy(setup, priv->setup, sizeof(setup));
	irq_unlock(key);

	if (pending) {
		/*
		 * Drops what is left of the previous request. Endpoint 0
		 * responds with NAK and setup_pending is still set, so none of
		 * it can be in progress.
		 */
		udc_setup_received(dev, setup);

		key = irq_lock();
		/* Another SETUP may have arrived, its work item clears it. */
		if ((k_work_busy_get(work) & K_WORK_QUEUED) == 0) {
			priv->setup_pending = false;
		}
		irq_unlock(key);
	}

	udc_unlock_internal(dev);
}

static int udc_wch_x035_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
				   struct net_buf *buf)
{
	unsigned int key;

	udc_buf_put(cfg, buf);

	key = irq_lock();
	x035_xfer_start(dev, cfg);
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	key = irq_lock();
	if (!cfg->stat.halted && udc_ep_is_busy(cfg)) {
		x035_ep_respond_nak(dev, cfg);
	}
	udc_ep_set_busy(cfg, false);
	udc_ep_cancel_queued(dev, cfg);
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	key = irq_lock();
	udc_ep_set_busy(cfg, false);
	x035_ep_reset_toggle(dev, cfg);
	x035_ep_respond_nak(dev, cfg);
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	key = irq_lock();
	udc_ep_set_busy(cfg, false);
	x035_ep_respond_stall(dev, cfg);
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_wch_x035_data *priv = udc_get_private(dev);
	unsigned int key;

	key = irq_lock();
	if (USB_EP_GET_IDX(cfg->addr) != 0U) {
		cfg->stat.halted = true;
		udc_ep_set_busy(cfg, false);
		x035_ep_respond_stall(dev, cfg);
	} else if (!priv->setup_pending) {
		/* Protocol stall in either direction, until the next SETUP */
		x035_ep_ctrl(dev, 0, X035_T_RES_MASK | X035_R_RES_MASK,
			     X035_T_RES_STALL | X035_R_RES_STALL);
	}
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	unsigned int key;

	if (USB_EP_GET_IDX(cfg->addr) == 0U) {
		return 0;
	}

	key = irq_lock();
	cfg->stat.halted = false;
	udc_ep_set_busy(cfg, false);
	x035_ep_reset_toggle(dev, cfg);
	x035_ep_respond_nak(dev, cfg);
	x035_xfer_start(dev, cfg);
	irq_unlock(key);

	return 0;
}

static int udc_wch_x035_set_address(const struct device *dev, const uint8_t addr)
{
	const struct udc_wch_x035_config *config = dev->config;

	sys_write8(addr & X035_ADDR_MASK, config->base + X035_DEV_ADDR);

	return 0;
}

static enum udc_bus_speed udc_wch_x035_device_speed(const struct device *dev)
{
	ARG_UNUSED(dev);

	return UDC_BUS_SPEED_FS;
}

/* Connect the transceiver to its pins, with the pull-up on D+. */
static void x035_phy_enable(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	unsigned int key;
	uint32_t ctlr;

	key = irq_lock();
	GPIOC->CFGXR = (GPIOC->CFGXR & ~X035_CFGXR_USB_MASK) | X035_CFGXR_USB;
	GPIOC->BSXR = X035_BSXR_DP_HIGH;

	ctlr = AFIO->CTLR & ~(UDP_PUE_MASK | UDM_PUE_MASK | USB_PHY_V33);
	if (config->vdd_5v) {
		ctlr |= UDP_PUE_10K;
	} else {
		ctlr |= USB_PHY_V33 | UDP_PUE_1K5;
	}
	AFIO->CTLR = ctlr | USB_IOEN;
	irq_unlock(key);
}

static void x035_phy_disable(void)
{
	unsigned int key;

	key = irq_lock();
	AFIO->CTLR &= ~(UDP_PUE_MASK | UDM_PUE_MASK | USB_IOEN);
	irq_unlock(key);
}

static int udc_wch_x035_enable(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	const mem_addr_t base = config->base;

	/* Endpoints 1 to 3 have a nibble each and 5 to 7 two bits each. */
	static const struct {
		uint8_t reg;
		uint8_t rx_tx_en;
	} ep_mode[X035_MAX_EPS] = {
		[1] = {X035_UEP4_1_MOD, 0xc0}, [2] = {X035_UEP2_3_MOD, 0x0c},
		[3] = {X035_UEP2_3_MOD, 0xc0}, [4] = {X035_UEP4_1_MOD, 0x0c},
		[5] = {X035_UEP567_MOD, 0x03}, [6] = {X035_UEP567_MOD, 0x0c},
		[7] = {X035_UEP567_MOD, 0x30},
	};
	uint8_t int_en = X035_INT_TRANSFER | X035_INT_BUS_RST | X035_INT_SUSPEND;

	sys_write8(X035_UC_RESET_SIE | X035_UC_CLR_ALL, base + X035_BASE_CTRL);
	k_busy_wait(10);
	sys_write8(0, base + X035_BASE_CTRL);

	sys_write8(0, base + X035_UEP4_1_MOD);
	sys_write8(0, base + X035_UEP2_3_MOD);
	sys_write8(0, base + X035_UEP567_MOD);

	for (uint8_t i = 0U; i < config->num_of_eps; i++) {
		if (i != 4U) {
			sys_write32(POINTER_TO_UINT(x035_ep_buf(config, i)),
				    base + X035_UEP_DMA(i));
		}

		if (i != 0U) {
			const mem_addr_t reg = base + ep_mode[i].reg;

			sys_write8(sys_read8(reg) | ep_mode[i].rx_tx_en, reg);
		}
	}

	x035_bus_reset(dev);

	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF)) {
		int_en |= X035_INT_EN_SOF;
	}

	sys_write8(0xff, base + X035_INT_FG);
	sys_write8(int_en, base + X035_INT_EN);
	sys_write8(X035_UD_PD_DIS | X035_UD_PORT_EN, base + X035_UDEV_CTRL);
	config->irq_enable_func(dev);

	x035_phy_enable(dev);
	sys_write8(X035_UC_DEV_PU_EN | X035_UC_INT_BUSY | X035_UC_DMA_EN, base + X035_BASE_CTRL);

	return 0;
}

static int udc_wch_x035_disable(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;

	config->irq_disable_func(dev);
	x035_phy_disable();
	sys_write8(0, config->base + X035_INT_EN);
	sys_write8(0, config->base + X035_UDEV_CTRL);
	sys_write8(X035_UC_RESET_SIE | X035_UC_CLR_ALL, config->base + X035_BASE_CTRL);
	k_busy_wait(10);
	sys_write8(0, config->base + X035_BASE_CTRL);

	return 0;
}

static int udc_wch_x035_init(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	int err;

	for (size_t i = 0; i < config->num_clocks; i++) {
		err = clock_control_on(config->clock_dev,
				       (clock_control_subsys_t)(uintptr_t)config->clock_ids[i]);
		if (err != 0) {
			LOG_ERR("Failed to enable clock %u", config->clock_ids[i]);
			return err;
		}
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, X035_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, X035_MPS, 0)) {
		LOG_ERR("Failed to enable control endpoint");
		return -EIO;
	}

	return 0;
}

static int udc_wch_x035_shutdown(const struct device *dev)
{
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	return 0;
}

static int x035_register_ep(const struct device *dev, struct udc_ep_config *const cfg,
			    const uint8_t addr)
{
	cfg->addr = addr;
	cfg->caps.mps = X035_MPS;

	if (USB_EP_DIR_IS_IN(addr)) {
		cfg->caps.in = 1;
	} else {
		cfg->caps.out = 1;
	}

	if (USB_EP_GET_IDX(addr) == 0U) {
		cfg->caps.control = 1;
	} else {
		cfg->caps.bulk = 1;
		cfg->caps.interrupt = 1;
	}

	return udc_register_ep(dev, cfg);
}

static int udc_wch_x035_preinit(const struct device *dev)
{
	const struct udc_wch_x035_config *config = dev->config;
	struct udc_wch_x035_data *priv = udc_get_private(dev);
	struct udc_data *data = dev->data;
	int err;

	k_mutex_init(&data->mutex);
	k_work_init(&priv->setup_work, x035_setup_work_handler);
	priv->dev = dev;

	data->caps.mps0 = UDC_MPS0_64;

	for (uint8_t i = 0U; i < config->num_of_eps; i++) {
		err = x035_register_ep(dev, &config->ep_cfg_out[i], USB_EP_DIR_OUT | i);
		if (err == 0) {
			err = x035_register_ep(dev, &config->ep_cfg_in[i], USB_EP_DIR_IN | i);
		}

		if (err != 0) {
			LOG_ERR("Failed to register endpoint %u", i);
			return err;
		}
	}

	return 0;
}

static void udc_wch_x035_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_wch_x035_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_wch_x035_api = {
	.lock = udc_wch_x035_lock,
	.unlock = udc_wch_x035_unlock,
	.device_speed = udc_wch_x035_device_speed,
	.init = udc_wch_x035_init,
	.enable = udc_wch_x035_enable,
	.disable = udc_wch_x035_disable,
	.shutdown = udc_wch_x035_shutdown,
	.set_address = udc_wch_x035_set_address,
	.ep_enable = udc_wch_x035_ep_enable,
	.ep_disable = udc_wch_x035_ep_disable,
	.ep_set_halt = udc_wch_x035_ep_set_halt,
	.ep_clear_halt = udc_wch_x035_ep_clear_halt,
	.ep_enqueue = udc_wch_x035_ep_enqueue,
	.ep_dequeue = udc_wch_x035_ep_dequeue,
};

#define X035_NUM_EPS(n) DT_INST_PROP(n, num_bidir_endpoints)

/* Endpoint 4 takes its two buffers from ep0_buf instead of ep_buf. */
#define X035_EP0_BUF_SIZE(n) ((X035_NUM_EPS(n) > 4 ? 3 : 1) * X035_MPS)
#define X035_EP_BUF_SIZE(n)                                                                        \
	((X035_NUM_EPS(n) - (X035_NUM_EPS(n) > 4 ? 2 : 1)) * 2 * X035_MPS)

#define X035_CLOCK_ID(node_id, prop, idx) DT_CLOCKS_CELL_BY_IDX(node_id, idx, id)

#define UDC_WCH_X035_DEFINE(n)                                                                     \
	BUILD_ASSERT(IN_RANGE(X035_NUM_EPS(n), 2, X035_MAX_EPS));                                  \
                                                                                                   \
	static void udc_wch_x035_irq_enable_##n(const struct device *dev)                          \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(n), 0, udc_wch_x035_isr, DEVICE_DT_INST_GET(n), 0);       \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static void udc_wch_x035_irq_disable_##n(const struct device *dev)                         \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		irq_disable(DT_INST_IRQN(n));                                                      \
	}                                                                                          \
                                                                                                   \
	static struct udc_ep_config ep_cfg_out_##n[X035_NUM_EPS(n)];                               \
	static struct udc_ep_config ep_cfg_in_##n[X035_NUM_EPS(n)];                                \
	static uint8_t ep0_buf_##n[X035_EP0_BUF_SIZE(n)] __aligned(4);                             \
	static uint8_t ep_buf_##n[X035_EP_BUF_SIZE(n)] __aligned(4);                               \
	static const uint8_t clock_ids_##n[] = {                                                   \
		DT_INST_FOREACH_PROP_ELEM_SEP(n, clocks, X035_CLOCK_ID, (,))};                     \
                                                                                                   \
	static const struct udc_wch_x035_config udc_wch_x035_config_##n = {                        \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_ids = clock_ids_##n,                                                        \
		.num_clocks = ARRAY_SIZE(clock_ids_##n),                                           \
		.num_of_eps = X035_NUM_EPS(n),                                                     \
		.ep_cfg_in = ep_cfg_in_##n,                                                        \
		.ep_cfg_out = ep_cfg_out_##n,                                                      \
		.ep0_buf = ep0_buf_##n,                                                            \
		.ep_buf = ep_buf_##n,                                                              \
		.irq_enable_func = udc_wch_x035_irq_enable_##n,                                    \
		.irq_disable_func = udc_wch_x035_irq_disable_##n,                                  \
		.vdd_5v = DT_INST_PROP(n, wch_vdd_5v),                                             \
	};                                                                                         \
                                                                                                   \
	static struct udc_wch_x035_data udc_priv_##n;                                              \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_priv_##n,                                                             \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_wch_x035_preinit, NULL, &udc_data_##n,                        \
			      &udc_wch_x035_config_##n, POST_KERNEL,                               \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_wch_x035_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_WCH_X035_DEFINE)
