/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ported from AMD Xilinx USBPSU (xusbpsu_endpoint.c, xusbpsu_ep0handler.c,
 * xusbpsu_ephandler.c, xusbpsu_controltransfers.c, xusbpsu_command.c).
 */

#include <errno.h>
#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "../udc/udc_common.h"

#include "dwc3_gadget_ep.h"
#include "dwc3_regs.h"

LOG_MODULE_DECLARE(dwc3_gadget, CONFIG_USB_DWC3_CORE_LOG_LEVEL);

static void dwc3_gadget_ep0_stall_restart(struct dwc3_gadget_port *port);
static int dwc3_gadget_recv_setup(struct dwc3_gadget_port *port);

static bool dwc3_gadget_ep0_may_arm_setup(const struct dwc3_gadget_port *port)
{
	if (port->ep0_state != DWC3_GADGET_EP0_SETUP) {
		return false;
	}

	if ((port->eps[0].ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return false;
	}

	if ((port->eps[1].ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return false;
	}

	return (port->eps[0].ep_status & DWC3_GADGET_EP_ENABLED) != 0U;
}

static void dwc3_gadget_ep0_arm_setup_work(struct k_work *work)
{
	struct dwc3_gadget_port *port = CONTAINER_OF(work, struct dwc3_gadget_port, ep0_arm_setup_work);

	if (!dwc3_gadget_ep0_may_arm_setup(port)) {
		port->ep0_setup_arm_pending = true;
		return;
	}

	port->ep0_setup_arm_pending = false;
	(void)dwc3_gadget_recv_setup(port);
}

static void dwc3_gadget_ep0_schedule_arm_setup(struct dwc3_gadget_port *port)
{
	if (dwc3_gadget_ep0_may_arm_setup(port)) {
		port->ep0_setup_arm_pending = false;
		(void)dwc3_gadget_recv_setup(port);
		return;
	}

	port->ep0_setup_arm_pending = true;
	k_work_submit(&port->ep0_arm_setup_work);
}

static inline uint32_t dwc3_readl(mm_reg_t base, uint32_t offset)
{
	return sys_read32(base + offset);
}

static inline void dwc3_writel(mm_reg_t base, uint32_t offset, uint32_t val)
{
	sys_write32(val, base + offset);
}

static int dwc3_wait_clear(mm_reg_t base, uint32_t offset, uint32_t mask, int timeout_us)
{
	while ((dwc3_readl(base, offset) & mask) != 0U && timeout_us > 0) {
		k_busy_wait(1);
		timeout_us--;
	}

	return (timeout_us > 0) ? 0 : -ETIMEDOUT;
}

static struct dwc3_gadget_ep_params *dwc3_gadget_get_ep_params(struct dwc3_gadget_port *port)
{
	port->ep_params.param0 = 0U;
	port->ep_params.param1 = 0U;
	port->ep_params.param2 = 0U;

	return &port->ep_params;
}

static void dwc3_trb_set_buffer(struct dwc3_gadget_trb *trb, const void *buf)
{
	uint64_t addr = (uint64_t)(uintptr_t)buf;

	trb->buffer_ptr_lo = (uint32_t)addr;
	trb->buffer_ptr_hi = (uint32_t)(addr >> 32);
}

static void dwc3_gadget_trb_cmd_params(struct dwc3_gadget_ep_params *params,
				     const struct dwc3_gadget_trb *trb)
{
	uint64_t dma = (uint64_t)(uintptr_t)trb;

	params->param0 = (uint32_t)(dma >> 32);
	params->param1 = (uint32_t)dma;
}

static int dwc3_gadget_send_ep_cmd(struct dwc3_gadget_port *port, uint8_t usb_ep_num,
				   uint8_t dir, uint32_t cmd,
				   struct dwc3_gadget_ep_params *params)
{
	uint32_t phy = dwc3_gadget_phy_ep(usb_ep_num, dir);
	mm_reg_t base = port->base;
	int ret;

	dwc3_writel(base, DWC3_DEPCMDPAR0(phy), params->param0);
	dwc3_writel(base, DWC3_DEPCMDPAR1(phy), params->param1);
	dwc3_writel(base, DWC3_DEPCMDPAR2(phy), params->param2);
	dwc3_writel(base, DWC3_DEPCMD(phy), cmd | DWC3_DEPCMD_CMDACT);

	ret = dwc3_wait_clear(base, DWC3_DEPCMD(phy), DWC3_DEPCMD_CMDACT, 500);

	return ret;
}

static uint8_t dwc3_gadget_ep_get_rsc_idx(struct dwc3_gadget_port *port, uint8_t usb_ep_num,
					  uint8_t dir)
{
	uint32_t phy = dwc3_gadget_phy_ep(usb_ep_num, dir);
	uint32_t reg = dwc3_readl(port->base, DWC3_DEPCMD(phy));

	return (uint8_t)DWC3_DEPCMD_GET_RSC_IDX(reg);
}

static struct dwc3_gadget_ep *dwc3_gadget_ep_from_cfg(struct dwc3_gadget_port *port,
						      struct udc_ep_config *const cfg)
{
	uint8_t num = USB_EP_GET_IDX(cfg->addr);
	uint8_t dir = USB_EP_DIR_IS_IN(cfg->addr) ? DWC3_GADGET_EP_DIR_IN :
						    DWC3_GADGET_EP_DIR_OUT;
	uint8_t phy = dwc3_gadget_phy_ep(num, dir);

	if (phy >= DWC3_GADGET_PHY_EPS_MAX) {
		return NULL;
	}

	return &port->eps[phy];
}

static int dwc3_gadget_start_ep_config(struct dwc3_gadget_port *port, uint8_t usb_ep_num,
					 uint8_t dir)
{
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	uint32_t cmd;
	uint8_t phy = dwc3_gadget_phy_ep(usb_ep_num, dir);

	if (phy != 1U) {
		cmd = DWC3_DEPCMD_DEPSTARTCFG;
		if (phy > 1U) {
			if (port->is_config_done) {
				return 0;
			}
			port->is_config_done = true;
			cmd |= DWC3_DEPCMD_PARAM(2U);
		}

		return dwc3_gadget_send_ep_cmd(port, 0U, DWC3_GADGET_EP_DIR_OUT, cmd, params);
	}

	return 0;
}

static int dwc3_gadget_set_ep_config(struct dwc3_gadget_port *port, struct dwc3_gadget_ep *ep,
				     uint32_t action)
{
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);

	params->param0 = DWC3_DEPCFG_EP_TYPE(ep->type) | DWC3_DEPCFG_MAX_PACKET_SIZE(ep->maxsize);
	params->param0 |= action;
	params->param1 = DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN;
	params->param1 |= DWC3_DEPCFG_EP_NUMBER(ep->phy_ep_num);

	if (ep->dir != DWC3_GADGET_EP_DIR_OUT) {
		params->param0 |= DWC3_DEPCFG_FIFO_NUMBER((uint32_t)ep->phy_ep_num >> 1U);
	}

	return dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir,
				       DWC3_DEPCMD_SETEPCONFIG, params);
}

static int dwc3_gadget_set_xfer_resource(struct dwc3_gadget_port *port, struct dwc3_gadget_ep *ep)
{
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);

	params->param0 = DWC3_DEPXFERCFG_NUM_XFER_RES(1U);

	return dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir,
				       DWC3_DEPCMD_SETTRANSFRESOURCE, params);
}

static int dwc3_gadget_ep_hw_enable(struct dwc3_gadget_port *port, struct dwc3_gadget_ep *ep)
{
	uint32_t reg;
	int ret;

	if ((ep->ep_status & DWC3_GADGET_EP_ENABLED) == 0U) {
		ret = dwc3_gadget_start_ep_config(port, ep->usb_ep_num, ep->dir);
		if (ret != 0) {
			return ret;
		}
	}

	ret = dwc3_gadget_set_ep_config(port, ep, DWC3_DEPCFG_ACTION_INIT);
	if (ret != 0) {
		return ret;
	}

	if ((ep->ep_status & DWC3_GADGET_EP_ENABLED) == 0U) {
		ret = dwc3_gadget_set_xfer_resource(port, ep);
		if (ret != 0) {
			return ret;
		}

		ep->ep_status |= DWC3_GADGET_EP_ENABLED;

		reg = dwc3_readl(port->base, DWC3_DALEPENA);
		reg |= DWC3_DALEPENA_EP(ep->phy_ep_num);
		dwc3_writel(port->base, DWC3_DALEPENA, reg);
	}

	return 0;
}

static void dwc3_gadget_stop_transfer(struct dwc3_gadget_port *port, struct dwc3_gadget_ep *ep,
				      bool force)
{
	struct dwc3_gadget_ep_params *params;
	uint32_t cmd;

	if (ep->resource_index == 0U) {
		return;
	}

	params = dwc3_gadget_get_ep_params(port);
	cmd = DWC3_DEPCMD_ENDTRANSFER;
	if (force) {
		cmd |= DWC3_DEPCMD_HIPRI_FORCERM;
	}
	cmd |= DWC3_DEPCMD_CMDIOC;
	cmd |= DWC3_DEPCMD_PARAM(ep->resource_index);

	(void)dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir, cmd, params);
	if (force) {
		ep->resource_index = 0U;
	}

	ep->ep_status &= ~DWC3_GADGET_EP_BUSY;
	k_busy_wait(100);
}

static void dwc3_gadget_ep0_quiesce(struct dwc3_gadget_port *port)
{
	dwc3_gadget_stop_transfer(port, &port->eps[0], true);
	dwc3_gadget_stop_transfer(port, &port->eps[1], true);
	port->eps[0].ep_status &= ~DWC3_GADGET_EP_BUSY;
	port->eps[1].ep_status &= ~DWC3_GADGET_EP_BUSY;
	port->eps[0].resource_index = 0U;
	port->eps[1].resource_index = 0U;
}

static void dwc3_gadget_select_setup_dma(struct dwc3_gadget_port *port)
{
	port->setup_dma = port->setup_buf;
	port->setup_dma_len = 64U;
}

static uint32_t dwc3_gadget_trb_bytes_done(const struct dwc3_gadget_trb *trb, uint32_t req_bytes,
					   bool is_in)
{
	uint32_t residue = trb->size & DWC3_TRB_SIZE_MASK;
	uint32_t trbsts = DWC3_TRB_SIZE_TRBSTS(trb->size);
	uint32_t done;

	if (trbsts == DWC3_TRBSTS_SETUP_PENDING) {
		return UINT32_MAX;
	}

	if (residue == 0U) {
		return req_bytes;
	}

	if (residue > req_bytes) {
		return req_bytes;
	}

	done = req_bytes - residue;

	/*
	 * Versal / USBPSU may leave residue == programmed length on a
	 * successful IN/OUT while clearing HWO (no decrement in TRB size).
	 */
	if (done == 0U && req_bytes != 0U && trbsts == DWC3_TRBSTS_OK &&
	    (trb->ctrl & DWC3_TRB_CTRL_HWO) == 0U) {
		return req_bytes;
	}

	/*
	 * XFERCOMPLETE can arrive before TRB write-back (HWO/residue) on Versal.
	 * Trust the event for EP0/IN when residue still equals length.
	 */
	if (done == 0U && is_in && req_bytes != 0U) {
		return req_bytes;
	}

	return done;
}

static int dwc3_gadget_recv_setup(struct dwc3_gadget_port *port)
{
	struct dwc3_gadget_ep *ep = &port->eps[0];
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	int ret;

	/* Linux dwc3_ep0_out_start / dwc3_ep0_start_trans: no ENDTRANSFER here. */
	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return 0;
	}

	dwc3_gadget_select_setup_dma(port);

	dwc3_trb_set_buffer(trb, port->setup_dma);
	trb->size = DWC3_TRB_SIZE_LENGTH(8U);
	trb->ctrl = DWC3_TRBCTL_CONTROL_SETUP;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC |
		     DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));
	sys_cache_data_flush_range(port->setup_dma, port->setup_dma_len);

	dwc3_gadget_trb_cmd_params(params, trb);

	port->ep0_state = DWC3_GADGET_EP0_SETUP;
	port->is_three_stage = false;

	ret = dwc3_gadget_send_ep_cmd(port, 0U, DWC3_GADGET_EP_DIR_OUT,
				      DWC3_DEPCMD_STARTTRANSFER, params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status |= DWC3_GADGET_EP_BUSY;
	ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, 0U, DWC3_GADGET_EP_DIR_OUT);
	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_COMPLETE;

	return 0;
}

static int dwc3_gadget_ep0_start_status(struct dwc3_gadget_port *port, uint8_t phy_epnum)
{
	struct dwc3_gadget_ep *ep;
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	uint32_t type;
	uint8_t dir;
	uint8_t phy;
	int ret;

	dir = port->control_dir == DWC3_GADGET_EP_DIR_IN ? DWC3_GADGET_EP_DIR_OUT :
							   DWC3_GADGET_EP_DIR_IN;
	phy = dwc3_gadget_phy_ep(0U, dir);
	ep = &port->eps[phy];

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return -EBUSY;
	}

	if (port->ep0_state == DWC3_GADGET_EP0_STATUS) {
		return -EBUSY;
	}

	type = port->is_three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 : DWC3_TRBCTL_CONTROL_STATUS2;

	dwc3_trb_set_buffer(trb, port->setup_buf);
	trb->size = DWC3_TRB_SIZE_LENGTH(0U);
	trb->ctrl = type;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC |
		     DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));

	dwc3_gadget_trb_cmd_params(params, trb);

	port->ep0_state = DWC3_GADGET_EP0_STATUS;

	ARG_UNUSED(phy_epnum);

	ret = dwc3_gadget_send_ep_cmd(port, 0U, dir, DWC3_DEPCMD_STARTTRANSFER, params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status |= DWC3_GADGET_EP_BUSY;
	ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, 0U, dir);
	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_COMPLETE;

	{
		uint8_t ep_addr = port->control_dir == DWC3_GADGET_EP_DIR_IN ? USB_CONTROL_EP_OUT :
									       USB_CONTROL_EP_IN;
		struct udc_ep_config *cfg = udc_get_ep_cfg(port->dev, ep_addr);

		if (cfg != NULL) {
			udc_ep_set_busy(cfg, true);
		}
	}

	return 0;
}

static int dwc3_gadget_ep0_start_data(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg,
				      struct net_buf *const buf)
{
	struct dwc3_gadget_ep *ep;
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	uint32_t size;
	uint8_t dir;
	int ret;

	dir = USB_EP_DIR_IS_IN(cfg->addr) ? DWC3_GADGET_EP_DIR_IN : DWC3_GADGET_EP_DIR_OUT;
	ep = &port->eps[dwc3_gadget_phy_ep(0U, dir)];

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return -EBUSY;
	}

	if (port->ep0_state != DWC3_GADGET_EP0_SETUP) {
		return -EBUSY;
	}

	if (dir == DWC3_GADGET_EP_DIR_IN && buf->len == 0U) {
		LOG_ERR("EP0 IN transfer with zero-length buffer");
		return -EINVAL;
	}

	ep->req_bytes = buf->len;
	size = buf->len;
	ep->bytes_xfed = 0U;
	ep->buffer_ptr = buf->data;
	ep->unaligned_tx = false;

	LOG_DBG("EP0 %s data start len %u", dir == DWC3_GADGET_EP_DIR_IN ? "IN" : "OUT", buf->len);

	if (dir == DWC3_GADGET_EP_DIR_OUT && (size % ep->maxsize) != 0U) {
		size = ROUND_UP(size, ep->maxsize);
		ep->unaligned_tx = true;
	}

	dwc3_trb_set_buffer(trb, buf->data);
	trb->size = DWC3_TRB_SIZE_LENGTH(size);
	trb->ctrl = DWC3_TRBCTL_CONTROL_DATA;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC |
		     DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));
	if (dir == DWC3_GADGET_EP_DIR_IN) {
		sys_cache_data_flush_range(buf->data, buf->len);
	} else {
		sys_cache_data_invd_range(buf->data, size);
	}

	dwc3_gadget_trb_cmd_params(params, trb);

	port->ep0_state = DWC3_GADGET_EP0_DATA;

	ret = dwc3_gadget_send_ep_cmd(port, 0U, dir, DWC3_DEPCMD_STARTTRANSFER, params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status |= DWC3_GADGET_EP_BUSY;
	ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, 0U, dir);
	udc_ep_set_busy(cfg, true);
	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_COMPLETE;

	return 0;
}

static int dwc3_gadget_bulk_start(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg,
				  struct net_buf *const buf)
{
	struct dwc3_gadget_ep *ep = dwc3_gadget_ep_from_cfg(port, cfg);
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb;
	uint32_t size;
	uint32_t cmd;
	uint8_t dir;
	int ret;

	if (ep == NULL) {
		return -EINVAL;
	}

	dir = ep->dir;
	ep->req_bytes = USB_EP_DIR_IS_IN(cfg->addr) ? buf->len : buf->size;
	size = ep->req_bytes;
	ep->bytes_xfed = 0U;
	ep->buffer_ptr = buf->data;
	ep->unaligned_tx = false;

	if (dir == DWC3_GADGET_EP_DIR_OUT && ((size % ep->maxsize) != 0U)) {
		size = ROUND_UP(size, ep->maxsize);
		ep->unaligned_tx = true;
	}

	trb = &ep->trb;
	dwc3_trb_set_buffer(trb, buf->data);
	trb->size = size & DWC3_TRB_SIZE_MASK;
	trb->ctrl = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_LST;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));
	if (dir == DWC3_GADGET_EP_DIR_IN) {
		sys_cache_data_flush_range(buf->data, buf->len);
	} else {
		sys_cache_data_invd_range(buf->data, size);
	}

	dwc3_gadget_trb_cmd_params(params, trb);

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		cmd = DWC3_DEPCMD_UPDATETRANSFER;
		cmd |= DWC3_DEPCMD_PARAM(ep->resource_index);
	} else {
		cmd = DWC3_DEPCMD_STARTTRANSFER;
	}

	ret = dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir, cmd, params);
	if (ret != 0) {
		return ret;
	}

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) == 0U) {
		ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, ep->usb_ep_num, ep->dir);
		ep->ep_status |= DWC3_GADGET_EP_BUSY;
	}

	udc_ep_set_busy(cfg, true);

	return 0;
}

static int dwc3_gadget_ep0_try_start_status(struct dwc3_gadget_port *port)
{
	struct udc_ep_config *cfg;
	struct net_buf *buf;
	struct udc_buf_info *bi;
	uint8_t status_ep;
	uint8_t phy;
	int ret;

	if (port->ep0_next_event != DWC3_GADGET_EP0_NEXT_NRDY_STATUS) {
		return 0;
	}

	if (port->setup_packet_pending) {
		return 0;
	}

	if (!port->ep0_status_nrdy) {
		return 0;
	}

	if (port->ep0_state != DWC3_GADGET_EP0_DATA &&
	    !(port->ep0_state == DWC3_GADGET_EP0_SETUP && !port->is_three_stage)) {
		return 0;
	}

	status_ep = port->control_dir == DWC3_GADGET_EP_DIR_IN ? USB_CONTROL_EP_OUT :
								 USB_CONTROL_EP_IN;
	cfg = udc_get_ep_cfg(port->dev, status_ep);
	if (cfg == NULL || udc_ep_is_busy(cfg)) {
		return 0;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		port->ep0_status_pending = true;
		return 0;
	}

	bi = udc_get_buf_info(buf);
	if (bi->status == 0U) {
		return 0;
	}

	phy = port->control_dir == DWC3_GADGET_EP_DIR_IN ? 0U : 1U;
	if ((port->eps[phy].ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		return 0;
	}

	ret = dwc3_gadget_ep0_start_status(port, phy);
	if (ret == 0) {
		port->ep0_status_nrdy = false;
		port->ep0_status_pending = false;
		LOG_DBG("EP0 status start (ep 0x%02x)", status_ep);
	} else if (ret == -EBUSY) {
		/* Redundant start (NRDY + enqueue race); keep net_buf queued. */
		ret = 0;
	}

	return ret;
}

static int dwc3_gadget_try_start_xfer(struct dwc3_gadget_port *port,
				      struct udc_ep_config *const cfg)
{
	struct net_buf *buf = udc_buf_peek(cfg);

	if (buf == NULL) {
		return 0;
	}

	if (udc_ep_is_busy(cfg)) {
		return 0;
	}

	if (cfg->addr == USB_CONTROL_EP_OUT) {
		struct udc_buf_info *bi = udc_get_buf_info(buf);

		if (bi->setup != 0U) {
			/*
			 * usbd enqueues the next SETUP net_buf before the current
			 * control transfer finishes. Only hardware-arm SETUP when
			 * EP0 is idle for setup (ep0_status_done / reset also arm).
			 */
			if (port->ep0_state != DWC3_GADGET_EP0_SETUP) {
				return 0;
			}

			if ((port->eps[0].ep_status & DWC3_GADGET_EP_ENABLED) != 0U &&
			    (port->eps[0].ep_status & DWC3_GADGET_EP_BUSY) == 0U) {
				return dwc3_gadget_recv_setup(port);
			}

			return 0;
		}
	}

	if (cfg->addr == USB_CONTROL_EP_IN || cfg->addr == USB_CONTROL_EP_OUT) {
		struct udc_buf_info *bi = udc_get_buf_info(buf);

		if (bi->status != 0U) {
			return dwc3_gadget_ep0_try_start_status(port);
		}

		if (port->ep0_state != DWC3_GADGET_EP0_SETUP) {
			return 0;
		}

		return dwc3_gadget_ep0_start_data(port, cfg, buf);
	}

	return dwc3_gadget_bulk_start(port, cfg, buf);
}

static int dwc3_gadget_ep0_send_zlp(struct dwc3_gadget_port *port)
{
	struct dwc3_gadget_ep *ep = &port->eps[1];
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	static uint8_t zlp_buf;
	int ret;

	dwc3_gadget_ep0_quiesce(port);

	dwc3_trb_set_buffer(trb, &zlp_buf);
	trb->size = 0U;
	trb->ctrl = DWC3_TRBCTL_CONTROL_DATA;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST | DWC3_TRB_CTRL_IOC |
		     DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));

	dwc3_gadget_trb_cmd_params(params, trb);

	port->ep0_state = DWC3_GADGET_EP0_DATA;

	ret = dwc3_gadget_send_ep_cmd(port, 0U, DWC3_GADGET_EP_DIR_IN,
				      DWC3_DEPCMD_STARTTRANSFER, params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status |= DWC3_GADGET_EP_BUSY;
	ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, 0U, DWC3_GADGET_EP_DIR_IN);

	return 0;
}

static int dwc3_gadget_bulk_send_zlp(struct dwc3_gadget_port *port, struct dwc3_gadget_ep *ep)
{
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);
	struct dwc3_gadget_trb *trb = &ep->trb;
	static uint8_t zlp_buf;
	uint32_t cmd;
	int ret;

	dwc3_trb_set_buffer(trb, &zlp_buf);
	trb->size = 0U;
	trb->ctrl = DWC3_TRBCTL_NORMAL | DWC3_TRB_CTRL_LST;
	trb->ctrl |= DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_IOC | DWC3_TRB_CTRL_ISP_IMI;

	sys_cache_data_flush_range(trb, sizeof(*trb));

	dwc3_gadget_trb_cmd_params(params, trb);

	ep->req_bytes = 0U;
	ep->buffer_ptr = &zlp_buf;

	cmd = DWC3_DEPCMD_STARTTRANSFER;
	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		cmd = DWC3_DEPCMD_UPDATETRANSFER;
		cmd |= DWC3_DEPCMD_PARAM(ep->resource_index);
	}

	ret = dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir, cmd, params);
	if (ret != 0) {
		return ret;
	}

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) == 0U) {
		ep->resource_index = dwc3_gadget_ep_get_rsc_idx(port, ep->usb_ep_num, ep->dir);
		ep->ep_status |= DWC3_GADGET_EP_BUSY;
	}

	return 0;
}

static void dwc3_gadget_xfer_complete_bulk(struct dwc3_gadget_port *port,
					   struct udc_ep_config *const cfg,
					   struct dwc3_gadget_ep *ep)
{
	struct dwc3_gadget_trb *trb = &ep->trb;
	struct net_buf *buf;
	uint32_t bytes;

	sys_cache_data_invd_range(trb, sizeof(*trb));

	if ((ep->ep_status & DWC3_GADGET_EP_BUSY) != 0U) {
		ep->ep_status &= ~DWC3_GADGET_EP_BUSY;
		ep->resource_index = 0U;
	}

	bytes = dwc3_gadget_trb_bytes_done(trb, ep->req_bytes, ep->dir == DWC3_GADGET_EP_DIR_IN);
	if (bytes == UINT32_MAX) {
		return;
	}

	if (ep->dir == DWC3_GADGET_EP_DIR_OUT && ep->unaligned_tx) {
		ep->unaligned_tx = false;
	}

	if (ep->dir == DWC3_GADGET_EP_DIR_OUT && bytes > 0U) {
		sys_cache_data_invd_range(ep->buffer_ptr, bytes);
	}

	buf = udc_buf_peek(cfg);
	if (buf != NULL && ep->dir == DWC3_GADGET_EP_DIR_IN && udc_ep_buf_has_zlp(buf) &&
	    bytes == buf->len && buf->len > 0U) {
		udc_ep_buf_clear_zlp(buf);
		(void)dwc3_gadget_bulk_send_zlp(port, ep);
		return;
	}

	buf = udc_buf_get(cfg);
	if (buf == NULL) {
		LOG_ERR("No buffer on ep 0x%02x complete", cfg->addr);
		return;
	}

	if (ep->dir == DWC3_GADGET_EP_DIR_OUT) {
		net_buf_add(buf, bytes);
	}

	udc_ep_set_busy(cfg, false);
	(void)udc_submit_ep_event(port->dev, buf, 0);

	(void)dwc3_gadget_try_start_xfer(port, cfg);
}

static void dwc3_gadget_ep0_data_done(struct dwc3_gadget_port *port, uint8_t phy_epnum)
{
	struct dwc3_gadget_ep *ep = &port->eps[phy_epnum];
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	struct udc_ep_config *cfg;
	struct net_buf *buf;
	uint32_t bytes;
	uint8_t ep_addr;

	sys_cache_data_invd_range(trb, sizeof(*trb));

	ep_addr = (phy_epnum == 1U) ? USB_CONTROL_EP_IN : USB_CONTROL_EP_OUT;
	cfg = udc_get_ep_cfg(port->dev, ep_addr);

	bytes = dwc3_gadget_trb_bytes_done(trb, ep->req_bytes, phy_epnum == 1U);
	if (bytes == UINT32_MAX) {
		buf = udc_buf_get(cfg);
		if (buf != NULL) {
			udc_ep_set_busy(cfg, false);
			(void)udc_submit_ep_event(port->dev, buf, -ECONNRESET);
		}

		port->setup_packet_pending = true;
		port->ep0_next_event = DWC3_GADGET_EP0_NEXT_NRDY_STATUS;
		return;
	}

	if (phy_epnum == 0U && ep->unaligned_tx) {
		ep->unaligned_tx = false;
	}

	if (phy_epnum == 0U && bytes > 0U) {
		sys_cache_data_invd_range(ep->buffer_ptr, bytes);
	}

	buf = udc_buf_peek(cfg);
	if (buf != NULL && phy_epnum == 1U && udc_ep_buf_has_zlp(buf) && bytes == buf->len) {
		udc_ep_buf_clear_zlp(buf);
		(void)dwc3_gadget_ep0_send_zlp(port);
		return;
	}

	buf = udc_buf_get(cfg);
	if (buf == NULL) {
		LOG_ERR("No EP0 data buffer");
		return;
	}

	if (phy_epnum == 1U && bytes < buf->len) {
		udc_ep_set_busy(cfg, false);
		(void)udc_submit_ep_event(port->dev, buf, -ECONNRESET);
		dwc3_gadget_ep0_stall_restart(port);
		return;
	}

	if (phy_epnum == 0U) {
		net_buf_add(buf, bytes);
	}

	udc_ep_set_busy(cfg, false);
	(void)udc_submit_ep_event(port->dev, buf, 0);

	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_NRDY_STATUS;

	LOG_DBG("EP0 data complete ep %u, %u bytes (req %u trb size 0x%08x ctrl 0x%08x)", phy_epnum,
		bytes, ep->req_bytes, trb->size, trb->ctrl);
}

static bool dwc3_gadget_setup_valid(const struct usb_setup_packet *setup)
{
	const uint8_t *raw = (const uint8_t *)setup;

	for (size_t i = 0; i < sizeof(*setup); i++) {
		if (raw[i] != 0U) {
			return true;
		}
	}

	return false;
}

static void dwc3_gadget_ep0_stall_restart(struct dwc3_gadget_port *port)
{
	struct dwc3_gadget_ep_params *params = dwc3_gadget_get_ep_params(port);

	(void)dwc3_gadget_send_ep_cmd(port, 0U, DWC3_GADGET_EP_DIR_OUT, DWC3_DEPCMD_CLEARSTALL,
				      params);
	(void)dwc3_gadget_send_ep_cmd(port, 0U, DWC3_GADGET_EP_DIR_IN, DWC3_DEPCMD_CLEARSTALL,
				      params);

	port->eps[0].ep_status = DWC3_GADGET_EP_ENABLED;
	port->eps[1].ep_status = DWC3_GADGET_EP_ENABLED;
	port->ep0_state = DWC3_GADGET_EP0_SETUP;
	(void)dwc3_gadget_recv_setup(port);
}

static void dwc3_gadget_ep0_setup_done(struct dwc3_gadget_port *port)
{
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	struct dwc3_gadget_ep *ep = &port->eps[0];
	uint32_t status;

	sys_cache_data_invd_range(trb, sizeof(*trb));

	status = DWC3_TRB_SIZE_TRBSTS(trb->size);
	if (status == DWC3_TRBSTS_SETUP_PENDING) {
		return;
	}

	dwc3_gadget_select_setup_dma(port);

	sys_cache_data_invd_range(port->setup_dma, port->setup_dma_len);

	if (!dwc3_gadget_setup_valid(port->setup_dma)) {
		LOG_WRN("Ignoring invalid SETUP (all zero) trbsts %u",
			DWC3_TRB_SIZE_TRBSTS(trb->size));
		(void)dwc3_gadget_recv_setup(port);
		return;
	}

	{
		const struct usb_setup_packet *setup = port->setup_dma;

		LOG_DBG("SETUP type 0x%02x req 0x%02x wValue 0x%04x wIndex 0x%04x len %u",
			setup->bmRequestType, setup->bRequest,
			sys_le16_to_cpu(setup->wValue), sys_le16_to_cpu(setup->wIndex),
			sys_le16_to_cpu(setup->wLength));
	}

	if (((struct usb_setup_packet *)port->setup_dma)->wLength == 0U) {
		port->is_three_stage = false;
		port->control_dir = DWC3_GADGET_EP_DIR_OUT;
		port->ep0_next_event = DWC3_GADGET_EP0_NEXT_NRDY_STATUS;
	} else {
		port->is_three_stage = true;
		port->control_dir =
			USB_REQTYPE_GET_DIR(
				((struct usb_setup_packet *)port->setup_dma)->bmRequestType) ==
					USB_REQTYPE_DIR_TO_HOST ?
				DWC3_GADGET_EP_DIR_IN :
				DWC3_GADGET_EP_DIR_OUT;
	}

	port->ep0_status_nrdy = false;
	port->ep0_status_pending = false;

	udc_setup_received(port->dev, port->setup_dma);

	ARG_UNUSED(ep);
}

static void dwc3_gadget_ep0_status_done(struct dwc3_gadget_port *port)
{
	struct dwc3_gadget_trb *trb = &port->ep0_trb;
	struct udc_ep_config *cfg;
	struct net_buf *buf;
	uint8_t ep_addr;

	sys_cache_data_invd_range(trb, sizeof(*trb));

	ep_addr = port->control_dir == DWC3_GADGET_EP_DIR_IN ? USB_CONTROL_EP_OUT :
								 USB_CONTROL_EP_IN;
	cfg = udc_get_ep_cfg(port->dev, ep_addr);
	if (cfg != NULL) {
		buf = udc_buf_get(cfg);
		if (buf != NULL) {
			udc_ep_set_busy(cfg, false);
			(void)udc_submit_ep_event(port->dev, buf, 0);
		} else {
			LOG_WRN("EP0 status complete without net_buf (ep 0x%02x)", ep_addr);
		}
	}

	port->ep0_state = DWC3_GADGET_EP0_SETUP;
	port->is_three_stage = false;
	port->ep0_status_nrdy = false;
	port->ep0_status_pending = false;
	LOG_DBG("EP0 status complete");

	if (port->ep0_setup_arm_pending) {
		dwc3_gadget_ep0_schedule_arm_setup(port);
	} else {
		k_work_submit(&port->ep0_arm_setup_work);
	}
}

static void dwc3_gadget_ep0_xfer_complete(struct dwc3_gadget_port *port, uint8_t phy_epnum)
{
	struct dwc3_gadget_ep *ep = &port->eps[phy_epnum];

	ep->ep_status &= ~DWC3_GADGET_EP_BUSY;
	ep->resource_index = 0U;
	port->setup_packet_pending = false;

	switch (port->ep0_state) {
	case DWC3_GADGET_EP0_SETUP:
		if (phy_epnum == 0U) {
			dwc3_gadget_ep0_setup_done(port);
		}
		break;
	case DWC3_GADGET_EP0_DATA:
		dwc3_gadget_ep0_data_done(port, phy_epnum);
		break;
	case DWC3_GADGET_EP0_STATUS:
		dwc3_gadget_ep0_status_done(port);
		break;
	default:
		break;
	}
}

static void dwc3_gadget_ep0_xfer_not_ready(struct dwc3_gadget_port *port, uint8_t phy_epnum,
					   uint8_t status)
{
	if (phy_epnum == 0U &&
	    DWC3_DEPEVT_STATUS_CONTROL_PHASE(status) == DWC3_DEPEVT_STATUS_CONTROL_SETUP) {
		if (port->ep0_state == DWC3_GADGET_EP0_SETUP) {
			(void)dwc3_gadget_recv_setup(port);
		}
		return;
	}

	if (DWC3_DEPEVT_STATUS_CONTROL_PHASE(status) == DWC3_DEPEVT_STATUS_CONTROL_STATUS) {
		LOG_DBG("EP0 XferNotReady STATUS (phy %u)", phy_epnum);

		if (port->ep0_next_event != DWC3_GADGET_EP0_NEXT_NRDY_STATUS) {
			return;
		}

		if (port->setup_packet_pending) {
			dwc3_gadget_ep0_stall_restart(port);
			return;
		}

		port->ep0_status_nrdy = true;

		/*
		 * Zero-length setup (SET_ADDRESS): usbd queues status IN only after
		 * the setup net_buf is handled in the usbd thread, which is after this
		 * ISR returns. Starting status here completes without a net_buf and
		 * post_status (device address) never runs.
		 */
		if (!port->is_three_stage && port->ep0_state == DWC3_GADGET_EP0_SETUP) {
			port->ep0_status_pending = true;
			return;
		}

		(void)dwc3_gadget_ep0_try_start_status(port);
	}
}

static void dwc3_gadget_ep0_event(struct dwc3_gadget_port *port, uint32_t raw)
{
	struct {
		uint32_t is_epevt : 1;
		uint32_t epnumber : 5;
		uint32_t endpoint_event : 4;
		uint32_t reserved11_10 : 2;
		uint32_t status : 4;
		uint32_t parameters : 16;
	} ev;

	ev.is_epevt = raw & BIT(0);
	ev.epnumber = (raw >> 1) & 0x1fU;
	ev.endpoint_event = (raw >> 6) & 0x0fU;
	ev.status = (raw >> 12) & 0x0fU;

	switch (ev.endpoint_event) {
	case DWC3_DEPEVT_XFERCOMPLETE:
		dwc3_gadget_ep0_xfer_complete(port, (uint8_t)ev.epnumber);
		break;
	case DWC3_DEPEVT_XFERNOTREADY:
		dwc3_gadget_ep0_xfer_not_ready(port, (uint8_t)ev.epnumber, (uint8_t)ev.status);
		break;
	default:
		break;
	}
}

void dwc3_gadget_ep_event(struct dwc3_gadget_port *port, uint32_t raw)
{
	struct {
		uint32_t is_epevt : 1;
		uint32_t epnumber : 5;
		uint32_t endpoint_event : 4;
		uint32_t reserved11_10 : 2;
		uint32_t status : 4;
		uint32_t parameters : 16;
	} ev;
	struct dwc3_gadget_ep *ep;
	struct udc_ep_config *cfg;
	uint8_t ep_addr;

	ev.is_epevt = raw & BIT(0);
	ev.epnumber = (raw >> 1) & 0x1fU;
	ev.endpoint_event = (raw >> 6) & 0x0fU;

	if (ev.epnumber >= DWC3_GADGET_PHY_EPS_MAX) {
		return;
	}

	ep = &port->eps[ev.epnumber];
	if ((ep->ep_status & DWC3_GADGET_EP_ENABLED) == 0U) {
		return;
	}

	if (ev.epnumber == 0U || ev.epnumber == 1U) {
		dwc3_gadget_ep0_event(port, raw);
		return;
	}

	ep_addr = ep->usb_ep_num | (ep->dir == DWC3_GADGET_EP_DIR_IN ? USB_EP_DIR_IN : 0U);
	cfg = udc_get_ep_cfg(port->dev, ep_addr);
	if (cfg == NULL) {
		return;
	}

	if (ev.endpoint_event == DWC3_DEPEVT_XFERCOMPLETE) {
		dwc3_gadget_xfer_complete_bulk(port, cfg, ep);
	}
}

void dwc3_gadget_port_init(struct dwc3_gadget_port *port, const struct device *dev, mm_reg_t base,
			   uint8_t *setup_buf)
{
	memset(port, 0, sizeof(*port));
	port->dev = dev;
	port->base = base;
	port->setup_buf = setup_buf;
	k_work_init(&port->ep0_arm_setup_work, dwc3_gadget_ep0_arm_setup_work);
}

static int dwc3_gadget_update_control_ep_mps(struct dwc3_gadget_port *port, uint16_t size)
{
	struct dwc3_gadget_ep *ep_out = &port->eps[0];
	struct dwc3_gadget_ep *ep_in = &port->eps[1];
	int ret;

	ep_out->maxsize = size;
	ep_in->maxsize = size;
	port->ep0_mps = size;

	ret = dwc3_gadget_set_ep_config(port, ep_out, DWC3_DEPCFG_ACTION_MODIFY);
	if (ret != 0) {
		return ret;
	}

	return dwc3_gadget_set_ep_config(port, ep_in, DWC3_DEPCFG_ACTION_MODIFY);
}

static int dwc3_gadget_enable_control_ep(struct dwc3_gadget_port *port, uint16_t size)
{
	struct dwc3_gadget_ep *ep_out = &port->eps[0];
	struct dwc3_gadget_ep *ep_in = &port->eps[1];
	int ret;

	ep_out->usb_ep_num = 0U;
	ep_out->dir = DWC3_GADGET_EP_DIR_OUT;
	ep_out->type = DWC3_ENDPOINT_XFER_CONTROL;
	ep_out->phy_ep_num = 0U;
	ep_out->maxsize = size;

	ep_in->usb_ep_num = 0U;
	ep_in->dir = DWC3_GADGET_EP_DIR_IN;
	ep_in->type = DWC3_ENDPOINT_XFER_CONTROL;
	ep_in->phy_ep_num = 1U;
	ep_in->maxsize = size;

	port->ep0_mps = size;

	ret = dwc3_gadget_ep_hw_enable(port, ep_out);
	if (ret != 0) {
		return ret;
	}

	return dwc3_gadget_ep_hw_enable(port, ep_in);
}

int dwc3_gadget_bootstrap_ep0(struct dwc3_gadget_port *port)
{
	int ret;

	ret = dwc3_gadget_enable_control_ep(port, CONFIG_UDC_DWC3_EP0_MPS);
	if (ret != 0) {
		return ret;
	}

	return dwc3_gadget_recv_setup(port);
}

void dwc3_gadget_connect_done(struct dwc3_gadget_port *port)
{
	uint32_t reg = dwc3_readl(port->base, DWC3_DSTS);
	uint8_t speed = (uint8_t)(reg & DWC3_DSTS_CONNECTSPD);
	uint16_t size = 64U;
	int ret;

	switch (speed) {
	case DWC3_DCFG_SUPERSPEED:
		size = 512U;
		break;
	case DWC3_DSTS_HIGHSPEED:
		size = 64U;
		break;
	case DWC3_DCFG_FULLSPEED1:
	case DWC3_DCFG_FULLSPEED2:
	case DWC3_DCFG_LOWSPEED:
	default:
		size = 64U;
		break;
	}

	if ((port->eps[0].ep_status & DWC3_GADGET_EP_ENABLED) != 0U) {
		ret = dwc3_gadget_update_control_ep_mps(port, size);
	} else {
		ret = dwc3_gadget_enable_control_ep(port, size);
	}

	if (ret != 0) {
		LOG_ERR("ConnectDone EP0 config failed: %d", ret);
		return;
	}

	port->link_spd = speed;
	port->link_spd_valid = true;

	LOG_INF("Connect done, EP0 MPS %u (DSTS spd %u)", size, speed);

	dwc3_gadget_ep0_schedule_arm_setup(port);
}

void dwc3_gadget_disconnect(struct dwc3_gadget_port *port)
{
	uint32_t reg;

	reg = dwc3_readl(port->base, DWC3_DCTL);
	reg &= ~DWC3_DCTL_INITU1ENA;
	dwc3_writel(port->base, DWC3_DCTL, reg);
	reg &= ~DWC3_DCTL_INITU2ENA;
	dwc3_writel(port->base, DWC3_DCTL, reg);

	dwc3_gadget_ep0_quiesce(port);
	port->ep0_state = DWC3_GADGET_EP0_SETUP;
	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_COMPLETE;
	port->setup_packet_pending = false;
	port->ep0_status_nrdy = false;
	port->ep0_status_pending = false;
	port->ep0_setup_arm_pending = false;
	port->link_spd = 0U;
	port->link_spd_valid = false;
	port->is_config_done = false;
}

void dwc3_gadget_reset(struct dwc3_gadget_port *port)
{
	uint32_t reg;
	uint8_t i;
	struct udc_ep_config *cfg;

	dwc3_gadget_ep0_quiesce(port);

	cfg = udc_get_ep_cfg(port->dev, USB_CONTROL_EP_IN);
	if (cfg != NULL) {
		udc_ep_cancel_queued(port->dev, cfg);
		udc_ep_set_busy(cfg, false);
	}

	cfg = udc_get_ep_cfg(port->dev, USB_CONTROL_EP_OUT);
	if (cfg != NULL) {
		udc_ep_cancel_queued(port->dev, cfg);
		udc_ep_set_busy(cfg, false);
	}

	port->ep0_state = DWC3_GADGET_EP0_SETUP;
	port->ep0_next_event = DWC3_GADGET_EP0_NEXT_COMPLETE;
	port->setup_packet_pending = false;
	port->ep0_status_nrdy = false;
	port->ep0_status_pending = false;

	for (i = 2U; i < DWC3_GADGET_PHY_EPS_MAX; i++) {
		struct dwc3_gadget_ep *ep = &port->eps[i];

		if ((ep->ep_status & DWC3_GADGET_EP_ENABLED) != 0U) {
			dwc3_gadget_stop_transfer(port, ep, true);
			reg = dwc3_readl(port->base, DWC3_DALEPENA);
			reg &= ~DWC3_DALEPENA_EP(i);
			dwc3_writel(port->base, DWC3_DALEPENA, reg);
		}
		ep->ep_status = 0U;
	}

	port->is_config_done = false;

	reg = dwc3_readl(port->base, DWC3_DCFG);
	reg &= ~DWC3_DCFG_DEVADDR_MASK;
	dwc3_writel(port->base, DWC3_DCFG, reg);

	port->eps[0].ep_status &= ~DWC3_GADGET_EP_BUSY;
	port->eps[0].resource_index = 0U;
	port->eps[1].ep_status &= ~DWC3_GADGET_EP_BUSY;
	port->eps[1].resource_index = 0U;
	port->link_spd = 0U;
	port->link_spd_valid = false;
	port->ep0_setup_arm_pending = false;

	if ((port->eps[0].ep_status & DWC3_GADGET_EP_ENABLED) == 0U) {
		if (port->ep0_mps != 0U) {
			(void)dwc3_gadget_enable_control_ep(port, port->ep0_mps);
		} else {
			(void)dwc3_gadget_bootstrap_ep0(port);
		}
	}

	/*
	 * USBPSU ResetIntr does not RecvSetup; the stack re-arms after
	 * UDC_EVT_RESET (usbd_init_control_pipe). Avoid double-arm here.
	 */
}

int dwc3_gadget_set_address(struct dwc3_gadget_port *port, uint8_t addr)
{
	uint32_t reg;

	reg = dwc3_readl(port->base, DWC3_DCFG);
	reg &= ~DWC3_DCFG_DEVADDR_MASK;
	reg |= DWC3_DCFG_DEVADDR(addr);
	dwc3_writel(port->base, DWC3_DCFG, reg);

	return 0;
}

int dwc3_gadget_ep_enable(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg)
{
	struct dwc3_gadget_ep *ep;
	uint8_t type;

	if (cfg->addr == USB_CONTROL_EP_OUT || cfg->addr == USB_CONTROL_EP_IN) {
		return 0;
	}

	ep = dwc3_gadget_ep_from_cfg(port, cfg);
	if (ep == NULL) {
		return -EINVAL;
	}

	switch (cfg->attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_BULK:
		type = DWC3_ENDPOINT_XFER_BULK;
		break;
	default:
		return -ENOTSUP;
	}

	ep->usb_ep_num = USB_EP_GET_IDX(cfg->addr);
	ep->dir = USB_EP_DIR_IS_IN(cfg->addr) ? DWC3_GADGET_EP_DIR_IN : DWC3_GADGET_EP_DIR_OUT;
	ep->type = type;
	ep->phy_ep_num = dwc3_gadget_phy_ep(ep->usb_ep_num, ep->dir);
	ep->maxsize = cfg->mps;

	return dwc3_gadget_ep_hw_enable(port, ep);
}

int dwc3_gadget_ep_disable(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg)
{
	struct dwc3_gadget_ep *ep;
	uint32_t reg;

	if (cfg->addr == USB_CONTROL_EP_OUT || cfg->addr == USB_CONTROL_EP_IN) {
		return 0;
	}

	ep = dwc3_gadget_ep_from_cfg(port, cfg);
	if (ep == NULL) {
		return -EINVAL;
	}

	dwc3_gadget_stop_transfer(port, ep, true);

	reg = dwc3_readl(port->base, DWC3_DALEPENA);
	reg &= ~DWC3_DALEPENA_EP(ep->phy_ep_num);
	dwc3_writel(port->base, DWC3_DALEPENA, reg);

	memset(ep, 0, sizeof(*ep));

	return 0;
}

int dwc3_gadget_ep_enqueue(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg,
			   struct net_buf *const buf)
{
	int ret;

	udc_buf_put(cfg, buf);

	if (cfg->stat.halted) {
		return 0;
	}

	ret = dwc3_gadget_try_start_xfer(port, cfg);
	if (ret != 0) {
		(void)udc_buf_get(cfg);
		return ret;
	}

	return 0;
}

int dwc3_gadget_ep_dequeue(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg)
{
	struct dwc3_gadget_ep *ep = dwc3_gadget_ep_from_cfg(port, cfg);

	if (ep != NULL) {
		dwc3_gadget_stop_transfer(port, ep, true);
	}

	udc_ep_cancel_queued(port->dev, cfg);
	udc_ep_set_busy(cfg, false);

	return 0;
}

int dwc3_gadget_ep_set_halt(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg)
{
	struct dwc3_gadget_ep *ep = dwc3_gadget_ep_from_cfg(port, cfg);
	struct dwc3_gadget_ep_params *params;
	int ret;

	if (ep == NULL) {
		return -EINVAL;
	}

	params = dwc3_gadget_get_ep_params(port);
	ret = dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir, DWC3_DEPCMD_SETSTALL,
				      params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status |= DWC3_GADGET_EP_STALL;
	cfg->stat.halted = true;

	return 0;
}

int dwc3_gadget_ep_clear_halt(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg)
{
	struct dwc3_gadget_ep *ep = dwc3_gadget_ep_from_cfg(port, cfg);
	struct dwc3_gadget_ep_params *params;
	int ret;

	if (cfg->addr == USB_CONTROL_EP_OUT || cfg->addr == USB_CONTROL_EP_IN) {
		dwc3_gadget_ep0_stall_restart(port);
		cfg->stat.halted = false;
		return 0;
	}

	if (ep == NULL) {
		return -EINVAL;
	}

	params = dwc3_gadget_get_ep_params(port);
	ret = dwc3_gadget_send_ep_cmd(port, ep->usb_ep_num, ep->dir, DWC3_DEPCMD_CLEARSTALL,
				      params);
	if (ret != 0) {
		return ret;
	}

	ep->ep_status &= ~DWC3_GADGET_EP_STALL;
	cfg->stat.halted = false;

	return dwc3_gadget_try_start_xfer(port, cfg);
}
