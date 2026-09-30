/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ported from AMD Xilinx USBPSU (embeddedsw .../drivers/usbpsu/).
 */

#include <errno.h>
#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "../udc/udc_common.h"

#include "dwc3_gadget.h"
#include "dwc3_gadget_ep.h"
#include "dwc3_regs.h"

LOG_MODULE_REGISTER(dwc3_gadget, CONFIG_USB_DWC3_CORE_LOG_LEVEL);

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

int dwc3_gadget_core_init(mm_reg_t base)
{
	uint32_t reg;
	uint32_t hwparams1;
	int ret;

	dwc3_writel(base, DWC3_DCTL, DWC3_DCTL_CSFTRST);
	ret = dwc3_wait_clear(base, DWC3_DCTL, DWC3_DCTL_CSFTRST, 500);
	if (ret != 0) {
		return ret;
	}

	reg = dwc3_readl(base, DWC3_GCTL);
	reg &= ~DWC3_GCTL_SCALEDOWN_MASK;
	reg &= ~DWC3_GCTL_DISSCRAMBLE;
	reg |= DWC3_GCTL_U2EXIT_LFPS;

	hwparams1 = dwc3_readl(base, DWC3_GHWPARAMS1);
	switch (DWC3_GHWPARAMS1_EN_PWROPT(hwparams1)) {
	case DWC3_GHWPARAMS1_EN_PWROPT_CLK:
		reg &= ~DWC3_GCTL_DSBLCLKGTNG;
		break;
	default:
		break;
	}

	dwc3_writel(base, DWC3_GCTL, reg);

	return 0;
}

void dwc3_gadget_event_buffers_setup(mm_reg_t base, struct dwc3_gadget_evt *evt)
{
	uint64_t addr = (uint64_t)(uintptr_t)evt->buf;

	evt->count = 0U;
	evt->offset = 0U;

	dwc3_writel(base, DWC3_GEVNTADRLO(0), (uint32_t)addr);
	dwc3_writel(base, DWC3_GEVNTADRHI(0), (uint32_t)(addr >> 32));
	dwc3_writel(base, DWC3_GEVNTSIZ(0), DWC3_GEVNTSIZ_SIZE(DWC3_GADGET_EVENT_BUF_SIZE));
	dwc3_writel(base, DWC3_GEVNTCOUNT(0), 0U);
}

void dwc3_gadget_set_speed_hs(mm_reg_t base)
{
	uint32_t reg;

	reg = dwc3_readl(base, DWC3_DCFG);
	reg &= ~DWC3_DCFG_SPEED_MASK;
	reg |= DWC3_DCFG_HIGHSPEED;
	dwc3_writel(base, DWC3_DCFG, reg);
}

void dwc3_gadget_enable_devt(mm_reg_t base)
{
	dwc3_writel(base, DWC3_DEVTEN, DWC3_DEVTEN_MSC_DEFAULT);
}

int dwc3_gadget_start(mm_reg_t base)
{
	uint32_t reg;
	int ret;

	reg = dwc3_readl(base, DWC3_DCTL);
	reg |= DWC3_DCTL_RUN_STOP;
	dwc3_writel(base, DWC3_DCTL, reg);

	ret = dwc3_wait_clear(base, DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, 500);
	if (ret != 0) {
		LOG_ERR("DCTL RUN_STOP: DSTS.DEVCTRLHLT timeout");
	}

	return ret;
}

static void dwc3_gadget_device_event(const struct device *udc_dev, struct dwc3_gadget_port *port,
				     uint32_t raw)
{
	struct dwc3_event_devt {
		uint32_t is_devevt : 1;
		uint32_t device_event : 7;
		uint32_t type : 4;
		uint32_t reserved15_12 : 4;
		uint32_t event_info : 9;
		uint32_t reserved31_25 : 7;
	};

	union {
		uint32_t raw;
		struct dwc3_event_devt devt;
	} ev = { .raw = raw };

	ARG_UNUSED(ev.devt.device_event);

	switch (ev.devt.type) {
	case DWC3_DEVICE_EVENT_RESET:
		if (port != NULL) {
			dwc3_gadget_reset(port);
		}
		(void)udc_submit_event(udc_dev, UDC_EVT_RESET, 0);
		break;
	case DWC3_DEVICE_EVENT_DISCONNECT:
		if (port != NULL) {
			port->vbus_ready_sent = false;
			dwc3_gadget_disconnect(port);
		}
		(void)udc_submit_event(udc_dev, UDC_EVT_VBUS_REMOVED, 0);
		break;
	case DWC3_DEVICE_EVENT_CONNECT_DONE:
		if (port != NULL) {
			dwc3_gadget_connect_done(port);
			if (!port->vbus_ready_sent) {
				port->vbus_ready_sent = true;
				(void)udc_submit_event(udc_dev, UDC_EVT_VBUS_READY, 0);
			}
		}
		break;
	case DWC3_DEVICE_EVENT_LINK_STATUS_CHANGE: {
		uint8_t link_state = (uint8_t)(ev.devt.event_info & 0x0fU);

		/*
		 * USBPSU: U2/U3 map to sleep/suspend on HS; RESUME (0x0f) back to U0.
		 * Linux dwc3_gadget_linksts_change uses the same event_info field.
		 */
		if (link_state == 0x02U || link_state == 0x03U) {
			(void)udc_submit_event(udc_dev, UDC_EVT_SUSPEND, 0);
		} else if (link_state == 0x00U || link_state == 0x0fU) {
			(void)udc_submit_event(udc_dev, UDC_EVT_RESUME, 0);
		} else {
			LOG_DBG("link state change %u", link_state);
		}
		break;
	}
	default:
		LOG_DBG("device event type %u info %u", ev.devt.type, ev.devt.event_info);
		break;
	}
}

void dwc3_gadget_handle_events(const struct device *udc_dev, mm_reg_t base,
			       struct dwc3_gadget_evt *evt,
			       struct dwc3_gadget_port *port)
{
	uint32_t reg;
	uint32_t count;

	count = dwc3_readl(base, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
	if (count == 0U) {
		return;
	}

	evt->count = (uint16_t)count;

	reg = dwc3_readl(base, DWC3_GEVNTSIZ(0));
	reg |= DWC3_GEVNTSIZ_INTMASK;
	dwc3_writel(base, DWC3_GEVNTSIZ(0), reg);

	sys_cache_data_invd_range(evt->buf, DWC3_GADGET_EVENT_BUF_SIZE);

	while (evt->count > 0U) {
		uint32_t raw;
		struct dwc3_event_type {
			uint32_t is_devevt : 1;
			uint32_t type : 7;
			uint32_t reserved : 24;
		};
		union {
			uint32_t raw;
			struct dwc3_event_type t;
		} ev;

		memcpy(&raw, &evt->buf[evt->offset], sizeof(raw));
		ev.raw = sys_le32_to_cpu(raw);

		if (ev.t.is_devevt == 0U) {
			if (port != NULL) {
				dwc3_gadget_ep_event(port, ev.raw);
			}
		} else if (ev.t.type == DWC3_EVENT_TYPE_DEV) {
			dwc3_gadget_device_event(udc_dev, port, ev.raw);
		}

		evt->offset = (evt->offset + 4U) % DWC3_GADGET_EVENT_BUF_SIZE;
		evt->count = (uint16_t)(evt->count - 4U);
		dwc3_writel(base, DWC3_GEVNTCOUNT(0), 4U);
	}

	evt->count = 0U;
	reg = dwc3_readl(base, DWC3_GEVNTSIZ(0));
	reg &= ~DWC3_GEVNTSIZ_INTMASK;
	dwc3_writel(base, DWC3_GEVNTSIZ(0), reg);
}
