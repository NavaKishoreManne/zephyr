/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synopsys DWC3 gadget endpoint layer (USBPSU / Linux dwc3 gadget aligned).
 */

#ifndef ZEPHYR_USB_DWC3_GADGET_EP_H
#define ZEPHYR_USB_DWC3_GADGET_EP_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/usb/usb_ch9.h>

#define DWC3_GADGET_EP_DIR_OUT 0U
#define DWC3_GADGET_EP_DIR_IN  1U

#define DWC3_GADGET_PHY_EPS_MAX 8U

#define DWC3_GADGET_EP_ENABLED BIT(0)
#define DWC3_GADGET_EP_BUSY    BIT(1)
#define DWC3_GADGET_EP_STALL   BIT(2)

#define DWC3_GADGET_EP0_SETUP  0U
#define DWC3_GADGET_EP0_DATA   1U
#define DWC3_GADGET_EP0_STATUS 2U

/* Linux dwc3 ep0_next_event (status phase is XferNotReady-driven only). */
#define DWC3_GADGET_EP0_NEXT_COMPLETE     0U
#define DWC3_GADGET_EP0_NEXT_NRDY_STATUS  1U

struct dwc3_gadget_trb {
	uint32_t buffer_ptr_lo;
	uint32_t buffer_ptr_hi;
	uint32_t size;
	uint32_t ctrl;
} __packed;

struct dwc3_gadget_ep_params {
	uint32_t param0;
	uint32_t param1;
	uint32_t param2;
};

struct dwc3_gadget_ep {
	uint8_t usb_ep_num;
	uint8_t dir;
	uint8_t type;
	uint8_t resource_index;
	uint8_t phy_ep_num;
	uint8_t ep_status;
	uint16_t maxsize;
	uint32_t req_bytes;
	uint32_t bytes_xfed;
	uint8_t *buffer_ptr;
	bool unaligned_tx;
	struct dwc3_gadget_trb trb __aligned(64);
};

struct dwc3_gadget_port {
	const struct device *dev;
	mm_reg_t base;
	struct dwc3_gadget_ep eps[DWC3_GADGET_PHY_EPS_MAX];
	struct dwc3_gadget_trb ep0_trb __aligned(64);
	uint8_t *setup_buf;
	struct dwc3_gadget_ep_params ep_params;
	uint8_t ep0_state;
	uint8_t ep0_next_event;
	uint8_t control_dir;
	bool is_three_stage;
	bool setup_packet_pending;
	bool ep0_status_nrdy;
	bool ep0_status_pending;
	bool is_config_done;
	bool vbus_ready_sent;
	bool ep0_setup_arm_pending;
	bool link_spd_valid;
	uint8_t link_spd;
	uint16_t ep0_mps;
	void *setup_dma;
	size_t setup_dma_len;
	struct k_work ep0_arm_setup_work;
};

static inline uint8_t dwc3_gadget_phy_ep(uint8_t usb_ep_num, uint8_t dir)
{
	return (uint8_t)((usb_ep_num << 1U) | dir);
}

/**
 * @brief Reset software endpoint state for a UDC instance.
 */
void dwc3_gadget_port_init(struct dwc3_gadget_port *port, const struct device *dev,
			   mm_reg_t base, uint8_t *setup_buf);

/**
 * @brief Enable EP0 and prime SETUP reception (Linux dwc3 gadget RUN / ep0_out_start).
 */
int dwc3_gadget_bootstrap_ep0(struct dwc3_gadget_port *port);

/**
 * @brief Handle USB reset device event (before UDC reset notification).
 */
void dwc3_gadget_reset(struct dwc3_gadget_port *port);

/**
 * @brief Handle disconnect (stop EP0, idle for next attach).
 */
void dwc3_gadget_disconnect(struct dwc3_gadget_port *port);

/**
 * @brief Handle connect-done device event (enable EP0, arm SETUP).
 */
void dwc3_gadget_connect_done(struct dwc3_gadget_port *port);

/**
 * @brief Dispatch one endpoint event from the event buffer.
 */
void dwc3_gadget_ep_event(struct dwc3_gadget_port *port, uint32_t raw);

int dwc3_gadget_ep_enable(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg);

int dwc3_gadget_ep_disable(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg);

int dwc3_gadget_ep_enqueue(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg,
			   struct net_buf *const buf);

int dwc3_gadget_ep_dequeue(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg);

int dwc3_gadget_ep_set_halt(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg);

int dwc3_gadget_ep_clear_halt(struct dwc3_gadget_port *port, struct udc_ep_config *const cfg);

int dwc3_gadget_set_address(struct dwc3_gadget_port *port, uint8_t addr);

#endif /* ZEPHYR_USB_DWC3_GADGET_EP_H */
