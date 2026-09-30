/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synopsys DWC3 USB device controller (gadget).
 *
 * Linux reference: drivers/usb/dwc3/gadget.c
 * AMD Xilinx reference: embeddedsw/.../drivers/usbpsu/ (USBPSU).
 * Endpoint TRB/command path: dwc3_gadget_ep.c (USBPSU aligned).
 */

#define DT_DRV_COMPAT snps_dwc3_udc

#include <errno.h>

#include "udc_common.h"

#include <zephyr/device.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/irq.h>
#include <zephyr/usb/usb_ch9.h>

#include "../uhc/dwc3_core.h"
#include "../uhc/dwc3_gadget.h"
#include "../uhc/dwc3_gadget_ep.h"
#include "../uhc/dwc3_regs.h"
#include "../uhc/dwc3_xilinx.h"

LOG_MODULE_REGISTER(udc_dwc3, CONFIG_UDC_DWC3_LOG_LEVEL);

#define UDC_DWC3_NUM_EPS 4

#define DEV_CFG(_dev) ((const struct udc_dwc3_config *)(_dev)->config)
#define DEV_DATA(_dev) ((struct udc_dwc3_data *)(udc_get_private(_dev)))

struct udc_dwc3_config {
	DEVICE_MMIO_NAMED_ROM(core);
	DEVICE_MMIO_NAMED_ROM(usb2_wrapper);
	size_t num_eps;
	struct udc_ep_config *ep_cfg_in;
	struct udc_ep_config *ep_cfg_out;
	int speed_idx;
	bool usb2_wrapper_present;
	struct dwc3_xilinx_config xilinx_cfg;
	void (*irq_enable_fn)(const struct device *dev);
	void (*irq_disable_fn)(const struct device *dev);
};

struct udc_dwc3_data {
	DEVICE_MMIO_NAMED_RAM(core);
	DEVICE_MMIO_NAMED_RAM(usb2_wrapper);
	const struct device *dev;
	struct dwc3_gadget_evt evt;
	struct dwc3_gadget_port port;
	uint8_t setup_buf[8] __aligned(64);
	bool core_inited;
};

static mm_reg_t udc_dwc3_core_mmio(const struct device *dev)
{
	return DEVICE_MMIO_NAMED_GET(dev, core);
}

static enum udc_bus_speed udc_dwc3_link_speed(const uint8_t dsts_spd)
{
	switch (dsts_spd) {
	case DWC3_DCFG_SUPERSPEED:
		return UDC_BUS_SPEED_SS;
	case DWC3_DSTS_HIGHSPEED:
		return UDC_BUS_SPEED_HS;
	case DWC3_DCFG_LOWSPEED:
	case DWC3_DCFG_FULLSPEED1:
	case DWC3_DCFG_FULLSPEED2:
		return UDC_BUS_SPEED_FS;
	default:
		return UDC_BUS_UNKNOWN;
	}
}

static enum udc_bus_speed udc_dwc3_device_speed(const struct device *dev)
{
	const struct udc_dwc3_config *config = dev->config;
	struct udc_dwc3_data *data = udc_get_private(dev);
	enum udc_bus_speed speed;

	if (data->port.link_spd_valid) {
		speed = udc_dwc3_link_speed(data->port.link_spd);
		if (speed != UDC_BUS_UNKNOWN) {
			return speed;
		}
	}

	switch (config->speed_idx) {
	case 1:
		return UDC_BUS_SPEED_FS;
	case 3:
		return UDC_BUS_SPEED_SS;
	case 2:
	default:
		return UDC_BUS_SPEED_HS;
	}
}

static void udc_dwc3_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_dwc3_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static int udc_dwc3_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 0;
}

static void udc_dwc3_isr(const struct device *dev)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	dwc3_gadget_handle_events(dev, udc_dwc3_core_mmio(dev), &data->evt, &data->port);
}

static int udc_dwc3_enable(const struct device *dev)
{
	const struct udc_dwc3_config *cfg = dev->config;
	struct udc_dwc3_data *data = udc_get_private(dev);
	mm_reg_t core = udc_dwc3_core_mmio(dev);
	int ret;

	if (data->core_inited) {
		return 0;
	}

	ret = dwc3_core_init_device_mode(dev, udc_dwc3_core_mmio);
	if (ret != 0) {
		LOG_ERR("DWC3 gadget core init failed: %d", ret);
		return ret;
	}

	if (cfg->usb2_wrapper_present) {
		dwc3_xilinx_gadget_tune_post(&cfg->xilinx_cfg, core,
					     DEVICE_MMIO_NAMED_GET(dev, usb2_wrapper));
	}

	ret = dwc3_gadget_core_init(core);
	if (ret != 0) {
		LOG_ERR("DWC3 gadget_core_init failed: %d", ret);
		return ret;
	}

	dwc3_gadget_port_init(&data->port, dev, core, data->setup_buf);
	dwc3_gadget_event_buffers_setup(core, &data->evt);
	dwc3_gadget_set_speed_hs(core);
	dwc3_gadget_enable_devt(core);

	{
		uint32_t dcfg = sys_read32(core + DWC3_DCFG);

		dcfg |= DWC3_DCFG_IGNSTRMPP;
		sys_write32(dcfg, core + DWC3_DCFG);
	}

	ret = dwc3_gadget_start(core);
	if (ret != 0) {
		return ret;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL,
				   CONFIG_UDC_DWC3_EP0_MPS, 0) != 0) {
		LOG_ERR("Failed to enable control OUT endpoint");
		cfg->irq_disable_fn(dev);
		return -EIO;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL,
				   CONFIG_UDC_DWC3_EP0_MPS, 0) != 0) {
		LOG_ERR("Failed to enable control IN endpoint");
		(void)udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT);
		cfg->irq_disable_fn(dev);
		return -EIO;
	}

	ret = dwc3_gadget_bootstrap_ep0(&data->port);
	if (ret != 0) {
		LOG_ERR("EP0 bootstrap failed: %d", ret);
		cfg->irq_disable_fn(dev);
		return ret;
	}

	cfg->irq_enable_fn(dev);

	data->core_inited = true;

	return 0;
}

static int udc_dwc3_disable(const struct device *dev)
{
	const struct udc_dwc3_config *cfg = dev->config;
	struct udc_dwc3_data *data = udc_get_private(dev);

	if (data->core_inited) {
		(void)udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT);
		(void)udc_ep_disable_internal(dev, USB_CONTROL_EP_IN);
	}

	cfg->irq_disable_fn(dev);
	data->core_inited = false;

	return 0;
}

static int udc_dwc3_shutdown(const struct device *dev)
{
	return udc_dwc3_disable(dev);
}

static int udc_dwc3_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
			       struct net_buf *const buf)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_enqueue(&data->port, cfg, buf);
}

static int udc_dwc3_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_dequeue(&data->port, cfg);
}

static int udc_dwc3_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_set_halt(&data->port, cfg);
}

static int udc_dwc3_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_clear_halt(&data->port, cfg);
}

static int udc_dwc3_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_enable(&data->port, cfg);
}

static int udc_dwc3_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_ep_disable(&data->port, cfg);
}

static int udc_dwc3_set_address(const struct device *dev, const uint8_t addr)
{
	struct udc_dwc3_data *data = udc_get_private(dev);

	return dwc3_gadget_set_address(&data->port, addr);
}

static int udc_dwc3_host_wakeup(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static int udc_dwc3_driver_preinit(const struct device *dev)
{
	const struct udc_dwc3_config *config = dev->config;
	struct udc_dwc3_data *priv = udc_get_private(dev);
	struct udc_data *data = dev->data;
	uint16_t mps = 1023;
	int err;

	k_mutex_init(&data->mutex);

	DEVICE_MMIO_NAMED_MAP(dev, core, K_MEM_CACHE_NONE);
	if (config->usb2_wrapper_present) {
		DEVICE_MMIO_NAMED_MAP(dev, usb2_wrapper, K_MEM_CACHE_NONE);
	}

	priv->dev = dev;

	data->caps.rwup = false;
	data->caps.mps0 = UDC_MPS0_64;
	/*
	 * Linux dwc3 programs DCFG.DEVADDR in the SET_ADDRESS setup handler
	 * (dwc3_ep0_set_address), not after the status phase. Match that on
	 * Versal USBPSU so enumeration behaves like configfs on fe200000.usb.
	 */
	data->caps.addr_before_status = true;
	if (config->speed_idx == 2) {
		data->caps.hs = true;
		mps = 1024;
	}

	for (size_t i = 0; i < config->num_eps; i++) {
		config->ep_cfg_out[i].caps.out = 1;
		if (i == 0) {
			config->ep_cfg_out[i].caps.control = 1;
			config->ep_cfg_out[i].caps.mps = CONFIG_UDC_DWC3_EP0_MPS;
		} else {
			config->ep_cfg_out[i].caps.bulk = 1;
			config->ep_cfg_out[i].caps.mps = mps;
		}

		config->ep_cfg_out[i].addr = USB_EP_DIR_OUT | i;
		err = udc_register_ep(dev, &config->ep_cfg_out[i]);
		if (err != 0) {
			LOG_ERR("Failed to register OUT ep");
			return err;
		}
	}

	for (size_t i = 0; i < config->num_eps; i++) {
		config->ep_cfg_in[i].caps.in = 1;
		if (i == 0) {
			config->ep_cfg_in[i].caps.control = 1;
			config->ep_cfg_in[i].caps.mps = CONFIG_UDC_DWC3_EP0_MPS;
		} else {
			config->ep_cfg_in[i].caps.bulk = 1;
			config->ep_cfg_in[i].caps.mps = mps;
		}

		config->ep_cfg_in[i].addr = USB_EP_DIR_IN | i;
		err = udc_register_ep(dev, &config->ep_cfg_in[i]);
		if (err != 0) {
			LOG_ERR("Failed to register IN ep");
			return err;
		}
	}

	return 0;
}

static const struct udc_api udc_dwc3_api = {
	.lock = udc_dwc3_lock,
	.unlock = udc_dwc3_unlock,
	.device_speed = udc_dwc3_device_speed,
	.init = udc_dwc3_init,
	.enable = udc_dwc3_enable,
	.disable = udc_dwc3_disable,
	.shutdown = udc_dwc3_shutdown,
	.set_address = udc_dwc3_set_address,
	.host_wakeup = udc_dwc3_host_wakeup,
	.ep_enable = udc_dwc3_ep_enable,
	.ep_disable = udc_dwc3_ep_disable,
	.ep_set_halt = udc_dwc3_ep_set_halt,
	.ep_clear_halt = udc_dwc3_ep_clear_halt,
	.ep_enqueue = udc_dwc3_ep_enqueue,
	.ep_dequeue = udc_dwc3_ep_dequeue,
};

#define UDC_DWC3_WRAPPER_ROM(n)                                                                    \
	COND_CODE_1(DT_INST_REG_HAS_NAME(n, usb2_wrapper),                                         \
		    (DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(usb2_wrapper, DT_DRV_INST(n)),), ())

#define UDC_DWC3_IRQ_DEFINE(n)                                                                     \
	static void udc_dwc3_irq_enable_##n(const struct device *dev)                                \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), udc_dwc3_isr,               \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
	static void udc_dwc3_irq_disable_##n(const struct device *dev)                             \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		irq_disable(DT_INST_IRQN(n));                                                      \
	}

#define UDC_DWC3_DEVICE_DEFINE(n)                                                                    \
	UDC_DWC3_IRQ_DEFINE(n)                                                                     \
	static struct udc_ep_config ep_cfg_out_##n[UDC_DWC3_NUM_EPS];                                \
	static struct udc_ep_config ep_cfg_in_##n[UDC_DWC3_NUM_EPS];                                  \
                                                                                                   \
	static const struct udc_dwc3_config udc_dwc3_cfg_##n = {                                     \
		DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(core, DT_DRV_INST(n)),                           \
		UDC_DWC3_WRAPPER_ROM(n)                                                            \
		.num_eps = UDC_DWC3_NUM_EPS,                                                       \
		.ep_cfg_in = ep_cfg_in_##n,                                                        \
		.ep_cfg_out = ep_cfg_out_##n,                                                      \
		.speed_idx = DT_ENUM_IDX(DT_DRV_INST(n), maximum_speed),                           \
		.usb2_wrapper_present = DT_INST_REG_HAS_NAME(n, usb2_wrapper),                     \
		.xilinx_cfg = DWC3_XILINX_CONFIG_INIT(n),                                          \
		.irq_enable_fn = udc_dwc3_irq_enable_##n,                                          \
		.irq_disable_fn = udc_dwc3_irq_disable_##n,                                          \
	};                                                                                         \
                                                                                                   \
	static struct udc_dwc3_data udc_priv_##n;                                                  \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                      \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_priv_##n,                                                             \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_dwc3_driver_preinit, NULL, &udc_data_##n,                     \
			      &udc_dwc3_cfg_##n, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,  \
			      &udc_dwc3_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_DWC3_DEVICE_DEFINE)
