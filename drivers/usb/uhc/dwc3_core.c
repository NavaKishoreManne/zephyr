/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "dwc3_core.h"
#include "dwc3_regs.h"
#include "xhci_hw.h"

LOG_MODULE_REGISTER(dwc3_core, CONFIG_USB_DWC3_CORE_LOG_LEVEL);

static inline uint32_t dwc3_readl(mm_reg_t base, uint32_t offset)
{
	return sys_read32(base + offset);
}

static inline void dwc3_writel(mm_reg_t base, uint32_t offset, uint32_t val)
{
	sys_write32(val, base + offset);
}

static inline uint32_t xhci_readl(mm_reg_t base, uint32_t offset)
{
	return sys_read32(base + offset);
}

static inline void xhci_writel(mm_reg_t base, uint32_t offset, uint32_t val)
{
	sys_write32(val, base + offset);
}

static void dwc3_core_phy_soft_reset(mm_reg_t base)
{
	dwc3_writel(base, DWC3_GUSB3PIPECTL(0),
		    dwc3_readl(base, DWC3_GUSB3PIPECTL(0)) | DWC3_GUSB3PIPECTL_PHYSOFTRST);
	dwc3_writel(base, DWC3_GUSB2PHYCFG(0),
		    dwc3_readl(base, DWC3_GUSB2PHYCFG(0)) | DWC3_GUSB2PHYCFG_PHYSOFTRST);

	k_busy_wait(5000);

	dwc3_writel(base, DWC3_GUSB3PIPECTL(0),
		    dwc3_readl(base, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_PHYSOFTRST);
	dwc3_writel(base, DWC3_GUSB2PHYCFG(0),
		    dwc3_readl(base, DWC3_GUSB2PHYCFG(0)) & ~DWC3_GUSB2PHYCFG_PHYSOFTRST);

	k_busy_wait(5000);
}

static int dwc3_core_set_mode(mm_reg_t base, unsigned int prtcap)
{
	uint32_t reg;

	reg = dwc3_readl(base, DWC3_GCTL);
	reg |= DWC3_GCTL_CORESOFTRESET;
	reg &= ~DWC3_GCTL_PRTCAP_MASK;
	reg |= DWC3_GCTL_PRTCAPDIR(prtcap);
	dwc3_writel(base, DWC3_GCTL, reg);

	dwc3_core_phy_soft_reset(base);

	reg = dwc3_readl(base, DWC3_GCTL);
	reg &= ~DWC3_GCTL_CORESOFTRESET;
	dwc3_writel(base, DWC3_GCTL, reg);

	k_busy_wait(5000);

	return 0;
}

int dwc3_core_init_device_mode(const struct device *dev, dwc3_mmio_fn core_mmio)
{
	ARG_UNUSED(dev);

	return dwc3_core_set_mode(core_mmio(dev), DWC3_GCTL_PRTCAP_DEVICE);
}

int dwc3_core_init_host_mode(const struct device *dev, dwc3_mmio_fn core_mmio)
{
	mm_reg_t base = core_mmio(dev);
	uint8_t caplength;
	mm_reg_t op_temp;
	uint32_t reg;
	int timeout;

	caplength = XHCI_CAPLENGTH(xhci_readl(base, XHCI_CAP_CAPBASE));
	op_temp = base + caplength;

	reg = xhci_readl(op_temp, XHCI_OP_USBCMD);
	if (reg & XHCI_USBCMD_RUN) {
		reg &= ~XHCI_USBCMD_RUN;
		xhci_writel(op_temp, XHCI_OP_USBCMD, reg);
		k_busy_wait(1000);
	}

	(void)dwc3_core_set_mode(base, DWC3_GCTL_PRTCAP_HOST);

	caplength = XHCI_CAPLENGTH(xhci_readl(base, XHCI_CAP_CAPBASE));
	op_temp = base + caplength;

	xhci_writel(op_temp, XHCI_OP_USBCMD, XHCI_USBCMD_HCRST);

	timeout = 1000;
	while ((xhci_readl(op_temp, XHCI_OP_USBCMD) & XHCI_USBCMD_HCRST) && timeout > 0) {
		k_busy_wait(100);
		timeout--;
	}
	if (timeout == 0) {
		LOG_ERR("DWC3: HCRST timed out");
		return -ETIMEDOUT;
	}

	reg = dwc3_readl(base, DWC3_OCTL);
	reg &= ~DWC3_OCTL_PERIMODE;
	dwc3_writel(base, DWC3_OCTL, reg);

	return 0;
}
