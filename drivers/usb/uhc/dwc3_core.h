/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synopsys DWC3 core mode programming (Linux dwc3/core.c aligned).
 * Shared by xHCI host (UHC) and gadget (UDC) drivers.
 */

#ifndef ZEPHYR_USB_DWC3_CORE_H
#define ZEPHYR_USB_DWC3_CORE_H

#include <zephyr/device.h>
#include <zephyr/sys/device_mmio.h>

typedef mm_reg_t (*dwc3_mmio_fn)(const struct device *dev);

/** Stop xHCI RUN if active, soft-reset core, select host port capability. */
int dwc3_core_init_host_mode(const struct device *dev, dwc3_mmio_fn core_mmio);

/** Soft-reset core, select device port capability (gadget). No xHCI setup. */
int dwc3_core_init_device_mode(const struct device *dev, dwc3_mmio_fn core_mmio);

#endif /* ZEPHYR_USB_DWC3_CORE_H */
