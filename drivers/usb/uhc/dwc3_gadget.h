/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synopsys DWC3 gadget helpers (AMD Xilinx USBPSU aligned).
 * Reference: embeddedsw/XilinxProcessorIPLib/drivers/usbpsu/
 */

#ifndef ZEPHYR_USB_DWC3_GADGET_H
#define ZEPHYR_USB_DWC3_GADGET_H

#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/device_mmio.h>

struct dwc3_gadget_port;

/** Event ring size (``XUSBPSU_EVENT_BUFFERS_SIZE`` in xusbpsu.h). */
#define DWC3_GADGET_EVENT_BUF_SIZE 256U

struct dwc3_gadget_evt {
	uint8_t buf[DWC3_GADGET_EVENT_BUF_SIZE] __aligned(64);
	uint16_t count;
	uint16_t offset;
};

/**
 * @brief Core soft-reset and GCTL tuning after peripheral mode is selected.
 *
 * Maps ``XUsbPsu_CoreInit()`` (xusbpsu_device.c) without hibernation/clocking.
 *
 * @param base DWC3 ``core`` MMIO base.
 *
 * @retval 0 Success.
 * @retval -ETIMEDOUT CSFTRST did not complete.
 */
int dwc3_gadget_core_init(mm_reg_t base);

/**
 * @brief Program GEVNT* for event buffer 0.
 *
 * Maps ``XUsbPsu_EventBuffersSetup()``.
 */
void dwc3_gadget_event_buffers_setup(mm_reg_t base, struct dwc3_gadget_evt *evt);

/** Maps ``XUsbPsu_SetSpeed()`` for high-speed max. */
void dwc3_gadget_set_speed_hs(mm_reg_t base);

/** Maps DEVTEN mask from ``xusb_freertos_massstorage_example.c``. */
void dwc3_gadget_enable_devt(mm_reg_t base);

/**
 * @brief Set DCTL.RUN_STOP and wait for controller run.
 *
 * Maps ``XUsbPsu_Start()``.
 */
int dwc3_gadget_start(mm_reg_t base);

/**
 * @brief Drain the event buffer (device events only for now).
 *
 * Maps ``XUsbPsu_IntrHandler()`` + ``XUsbPsu_EventBufferHandler()`` +
 * ``XUsbPsu_DeviceEvent()`` subset.
 */
void dwc3_gadget_handle_events(const struct device *udc_dev, mm_reg_t base,
			       struct dwc3_gadget_evt *evt,
			       struct dwc3_gadget_port *port);

#endif /* ZEPHYR_USB_DWC3_GADGET_H */
