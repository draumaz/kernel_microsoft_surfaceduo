// SPDX-License-Identifier: GPL-2.0
/*
 * HID over SPI protocol implementation
 * spi-hid-core.h
 *
 * Copyright (c) 2020 Microsoft Corporation
 *
 * This code is partly based on "HID over I2C protocol implementation:
 *
 *  Copyright (c) 2012 Benjamin Tissoires <benjamin.tissoires@gmail.com>
 *  Copyright (c) 2012 Ecole Nationale de l'Aviation Civile, France
 *  Copyright (c) 2012 Red Hat, Inc
 *
 *  which in turn is partly based on "USB HID support for Linux":
 *
 *  Copyright (c) 1999 Andreas Gal
 *  Copyright (c) 2000-2005 Vojtech Pavlik <vojtech@suse.cz>
 *  Copyright (c) 2005 Michael Haboustak <mike-@cinci.rr.com> for Concept2, Inc
 *  Copyright (c) 2007-2008 Oliver Neukum
 *  Copyright (c) 2006-2010 Jiri Kosina
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License version 2 as published by
 * the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/spi/spi.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/wait.h>
#include <linux/err.h>
#include <linux/string.h>
#include <linux/list.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/hid.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <linux/dma-mapping.h>
#include <linux/crc32.h>
#include <linux/kernel.h>

#include "spi-hid-core.h"
#include "spi-hid_trace.h"

#define SPI_HID_MAX_RESET_ATTEMPTS 3

/*
 * Sleep power mode when runtime-suspended or system-suspended:
 *   0 = D0 (legacy IRQ-mask only, rail stays on)
 *   2 = D2 (SPI_HID_POWER_MODE_SLEEP command, rail stays on)
 *   3 = D3 (full spi_hid_power_down, pm8150_l9 disabled & reset asserted)
 */
static unsigned int power_sleep_mode = 2;
module_param(power_sleep_mode, uint, 0644);
MODULE_PARM_DESC(power_sleep_mode,
		 "Touch controller sleep mode on suspend (0=D0, 2=D2, 3=D3)");

static struct hid_ll_driver spi_hid_ll_driver;

static void spi_hid_parse_dev_desc(struct spi_hid_device_desc_raw *raw,
		struct spi_hid_device_descriptor *desc)
{
	u8 power_caps = le16_to_cpu(raw->wFlags) & 0xff;

	desc->hid_version = le16_to_cpu(raw->bcdVersion);
	desc->report_descriptor_length = le16_to_cpu(raw->wReportDescLength);
	desc->report_descriptor_register =
		le16_to_cpu(raw->wReportDescRegister);
	desc->input_register = le16_to_cpu(raw->wInputRegister);
	if (!desc->input_register)
		desc->input_register = SPI_HID_DEFAULT_INPUT_REGISTER;
	desc->max_input_length = le16_to_cpu(raw->wMaxInputLength);
	desc->output_register = le16_to_cpu(raw->wOutputRegister);
	desc->max_output_length = le16_to_cpu(raw->wMaxOutputLength);
	desc->command_register = le16_to_cpu(raw->wCommandRegister);
	desc->vendor_id = le16_to_cpu(raw->wVendorID);
	desc->product_id = le16_to_cpu(raw->wProductID);
	desc->version_id = le16_to_cpu(raw->wVersionID);
	desc->device_power_support = (power_caps >> 6) & 0x03;
	desc->power_response_delay = (power_caps & 0x3f) << 1;
}

static void spi_hid_populate_input_header(__u8 *buf,
		struct spi_hid_input_header *header)
{
	header->version       = (buf[0] >> 0) & 0xf;
	header->report_type   = (buf[0] >> 4) & 0xf;
	header->fragment_id   = (buf[1] >> 0) & 0xf;
	header->report_length = ((((buf[1] >> 4) & 0xf) << 0) |
			(buf[2] << 4)) * 4;
	header->sync_const    = buf[3];
}

static void spi_hid_populate_input_body(__u8 *buf,
		struct spi_hid_input_body *body)
{
	body->content_length = (buf[0] | (buf[1] << 8)) -
		(sizeof(body->content_length) + sizeof(body->content_id));
	body->content_id = buf[2];
}

static void spi_hid_input_report_prepare(struct spi_hid_input_buf *buf,
		struct spi_hid_input_report *report)
{
	struct spi_hid_input_header header;
	struct spi_hid_input_body body;

	spi_hid_populate_input_header(buf->header, &header);
	spi_hid_populate_input_body(buf->body, &body);
	report->report_type = header.report_type;
	report->content_length = body.content_length;
	report->content_id = body.content_id;
	report->content = buf->content;
}

static void spi_hid_output_header(__u8 *buf,
		u16 output_register, u16 output_report_length)
{
	buf[0] = SPI_HID_OUTPUT_HEADER_OPCODE_WRITE;
	buf[1] = (output_register >> 16) & 0xff;
	buf[2] = (output_register >> 8) & 0xff;
	buf[3] = (output_register >> 0) & 0xff;
	buf[4] = (SPI_HID_OUTPUT_HEADER_VERSION << 0) |
			(((output_report_length >> 0) & 0xf) << 4);
	buf[5] = (output_report_length >> 4) & 0xff;
}

static void spi_hid_output_body(__u8 *buf,
		struct spi_hid_output_report *report)
{
	/*
	 * Per the HID-over-SPI protocol the content_length field includes
	 * its own 2 bytes and the 1-byte content id.
	 */
	u16 content_length = report->content_length + 3;

	buf[0] = report->content_type;
	buf[1] = (content_length >> 0) & 0xff;
	buf[2] = (content_length >> 8) & 0xff;
	buf[3] = report->content_id;
}

static void spi_hid_read_approval(u32 input_register, u8 *buf)
{
	buf[0] = SPI_HID_READ_APPROVAL_OPCODE_READ;
	buf[1] = (input_register >> 16) & 0xff;
	buf[2] = (input_register >> 8) & 0xff;
	buf[3] = (input_register >> 0) & 0xff;
	buf[4] = SPI_HID_READ_APPROVAL_CONSTANT;
}

static void spi_hid_input_complete(void *_shid)
{
	struct spi_hid *shid = _shid;

	if (shid->input_rx_target && shid->input_rx_len)
		memcpy(shid->input_rx_target,
		       shid->input_rx_buf + SPI_HID_READ_APPROVAL_LEN,
		       shid->input_rx_len);

	if (shid->input_rx_complete)
		shid->input_rx_complete(shid);
}

static int spi_hid_input_async(struct spi_hid *shid, void *buf, u16 length,
		void (*complete)(void*))
{
	int ret;

	/*
	 * Surface Duo stock 4.14 driver sends read approval + header/body in
	 * one full-duplex transfer. The QUP GENI SPI controller does not handle
	 * the split TX-only + RX-only transfer sequence reliably for this
	 * device (returns 02 02 02 02 header); mirror 4.14 single-xfer layout.
	 */
	spi_hid_read_approval(shid->desc.input_register, shid->input_txrx);
	memset(shid->input_txrx + SPI_HID_READ_APPROVAL_LEN, 0, length);

	shid->input_rx_target = buf;
	shid->input_rx_len = length;
	shid->input_rx_complete = complete;

	memset(&shid->input_transfer[0], 0, sizeof(shid->input_transfer[0]));
	shid->input_transfer[0].tx_buf = shid->input_txrx;
	shid->input_transfer[0].rx_buf = shid->input_rx_buf;
	shid->input_transfer[0].len = SPI_HID_READ_APPROVAL_LEN + length;

	spi_message_init_with_transfers(&shid->input_message,
			shid->input_transfer, 1);

	shid->input_message.complete = spi_hid_input_complete;
	shid->input_message.context = shid;

	trace_spi_hid_input_async(shid,
			shid->input_transfer[0].tx_buf,
			SPI_HID_READ_APPROVAL_LEN,
			shid->input_transfer[0].rx_buf,
			length, 0);

	ret = spi_async(shid->spi, &shid->input_message);
	if (ret) {
		shid->bus_error_count++;
		shid->bus_last_error = ret;
	}

	return ret;
}

static bool spi_hid_input_busy(struct spi_hid *shid)
{
	unsigned long flags;
	bool busy;

	spin_lock_irqsave(&shid->input_lock, flags);
	busy = shid->input_in_flight;
	spin_unlock_irqrestore(&shid->input_lock, flags);

	return busy;
}

static void spi_hid_finish_input_locked(struct spi_hid *shid, bool schedule_err)
{
	shid->input_stage = SPI_HID_INPUT_STAGE_IDLE;
	shid->input_transfer_pending = 0;
	shid->input_in_flight = false;
	wake_up_all(&shid->input_done_wait);
	if (schedule_err)
		schedule_work(&shid->error_work);
	schedule_work(&shid->irq_enable_work);
}

static int spi_hid_output(struct spi_hid *shid, void *buf, u16 length)
{
	struct spi_transfer transfer;
	struct spi_message message;
	int ret;

	memset(&transfer, 0, sizeof(transfer));

	transfer.tx_buf = buf;
	transfer.len = length;

	spi_message_init_with_transfers(&message, &transfer, 1);

	/*
	 * Serialize output writes against the two-stage async input read
	 * (header -> body) so Surface G6 framing is never interleaved.
	 */
	disable_irq(shid->spi->irq);
	if (!wait_event_timeout(shid->input_done_wait,
				!spi_hid_input_busy(shid),
				msecs_to_jiffies(500))) {
		dev_err(&shid->spi->dev,
			"timed out waiting for in-flight input before output\n");
	}

	/*
	 * REVISIT: Should output be asynchronous?
	 *
	 * According to Documentation/hid/hid-transport.rst, ->output_report()
	 * must be implemented as an asynchronous operation.
	 */
	trace_spi_hid_output_begin(shid, transfer.tx_buf,
			transfer.len, NULL, 0, 0);

	ret = spi_sync(shid->spi, &message);

	trace_spi_hid_output_end(shid, transfer.tx_buf,
			transfer.len, NULL, 0, ret);

	enable_irq(shid->spi->irq);

	if (ret) {
		shid->bus_error_count++;
		shid->bus_last_error = ret;
	}

	return ret;
}

static const char *const spi_hid_power_mode_string(u8 power_state)
{
	switch (power_state) {
	case SPI_HID_POWER_MODE_ACTIVE:
		return "d0";
	case SPI_HID_POWER_MODE_SLEEP:
		return "d2";
	case SPI_HID_POWER_MODE_OFF:
		return "d3";
	case SPI_HID_POWER_MODE_WAKING_SLEEP:
		return "d3*";
	default:
		return "unknown";
	}
}

static int spi_hid_power_down(struct spi_hid *shid)
{
	struct device *dev = &shid->spi->dev;
	int ret;

	if (!shid->powered)
		return 0;

	pinctrl_select_state(shid->pinctrl, shid->pinctrl_sleep);

	ret = regulator_disable(shid->supply);
	if (ret) {
		dev_err(dev, "failed to disable regulator\n");
		return ret;
	}

	shid->powered = false;

	return 0;
}

static struct hid_device *spi_hid_disconnect_hid(struct spi_hid *shid)
{
	struct hid_device *hid = shid->hid;

	if (hid)
		pm_runtime_get_noresume(&shid->spi->dev);
	shid->hid = NULL;
	shid->ready = false;
	sysfs_notify(&shid->spi->dev.kobj, NULL, "ready");

	return hid;
}

static void spi_hid_stop_hid(struct spi_hid *shid)
{
	struct hid_device *hid;

	hid = spi_hid_disconnect_hid(shid);
	if (hid) {
		cancel_work_sync(&shid->create_device_work);
		cancel_work_sync(&shid->refresh_device_work);
		hid_destroy_device(hid);
	}
}

static int spi_hid_error_handler(struct spi_hid *shid)
{
	struct device *dev = &shid->spi->dev;
	struct hid_device *hid = NULL;
	unsigned long flags;
	int ret = 0;

	mutex_lock(&shid->power_lock);
	if (shid->power_state == SPI_HID_POWER_MODE_OFF || shid->suspended) {
		mutex_unlock(&shid->power_lock);
		return 0;
	}

	dev_err(dev, "Error Handler\n");

	if (shid->irq_enabled) {
		disable_irq(shid->spi->irq);
		shid->irq_enabled = false;
	}

	if (!wait_event_timeout(shid->input_done_wait,
				!spi_hid_input_busy(shid),
				msecs_to_jiffies(500))) {
		dev_warn(dev, "%s: timed out draining in-flight input\n",
			 __func__);
	}
	flush_work(&shid->irq_enable_work);

	shid->output_aborted = true;
	complete_all(&shid->output_done);

	if (shid->attempts++ >= SPI_HID_MAX_RESET_ATTEMPTS) {
		dev_err(dev, "unresponsive device, aborting.\n");
		hid = spi_hid_disconnect_hid(shid);
		shid->power_state = SPI_HID_POWER_MODE_OFF;
		wake_up_all(&shid->ready_wait);
		spi_hid_power_down(shid);
		mutex_unlock(&shid->power_lock);

		if (hid) {
			cancel_work_sync(&shid->create_device_work);
			cancel_work_sync(&shid->refresh_device_work);
			hid_destroy_device(hid);
		}

		return -ESHUTDOWN;
	}

	if (!shid->opening && shid->hid) {
		shid->refresh_in_progress = true;
		hid = spi_hid_disconnect_hid(shid);
	} else {
		shid->ready = false;
		sysfs_notify(&dev->kobj, NULL, "ready");
	}

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_reset);
	if (ret) {
		dev_err(dev, "Power Reset failed\n");
		wake_up_all(&shid->ready_wait);
		mutex_unlock(&shid->power_lock);
		if (hid) {
			hid_destroy_device(hid);
			mutex_lock(&shid->power_lock);
			shid->refresh_in_progress = false;
			mutex_unlock(&shid->power_lock);
		}
		return ret;
	}

	shid->power_state = SPI_HID_POWER_MODE_OFF;
	spin_lock_irqsave(&shid->input_lock, flags);
	shid->input_stage = SPI_HID_INPUT_STAGE_IDLE;
	shid->input_transfer_pending = 0;
	shid->input_in_flight = false;
	wake_up_all(&shid->input_done_wait);
	spin_unlock_irqrestore(&shid->input_lock, flags);
	mutex_unlock(&shid->power_lock);

	/*
	 * Notify userspace immediately outside power_lock/shid->lock so
	 * touchpen@1.0-service drops the stale /dev/hidraw fd while the
	 * controller resets (avoids ABBA deadlock with hidraw minors_lock).
	 */
	if (hid)
		hid_destroy_device(hid);

	cancel_work_sync(&shid->reset_work);

	/* Drive reset for at least 100 ms */
	msleep(100);

	mutex_lock(&shid->power_lock);
	shid->power_state = SPI_HID_POWER_MODE_ACTIVE;
	shid->output_aborted = false;
	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_active);
	if (ret) {
		dev_err(dev, "Power Restart failed\n");
		shid->power_state = SPI_HID_POWER_MODE_OFF;
		wake_up_all(&shid->ready_wait);
		mutex_unlock(&shid->power_lock);
		return ret;
	}

	if (shid->suspended) {
		shid->irq_suspended = true;
	} else if (!shid->irq_enabled) {
		enable_irq(shid->spi->irq);
		shid->irq_enabled = true;
	}

	mutex_unlock(&shid->power_lock);
	return ret;
}

static void spi_hid_error_work(struct work_struct *work)
{
	struct spi_hid *shid = container_of(work, struct spi_hid, error_work);
	struct device *dev = &shid->spi->dev;
	int ret;

	/* A failed hid_add_device() must unwind before we detach its HID. */
	flush_work(&shid->create_device_work);
	flush_work(&shid->refresh_device_work);
	ret = spi_hid_error_handler(shid);
	if (ret)
		dev_err(dev, "%s: error handler failed\n", __func__);
}

/**
 * Handle the reset response from the FW by sending a request for the device
 * descriptor.
 * @shid: a pointer to the driver context
 */
static void spi_hid_reset_work(struct work_struct *work)
{
	struct spi_hid *shid =
		container_of(work, struct spi_hid, reset_work);
	struct device *dev = &shid->spi->dev;
	struct spi_hid_output_buf *buf = &shid->output;
	struct hid_device *hid = NULL;
	int ret;

	trace_spi_hid_reset_work(shid);

	dev_dbg(dev, "Reset Handler\n");
	if (shid->ready) {
		dev_err(dev, "Spontaneous FW reset!\n");
		shid->dir_count++;
		mutex_lock(&shid->power_lock);
		shid->output_aborted = true;
		complete_all(&shid->output_done);
		if (!shid->opening && shid->hid) {
			shid->refresh_in_progress = true;
			hid = spi_hid_disconnect_hid(shid);
		} else {
			shid->ready = false;
			sysfs_notify(&dev->kobj, NULL, "ready");
		}
		mutex_unlock(&shid->power_lock);
		if (hid)
			hid_destroy_device(hid);
	}

	if (flush_work(&shid->create_device_work))
		dev_err(dev, "Reset handler waited for create_device_work");

	if (flush_work(&shid->refresh_device_work))
		dev_err(dev, "Reset handler waited for refresh_device_work");

	mutex_lock(&shid->power_lock);
	if (shid->power_state == SPI_HID_POWER_MODE_OFF || shid->suspended) {
		mutex_unlock(&shid->power_lock);
		return;
	}
	mutex_unlock(&shid->power_lock);

	mutex_lock(&shid->lock);
	shid->output_aborted = false;
	memset(&buf->body, 0x00, SPI_HID_OUTPUT_BODY_LEN);
	spi_hid_output_header(buf->header, shid->hid_desc_addr,
			round_up(sizeof(buf->body), 4));
	/* One reset handshake may dispatch exactly one descriptor worker. */
	WRITE_ONCE(shid->descriptor_pending, true);
	ret = spi_hid_output(shid, buf, SPI_HID_OUTPUT_HEADER_LEN +
			SPI_HID_OUTPUT_BODY_LEN);
	mutex_unlock(&shid->lock);
	if (ret) {
		WRITE_ONCE(shid->descriptor_pending, false);
		dev_err(dev, "failed to send device descriptor request\n");
		schedule_work(&shid->error_work);
		return;
	}
}

static int spi_hid_input_report_handler(struct spi_hid *shid,
		struct spi_hid_input_buf *buf)
{
	struct device *dev = &shid->spi->dev;
	struct spi_hid_input_report r;
	int ret;

	dev_dbg(dev, "Input Report Handler\n");

	trace_spi_hid_input_report_handler(shid);

	if (!shid->ready) {
		dev_err(dev, "discarding input report, not ready!\n");
		return 0;
	}

	if (shid->refresh_in_progress) {
		dev_err(dev, "discarding input report, refresh in progress!\n");
		return 0;
	}

	if (!shid->hid) {
		dev_err(dev, "discarding input report, no HID device!\n");
		return 0;
	}

	spi_hid_input_report_prepare(buf, &r);

	if (shid->perf_mode &&
			(r.content_id == SPI_HID_RIGHT_SCREEN_TOUCH_HEAT_MAP_REPORT_ID ||
			r.content_id == SPI_HID_LEFT_SCREEN_TOUCH_HEAT_MAP_REPORT_ID)) {
		r.content[1] = shid->touch_signature_index >> 8;
		r.content[0] = shid->touch_signature_index++;
	}

	ret = hid_input_report(shid->hid, HID_INPUT_REPORT,
			r.content - 1,
			r.content_length + 1, 1);

	if (shid->perf_mode &&
			(r.content_id == SPI_HID_HEARTBEAT_REPORT_ID ||
			r.content_id == SPI_HID_RIGHT_SCREEN_TOUCH_HEAT_MAP_REPORT_ID ||
			r.content_id == SPI_HID_LEFT_SCREEN_TOUCH_HEAT_MAP_REPORT_ID)) {
		shid->latencies[shid->latency_index].end_time = ktime_get_ns();
		shid->latencies[shid->latency_index].report_id = r.content_id;
		shid->latencies[shid->latency_index].signature = (r.content[1] << 8) | r.content[0];
		shid->latencies[shid->latency_index].start_time = shid->interrupt_time_stamps[0];

		shid->latency_index = (shid->latency_index + 1) % SPI_HID_MAX_LATENCIES;
	}

	if (ret == -ENODEV || ret == -EBUSY) {
		dev_err(dev, "ignoring report --> %d\n", ret);
		return 0;
	}

	return ret;
}

static int spi_hid_response_handler(struct spi_hid *shid,
		struct spi_hid_input_buf *buf)
{
	trace_spi_hid_response_handler(shid);
	dev_dbg(&shid->spi->dev, "Response Handler\n");

	/* completion_done returns 0 if there are waiters, otherwise 1 */
	if (completion_done(&shid->output_done))
		dev_err(&shid->spi->dev, "Unexpected response report\n");
	else
		complete(&shid->output_done);

	return 0;
}

static int spi_hid_send_output_report(struct spi_hid *shid, u32 output_register,
		struct spi_hid_output_report *report)
{
	struct spi_hid_output_buf *buf = &shid->output;
	struct device *dev = &shid->spi->dev;

	u16 padded_length;
	u16 body_length;
	u8 padding;
	u16 max_length;

	int ret;

	body_length = sizeof(buf->body) + report->content_length;
	padded_length = round_up(body_length, 4);
	padding = padded_length - body_length;
	max_length = shid->desc.max_output_length + sizeof(buf->body);

	if (padded_length < report->content_length) {
		dev_err(dev, "Output report padded_length overflow\n");
		ret = -E2BIG;
		goto out;
	}

	if (padded_length > max_length) {
		dev_err(dev, "Output report too big\n");
		ret = -E2BIG;
		goto out;
	}

	spi_hid_output_header(buf->header, output_register, padded_length);
	spi_hid_output_body(buf->body, report);

	if (report->content_length)
		memcpy(&buf->content, report->content, report->content_length);

	memset(&buf->content[report->content_length], 0, padding);

	ret = spi_hid_output(shid, buf, sizeof(buf->header) +
			padded_length);
	if (ret) {
		dev_err(dev, "failed output transfer\n");
		goto out;
	}

	return 0;

out:
	return ret;
}

/*
* This function shouldn't be called from the interrupt thread context since it
* waits for completion that gets completed in one of the future runs of the
* interrupt thread.
*/
static int spi_hid_sync_request(struct spi_hid *shid, u16 output_register,
		struct spi_hid_output_report *report)
{
	struct device *dev = &shid->spi->dev;
	int ret = 0;

	shid->output_aborted = false;
	reinit_completion(&shid->output_done);

	ret = spi_hid_send_output_report(shid, output_register,
			report);
	if (ret) {
		dev_err(dev, "failed to transfer output report\n");
		return ret;
	}

	/*
	 * A second caller must not reinitialize output_done or replace the
	 * shared response before the first caller consumes it. The async
	 * input callback completes under input_lock, never this mutex.
	 */
	ret = wait_for_completion_interruptible_timeout(&shid->output_done,
			msecs_to_jiffies(1000));
	if (ret < 0)
		return ret;
	if (ret == 0) {
		dev_err(dev, "response timed out\n");
		schedule_work(&shid->error_work);
		return -ETIMEDOUT;
	}
	if (shid->output_aborted)
		return -ENODEV;

	return 0;
}

/*
* This function returns the length of the report descriptor, or a negative
* error code if something went wrong.
*/
static int spi_hid_report_descriptor_request(struct spi_hid *shid)
{
	int ret;
	struct device *dev = &shid->spi->dev;
	struct spi_hid_output_report report = {
		.content_type = SPI_HID_CONTENT_TYPE_COMMAND,
		.content_length = 0,
		.content_id = 0,
		.content = NULL,
	};


	ret =  spi_hid_sync_request(shid,
			shid->desc.report_descriptor_register, &report);
	if (ret) {
		dev_err(dev, "Expected report descriptor not received!\n");
		goto out;
	}

	ret = (shid->response.body[0] | (shid->response.body[1] << 8)) - 3;
	if (ret != shid->desc.report_descriptor_length) {
		dev_err(dev, "Received report descriptor length doesn't match device descriptor field, using min of the two\n");
		ret = min_t(unsigned int, ret,
			shid->desc.report_descriptor_length);
	}
out:
	return ret;
}

static int spi_hid_process_input_report(struct spi_hid *shid,
		struct spi_hid_input_buf *buf)
{
	struct spi_hid_input_header header;
	struct spi_hid_input_body body;
	struct device *dev = &shid->spi->dev;
	struct spi_hid_device_desc_raw *raw;
	int ret;

	trace_spi_hid_process_input_report(shid);

	spi_hid_populate_input_header(buf->header, &header);
	spi_hid_populate_input_body(buf->body, &body);

	if (body.content_length > header.report_length) {
		dev_err(dev, "Bad body length %d > %d\n", body.content_length,
							header.report_length);
		return -EINVAL;
	}

	if (body.content_id == SPI_HID_HEARTBEAT_REPORT_ID) {
		dev_warn(dev, "Heartbeat ID 0x%x from device %u\n",
			buf->content[1], buf->content[0]);
	}

	switch (header.report_type) {
	case SPI_HID_REPORT_TYPE_DATA:
		ret = spi_hid_input_report_handler(shid, buf);
		break;
	case SPI_HID_REPORT_TYPE_RESET_RESP:
		WRITE_ONCE(shid->descriptor_pending, false);
		if (READ_ONCE(shid->ready))
			dev_warn_ratelimited(dev, "RESET_RESP state=%u rpm_suspended=%u opening=%u\n",
					     READ_ONCE(shid->power_state),
					     READ_ONCE(shid->rpm_suspended),
					     READ_ONCE(shid->opening));
		schedule_work(&shid->reset_work);
		ret = 0;
		break;
	case SPI_HID_REPORT_TYPE_DEVICE_DESC:
		dev_dbg(dev, "Received device descriptor\n");
		if (!xchg(&shid->descriptor_pending, false)) {
			dev_warn_ratelimited(dev, "Ignoring unsolicited device descriptor\n");
			return 0;
		}
		raw = (struct spi_hid_device_desc_raw *) buf->content;
		spi_hid_parse_dev_desc(raw, &shid->desc);
		dev_info_once(dev,
			      "desc: wFlags=0x%04x power_support=%u power_delay=%u ms cmd_reg=0x%04x\n",
			      le16_to_cpu(raw->wFlags),
			      shid->desc.device_power_support,
			      shid->desc.power_response_delay,
			      shid->desc.command_register);
		if (!shid->hid) {
			schedule_work(&shid->create_device_work);
		} else {
			schedule_work(&shid->refresh_device_work);
		}
		ret = 0;
		break;
	case SPI_HID_REPORT_TYPE_COMMAND_RESP:
	case SPI_HID_REPORT_TYPE_GET_FEATURE_RESP:
		if (!shid->ready) {
			dev_err(dev,
				"Unexpected response report type while not ready: 0x%x\n",
				header.report_type);
			ret = -EINVAL;
			break;
		}
		/* fall through */
	case SPI_HID_REPORT_TYPE_REPORT_DESC:
		ret = spi_hid_response_handler(shid, buf);
		break;
	default:
		dev_err(dev, "Unknown input report: 0x%x\n", header.report_type);
		ret = -EINVAL;
		break;
	}


	return ret;
}

static int spi_hid_bus_validate_header(struct spi_hid *shid, struct spi_hid_input_header *header)
{
	struct device *dev = &shid->spi->dev;

	if (header->sync_const != SPI_HID_INPUT_HEADER_SYNC_BYTE) {
		dev_err(dev, "Invalid input report sync constant (0x%x)\n",
				header->sync_const);
		return -EINVAL;
	}

	if (header->version != SPI_HID_INPUT_HEADER_VERSION) {
		dev_err(dev, "Unknown input report version (v 0x%x)\n",
				header->version);
		return -EINVAL;
	}

	if (shid->desc.max_input_length != 0 && header->report_length > shid->desc.max_input_length) {
		dev_err(dev, "Report body of size %u larger than max expected of %u\n",
				header->report_length, shid->desc.max_input_length);
		return -EMSGSIZE;
	}

	return 0;
}

static int spi_hid_enter_sleep(struct spi_hid *shid, bool system_suspend);
static int spi_hid_exit_sleep(struct spi_hid *shid, bool system_suspend);

static int spi_hid_child_runtime_suspend(struct device *dev)
{
	struct hid_device *hid = to_hid_device(dev);
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi ? spi_get_drvdata(spi) : NULL;

	if (!shid)
		return 0;

	return spi_hid_enter_sleep(shid, false);
}

static int spi_hid_child_runtime_resume(struct device *dev)
{
	struct hid_device *hid = to_hid_device(dev);
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi ? spi_get_drvdata(spi) : NULL;

	if (!shid)
		return 0;

	return spi_hid_exit_sleep(shid, false);
}

static int spi_hid_child_runtime_idle(struct device *dev)
{
	return 0;
}

static struct dev_pm_domain spi_hid_child_pm_domain = {
	.ops = {
		.runtime_suspend = spi_hid_child_runtime_suspend,
		.runtime_resume = spi_hid_child_runtime_resume,
		.runtime_idle = spi_hid_child_runtime_idle,
	},
};

static int spi_hid_create_device(struct spi_hid *shid)
{
	struct hid_device *hid;
	struct device *dev = &shid->spi->dev;
	int ret;

	hid = hid_allocate_device();

	if (IS_ERR(hid)) {
		dev_err(dev, "Failed to allocate hid device: %ld\n",
				PTR_ERR(hid));
		ret = PTR_ERR(hid);
		return ret;
	}

	hid->driver_data = shid->spi;
	hid->ll_driver = &spi_hid_ll_driver;
	hid->dev.parent = &shid->spi->dev;
	hid->bus = BUS_SPI;
	hid->version = shid->desc.hid_version;
	hid->vendor = shid->desc.vendor_id;
	hid->product = shid->desc.product_id;

	snprintf(hid->name, sizeof(hid->name), "spi %04hX:%04hX",
			hid->vendor, hid->product);
	strlcpy(hid->phys, dev_name(&shid->spi->dev), sizeof(hid->phys));

	shid->hid = hid;
	/*
	 * The device descriptor has already been fetched at this point, so the
	 * transport is usable. Mark it ready before hid_add_device() so that
	 * HID drivers probing during registration (and userspace right after)
	 * can issue get/set feature reports instead of getting -ENODEV.
	 */
	shid->ready = true;
	sysfs_notify(&dev->kobj, NULL, "ready");
	wake_up_all(&shid->ready_wait);

	/*
	 * Enable Runtime PM on the child hid_device with a minimal pm_domain
	 * so vendor.surface.touchpen writing "auto"/"on" to
	 * <hid>/power/control transitions cleanly and drives parent spi1.0.
	 */
	hid->dev.pm_domain = &spi_hid_child_pm_domain;
	pm_runtime_set_active(&hid->dev);
	pm_runtime_enable(&hid->dev);
	pm_runtime_forbid(&hid->dev);

	ret = hid_add_device(hid);
	if (ret) {
		dev_err(dev, "Failed to add hid device: %d\n", ret);
		/*
		* We likely got here because report descriptor request timed
		* out. Let's disconnect and destroy the hid_device structure.
		*/
		hid = spi_hid_disconnect_hid(shid);
		if (hid) {
			/* Registration never dropped the parent's existing hold. */
			pm_runtime_put_noidle(dev);
			hid_destroy_device(hid);
		}
		return ret;
	}

	pm_runtime_put(&shid->spi->dev);

	return 0;
}

static void spi_hid_create_device_work(struct work_struct *work)
{
	struct spi_hid *shid =
		container_of(work, struct spi_hid, create_device_work);
	struct device *dev = &shid->spi->dev;
	u8 prev_state;
	int ret;

	trace_spi_hid_create_device_work(shid);
	dev_dbg(dev, "Create device work\n");

	if (shid->desc.hid_version != SPI_HID_SUPPORTED_VERSION) {
		dev_err(dev, "Unsupported device descriptor version %4x\n",
			shid->desc.hid_version);
		schedule_work(&shid->error_work);
		return;
	}

	ret = spi_hid_create_device(shid);
	if (ret) {
		dev_err(dev, "Failed to create hid device\n");
		mutex_lock(&shid->power_lock);
		if (shid->boot_init_done)
			shid->refresh_in_progress = false;
		mutex_unlock(&shid->power_lock);
		return;
	}

	shid->attempts = 0;

	mutex_lock(&shid->power_lock);
	prev_state = shid->power_state;
	if (!shid->boot_init_done) {
		shid->boot_init_done = true;
		if (!shid->hid_opened) {
			if (shid->irq_enabled) {
				disable_irq(shid->spi->irq);
				shid->irq_enabled = false;
			} else {
				dev_err(dev, "%s called with interrupt already disabled\n",
						__func__);
				shid->logic_error_count++;
				shid->logic_last_error = -ENOEXEC;
			}
			wait_event_timeout(shid->input_done_wait,
					   !spi_hid_input_busy(shid),
					   msecs_to_jiffies(500));
			flush_work(&shid->irq_enable_work);
			shid->ready = false;
			sysfs_notify(&dev->kobj, NULL, "ready");
			wake_up_all(&shid->ready_wait);
			ret = spi_hid_power_down(shid);
			if (ret) {
				dev_err(dev, "%s: could not power down\n", __func__);
				mutex_unlock(&shid->power_lock);
				return;
			}
			shid->power_state = SPI_HID_POWER_MODE_OFF;
			dev_err(dev, "%s: %s -> %s\n", __func__,
					spi_hid_power_mode_string(prev_state),
					spi_hid_power_mode_string(shid->power_state));
		}
	} else {
		shid->refresh_in_progress = false;
		dev_info(dev, "%s: recreated HID device after reset\n", __func__);
	}
	mutex_unlock(&shid->power_lock);
}

static void spi_hid_refresh_device_work(struct work_struct *work)
{
	struct spi_hid *shid =
		container_of(work, struct spi_hid, refresh_device_work);
	struct device *dev = &shid->spi->dev;
	struct hid_device *hid;
	int ret;
	u32 new_crc32;

	trace_spi_hid_refresh_device_work(shid);
	dev_dbg(dev, "Refresh device work\n");

	if (shid->desc.hid_version != SPI_HID_SUPPORTED_VERSION) {
		dev_err(dev, "Unsupported device descriptor version %4x\n",
			shid->desc.hid_version);
		schedule_work(&shid->error_work);
		return;
	}

	mutex_lock(&shid->power_lock);

	if (shid->power_state == SPI_HID_POWER_MODE_OFF || shid->suspended) {
		mutex_unlock(&shid->power_lock);
		return;
	}

	mutex_lock(&shid->lock);
	ret = spi_hid_report_descriptor_request(shid);
	if (ret >= 0)
		new_crc32 = crc32_le(0, shid->response.content, ret);
	mutex_unlock(&shid->lock);
	if (ret < 0) {
		dev_err(dev, "Refresh: failed report descriptor request, error %d", ret);
		mutex_unlock(&shid->power_lock);
		return;
	}

	if (shid->opening ||
	    (shid->d3_resuming && new_crc32 == shid->report_descriptor_crc32)) {
		shid->attempts = 0;
		shid->report_descriptor_crc32 = new_crc32;
		shid->d3_resuming = false;
		shid->ready = true;
		sysfs_notify(&dev->kobj, NULL, "ready");
		wake_up_all(&shid->ready_wait);
		mutex_unlock(&shid->power_lock);
		return;
	}
	shid->d3_resuming = false;

	/*
	 * Always recreate the HID device after a runtime reset so
	 * vendor.surface.touchpen@1.0-service reopens /dev/hidraw and
	 * re-applies full digitizer/pen configuration.
	 */
	dev_err(dev, "Re-creating the HID device\n");

	shid->report_descriptor_crc32 = new_crc32;
	shid->refresh_in_progress = true;

	hid = spi_hid_disconnect_hid(shid);
	mutex_unlock(&shid->power_lock);

	if (hid)
		hid_destroy_device(hid);

	ret = spi_hid_create_device(shid);
	if (ret)
		dev_err(dev, "Failed to create hid device\n");

	mutex_lock(&shid->power_lock);
	shid->refresh_in_progress = false;
	if (!ret && shid->power_state == SPI_HID_POWER_MODE_ACTIVE) {
		shid->attempts = 0;
		shid->ready = true;
		sysfs_notify(&dev->kobj, NULL, "ready");
		wake_up_all(&shid->ready_wait);
	}
	mutex_unlock(&shid->power_lock);
}

static void spi_hid_input_header_complete(void *_shid);

static void spi_hid_input_body_complete(void *_shid)
{
	struct spi_hid *shid = _shid;
	struct device *dev = &shid->spi->dev;
	unsigned long flags;
	int ret;
	struct spi_hid_input_buf *buf;
	struct spi_hid_input_header header;

	spin_lock_irqsave(&shid->input_lock, flags);
	shid->input_stage = SPI_HID_INPUT_STAGE_IDLE;

	if (!shid->powered) {
		spi_hid_finish_input_locked(shid, false);
		goto out;
	}

	trace_spi_hid_input_body_complete(shid,
			shid->input_transfer[0].tx_buf,
			shid->input_transfer[0].len,
			shid->input_transfer[1].rx_buf,
			shid->input_transfer[1].len,
			shid->input_message.status);

	if (shid->input_message.status < 0) {
		dev_warn(dev, "error reading body, resetting %d\n",
				shid->input_message.status);
		shid->bus_error_count++;
		shid->bus_last_error = shid->input_message.status;
		spi_hid_finish_input_locked(shid, true);
		goto out;
	}

	if (shid->power_state == SPI_HID_POWER_MODE_OFF) {
		dev_warn(dev, "input body complete called while device is "
				"off\n");
		spi_hid_finish_input_locked(shid, false);
		goto out;
	}

	spi_hid_populate_input_header(shid->input.header, &header);
	buf = &shid->input;
	if (header.report_type == SPI_HID_REPORT_TYPE_COMMAND_RESP ||
		header.report_type == SPI_HID_REPORT_TYPE_GET_FEATURE_RESP ||
		header.report_type == SPI_HID_REPORT_TYPE_REPORT_DESC) {
			buf = &shid->response;
	}

	ret = spi_hid_process_input_report(shid, buf);
	if (ret) {
		dev_err(dev, "failed input callback: %d\n", ret);
		spi_hid_finish_input_locked(shid, true);
		goto out;
	}

	if (--shid->input_transfer_pending) {
		buf = &shid->input;

		// On interrupt, the old start value is stored at index 1. This replaces it back to 0 after the interrupt
		shid->interrupt_time_stamps[0] = shid->interrupt_time_stamps[1];

		ret = spi_hid_input_async(shid, buf->header,
				sizeof(buf->header),
				spi_hid_input_header_complete);
		if (ret) {
			dev_err(dev, "failed to start header --> %d\n", ret);
			spi_hid_finish_input_locked(shid, true);
		}
	} else {
		shid->input_in_flight = false;
		wake_up_all(&shid->input_done_wait);
		schedule_work(&shid->irq_enable_work);
	}

out:
	spin_unlock_irqrestore(&shid->input_lock, flags);
}

static void spi_hid_input_header_complete(void *_shid)
{
	struct spi_hid *shid = _shid;
	struct device *dev = &shid->spi->dev;
	struct spi_hid_input_header header;
	struct spi_hid_input_buf *buf;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&shid->input_lock, flags);
	if (!shid->powered) {
		spi_hid_finish_input_locked(shid, false);
		goto out;
	}

	trace_spi_hid_input_header_complete(shid,
			shid->input_transfer[0].tx_buf,
			shid->input_transfer[0].len,
			shid->input_transfer[1].rx_buf,
			shid->input_transfer[1].len,
			shid->input_message.status);

	if (shid->input_message.status < 0) {
		dev_warn(dev, "error reading header, resetting %d\n",
				shid->input_message.status);
		shid->bus_error_count++;
		shid->bus_last_error = shid->input_message.status;
		spi_hid_finish_input_locked(shid, true);
		goto out;
	}

	if (shid->power_state == SPI_HID_POWER_MODE_OFF) {
		dev_warn(dev, "input header complete called while device is "
				"off\n");
		spi_hid_finish_input_locked(shid, false);
		goto out;
	}

	spi_hid_populate_input_header(shid->input.header, &header);

	ret = spi_hid_bus_validate_header(shid, &header);
	if (ret) {
		dev_err(dev, "failed to validate header: %d\n", ret);
		print_hex_dump(KERN_ERR, "spi_hid: header buffer: ",
						DUMP_PREFIX_NONE, 16, 1,
						shid->input.header,
						sizeof(shid->input.header),
						false);
		shid->bus_error_count++;
		shid->bus_last_error = ret;
		spi_hid_finish_input_locked(shid, false);
		goto out;
	}

	buf = &shid->input;
	if (header.report_type == SPI_HID_REPORT_TYPE_COMMAND_RESP ||
		header.report_type == SPI_HID_REPORT_TYPE_GET_FEATURE_RESP ||
		header.report_type == SPI_HID_REPORT_TYPE_REPORT_DESC) {
			buf = &shid->response;
			memcpy(shid->response.header, shid->input.header,
					sizeof(shid->input.header));
	}

	shid->input_stage = SPI_HID_INPUT_STAGE_BODY;

	ret = spi_hid_input_async(shid, buf->body, header.report_length,
			spi_hid_input_body_complete);
	if (ret) {
		dev_err(dev, "failed body async transfer: %d\n", ret);
		spi_hid_finish_input_locked(shid, true);
	}

out:
	spin_unlock_irqrestore(&shid->input_lock, flags);
}

static int spi_hid_bus_input_report(struct spi_hid *shid)
{
	struct device *dev = &shid->spi->dev;
	int ret;

	trace_spi_hid_bus_input_report(shid);
	if (shid->input_transfer_pending++)
		return 0;

	shid->input_in_flight = true;
	ret = spi_hid_input_async(shid, shid->input.header,
			sizeof(shid->input.header),
			spi_hid_input_header_complete);
	if (ret) {
		dev_err(dev, "Failed to receive header: %d\n", ret);
		return ret;
	}

	return 0;
}

static int spi_hid_assert_reset(struct spi_hid *shid)
{
	int ret;

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_reset);
	if (ret)
		return ret;

	/* Let VREG_TS_5V0 stabilize */
	usleep_range(10000, 11000);

	return 0;
}

static int spi_hid_deassert_reset(struct spi_hid *shid)
{
	int ret;

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_active);
	if (ret)
		return ret;

	/* Let VREG_S10B_1P8V stabilize */
	usleep_range(5000, 6000);

	return 0;
}

static int spi_hid_power_up(struct spi_hid *shid)
{
	int ret;

	if (shid->powered)
		return 0;

	shid->input_transfer_pending = 0;
	shid->powered = true;

	ret = regulator_enable(shid->supply);
	if (ret) {
		shid->regulator_error_count++;
		shid->regulator_last_error = ret;
		goto err0;
	}

	/* Let VREG_S10B_1P8V stabilize */
	usleep_range(5000, 6000);

	return 0;

err0:
	shid->powered = false;

	return ret;
}

static int spi_hid_set_power_locked(struct spi_hid *shid, u8 mode)
{
	struct spi_hid_output_report report = {
		.content_type = SPI_HID_CONTENT_TYPE_COMMAND,
		.content_length = sizeof(mode),
		.content_id = SPI_HID_COMMAND_SET_POWER,
		.content = &mode,
	};
	int ret;

	switch (shid->desc.device_power_support) {
	case SPI_HID_POWER_SUPPORT_RESP:
		if (mode == SPI_HID_POWER_MODE_ACTIVE)
			return spi_hid_sync_request(shid,
					shid->desc.command_register, &report);
		/* fallthrough */
	case SPI_HID_POWER_SUPPORT_NO_RESP:
		ret = spi_hid_send_output_report(shid,
				shid->desc.command_register, &report);
		if (!ret && shid->desc.power_response_delay)
			msleep(shid->desc.power_response_delay);
		return ret;
	case SPI_HID_POWER_SUPPORT_NONE:
	default:
		return -EOPNOTSUPP;
	}
}

static int spi_hid_get_request(struct spi_hid *shid, u8 content_id)
{
	struct spi_hid_output_report report = {
		.content_type = SPI_HID_CONTENT_TYPE_GET_FEATURE,
		.content_length = 0,
		.content_id = content_id,
		.content = NULL,
	};


	return spi_hid_sync_request(shid, shid->desc.output_register,
			&report);
}

static int spi_hid_set_request(struct spi_hid *shid,
		u8 *arg_buf, u16 arg_len, u8 content_id)
{
	struct spi_hid_output_report report = {
		.content_type = SPI_HID_CONTENT_TYPE_SET_FEATURE,
		.content_length = arg_len,
		.content_id = content_id,
		.content = arg_buf,
	};


	return spi_hid_send_output_report(shid,
			shid->desc.output_register, &report);
}

static void spi_hid_irq_enable_work(struct work_struct *work)
{
	struct spi_hid *shid =
		container_of(work, struct spi_hid, irq_enable_work);
	unsigned long flags;
	bool should_enable;

	spin_lock_irqsave(&shid->input_lock, flags);
	should_enable = shid->irq_disabled_handler;
	shid->irq_disabled_handler = false;
	spin_unlock_irqrestore(&shid->input_lock, flags);

	if (should_enable)
		enable_irq(shid->spi->irq);
}

static irqreturn_t spi_hid_dev_irq(int irq, void *_shid)
{
	struct spi_hid *shid = _shid;
	struct device *dev = &shid->spi->dev;
	int ret = 0;

	spin_lock(&shid->input_lock);
	if (shid->irq_disabled_handler) {
		spin_unlock(&shid->input_lock);
		return IRQ_HANDLED;
	}
	shid->irq_disabled_handler = true;
	disable_irq_nosync(irq);
	trace_spi_hid_dev_irq(shid, irq);

	shid->interrupt_time_stamps[shid->input_transfer_pending] = ktime_get_ns();

	ret = spi_hid_bus_input_report(shid);

	if (ret) {
		dev_err(dev, "Input transaction failed: %d\n", ret);
		spi_hid_finish_input_locked(shid, true);
	}
	spin_unlock(&shid->input_lock);

	return IRQ_HANDLED;
}

/* hid_ll_driver interface functions */

static int spi_hid_ll_start(struct hid_device *hid)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);

	if (shid->desc.max_input_length < HID_MIN_BUFFER_SIZE) {
		dev_err(&shid->spi->dev, "HID_MIN_BUFFER_SIZE > max_input_length (%d)\n",
				shid->desc.max_input_length);
		return -EINVAL;
	}

	return 0;
}

static void spi_hid_ll_stop(struct hid_device *hid)
{
	hid->claimed = 0;
}

static int spi_hid_ll_open(struct hid_device *hid)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;
	u8 prev_state;
	int ret;

	mutex_lock(&shid->power_lock);
	if (shid->hid != hid) {
		mutex_unlock(&shid->power_lock);
		return -ENODEV;
	}
	prev_state = shid->power_state;
	shid->hid_opened = true;

	if (shid->refresh_in_progress || prev_state == SPI_HID_POWER_MODE_ACTIVE) {
		mutex_unlock(&shid->power_lock);
		if (!wait_event_timeout(shid->ready_wait,
					shid->ready || shid->power_state == SPI_HID_POWER_MODE_OFF,
					msecs_to_jiffies(1000))) {
			dev_warn(dev, "%s: timed out waiting for ready\n", __func__);
		}
		return 0;
	}

	shid->opening = true;
	shid->ready = false;
	shid->attempts = 0;
	shid->output_aborted = false;

	ret = spi_hid_assert_reset(shid);
	if (ret) {
		dev_err(dev, "%s: failed to assert reset\n", __func__);
		goto err0;
	}

	shid->power_state = SPI_HID_POWER_MODE_ACTIVE;
	if (!shid->irq_enabled) {
		enable_irq(spi->irq);
		shid->irq_enabled = true;
	} else {
		dev_err(dev, "%s called with interrupt already enabled\n",
								__func__);
		shid->logic_error_count++;
		shid->logic_last_error = -EEXIST;
	}

	ret = spi_hid_power_up(shid);
	if (ret) {
		dev_err(dev, "%s: could not power up\n", __func__);
		goto err1;
	}

	ret = spi_hid_deassert_reset(shid);
	if (ret) {
		dev_err(dev, "%s: failed to deassert reset\n", __func__);
		goto err2;
	}

	mutex_unlock(&shid->power_lock);

	/*
	 * Wait for the actual RESET_RESP -> DEVICE_DESC -> REPORT_DESC
	 * handshake instead of a blind msleep(200) so userspace never races
	 * an unready controller on open.
	 */
	if (!wait_event_timeout(shid->ready_wait,
				shid->ready || shid->power_state == SPI_HID_POWER_MODE_OFF,
				msecs_to_jiffies(1000))) {
		dev_warn(dev, "%s: timed out waiting for firmware ready, marking ready\n",
			 __func__);
		shid->ready = true;
		sysfs_notify(&dev->kobj, NULL, "ready");
	}

	mutex_lock(&shid->power_lock);
	shid->opening = false;
	dev_err(dev, "%s: %s -> %s\n", __func__,
			spi_hid_power_mode_string(prev_state),
			spi_hid_power_mode_string(shid->power_state));
	mutex_unlock(&shid->power_lock);

	return 0;

err2:
	spi_hid_power_down(shid);

err1:
	if (shid->irq_enabled) {
		disable_irq(spi->irq);
		shid->irq_enabled = false;
	}
	shid->power_state = SPI_HID_POWER_MODE_OFF;
	pinctrl_select_state(shid->pinctrl, shid->pinctrl_sleep);

err0:
	shid->opening = false;
	shid->hid_opened = false;
	mutex_unlock(&shid->power_lock);
	return ret;
}

static void spi_hid_ll_close(struct hid_device *hid)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;
	u8 prev_state;
	int ret;

	mutex_lock(&shid->power_lock);
	/* A late close of the detached hidraw must not power off its replacement. */
	if (shid->hid != hid || shid->refresh_in_progress)
		goto out;
	shid->hid_opened = false;
	prev_state = shid->power_state;
	if (prev_state == SPI_HID_POWER_MODE_OFF)
		goto out;

	if (shid->irq_enabled) {
		disable_irq(shid->spi->irq);
		shid->irq_enabled = false;
	} else if (!shid->irq_suspended) {
		dev_err(dev, "%s called with interrupt already disabled\n",
								__func__);
		shid->logic_error_count++;
		shid->logic_last_error = -ENOEXEC;
	}

	wait_event_timeout(shid->input_done_wait,
			   !spi_hid_input_busy(shid),
			   msecs_to_jiffies(500));
	flush_work(&shid->irq_enable_work);

	shid->ready = false;
	sysfs_notify(&dev->kobj, NULL, "ready");
	wake_up_all(&shid->ready_wait);
	shid->attempts = 0;
	ret = spi_hid_power_down(shid);
	if (ret) {
		dev_err(dev, "%s: could not power down\n", __func__);
		goto out;
	}

	shid->power_state = SPI_HID_POWER_MODE_OFF;
	dev_err(dev, "%s: %s -> %s\n", __func__,
			spi_hid_power_mode_string(prev_state),
			spi_hid_power_mode_string(shid->power_state));

out:
	mutex_unlock(&shid->power_lock);
}

static int spi_hid_ll_power(struct hid_device *hid, int level)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	int ret = 0;

	mutex_lock(&shid->lock);
	if (!shid->hid)
		ret = -ENODEV;
	mutex_unlock(&shid->lock);

	return ret;
}

static int spi_hid_ll_parse(struct hid_device *hid)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;
	int ret, len;

	mutex_lock(&shid->lock);

	len = spi_hid_report_descriptor_request(shid);
	if (len < 0) {
		dev_err(dev, "Report descriptor request failed, %d\n", len);
		ret = len;
		goto out;
	}

	/*
	* TODO: below call returning 0 doesn't mean that the report descriptor
	* is good. We might be caching a crc32 of a corrupted r. d. or who
	* knows what the FW sent. Need to have a feedback loop about r. d.
	* being ok and only then cache it.
	*/
	ret = hid_parse_report(hid, (__u8 *) shid->response.content, len);
	if (ret)
		dev_err(dev, "failed parsing report: %d\n", ret);
	else
		shid->report_descriptor_crc32 = crc32_le(0,
					(unsigned char const *)  shid->response.content,
					len);

out:
	mutex_unlock(&shid->lock);

	return ret;
}

static int spi_hid_ll_raw_request(struct hid_device *hid,
		unsigned char reportnum, __u8 *buf, size_t len,
		unsigned char rtype, int reqtype)
{
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;
	int ret;

	ret = pm_runtime_resume_and_get(&hid->dev);
	if (ret < 0)
		return ret;

	if (!shid->ready && (shid->d3_resuming || shid->opening)) {
		wait_event_timeout(shid->ready_wait,
				   shid->ready ||
				   shid->power_state == SPI_HID_POWER_MODE_OFF,
				   msecs_to_jiffies(600));
	}

	mutex_lock(&shid->lock);
	if (!shid->ready || shid->hid != hid) {
		mutex_unlock(&shid->lock);
		pm_runtime_put_sync(&hid->dev);
		return -ENODEV;
	}

	switch (reqtype) {
	case HID_REQ_SET_REPORT:
		if (buf[0] != reportnum) {
			dev_err(dev, "report id mismatch\n");
			ret = -EINVAL;
			break;
		}

		ret = spi_hid_set_request(shid, &buf[1], len-1,
				reportnum);
		if (ret) {
			dev_err(dev, "failed to set report\n");
			break;
		}

		/* hidraw HIDIOCSFEATURE expects 0 on success. */
		ret = 0;
		break;
	case HID_REQ_GET_REPORT:
		ret = spi_hid_get_request(shid, reportnum);
		if (ret) {
			dev_err(dev, "failed to get report\n");
			break;
		}

		ret = min_t(size_t, len,
			(shid->response.body[0] | (shid->response.body[1] << 8)) - 3);
		memcpy(buf, &shid->response.content, ret);
		break;
	default:
		dev_err(dev, "invalid request type\n");
		ret = -EIO;
	}

	mutex_unlock(&shid->lock);
	pm_runtime_put_sync(&hid->dev);

	return ret;
}

static int spi_hid_ll_output_report(struct hid_device *hid,
		__u8 *buf, size_t len)
{
	int ret;
	struct spi_device *spi = hid->driver_data;
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;
	struct spi_hid_output_report report = {
		.content_type = SPI_HID_CONTENT_TYPE_OUTPUT_REPORT,
		.content_length = len - 1,
		.content_id = buf[0],
		.content = &buf[1],
	};

	ret = pm_runtime_resume_and_get(&hid->dev);
	if (ret < 0)
		return ret;

	if (!shid->ready && (shid->d3_resuming || shid->opening)) {
		wait_event_timeout(shid->ready_wait,
				   shid->ready ||
				   shid->power_state == SPI_HID_POWER_MODE_OFF,
				   msecs_to_jiffies(600));
	}

	mutex_lock(&shid->lock);
	if (!shid->ready || shid->hid != hid) {
		dev_err(dev, "%s called in unready state\n", __func__);
		ret = -ENODEV;
		goto out;
	}

	ret = spi_hid_send_output_report(shid, shid->desc.output_register, &report);
	if (ret)
		dev_err(dev, "failed to send output report\n");

out:
	mutex_unlock(&shid->lock);
	pm_runtime_put_sync(&hid->dev);

	if (ret > 0)
		return -ret;

	if (ret < 0)
		return ret;

	return len;
}

static struct hid_ll_driver spi_hid_ll_driver = {
	.start = spi_hid_ll_start,
	.stop = spi_hid_ll_stop,
	.open = spi_hid_ll_open,
	.close = spi_hid_ll_close,
	.power = spi_hid_ll_power,
	.parse = spi_hid_ll_parse,
	.output_report = spi_hid_ll_output_report,
	.raw_request = spi_hid_ll_raw_request,
};

static const struct of_device_id spi_hid_of_match[] = {
	{ .compatible = "hid-over-spi" },
	{},
};
MODULE_DEVICE_TABLE(of, spi_hid_of_match);

static ssize_t ready_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%s\n",
			shid->ready ? "ready" : "not ready");
}
static DEVICE_ATTR_RO(ready);

static ssize_t bus_error_count_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d (%d)\n",
			shid->bus_error_count, shid->bus_last_error);
}
static DEVICE_ATTR_RO(bus_error_count);

static ssize_t regulator_error_count_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d (%d)\n",
			shid->regulator_error_count,
			shid->regulator_last_error);
}
static DEVICE_ATTR_RO(regulator_error_count);

static ssize_t device_initiated_reset_count_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", shid->dir_count);
}
static DEVICE_ATTR_RO(device_initiated_reset_count);

static ssize_t logic_error_count_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%d (%d)\n",
			shid->logic_error_count, shid->logic_last_error);
}
static DEVICE_ATTR_RO(logic_error_count);

static ssize_t
spi_hid_latency_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);
	int count = 0;
	int i = 0;

	for (i = 0; i < SPI_HID_MAX_LATENCIES; i++) {
		if (shid->latencies[i].report_id == 0)
			break;

		count += snprintf(buf + count, PAGE_SIZE, "%u %u %llu %llu|",
					shid->latencies[i].report_id,
					shid->latencies[i].signature,
					shid->latencies[i].start_time,
					shid->latencies[i].end_time);
	}

	return count;
}
static DEVICE_ATTR_RO(spi_hid_latency);

static ssize_t
spi_hid_perf_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct spi_hid *shid = dev_get_drvdata(dev);
	int count = 0;

	count += snprintf(buf, PAGE_SIZE, "%d", shid->perf_mode);

	return count;
}

static ssize_t
spi_hid_perf_mode_store(struct device *dev,
			struct device_attribute *attr,
			const char *buf,
			size_t size)
{
	struct spi_hid *shid = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&shid->input_lock, flags);
	if (kstrtou8(buf, 10, &shid->perf_mode)) {
		spin_unlock_irqrestore(&shid->input_lock, flags);
		return -EINVAL;
	}

	// Reset the log
	if (shid->perf_mode) {
		memset(shid->latencies, 0, sizeof(shid->latencies));
		shid->latency_index = 0;
	}

	spin_unlock_irqrestore(&shid->input_lock, flags);

	return size;
}

static DEVICE_ATTR_RW(spi_hid_perf_mode);

static const struct attribute *const spi_hid_attributes[] = {
	&dev_attr_ready.attr,
	&dev_attr_bus_error_count.attr,
	&dev_attr_regulator_error_count.attr,
	&dev_attr_device_initiated_reset_count.attr,
	&dev_attr_logic_error_count.attr,
	&dev_attr_spi_hid_latency.attr,
	&dev_attr_spi_hid_perf_mode.attr,
	NULL	/* Terminator */
};

static int spi_hid_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct spi_hid *shid;
	unsigned long irqflags;
	int ret;
	u32 val;

	if (spi->irq <= 0) {
		dev_err(dev, "Missing IRQ\n");
		ret = spi->irq ?: -EINVAL;
		goto err0;
	}

	shid = devm_kzalloc(dev, sizeof(struct spi_hid), GFP_KERNEL);
	if (!shid) {
		ret = -ENOMEM;
		goto err0;
	}

	shid->spi = spi;
	shid->power_state = SPI_HID_POWER_MODE_ACTIVE;
	shid->input_txrx = devm_kzalloc(dev,
			SPI_HID_READ_APPROVAL_LEN + SZ_8K, GFP_KERNEL);
	shid->input_rx_buf = devm_kzalloc(dev,
			SPI_HID_READ_APPROVAL_LEN + SZ_8K, GFP_KERNEL);
	if (!shid->input_txrx || !shid->input_rx_buf) {
		ret = -ENOMEM;
		goto err0;
	}
	spi_set_drvdata(spi, shid);

	ret = sysfs_create_files(&dev->kobj, spi_hid_attributes);
	if (ret) {
		dev_err(dev, "Unable to create sysfs attributes\n");
		goto err0;
	}

	ret = device_property_read_u32(dev, "hid-descr-addr", &val);
	if (ret) {
		dev_err(dev, "HID descriptor register address not provided\n");
		ret = -ENODEV;
		goto err1;
	}
	shid->device_descriptor_register = val;

	/*
	* input_register is used for read approval. Set to default value here.
	* It will be overwritten later with value from device descriptor
	*/
	shid->desc.input_register = SPI_HID_DEFAULT_INPUT_REGISTER;

	mutex_init(&shid->lock);
	mutex_init(&shid->power_lock);
	init_completion(&shid->output_done);

	shid->supply = devm_regulator_get(dev, "vdd");
	if (IS_ERR(shid->supply)) {
		if (PTR_ERR(shid->supply) != -EPROBE_DEFER)
			dev_err(dev, "Failed to get regulator: %ld\n",
					PTR_ERR(shid->supply));
		ret = PTR_ERR(shid->supply);
		goto err1;
	}

	shid->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(shid->pinctrl)) {
		dev_err(dev, "Could not get pinctrl handle: %ld\n",
				PTR_ERR(shid->pinctrl));
		ret = PTR_ERR(shid->pinctrl);
		goto err1;
	}

	shid->pinctrl_reset = pinctrl_lookup_state(shid->pinctrl, "reset");
	if (IS_ERR(shid->pinctrl_reset)) {
		dev_err(dev, "Could not get pinctrl reset: %ld\n",
				PTR_ERR(shid->pinctrl_reset));
		ret = PTR_ERR(shid->pinctrl_reset);
		goto err1;
	}

	shid->pinctrl_active = pinctrl_lookup_state(shid->pinctrl, "active");
	if (IS_ERR(shid->pinctrl_active)) {
		dev_err(dev, "Could not get pinctrl active: %ld\n",
				PTR_ERR(shid->pinctrl_active));
		 ret = PTR_ERR(shid->pinctrl_active);
		 goto err1;
	}

	shid->pinctrl_sleep = pinctrl_lookup_state(shid->pinctrl, "sleep");
	if (IS_ERR(shid->pinctrl_sleep)) {
		dev_err(dev, "Could not get pinctrl sleep: %ld\n",
				PTR_ERR(shid->pinctrl_sleep));
		ret = PTR_ERR(shid->pinctrl_sleep);
		goto err1;
	}

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_sleep);
	if (ret) {
		dev_err(dev, "Could not select sleep state\n");
		goto err1;
	}

	msleep(100);

	shid->hid_desc_addr = shid->device_descriptor_register;

	spin_lock_init(&shid->input_lock);
	init_waitqueue_head(&shid->input_done_wait);
	init_waitqueue_head(&shid->ready_wait);
	INIT_WORK(&shid->reset_work, spi_hid_reset_work);
	INIT_WORK(&shid->create_device_work, spi_hid_create_device_work);
	INIT_WORK(&shid->refresh_device_work, spi_hid_refresh_device_work);
	INIT_WORK(&shid->error_work, spi_hid_error_work);
	INIT_WORK(&shid->irq_enable_work, spi_hid_irq_enable_work);

	/* Match stock 4.14 power/reset sequencing before enabling IRQ */
	ret = spi_hid_power_up(shid);
	if (ret) {
		dev_err(dev, "%s: could not power up\n", __func__);
		goto err1;
	}

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_sleep);
	if (ret) {
		dev_err(dev, "%s: failed to select sleep\n", __func__);
		goto err1;
	}
	msleep(5);

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_reset);
	if (ret) {
		dev_err(dev, "%s: failed to assert reset\n", __func__);
		goto err1;
	}
	msleep(2);

	ret = pinctrl_select_state(shid->pinctrl, shid->pinctrl_active);
	if (ret) {
		dev_err(dev, "%s: failed to deassert reset\n", __func__);
		goto err1;
	}

	/* Let touch controller boot after reset */
	msleep(200);

	/* Hold the parent active until the IRQ worker registers its HID child. */
	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	irqflags = irq_get_trigger_type(spi->irq) | IRQF_ONESHOT;
	ret = request_irq(spi->irq, spi_hid_dev_irq, irqflags,
			dev_name(&spi->dev), shid);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		goto err1;
	}
	shid->irq_enabled = true;

	dev_err(dev, "%s: d3 -> %s\n", __func__,
			spi_hid_power_mode_string(shid->power_state));

	return 0;

err1:
	sysfs_remove_files(&dev->kobj, spi_hid_attributes);

err0:
	return ret;
}

static int spi_hid_remove(struct spi_device *spi)
{
	struct spi_hid *shid = spi_get_drvdata(spi);
	struct device *dev = &spi->dev;

	dev_info(dev, "%s\n", __func__);

	pm_runtime_disable(dev);
	spi_hid_power_down(shid);
	free_irq(spi->irq, shid);
	shid->irq_enabled = false;
	sysfs_remove_files(&dev->kobj, spi_hid_attributes);
	spi_hid_stop_hid(shid);

	return 0;
}

static int spi_hid_enter_sleep(struct spi_hid *shid, bool system_suspend)
{
	struct device *dev = &shid->spi->dev;
	unsigned int mode = READ_ONCE(power_sleep_mode);
	int ret;

	mutex_lock(&shid->power_lock);
	if (system_suspend)
		shid->suspended = true;
	if (shid->rpm_suspended || shid->power_state == SPI_HID_POWER_MODE_OFF) {
		mutex_unlock(&shid->power_lock);
		return 0;
	}

	if (!shid->ready) {
		if (!system_suspend) {
			mutex_unlock(&shid->power_lock);
			return -EBUSY;
		}
		mode = 0;
	}

	if (mode == 2) {
		mutex_lock(&shid->lock);
		ret = spi_hid_set_power_locked(shid, SPI_HID_POWER_MODE_SLEEP);
		mutex_unlock(&shid->lock);
		if (ret) {
			dev_warn(dev, "%s: D2 SET_POWER failed (%d), falling back to D0 mask\n",
				 __func__, ret);
			mode = 0;
		}
	}

	if (shid->irq_enabled) {
		disable_irq(shid->spi->irq);
		shid->irq_enabled = false;
		shid->irq_suspended = true;
	}

	if (!wait_event_timeout(shid->input_done_wait,
				!spi_hid_input_busy(shid),
				msecs_to_jiffies(500))) {
		dev_warn(dev, "%s: timed out draining in-flight input\n",
			 __func__);
	}
	flush_work(&shid->irq_enable_work);
	if (mode == 3) {
		shid->ready = false;
		sysfs_notify(&dev->kobj, NULL, "ready");
		wake_up_all(&shid->ready_wait);
		ret = spi_hid_power_down(shid);
		if (ret)
			dev_err(dev, "%s: power_down failed (%d)\n", __func__, ret);
		shid->power_state = SPI_HID_POWER_MODE_OFF;
		dev_info(dev, "%s: d0 -> d3\n", __func__);
	} else if (mode == 2) {
		shid->power_state = SPI_HID_POWER_MODE_SLEEP;
		dev_info(dev, "%s: d0 -> d2\n", __func__);
	} else {
		dev_info(dev, "%s: d0 -> d0 (irq masked)\n", __func__);
	}
	shid->rpm_suspended = true;
	mutex_unlock(&shid->power_lock);

	/* Recovery may destroy the HID child and wait for its runtime PM. */
	if (system_suspend) {
		flush_work(&shid->error_work);
		flush_work(&shid->reset_work);
	}

	return 0;
}

static int spi_hid_exit_sleep(struct spi_hid *shid, bool system_resume)
{
	struct device *dev = &shid->spi->dev;
	ktime_t t0 = ktime_get();
	int ret = 0;

	mutex_lock(&shid->power_lock);
	if (system_resume)
		shid->suspended = false;
	if (!shid->rpm_suspended) {
		mutex_unlock(&shid->power_lock);
		return 0;
	}

	if (shid->power_state == SPI_HID_POWER_MODE_OFF) {
		if (!shid->hid_opened) {
			shid->rpm_suspended = false;
			shid->irq_suspended = false;
			mutex_unlock(&shid->power_lock);
			return 0;
		}
		shid->d3_resuming = true;
		shid->ready = false;
		shid->attempts = 0;
		shid->output_aborted = false;

		ret = spi_hid_assert_reset(shid);
		if (ret) {
			dev_err(dev, "%s: failed to assert reset (%d)\n", __func__, ret);
			shid->d3_resuming = false;
			mutex_unlock(&shid->power_lock);
			return ret;
		}

		shid->power_state = SPI_HID_POWER_MODE_ACTIVE;
		shid->irq_suspended = false;
		if (!shid->irq_enabled) {
			enable_irq(shid->spi->irq);
			shid->irq_enabled = true;
		}

		ret = spi_hid_power_up(shid);
		if (ret) {
			dev_err(dev, "%s: power_up failed (%d)\n", __func__, ret);
			if (shid->irq_enabled) {
				disable_irq(shid->spi->irq);
				shid->irq_enabled = false;
			}
			shid->power_state = SPI_HID_POWER_MODE_OFF;
			shid->d3_resuming = false;
			mutex_unlock(&shid->power_lock);
			return ret;
		}

		ret = spi_hid_deassert_reset(shid);
		if (ret)
			dev_err(dev, "%s: failed to deassert reset (%d)\n", __func__, ret);

		shid->rpm_suspended = false;
		mutex_unlock(&shid->power_lock);

		if (!wait_event_timeout(shid->ready_wait,
					shid->ready ||
					shid->power_state == SPI_HID_POWER_MODE_OFF,
					msecs_to_jiffies(800))) {
			dev_warn(dev, "%s: d3 -> d0 timed out waiting for ready\n", __func__);
			mutex_lock(&shid->power_lock);
			shid->d3_resuming = false;
			mutex_unlock(&shid->power_lock);
			schedule_work(&shid->error_work);
		} else {
			dev_info(dev, "%s: d3 -> d0 ready in %lld ms\n",
				 __func__, ktime_ms_delta(ktime_get(), t0));
		}
		return 0;
	}

	if (shid->power_state == SPI_HID_POWER_MODE_SLEEP) {
		shid->power_state = SPI_HID_POWER_MODE_ACTIVE;
		shid->irq_suspended = false;
		if (!shid->irq_enabled) {
			enable_irq(shid->spi->irq);
			shid->irq_enabled = true;
		}
		shid->rpm_suspended = false;
		mutex_lock(&shid->lock);
		ret = spi_hid_set_power_locked(shid, SPI_HID_POWER_MODE_ACTIVE);
		mutex_unlock(&shid->lock);
		mutex_unlock(&shid->power_lock);

		if (ret) {
			dev_warn(dev, "%s: d2 -> d0 SET_POWER failed (%d), resetting\n",
				 __func__, ret);
			schedule_work(&shid->error_work);
		} else {
			dev_info(dev, "%s: d2 -> d0 ready in %lld ms\n",
				 __func__, ktime_ms_delta(ktime_get(), t0));
		}
		return 0;
	}

	/* D0 irq-masked resume */
	shid->rpm_suspended = false;
	if (shid->irq_suspended) {
		shid->irq_suspended = false;
		if (shid->power_state == SPI_HID_POWER_MODE_ACTIVE &&
		    !shid->irq_enabled) {
			enable_irq(shid->spi->irq);
			shid->irq_enabled = true;
		}
	}
	mutex_unlock(&shid->power_lock);
	dev_info(dev, "%s: d0 -> d0 ready in %lld ms\n",
		 __func__, ktime_ms_delta(ktime_get(), t0));

	return 0;
}

static int spi_hid_runtime_suspend(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct spi_hid *shid = spi_get_drvdata(spi);

	return spi_hid_enter_sleep(shid, false);
}

static int spi_hid_runtime_resume(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct spi_hid *shid = spi_get_drvdata(spi);

	return spi_hid_exit_sleep(shid, false);
}

#ifdef CONFIG_PM_SLEEP
static int spi_hid_suspend(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct spi_hid *shid = spi_get_drvdata(spi);

	return spi_hid_enter_sleep(shid, true);
}

static int spi_hid_resume(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct spi_hid *shid = spi_get_drvdata(spi);

	mutex_lock(&shid->power_lock);
	if (pm_runtime_suspended(dev) ||
	    (shid->hid && pm_runtime_suspended(&shid->hid->dev))) {
		shid->suspended = false;
		mutex_unlock(&shid->power_lock);
		return 0;
	}
	mutex_unlock(&shid->power_lock);

	return spi_hid_exit_sleep(shid, true);
}
#endif

static const struct dev_pm_ops spi_hid_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(spi_hid_suspend, spi_hid_resume)
	SET_RUNTIME_PM_OPS(spi_hid_runtime_suspend, spi_hid_runtime_resume, NULL)
};

static const struct spi_device_id spi_hid_id_table[] = {
	{ "hid", 0 },
	{ "hid-over-spi", 0 },
	{ },
};
MODULE_DEVICE_TABLE(spi, spi_hid_id_table);

static struct spi_driver spi_hid_driver = {
	.driver = {
		.name	= "spi_hid",
		.owner	= THIS_MODULE,
		.pm	= &spi_hid_pm_ops,
		.of_match_table = of_match_ptr(spi_hid_of_match),
	},
	.probe		= spi_hid_probe,
	.remove		= spi_hid_remove,
	.id_table	= spi_hid_id_table,
};

module_spi_driver(spi_hid_driver);

MODULE_DESCRIPTION("HID over SPI transport driver");
MODULE_LICENSE("GPL");
