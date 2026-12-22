/*
 * Copyright (c) 2025 TDK Invensense
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/check.h>
#include <zephyr/drivers/i3c.h>

#include "icm506xx.h"
#include "icm506xx_bus.h"
#include "icm506xx_stream.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ICM506XX_STREAM, CONFIG_SENSOR_LOG_LEVEL);

enum icm506xx_stream_state {
	ICM506XX_STREAM_OFF = 0,
	ICM506XX_STREAM_ON = 1,
	ICM506XX_STREAM_BUSY = 2,
};

static struct sensor_stream_trigger *get_read_config_trigger(const struct sensor_read_config *cfg,
							     enum sensor_trigger_type trig)
{
	for (int i = 0; i < cfg->count; ++i) {
		if (cfg->triggers[i].trigger == trig) {
			return &cfg->triggers[i];
		}
	}
	LOG_DBG("Unsupported trigger (%d)", trig);
	return NULL;
}

static inline bool should_flush_fifo(const struct sensor_read_config *read_cfg, uint8_t int_status)
{
	struct sensor_stream_trigger *trig_fifo_ths =
		get_read_config_trigger(read_cfg, SENSOR_TRIG_FIFO_WATERMARK);
	int1_status_t status = *(int1_status_t *)&int_status;
	bool fifo_ths  = status.int1_status_fifo_ths;
	bool fifo_full = status.int1_status_fifo_full;

	if ((trig_fifo_ths && trig_fifo_ths->opt == SENSOR_STREAM_DATA_DROP && fifo_ths) ||
	    (fifo_full)) {
		return true;
	}

	return false;
}

static inline bool should_read_fifo(const struct sensor_read_config *read_cfg)
{
	struct sensor_stream_trigger *trig_fifo_ths =
		get_read_config_trigger(read_cfg, SENSOR_TRIG_FIFO_WATERMARK);
	struct sensor_stream_trigger *trig_fifo_full =
		get_read_config_trigger(read_cfg, SENSOR_TRIG_FIFO_FULL);

	if ((trig_fifo_ths && trig_fifo_ths->opt == SENSOR_STREAM_DATA_INCLUDE) ||
	    (trig_fifo_full && trig_fifo_full->opt == SENSOR_STREAM_DATA_INCLUDE)) {
		return true;
	}

	return false;
}

static inline bool should_read_all_fifo(const struct sensor_read_config *read_cfg)
{
	struct sensor_stream_trigger *trig_fifo_full =
		get_read_config_trigger(read_cfg, SENSOR_TRIG_FIFO_FULL);

	return trig_fifo_full && trig_fifo_full->opt == SENSOR_STREAM_DATA_INCLUDE;
}

static inline bool should_read_data(const struct sensor_read_config *read_cfg)
{
	struct sensor_stream_trigger *trig_drdy =
		get_read_config_trigger(read_cfg, SENSOR_TRIG_DATA_READY);

	if (trig_drdy && trig_drdy->opt == SENSOR_STREAM_DATA_INCLUDE) {
		return true;
	}

	return false;
}

static inline void icm506xx_stream_result(const struct device *dev, int result)
{
	struct icm506xx_data *data = dev->data;
	const struct icm506xx_config *cfg = dev->config;
	struct rtio_iodev_sqe *iodev_sqe = data->stream.iodev_sqe;

	(void)atomic_set(&data->stream.state, ICM506XX_STREAM_OFF);
	memset(&data->stream.data, 0, sizeof(data->stream.data));
	data->stream.iodev_sqe = NULL;

	if (result < 0) {
		/** Clear config-set so next submission re-configures the IMU */
		memset(&data->stream.settings, 0, sizeof(data->stream.settings));
		(void)gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_DISABLE);
		rtio_iodev_sqe_err(iodev_sqe, result);
	} else {
		rtio_iodev_sqe_ok(iodev_sqe, 0);
	}
}

static void icm506xx_complete_handler(struct rtio *ctx, const struct rtio_sqe *sqe, int result,
				      void *arg)
{
	const struct device *dev = (const struct device *)arg;
	struct icm506xx_data *data = dev->data;
	const struct icm506xx_config *cfg = dev->config;
	const struct sensor_read_config *read_cfg = data->stream.iodev_sqe->sqe.iodev->data;
	const bool wm_gt_ths = !cfg->settings.fifo_watermark_equals;
	uint8_t int_status = data->stream.data.int_status;
	int1_status_t status = *(int1_status_t *)&int_status;
	int err;

	if (result < 0) {
#if defined(CONFIG_TDK_APEX)
		data->stream.data.apex_step = 0;
#endif
		LOG_ERR("Data readout failed: %d", result);
		icm506xx_stream_result(dev, result);
		return;
	}

#if defined(CONFIG_TDK_APEX)
	if (status.int1_status_apex_event && data->stream.data.apex_step == 0) {
		struct rtio_sqe *apex_sqe, *cb_sqe;

		data->stream.data.apex_step = 1;

		icm506xx_prep_reg_read_rtio_async(&data->bus, EDMP_APEX_STATUS0 | REG_READ_BIT,
						  (uint8_t *)&data->stream.data.apex_status, 2, &apex_sqe);
		apex_sqe->flags |= RTIO_SQE_CHAINED;

		cb_sqe = rtio_sqe_acquire(ctx);
		rtio_sqe_prep_callback_no_cqe(cb_sqe, icm506xx_complete_handler, (void *)dev,
					      data->stream.iodev_sqe);
		rtio_submit(ctx, 0);
		return;
	}

	if (status.int1_status_apex_event && data->stream.data.apex_step == 1 &&
	    data->stream.data.apex_status.edmp_apex_status1.rsvd_apex_status) {
		struct rtio_sqe *addr_sqe, *read_sqe, *cb_sqe;
		static uint8_t tap_num_addr[2] = {
			(EDMP_TAP_NUM & 0xFF00) >> 8,
			EDMP_TAP_NUM & 0xFF
		};

		data->stream.data.apex_step = 2;

		icm506xx_prep_reg_write_rtio_async(&data->bus, IREG_ADDR_15_8, tap_num_addr, 2, &addr_sqe);
		addr_sqe->flags |= RTIO_SQE_CHAINED;

		icm506xx_prep_reg_read_rtio_async(&data->bus, IREG_DATA | REG_READ_BIT,
						  &data->stream.data.tap_num, 1, &read_sqe);
		read_sqe->flags |= RTIO_SQE_CHAINED;

		cb_sqe = rtio_sqe_acquire(ctx);
		rtio_sqe_prep_callback_no_cqe(cb_sqe, icm506xx_complete_handler, (void *)dev,
					      data->stream.iodev_sqe);
		rtio_submit(ctx, 0);
		return;
	}
	
	data->stream.data.apex_step = 0;
	memset(&data->stream.data.events, 0, sizeof(data->stream.data.events));
#endif
	data->stream.data.events.drdy = status.int1_status_drdy;
	data->stream.data.events.fifo_ths = status.int1_status_fifo_ths;
	data->stream.data.events.fifo_full = status.int1_status_fifo_full;

#if defined(CONFIG_TDK_APEX)
	if (status.int1_status_apex_event) {
		edmp_apex_statusx_t *apex_st = &data->stream.data.apex_status;

		data->stream.data.events.wom      = apex_st->edmp_apex_status1.wom_apex_status;
		data->stream.data.events.tilt     = apex_st->edmp_apex_status1.tilt_apex_status;
		data->stream.data.events.freefall = apex_st->edmp_apex_status0.ff_apex_status;

		if (apex_st->edmp_apex_status1.rsvd_apex_status) {
			if (data->stream.data.tap_num == INV_IMU_EDMP_TAP_SINGLE) {
				data->stream.data.events.tap = 1;
			} else if (data->stream.data.tap_num == INV_IMU_EDMP_TAP_DOUBLE) {
				data->stream.data.events.double_tap = 1;
			}
		}

		LOG_DBG("APEX event - TAP:%d, TILT:%d, WOM:%d, FF:%d double_tap : %d",
			data->stream.data.events.tap,
			data->stream.data.events.tilt,
			data->stream.data.events.wom,
			data->stream.data.events.freefall,
			data->stream.data.events.double_tap);
	}
#endif
	struct icm506xx_encoded_data *buf;
	uint32_t buf_len;

	err = rtio_sqe_rx_buf(data->stream.iodev_sqe, 0, 0, (uint8_t **)&buf, &buf_len);
	CHECKIF(err != 0 || buf_len == 0) {
		LOG_ERR("Failed to acquire buffer for encoded data: %d, len: %d", err, buf_len);
		icm506xx_stream_result(dev, -ENOMEM);
		return;
	}

	buf->header.timestamp = data->stream.data.timestamp;
	buf->header.events = *(uint8_t *)&data->stream.data.events;

	if (should_flush_fifo(read_cfg, int_status)) {
		fifo_config2_t fifo_cfg2 = { 0 };
		fsd_config0_t fsd_cfg0 = { 0 };

		fifo_cfg2.fifo_wr_wm_gt_th = wm_gt_ths;
		uint8_t write_reg = *(uint8_t *)&fifo_cfg2;

		err = icm506xx_prep_reg_write_rtio_async(&data->bus, FIFO_CONFIG2, &write_reg, 1,
							 NULL);
		if (err < 0) {
			LOG_ERR("Failed to acquire RTIO SQE");
			icm506xx_stream_result(dev, -ENOMEM);
			return;
		}

		fsd_cfg0.fifo_flush       = 1;
		write_reg = *(uint8_t *)&fsd_cfg0;

		LOG_WRN("Flushing FIFO: %d", int_status);

		err = icm506xx_prep_reg_write_rtio_async(&data->bus, FSD_CONFIG0, &write_reg, 1,
							 NULL);
		if (err < 0) {
			LOG_ERR("Failed to acquire RTIO SQE");
			icm506xx_stream_result(dev, -ENOMEM);
			return;
		}
		icm506xx_stream_result(dev, 0);
		return;
	}

	struct rtio_cqe *cqe;

	err = 0;
	do {
		cqe = rtio_cqe_consume(ctx);
		if (cqe != NULL) {
			if (err == 0) {
				err = cqe->result;
			}
			rtio_cqe_release(ctx, cqe);
		}
	} while (cqe != NULL);

	icm506xx_stream_result(dev, err);
}

static void icm506xx_event_handler(const struct device *dev)
{
	struct icm506xx_data *data = dev->data;
	const struct icm506xx_config *cfg = dev->config;
	const struct sensor_read_config *read_cfg;
	uint8_t val = 0;
	uint64_t cycles;
	int err;

#if defined(CONFIG_TDK_APEX)
	data->stream.data.int_status = 0;
	memset(&data->stream.data.apex_status, 0, sizeof(data->stream.data.apex_status));
#endif

	if (!data->stream.iodev_sqe ||
	    rtio_iodev_sqe_is_canceled(data->stream.iodev_sqe)) {
		LOG_WRN("Callback triggered with no streaming submission - Disabling interrupts");
		(void)atomic_set(&data->stream.state, ICM506XX_STREAM_OFF);
		(void)gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_DISABLE);
		err = icm506xx_prep_reg_write_rtio_async(&data->bus, INT1_CONFIG1, &val, 1, NULL);
		if (err < 0) {
			LOG_ERR("Failed to prepare write to disable interrupts: %d", err);
			rtio_sqe_drop_all(data->bus.rtio.ctx);
			data->stream.iodev_sqe = NULL;
			return;
		}
		rtio_submit(data->bus.rtio.ctx, 0);

		memset(&data->stream.settings, 0, sizeof(data->stream.settings));
#if defined(CONFIG_TDK_APEX)
		data->stream.data.apex_step = 0;
#endif
		return;
	}

	read_cfg = data->stream.iodev_sqe->sqe.iodev->data;

	if (atomic_cas(&data->stream.state, ICM506XX_STREAM_ON, ICM506XX_STREAM_BUSY) == false) {
		LOG_WRN("Event handler triggered while a stream is in progress! Ignoring");
		return;
	}

	err = sensor_clock_get_cycles(&cycles);
	if (err) {
		LOG_ERR("Failed to get timestamp: %d", err);
		icm506xx_stream_result(dev, err);
		return;
	}

	data->stream.data.timestamp = sensor_clock_cycles_to_ns(cycles);

	/** Prepare an asynchronous read of the INT status register */
	struct rtio_sqe *read_sqe;
	struct rtio_sqe *data_rd_sqe;

	/** Directly read Status Register to determine what triggered the event */
	err = icm506xx_prep_reg_read_rtio_async(&data->bus, INT1_STATUS | REG_READ_BIT,
						&data->stream.data.int_status, 1, &read_sqe);
	if (err < 0) {
		LOG_ERR("Failed to prepare Status-reg read: %d", err);
		icm506xx_stream_result(dev, -ENOMEM);
		return;
	}
	read_sqe->flags |= RTIO_SQE_CHAINED;

	struct icm506xx_encoded_data *buf;
	uint32_t buf_len;
	uint32_t buf_len_required = sizeof(struct icm506xx_encoded_header);

	/** We just need the header to communicate the events occurred during
	 * this SQE. Only include more data if the associated trigger needs it.
	 */
	if (should_read_fifo(read_cfg)) {
		size_t num_frames_to_read = should_read_all_fifo(read_cfg)
						    ? FIFO_COUNT_MAX_HIGH_RES
						    : cfg->settings.fifo_watermark;

		buf_len_required +=
			(num_frames_to_read * sizeof(struct icm506xx_encoded_fifo_payload));
	} else if (should_read_data(read_cfg)) {
		buf_len_required += sizeof(struct icm506xx_encoded_payload);
	} else {
		/** No need additional space as probably we'll want to
		 * flush the data or just report the event.
		 */
	}
	err = rtio_sqe_rx_buf(data->stream.iodev_sqe, buf_len_required, buf_len_required,
			      (uint8_t **)&buf, &buf_len);
	CHECKIF(err != 0) {
		LOG_ERR("Failed to acquire buffer (len: %d) for encoded data: %d. Please revisit"
			" RTIO queue sizing and look for bottlenecks during sensor data processing",
			buf_len_required, err);
		rtio_sqe_drop_all(data->bus.rtio.ctx);
		icm506xx_stream_result(dev, -ENOMEM);
		return;
	}

	if (should_read_fifo(read_cfg)) {
		/** In FIFO data, the scale is fixed, irrespective of
		 * the configured settings.
		 */
		buf->header.accel_fs = data->edata.header.accel_fs;
		buf->header.gyro_fs = data->edata.header.gyro_fs;
		buf->header.channels = 0x7F; /* Signal all channels are available */
		buf->header.fifo_count = should_read_all_fifo(read_cfg)
						 ? FIFO_COUNT_MAX_HIGH_RES
						 : cfg->settings.fifo_watermark;

		err = icm506xx_prep_reg_read_rtio_async(
			&data->bus, FIFO_DATA | REG_READ_BIT, (uint8_t *)&buf->fifo_payload,
			buf->header.fifo_count * sizeof(struct icm506xx_encoded_fifo_payload),
			&data_rd_sqe);
		if (err < 0) {
			LOG_ERR("Failed to acquire RTIO SQEs");
			icm506xx_stream_result(dev, -ENOMEM);
			return;
		}
		data_rd_sqe->flags |= RTIO_SQE_CHAINED;
	} else if (should_read_data(read_cfg)) {
		buf->header.accel_fs = data->edata.header.accel_fs;
		buf->header.gyro_fs = data->edata.header.gyro_fs;
		buf->header.channels = 0x7F; /* Signal all channels are available */

		err = icm506xx_prep_reg_read_rtio_async(&data->bus, SREG_DATA | REG_READ_BIT,
							buf->payload.buf, 14, &data_rd_sqe);
		if (err < 0) {
			LOG_ERR("Failed to acquire RTIO SQEs");
			icm506xx_stream_result(dev, -ENOMEM);
			return;
		}
		data_rd_sqe->flags |= RTIO_SQE_CHAINED;
	} else {
		/** No need additional actions as probably we'll want to
		 * flush the data or just report the event.
		 */
	}

	struct rtio_sqe *complete_sqe = rtio_sqe_acquire(data->bus.rtio.ctx);

	if (!complete_sqe) {
		LOG_ERR("Failed to acquire complete_sqe");
		rtio_sqe_drop_all(data->bus.rtio.ctx);
		icm506xx_stream_result(dev, -ENOMEM);
		return;
	}
	rtio_sqe_prep_callback_no_cqe(complete_sqe, icm506xx_complete_handler, (void *)dev,
				      data->stream.iodev_sqe);

	rtio_submit(data->bus.rtio.ctx, 0);
}

#if defined(CONFIG_I3C_USE_IBI)
static int icm506xx_ibi_cb(struct i3c_device_desc *target, struct i3c_ibi_payload *payload)
{
	icm506xx_event_handler(target->dev);

	return 0;
}
#endif

static void icm506xx_gpio_callback(const struct device *gpio_dev, struct gpio_callback *cb,
				   uint32_t pins)
{
	struct icm506xx_stream *stream = CONTAINER_OF(cb, struct icm506xx_stream, cb);
	const struct device *dev = stream->dev;

	icm506xx_event_handler(dev);
}

static inline bool settings_changed(const struct icm506xx_stream *a,
				    const struct icm506xx_stream *b)
{
	return 
#ifdef CONFIG_TDK_APEX
			(a->settings.opt.tap != b->settings.opt.tap) ||
			(a->settings.opt.wom != b->settings.opt.wom) ||
			(a->settings.opt.double_tap != b->settings.opt.double_tap) ||
			(a->settings.opt.tilt != b->settings.opt.tilt) ||
			(a->settings.opt.freefall != b->settings.opt.freefall) ||
#endif
			(a->settings.enabled.drdy != b->settings.enabled.drdy) ||
			(a->settings.opt.drdy != b->settings.opt.drdy) ||
			(a->settings.enabled.fifo_ths != b->settings.enabled.fifo_ths) ||
			(a->settings.opt.fifo_ths != b->settings.opt.fifo_ths) ||
			(a->settings.enabled.fifo_full != b->settings.enabled.fifo_full) ||
			(a->settings.opt.fifo_full != b->settings.opt.fifo_full);
}

void icm506xx_stream_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_cfg = iodev_sqe->sqe.iodev->data;
	struct icm506xx_data *data = dev->data;
	const struct icm506xx_config *cfg = dev->config;
	const bool wm_gt_ths = !cfg->settings.fifo_watermark_equals;
	uint8_t val = 0;
	int err;

	/** This separate struct is required due to the streaming API using a
	 * multi-shot RTIO submission: meaning, re-submitting itself after
	 * completion; hence, we don't have context to determine if this was
	 * the first submission that kicked things off. We're then, inferring
	 * this by comparing if the read-config has changed, and only restart
	 * in such case.
	 */
	struct icm506xx_stream stream = {0};

	for (size_t i = 0; i < read_cfg->count; i++) {
		switch (read_cfg->triggers[i].trigger) {
		case SENSOR_TRIG_DATA_READY:
			stream.settings.enabled.drdy = true;
			stream.settings.opt.drdy = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_FIFO_WATERMARK:
			stream.settings.enabled.fifo_ths = true;
			stream.settings.opt.fifo_ths = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_FIFO_FULL:
			stream.settings.enabled.fifo_full = true;
			stream.settings.opt.fifo_full = read_cfg->triggers[i].opt;
			break;
#ifdef CONFIG_TDK_APEX
		case SENSOR_TRIG_MOTION:
			stream.settings.enabled.wom = true;
			stream.settings.opt.wom = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_TAP:
			stream.settings.enabled.tap = true;
			stream.settings.opt.tap = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_DOUBLE_TAP:
			stream.settings.enabled.double_tap = true;
			stream.settings.opt.double_tap = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_TILT:
			stream.settings.enabled.tilt = true;
			stream.settings.opt.tilt = read_cfg->triggers[i].opt;
			break;
		case SENSOR_TRIG_FREEFALL:
			stream.settings.enabled.freefall = true;
			stream.settings.opt.freefall = read_cfg->triggers[i].opt;
			break;
#endif
		default:
			LOG_ERR("Unsupported trigger (%d)", read_cfg->triggers[i].trigger);
			rtio_iodev_sqe_err(iodev_sqe, -ENOTSUP);
			return;
		}
	}

	__ASSERT(!(stream.settings.enabled.drdy &&
		   (stream.settings.enabled.fifo_ths || stream.settings.enabled.fifo_full)),
		 "DRDY should not be enabled alongside FIFO triggers");

	__ASSERT(!stream.settings.enabled.fifo_ths ||
			 (stream.settings.enabled.fifo_ths && cfg->settings.fifo_watermark),
		 "FIFO watermark trigger requires a watermark level. Please "
		 "configure it on the device-tree");

	/* Store context for next submission (handled within callbacks) */
	data->stream.iodev_sqe = iodev_sqe;
	(void)atomic_set(&data->stream.state, ICM506XX_STREAM_ON);

	if (settings_changed(&data->stream, &stream)) {
		fsd_config0_t fsd_cfg0 = { 0 };
		fifo_config0_t fifo_cfg0 = { 0 };
		int1_config1_t int1_cfg = { 0 };

		data->stream.settings = stream.settings;

		/* Disable all interrupts before re-configuring */
		err = icm506xx_reg_write(&data->bus, INT1_CONFIG1, &val, 1);
		if (err) {
			LOG_ERR("Failed to disable interrupts on INT1_CONFIG0: %d", err);
			icm506xx_stream_result(dev, err);
			return;
		}

		/* Read flags to clear them */
		err = icm506xx_reg_read(&data->bus, INT1_STATUS, &val, 1);
		if (err) {
			LOG_ERR("Failed to read INT1_STATUS: %d", err);
			icm506xx_stream_result(dev, err);
			return;
		}

		int1_cfg.int1_en_drdy	  = data->stream.settings.enabled.drdy;
		int1_cfg.int1_en_fifo_ths  = data->stream.settings.enabled.fifo_ths;
		int1_cfg.int1_en_fifo_full = data->stream.settings.enabled.fifo_full;

#ifdef CONFIG_TDK_APEX
		bool apex_enabled = data->stream.settings.enabled.wom ||
							data->stream.settings.enabled.tap ||
							data->stream.settings.enabled.double_tap ||
							data->stream.settings.enabled.tilt ||
							data->stream.settings.enabled.freefall;


		if (apex_enabled) {
			int1_cfg.int1_en_apex_event = true;
		}
#endif
		val = *(uint8_t *)&int1_cfg;

		err = icm506xx_reg_write(&data->bus, INT1_CONFIG1, &val, 1);
		if (err) {
			LOG_ERR("Failed to configure INT1_CONFIG0: %d", err);
			icm506xx_stream_result(dev, err);
			return;
		}

#ifdef CONFIG_TDK_APEX
		if (data->stream.settings.enabled.freefall ||
			data->stream.settings.enabled.tap ||
			data->stream.settings.enabled.double_tap) {
			icm506xx_apex_enable_init(&data->driver, ACCEL_CONFIG0_ACCEL_ODR_800_HZ);
		} else {
			icm506xx_apex_enable_init(&data->driver, ACCEL_CONFIG0_ACCEL_ODR_50_HZ);
		}

		if (apex_enabled) {
			if (data->stream.settings.enabled.tap || 
				data->stream.settings.enabled.double_tap) {
				icm506xx_apex_enable_tap(&data->driver);
			}

			if (data->stream.settings.enabled.wom) {
				icm506xx_apex_enable_wom(&data->driver);
			}

			if (data->stream.settings.enabled.tilt) {
				icm506xx_apex_enable_tilt(&data->driver);
			}

			if (data->stream.settings.enabled.freefall) {
				icm506xx_apex_enable_ff(&data->driver);
			}
		}
#endif

		fsd_cfg0.fifo_mode  = FIFO_CONFIG0_FIFO_MODE_BYPASS;
		val = *(uint8_t *)&fsd_cfg0;

		err = icm506xx_reg_write(&data->bus, FSD_CONFIG0, &val, 1);
		if (err) {
			LOG_ERR("Failed to configure FSD_CONFIG0: %d", err);
			icm506xx_stream_result(dev, err);
			return;
		}

		fifo_cfg0.fifo_depth = FIFO_CONFIG0_FIFO_DEPTH_APEX;
		val = *(uint8_t *)&fifo_cfg0;
		
		err = icm506xx_reg_write(&data->bus, FIFO_CONFIG0, &val, 1);
		if (err) {
			LOG_ERR("Failed to configure FIFO_CONFIG0: %d", err);
			icm506xx_stream_result(dev, err);
			return;
		}

		if (data->stream.settings.enabled.fifo_ths ||
		    data->stream.settings.enabled.fifo_full) {
			/** AN-000364: When operating in FIFO streaming mode, if FIFO threshold
			 * interrupt is triggered with M number of FIFO frames accumulated in the
			 * FIFO buffer, the host should only read the first M-1 number of FIFO
			 * frames.
			 *
			 * To avoid the case where M == 1 and M-- would be 0,
			 * M + 1 threshold is used so M count is read.
			 */
			uint16_t fifo_ths = data->stream.settings.enabled.fifo_ths
						    ? cfg->settings.fifo_watermark + 1
						    : 0;
			fifo_config1_t fifo_cfg1 = { 0 };
			fifo_config2_t fifo_cfg2 = { 0 };

			fifo_cfg1.fifo_wm_th = fifo_ths;
			val = *(uint8_t *)&fifo_cfg1;

			err = icm506xx_reg_write(&data->bus, FIFO_CONFIG1, &val, 1);

			if (err) {
				LOG_ERR("Failed to configure FIFO watermark: %d", err);
				icm506xx_stream_result(dev, err);
				return;
			}

			fifo_cfg2.fifo_wr_wm_gt_th = wm_gt_ths;
			val = *(uint8_t *)&fifo_cfg2;

			err = icm506xx_reg_write(&data->bus, FIFO_CONFIG2, &val, 1);
			if (err) {
				LOG_ERR("Failed to configure greater-than FIFO threshold: %d", err);
				icm506xx_stream_result(dev, err);
				return;
			}

			fsd_cfg0.fifo_mode  = FIFO_CONFIG0_FIFO_MODE_STREAM;
			fsd_cfg0.fifo_flush = 1;
			val = *(uint8_t *)&fsd_cfg0;

			err = icm506xx_reg_write(&data->bus, FSD_CONFIG0, &val, 1);
			if (err) {
				LOG_ERR("Failed to configure IFO flush: %d", err);
				icm506xx_stream_result(dev, err);
				return;
			}
		}
	}
	(void)gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
}

int icm506xx_stream_init(const struct device *dev)
{
	const struct icm506xx_config *cfg = dev->config;
	struct icm506xx_data *data = dev->data;
	inv_imu_int_state_t int_config;
	inv_imu_int_pin_config_t int_pin_config;
	int err;

	/** Needed to get back the device handle from the callback context */
	data->stream.dev = dev;

	(void)atomic_set(&data->stream.state, ICM506XX_STREAM_OFF);

	if (cfg->int_gpio.port) {
		if (!gpio_is_ready_dt(&cfg->int_gpio)) {
			LOG_ERR("gpio_is_ready_dt not supplied");
			return -ENODEV;
		}

		err = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
		if (err) {
			LOG_ERR("Failed to configure interrupt GPIO");
			return -EIO;
		}

		gpio_init_callback(&data->stream.cb, icm506xx_gpio_callback,
				   BIT(cfg->int_gpio.pin));

		err = gpio_add_callback(cfg->int_gpio.port, &data->stream.cb);
		if (err) {
			LOG_ERR("Failed to add interrupt callback");
			return -EIO;
		}

		err = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
		if (err) {
			LOG_ERR("Failed to configure interrupt");
		}

		err = icm506xx_set_config_int(&data->driver, INV_IMU_INT1, &int_config);
		if (err) {
			LOG_ERR("Failed to disable all INTs");
		}

		int_pin_config.int_polarity = INTX_CONFIG_POLARITY_HIGH;
		int_pin_config.int_mode = INTX_CONFIG_MODE_PULSE;
		int_pin_config.int_drive = INTX_CONFIG_DRIVE_PP;
		err = icm506xx_set_pin_config_int(&data->driver, INV_IMU_INT1, &int_pin_config);

		if (err) {
			LOG_ERR("Failed to configure INT as push-pull: %d", err);
		}
		/** I3C devices use IBI only if no GPIO INT pin is defined. */
	} else if (data->bus.rtio.type == ICM506XX_BUS_I3C) {
#if defined(CONFIG_I3C_USE_IBI)
		const struct device *i3c_master_bus =
			(const struct device *)data->bus.rtio.iodev->api;

		data->bus.rtio.i3c.desc = i3c_device_find(i3c_master_bus, &data->bus.rtio.i3c.id);
		if (data->bus.rtio.i3c.desc == NULL) {
			LOG_ERR("Failed to find I3C device");
			return -ENODEV;
		}
		data->bus.rtio.i3c.desc->ibi_cb = icm506xx_ibi_cb;

		err = i3c_ibi_enable(data->bus.rtio.i3c.desc);
		if (err) {
			LOG_ERR("Failed to enable IBI: %d", err);
			return err;
		}
#endif
	} else {
		LOG_ERR("Interrupt GPIO not supplied");
		return -ENODEV;
	}

	return 0;
}
