/*
 * Copyright (c) 2023 Google LLC
 * Copyright (c) 2025 Croxel Inc.
 * Copyright (c) 2025 CogniPilot Foundation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/check.h>

#include "icm506xx.h"
#include "icm506xx_decoder.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ICM506XX_DECODER, LOG_LEVEL_DBG);

#define DT_DRV_COMPAT invensense_icm506xx

/* Hardware timestamp resolution: 16μs per tick (TMST_RESOL=1 in TMST_WOM_CONFIG).
 * Each 20-byte FIFO packet contains a 16-bit hardware timestamp at this resolution.
 * The signed int16_t delta handles 16-bit wraparound, valid for batch spans < 524ms.
 */
#define ICM506XX_HW_TS_NS_PER_TICK UINT32_C(16000) /* 16μs in ns */

static int icm506xx_get_shift(enum sensor_channel channel, int accel_fs, int gyro_fs, int8_t *shift)
{
	switch (channel) {
	case SENSOR_CHAN_ACCEL_XYZ:
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
		switch (accel_fs) {
		case ICM506XX_DT_ACCEL_FS_32:
			*shift = 9;
			return 0;
		case ICM506XX_DT_ACCEL_FS_16:
			*shift = 8;
			return 0;
		case ICM506XX_DT_ACCEL_FS_8:
			*shift = 7;
			return 0;
		case ICM506XX_DT_ACCEL_FS_4:
			*shift = 6;
			return 0;
		case ICM506XX_DT_ACCEL_FS_2:
			*shift = 5;
			return 0;
		default:
			return -EINVAL;
		}
	case SENSOR_CHAN_GYRO_XYZ:
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
		switch (gyro_fs) {
		case ICM506XX_DT_GYRO_FS_4000:
			*shift = 12;
			return 0;
		case ICM506XX_DT_GYRO_FS_2000:
			*shift = 11;
			return 0;
		case ICM506XX_DT_GYRO_FS_1000:
			*shift = 10;
			return 0;
		case ICM506XX_DT_GYRO_FS_500:
			*shift = 9;
			return 0;
		case ICM506XX_DT_GYRO_FS_250:
			*shift = 8;
			return 0;
		case ICM506XX_DT_GYRO_FS_125:
			*shift = 7;
			return 0;
		case ICM506XX_DT_GYRO_FS_62_5:
			*shift = 6;
			return 0;
		case ICM506XX_DT_GYRO_FS_31_25:
			*shift = 5;
			return 0;
		case ICM506XX_DT_GYRO_FS_15_625:
			*shift = 4;
			return 0;
		default:
			return -EINVAL;
		}
	case SENSOR_CHAN_DIE_TEMP:
		*shift = 9;
		return 0;
	default:
		return -EINVAL;
	}
}

int icm506xx_convert_raw_to_q31(struct icm506xx_encoded_data *edata, enum sensor_channel chan,
				int32_t reading, q31_t *out)
{
	int32_t whole;
	int32_t fraction;
	int64_t intermediate;
	int8_t shift;
	int rc;

	rc = icm506xx_get_shift(chan, edata->header.accel_fs, edata->header.gyro_fs, &shift);
	if (rc != 0) {
		return rc;
	}

	switch (chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
		icm506xx_accel_ms(edata->header.accel_fs, reading, false, &whole, &fraction);
		break;
	case SENSOR_CHAN_GYRO_XYZ:
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
		icm506xx_gyro_rads(edata->header.gyro_fs, reading, false, &whole, &fraction);
		break;
	case SENSOR_CHAN_DIE_TEMP:
		icm506xx_temp_c(reading, &whole, &fraction);
		break;
	default:
		return -ENOTSUP;
	}
	intermediate = ((int64_t)whole * INT64_C(1000000) + fraction);
	if (shift < 0) {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) * (1 << -shift) / INT64_C(1000000);
	} else {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) / ((1 << shift) * INT64_C(1000000));
	}
	*out = CLAMP(intermediate, INT32_MIN, INT32_MAX);

	return 0;
}

static int icm506xx_get_channel_position(enum sensor_channel chan)
{
	switch (chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
	case SENSOR_CHAN_ACCEL_X:
		return offsetof(struct icm506xx_encoded_payload, accel.x) / sizeof(int16_t);
	case SENSOR_CHAN_ACCEL_Y:
		return offsetof(struct icm506xx_encoded_payload, accel.y) / sizeof(int16_t);
	case SENSOR_CHAN_ACCEL_Z:
		return offsetof(struct icm506xx_encoded_payload, accel.z) / sizeof(int16_t);
	case SENSOR_CHAN_GYRO_XYZ:
	case SENSOR_CHAN_GYRO_X:
		return offsetof(struct icm506xx_encoded_payload, gyro.x) / sizeof(int16_t);
	case SENSOR_CHAN_GYRO_Y:
		return offsetof(struct icm506xx_encoded_payload, gyro.y) / sizeof(int16_t);
	case SENSOR_CHAN_GYRO_Z:
		return offsetof(struct icm506xx_encoded_payload, gyro.z) / sizeof(int16_t);
	case SENSOR_CHAN_DIE_TEMP:
		return offsetof(struct icm506xx_encoded_payload, temp) / sizeof(int16_t);
	default:
		return 0;
	}
}

static uint8_t icm506xx_encode_channel(enum sensor_channel chan)
{
	uint8_t encode_bmask = 0;

	switch (chan) {
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
	case SENSOR_CHAN_DIE_TEMP:
		encode_bmask = BIT(icm506xx_get_channel_position(chan));
		break;
	case SENSOR_CHAN_ACCEL_XYZ:
		encode_bmask = BIT(icm506xx_get_channel_position(SENSOR_CHAN_ACCEL_X)) |
			       BIT(icm506xx_get_channel_position(SENSOR_CHAN_ACCEL_Y)) |
			       BIT(icm506xx_get_channel_position(SENSOR_CHAN_ACCEL_Z));
		break;
	case SENSOR_CHAN_GYRO_XYZ:
		encode_bmask = BIT(icm506xx_get_channel_position(SENSOR_CHAN_GYRO_X)) |
			       BIT(icm506xx_get_channel_position(SENSOR_CHAN_GYRO_Y)) |
			       BIT(icm506xx_get_channel_position(SENSOR_CHAN_GYRO_Z));
		break;
	default:
		break;
	}

	return encode_bmask;
}

int icm506xx_encode(const struct device *dev, const struct sensor_chan_spec *const channels,
		    const size_t num_channels, uint8_t *buf)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buf;
	const struct icm506xx_config *dev_config = dev->config;
	uint64_t cycles;
	int err;

	edata->header.channels = 0;

	for (size_t i = 0; i < num_channels; i++) {
		edata->header.channels |= icm506xx_encode_channel(channels[i].chan_type);
	}

	err = sensor_clock_get_cycles(&cycles);
	if (err != 0) {
		return err;
	}

	edata->header.events = 0;
	edata->header.accel_fs = dev_config->settings.accel.fs;
	edata->header.gyro_fs = dev_config->settings.gyro.fs;
	edata->header.timestamp = sensor_clock_cycles_to_ns(cycles);

	return 0;
}

static int icm506xx_decoder_get_frame_count(const uint8_t *buffer,
					    struct sensor_chan_spec chan_spec,
					    uint16_t *frame_count)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buffer;

	if (chan_spec.chan_idx != 0) {
		return -ENOTSUP;
	}

	uint8_t channel_request = icm506xx_encode_channel(chan_spec.chan_type);

	if ((edata->header.channels & channel_request) != channel_request) {
		return -ENODATA;
	}

	uint8_t ev_raw = edata->header.events;
	encoded_events_t *ev_status = (encoded_events_t *)&ev_raw;

	if (ev_raw == 0 || ev_status->int1_status_drdy) {
		switch (chan_spec.chan_type) {
		case SENSOR_CHAN_ACCEL_X:
		case SENSOR_CHAN_ACCEL_Y:
		case SENSOR_CHAN_ACCEL_Z:
		case SENSOR_CHAN_ACCEL_XYZ:
		case SENSOR_CHAN_GYRO_X:
		case SENSOR_CHAN_GYRO_Y:
		case SENSOR_CHAN_GYRO_Z:
		case SENSOR_CHAN_GYRO_XYZ:
		case SENSOR_CHAN_DIE_TEMP:
			*frame_count = 1;
			return 0;
		default:
			return -ENOTSUP;
		}
	}

	if (ev_status->int1_status_fifo_ths ||
		ev_status->int1_status_fifo_full) {
		switch (chan_spec.chan_type) {
		case SENSOR_CHAN_ACCEL_XYZ:
		case SENSOR_CHAN_GYRO_XYZ:
		case SENSOR_CHAN_DIE_TEMP:
			*frame_count = edata->header.fifo_count;
			return 0;
		/** We're skipping individual axis for fifo packets */
		default:
			return -ENOTSUP;
		}
	}

	return -1;
}

static int icm506xx_decoder_get_size_info(struct sensor_chan_spec chan_spec, size_t *base_size,
					  size_t *frame_size)
{
	switch (chan_spec.chan_type) {
	case SENSOR_CHAN_ACCEL_XYZ:
	case SENSOR_CHAN_GYRO_XYZ:
		*base_size = sizeof(struct sensor_three_axis_data);
		*frame_size = sizeof(struct sensor_three_axis_sample_data);
		return 0;
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
	case SENSOR_CHAN_DIE_TEMP:
		*base_size = sizeof(struct sensor_q31_data);
		*frame_size = sizeof(struct sensor_q31_sample_data);
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int icm506xx_one_shot_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				    uint32_t *fit, uint16_t max_count, void *data_out)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buffer;
	uint8_t channel_request;
	int err;

	if (*fit != 0) {
		return 0;
	}

	if (max_count == 0 || chan_spec.chan_idx != 0) {
		return -EINVAL;
	}

	switch (chan_spec.chan_type) {
	case SENSOR_CHAN_ACCEL_X:
	case SENSOR_CHAN_ACCEL_Y:
	case SENSOR_CHAN_ACCEL_Z:
	case SENSOR_CHAN_GYRO_X:
	case SENSOR_CHAN_GYRO_Y:
	case SENSOR_CHAN_GYRO_Z:
	case SENSOR_CHAN_DIE_TEMP: {
		channel_request = icm506xx_encode_channel(chan_spec.chan_type);
		if ((channel_request & edata->header.channels) != channel_request) {
			return -ENODATA;
		}

		struct sensor_q31_data *out = data_out;

		out->header.base_timestamp_ns = edata->header.timestamp;
		out->header.reading_count = 1;

		err = icm506xx_get_shift(chan_spec.chan_type, edata->header.accel_fs,
					 edata->header.gyro_fs, &out->shift);
		if (err != 0) {
			return -EINVAL;
		}

		int16_t raw_val = (int16_t)sys_be16_to_cpu(
				edata->payload.readings[icm506xx_get_channel_position(chan_spec.chan_type)]);

		icm506xx_convert_raw_to_q31(edata, chan_spec.chan_type,	raw_val,
									&out->readings[0].value);
		*fit = 1;
		return 1;
	}
	case SENSOR_CHAN_ACCEL_XYZ:
	case SENSOR_CHAN_GYRO_XYZ: {
		channel_request = icm506xx_encode_channel(chan_spec.chan_type);
		if ((channel_request & edata->header.channels) != channel_request) {
			return -ENODATA;
		}

		struct sensor_three_axis_data *out = data_out;
		struct icm506xx_encoded_payload *payload = &edata->payload;

		out->header.base_timestamp_ns = edata->header.timestamp;
		out->header.reading_count = 1;

		err = icm506xx_get_shift(chan_spec.chan_type, edata->header.accel_fs,
					 edata->header.gyro_fs, &out->shift);
		if (err != 0) {
			return -EINVAL;
		}

		int16_t raw_x = (int16_t)sys_be16_to_cpu(
				payload->readings[icm506xx_get_channel_position(chan_spec.chan_type - 3)]);
		int16_t raw_y = (int16_t)sys_be16_to_cpu(
				payload->readings[icm506xx_get_channel_position(chan_spec.chan_type - 2)]);
		int16_t raw_z = (int16_t)sys_be16_to_cpu(
				payload->readings[icm506xx_get_channel_position(chan_spec.chan_type - 1)]);

		icm506xx_convert_raw_to_q31(edata, chan_spec.chan_type - 3, raw_x,
									&out->readings[0].x);
		icm506xx_convert_raw_to_q31(edata, chan_spec.chan_type - 2, raw_y,
									&out->readings[0].y);
		icm506xx_convert_raw_to_q31(edata, chan_spec.chan_type - 1, raw_z,
									&out->readings[0].z);
		*fit = 1;
		return 1;
	}
	default:
		return -EINVAL;
	}
}

static q31_t icm506xx_fifo_read_temp_from_packet(const uint8_t *pkt)
{
	struct icm506xx_encoded_fifo_payload *fdata = (struct icm506xx_encoded_fifo_payload *)pkt;

	int32_t whole;
	uint32_t fraction;
	int64_t intermediate;
	int8_t shift;
	int err;

	err = icm506xx_get_shift(SENSOR_CHAN_DIE_TEMP, 0, 0, &shift);
	if (err != 0) {
		return -1;
	}

	icm506xx_temp_c(fdata->temp, &whole, &fraction);

	intermediate = ((int64_t)whole * INT64_C(1000000) + fraction);
	if (shift < 0) {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) * (1 << -shift) / INT64_C(1000000);
	} else {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) / ((1 << shift) * INT64_C(1000000));
	}

	return CLAMP(intermediate, INT32_MIN, INT32_MAX);
}

static int icm506xx_fifo_read_imu_from_packet(const uint8_t *pkt, bool is_accel,
					      uint8_t axis_offset, q31_t *out)
{
	uint32_t unsigned_value;
	int32_t signed_value;
	int offset = 1 + (axis_offset * 2) + (is_accel ? 0 : 6);
	uint32_t mask = is_accel ? GENMASK(7, 4) : GENMASK(3, 0);
	uint8_t accel_fs = ICM506XX_DT_ACCEL_FS_32;
	uint8_t gyro_fs = ICM506XX_DT_GYRO_FS_4000;

	int32_t whole;
	int32_t fraction;
	int64_t intermediate;
	int8_t shift;

	unsigned_value = (pkt[offset] | (pkt[offset + 1] << 8));
	if (unsigned_value == FIFO_NO_DATA) {
		return -ENODATA;
	}

	unsigned_value =
		(unsigned_value << 4) | ((pkt[17 + axis_offset] & mask) >> (is_accel ? 4 : 0));
	signed_value = sign_extend(unsigned_value, 19);

	if (!is_accel) {
		icm506xx_get_shift(SENSOR_CHAN_GYRO_XYZ, accel_fs, gyro_fs, &shift);
		icm506xx_gyro_rads(gyro_fs, signed_value, true, &whole, &fraction);
	} else {
		icm506xx_get_shift(SENSOR_CHAN_ACCEL_XYZ, accel_fs, gyro_fs, &shift);
		icm506xx_accel_ms(accel_fs, signed_value, true, &whole, &fraction);
	}

	intermediate = ((int64_t)whole * INT64_C(1000000) + fraction);
	if (shift < 0) {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) * (1 << -shift) / INT64_C(1000000);
	} else {
		intermediate =
			intermediate * ((int64_t)INT32_MAX + 1) / ((1 << shift) * INT64_C(1000000));
	}

	*out = CLAMP(intermediate, INT32_MIN, INT32_MAX);

	return 0;
}

static int icm506xx_fifo_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				uint32_t *fit, uint16_t max_count, void *data_out)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buffer;
	struct icm506xx_encoded_fifo_payload *frame_begin = edata->fifo_payload;
	int count = 0;
	int err;

	if (*fit >= edata->header.fifo_count || chan_spec.chan_idx != 0) {
		return 0;
	}

	uint16_t total = edata->header.fifo_count;

	/*
	 * Each 20-byte FIFO packet contains a 16-bit hardware timestamp at 16μs resolution.
	 * The last packet's timestamp correlates with the host IRQ time (edata->header.timestamp).
	 * Casting the delta to int16_t handles 16-bit counter wraparound — valid for batch
	 * spans up to ±32767 * 16μs ≈ ±524ms.
	 *
	 * base_timestamp_ns = host_irq_time + (ts_first - ts_last) * 16μs
	 *                   ≈ host time of the first sample in the batch
	 */
	uint16_t ts_first = (total > 0) ? frame_begin[0].timestamp : 0;
	uint16_t ts_last  = (total > 0) ? frame_begin[total - 1].timestamp : 0;
	int32_t  span_ns  = (int16_t)(ts_first - ts_last) * (int32_t)ICM506XX_HW_TS_NS_PER_TICK;
	uint64_t base_ts  = edata->header.timestamp + (int64_t)span_ns;

	while (count < max_count && (*fit < edata->header.fifo_count)) {
		struct icm506xx_encoded_fifo_payload *fdata = &frame_begin[*fit];

		/* Per-packet delta from first sample using hardware timestamps */
		uint32_t hw_delta_ns = (uint32_t)((int16_t)(fdata->timestamp - ts_first) *
						   (int32_t)ICM506XX_HW_TS_NS_PER_TICK);

		switch (chan_spec.chan_type) {
		case SENSOR_CHAN_ACCEL_XYZ:
		case SENSOR_CHAN_GYRO_XYZ: {
			struct sensor_three_axis_data *out = data_out;
			bool is_accel = chan_spec.chan_type == SENSOR_CHAN_ACCEL_XYZ;

			icm506xx_get_shift(chan_spec.chan_type, edata->header.accel_fs,
					   edata->header.gyro_fs, &out->shift);

			out->header.base_timestamp_ns = base_ts;
			out->readings[count].timestamp_delta = hw_delta_ns;

			err = icm506xx_fifo_read_imu_from_packet((uint8_t *)fdata, is_accel, 0,
								 &out->readings[count].x);
			err |= icm506xx_fifo_read_imu_from_packet((uint8_t *)fdata, is_accel, 1,
								  &out->readings[count].y);
			err |= icm506xx_fifo_read_imu_from_packet((uint8_t *)fdata, is_accel, 2,
								  &out->readings[count].z);
			if (err != 0) {
				count--;
			}
			break;
		}
		case SENSOR_CHAN_DIE_TEMP: {
			struct sensor_q31_data *out = data_out;

			icm506xx_get_shift(chan_spec.chan_type, edata->header.accel_fs,
					   edata->header.gyro_fs, &out->shift);

			out->header.base_timestamp_ns = base_ts;
			out->readings[count].timestamp_delta = hw_delta_ns;
			out->readings[count].temperature =
				icm506xx_fifo_read_temp_from_packet((uint8_t *)fdata);
			break;
		}
		default:
			return 0;
		}
		*fit = *fit + 1;
		count++;
	}

	return count;
}

static int icm506xx_decoder_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				   uint32_t *fit, uint16_t max_count, void *data_out)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buffer;
	uint8_t ev_raw = edata->header.events;
	encoded_events_t ev_status = *(encoded_events_t *)&ev_raw;

	if (ev_status.int1_status_fifo_ths ||
		ev_status.int1_status_fifo_full) {
		return icm506xx_fifo_decode(buffer, chan_spec, fit, max_count, data_out);
	} else {
		return icm506xx_one_shot_decode(buffer, chan_spec, fit, max_count, data_out);
	}
}

static bool icm506xx_decoder_has_trigger(const uint8_t *buffer, enum sensor_trigger_type trigger)
{
	struct icm506xx_encoded_data *edata = (struct icm506xx_encoded_data *)buffer;
	uint8_t ev_raw = edata->header.events;
	encoded_events_t ev_status = *(encoded_events_t *)&ev_raw;

	switch (trigger) {
		case SENSOR_TRIG_DATA_READY:
			return ev_status.int1_status_drdy;
		case SENSOR_TRIG_FIFO_WATERMARK:
			return ev_status.int1_status_fifo_ths;
		case SENSOR_TRIG_FIFO_FULL:
			return ev_status.int1_status_fifo_full;
		case SENSOR_TRIG_MOTION:
			return ev_status.apex_wom;
		case SENSOR_TRIG_TAP:
			return ev_status.apex_tap;
		case SENSOR_TRIG_DOUBLE_TAP:
			return ev_status.apex_double_tap;
		case SENSOR_TRIG_TILT:
			return ev_status.apex_tilt;
		case SENSOR_TRIG_FREEFALL:
			return ev_status.apex_freefall;
	default:
		break;
	}

	return false;
}

SENSOR_DECODER_API_DT_DEFINE() = {
	.get_frame_count = icm506xx_decoder_get_frame_count,
	.get_size_info = icm506xx_decoder_get_size_info,
	.decode = icm506xx_decoder_decode,
	.has_trigger = icm506xx_decoder_has_trigger,
};

int icm506xx_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
	ARG_UNUSED(dev);
	*decoder = &SENSOR_DECODER_NAME();

	return 0;
}
