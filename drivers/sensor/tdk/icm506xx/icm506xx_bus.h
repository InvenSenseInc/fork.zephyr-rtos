/*
 * Copyright (c) 2025 Croxel, Inc.
 * Copyright (c) 2025 CogniPilot Foundation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_ICM506XX_BUS_H_
#define ZEPHYR_DRIVERS_SENSOR_ICM506XX_BUS_H_

#include <zephyr/kernel.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/drivers/i3c.h>

enum icm506xx_bus_type {
	ICM506XX_BUS_I2C,
	ICM506XX_BUS_SPI,
	ICM506XX_BUS_I3C,
};

struct icm506xx_bus {
	struct {
		struct rtio *ctx;
		struct rtio_iodev *iodev;
		enum icm506xx_bus_type type;
		struct {
			struct i3c_device_desc *desc;
			const struct i3c_device_id id;
		} i3c;
	} rtio;
};

int icm506xx_prep_reg_read_rtio_async(const struct icm506xx_bus *bus, uint8_t reg, uint8_t *buf,
				      size_t size, struct rtio_sqe **out);

int icm506xx_prep_reg_write_rtio_async(const struct icm506xx_bus *bus, uint8_t reg,
				       const uint8_t *buf, size_t size, struct rtio_sqe **out);

int icm506xx_reg_read_rtio(const struct icm506xx_bus *bus, uint8_t start, uint8_t *buf, int size);

int icm506xx_reg_write_rtio(const struct icm506xx_bus *bus, uint8_t reg, const uint8_t *buf,
			    int size);

int icm506xx_reg_read(const struct icm506xx_bus *bus, uint16_t start, uint8_t *buf, int size);

int icm506xx_reg_write(const struct icm506xx_bus *bus, uint16_t reg, const uint8_t *buf,
			    int size);

#endif /* ZEPHYR_DRIVERS_SENSOR_ICM506XX_BUS_H_ */
