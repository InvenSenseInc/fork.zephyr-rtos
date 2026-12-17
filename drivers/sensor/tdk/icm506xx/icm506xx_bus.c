/*
 * Copyright (c) 2025 Croxel, Inc.
 * Copyright (c) 2025 CogniPilot Foundation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm506xx.h"
#include "icm506xx_bus.h"

int icm506xx_prep_reg_read_rtio_async(const struct icm506xx_bus *bus, uint8_t reg, uint8_t *buf,
				      size_t size, struct rtio_sqe **out)
{
	struct rtio *ctx = bus->rtio.ctx;
	struct rtio_iodev *iodev = bus->rtio.iodev;
	struct rtio_sqe *write_reg_sqe = rtio_sqe_acquire(ctx);
	struct rtio_sqe *dummy_read_sqe = NULL;
	struct rtio_sqe *read_buf_sqe = NULL;
	static uint8_t spi_dummy_rx;
	int num_sqes = 2;

	if (bus->rtio.type == ICM506XX_BUS_SPI) {
		dummy_read_sqe = rtio_sqe_acquire(ctx);
		num_sqes = 3;
	}
	read_buf_sqe = rtio_sqe_acquire(ctx);

	if (!write_reg_sqe || !read_buf_sqe ||
	    (bus->rtio.type == ICM506XX_BUS_SPI && !dummy_read_sqe)) {
		rtio_sqe_drop_all(ctx);
		return -ENOMEM;
	}

	rtio_sqe_prep_tiny_write(write_reg_sqe, iodev, RTIO_PRIO_NORM, &reg, 1, NULL);
	write_reg_sqe->flags |= RTIO_SQE_TRANSACTION;

	if (bus->rtio.type == ICM506XX_BUS_SPI) {
		rtio_sqe_prep_read(dummy_read_sqe, iodev, RTIO_PRIO_NORM, &spi_dummy_rx, 1, NULL);
		dummy_read_sqe->flags |= RTIO_SQE_TRANSACTION;
	}

	rtio_sqe_prep_read(read_buf_sqe, iodev, RTIO_PRIO_NORM, buf, size, NULL);
	if (bus->rtio.type == ICM506XX_BUS_I2C) {
		read_buf_sqe->iodev_flags |= RTIO_IODEV_I2C_STOP | RTIO_IODEV_I2C_RESTART;
	} else if (bus->rtio.type == ICM506XX_BUS_I3C) {
		read_buf_sqe->iodev_flags |= RTIO_IODEV_I3C_STOP | RTIO_IODEV_I3C_RESTART;
	} else {
		/* SPI does not require setting additional flags to the read-buf SQE */
	}

	/** Send back last SQE so it can be concatenated later. */
	if (out) {
		*out = read_buf_sqe;
	}

	return num_sqes;
}

int icm506xx_prep_reg_write_rtio_async(const struct icm506xx_bus *bus, uint8_t reg,
				       const uint8_t *buf, size_t size, struct rtio_sqe **out)
{
	struct rtio *ctx = bus->rtio.ctx;
	struct rtio_iodev *iodev = bus->rtio.iodev;
	struct rtio_sqe *write_reg_sqe = rtio_sqe_acquire(ctx);
	struct rtio_sqe *write_buf_sqe = rtio_sqe_acquire(ctx);

	if (!write_reg_sqe || !write_buf_sqe) {
		rtio_sqe_drop_all(ctx);
		return -ENOMEM;
	}

	/** More than 7 won't work with tiny-write */
	if (size > 7) {
		return -EINVAL;
	}

	rtio_sqe_prep_tiny_write(write_reg_sqe, iodev, RTIO_PRIO_NORM, &reg, 1, NULL);
	write_reg_sqe->flags |= RTIO_SQE_TRANSACTION;
	rtio_sqe_prep_tiny_write(write_buf_sqe, iodev, RTIO_PRIO_NORM, buf, size, NULL);
	if (bus->rtio.type == ICM506XX_BUS_I2C) {
		write_buf_sqe->iodev_flags |= RTIO_IODEV_I2C_STOP;
	} else if (bus->rtio.type == ICM506XX_BUS_I3C) {
		write_buf_sqe->iodev_flags |= RTIO_IODEV_I3C_STOP;
	} else {
		/* SPI does not require setting additional flags to the write-buf SQE */
	}

	/** Send back last SQE so it can be concatenated later. */
	if (out) {
		*out = write_buf_sqe;
	}

	return 2;
}

int icm506xx_reg_read_rtio(const struct icm506xx_bus *bus, uint8_t start, uint8_t *buf, int size)
{
	struct rtio *ctx = bus->rtio.ctx;
	struct rtio_cqe *cqe;
	int ret;

	ret = icm506xx_prep_reg_read_rtio_async(bus, start, buf, size, NULL);
	if (ret < 0) {
		return ret;
	}

	ret = rtio_submit(ctx, ret);
	if (ret) {
		return ret;
	}

	do {
		cqe = rtio_cqe_consume(ctx);
		if (cqe != NULL) {
			ret = cqe->result;
			rtio_cqe_release(ctx, cqe);
		}
	} while (cqe != NULL);

	return ret;
}

int icm506xx_reg_read(const struct icm506xx_bus *bus, uint16_t reg, uint8_t *buf, int size)
{
	int ret;

	if ((reg & 0xFF00) == 0) {
		return icm506xx_reg_read_rtio(bus, (uint8_t)reg | REG_READ_BIT, buf, size);
	}

	uint8_t addr[2] = {
		(reg & 0xFF00) >> 8,
		reg & 0xFF
	};

	k_busy_wait(4);
	ret = icm506xx_reg_write_rtio(bus, IREG_ADDR_15_8, addr, 2);
	if (ret) {
		return ret;
	}

	for (size_t i = 0; i < size; i++) {
		k_busy_wait(4);
		ret = icm506xx_reg_read_rtio(bus, IREG_DATA | REG_READ_BIT, &buf[i], 1);
		if (ret) {
			return ret;
		}
	}

	return 0;
}

int icm506xx_reg_write_rtio(const struct icm506xx_bus *bus, uint8_t reg, const uint8_t *buf,
			    int size)
{
	struct rtio *ctx = bus->rtio.ctx;
	struct rtio_cqe *cqe;
	int ret;

	ret = icm506xx_prep_reg_write_rtio_async(bus, reg, buf, size, NULL);
	if (ret < 0) {
		return ret;
	}

	ret = rtio_submit(ctx, ret);
	if (ret) {
		return ret;
	}

	do {
		cqe = rtio_cqe_consume(ctx);
		if (cqe != NULL) {
			ret = cqe->result;
			rtio_cqe_release(ctx, cqe);
		}
	} while (cqe != NULL);

	return ret;
}

int icm506xx_reg_write(const struct icm506xx_bus *bus, uint16_t reg, const uint8_t *buf,
			     int size)
{
	int ret;

	if ((reg & 0xFF00) == 0) {
		return icm506xx_reg_write_rtio(bus, (uint8_t)reg, buf, size);
	}

	uint8_t addr[2] = {
		(reg & 0xFF00) >> 8,
		reg & 0xFF
	};

	k_busy_wait(4);
	ret = icm506xx_reg_write_rtio(bus, IREG_ADDR_15_8, addr, 2);
	if (ret) {
		return ret;
	}

	for (size_t i = 0; i < size; i++) {
		k_busy_wait(4);
		ret = icm506xx_reg_write_rtio(bus, IREG_DATA, &buf[i], 1);
		if (ret) {
			return ret;
		}
	}

	return 0;
}

