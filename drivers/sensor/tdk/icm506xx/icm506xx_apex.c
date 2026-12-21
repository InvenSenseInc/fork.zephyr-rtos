/*
 * Copyright (c) 2025 TDK Invensense
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm506xx.h"
#include "imu/inv_imu_driver.h"
#include "imu/inv_imu_edmp.h"
#include "imu/inv_imu_driver_advanced.h"
#include "imu/inv_imu_edmp_tap.h"
#include <zephyr/logging/log.h>

#define DEFAULT_WOM_THS_MG 192 // mg
#define DEFAULT_WOM_THS_LSB ((DEFAULT_WOM_THS_MG * 4096) / 1000)
	
LOG_MODULE_REGISTER(ICM506XX_APEX, CONFIG_SENSOR_LOG_LEVEL);

int icm506xx_apex_disable(inv_imu_device_t *s)
{
	int rc = 0;

	rc = icm506xx_edmp_tap_disable(s);
	rc |= icm506xx_edmp_disable_ff(s);
	rc |= icm506xx_edmp_disable_wom(s);
	rc |= icm506xx_edmp_disable_tilt(s);

	return rc;
}

int icm506xx_apex_enable_tilt(inv_imu_device_t *s)
{
	int rc = 0;
	inv_imu_edmp_tilt_parameters_t tilt_parameters;

	rc = icm506xx_edmp_init_apex(s);

	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_OFF);
	rc |= icm506xx_set_accel_frequency(s, ACCEL_CONFIG0_ACCEL_ODR_50_HZ);
	rc |= icm506xx_set_accel_ln_bw(s, IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_4);
	rc |= icm506xx_select_accel_lp_clk(s, PWR_MGMT_0_ACCEL_LP_CLK_WUOSC);
	rc |= icm506xx_set_accel_lp_avg(s, IPREG_SYS2_REG_8_ACCEL_LP_AVG_1);

	rc |= icm506xx_edmp_get_tilt_parameters(s, &tilt_parameters);	
	tilt_parameters.tilt_wait_time = 10;
	rc |= icm506xx_edmp_set_tilt_parameters(s, &tilt_parameters);

	rc |= icm506xx_edmp_enable_tilt(s);
	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);

	return rc;
}


int icm506xx_apex_enable_wom(inv_imu_device_t *s)
{
	int rc = 0;
	inv_imu_edmp_wom_parameters_t wom_parameters;

	rc = icm506xx_edmp_init_apex(s);

	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_OFF);
	rc |= icm506xx_set_accel_frequency(s, ACCEL_CONFIG0_ACCEL_ODR_50_HZ);
	rc |= icm506xx_set_accel_ln_bw(s, IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_4);
	rc |= icm506xx_select_accel_lp_clk(s, PWR_MGMT_0_ACCEL_LP_CLK_WUOSC);
	rc |= icm506xx_set_accel_lp_avg(s, IPREG_SYS2_REG_8_ACCEL_LP_AVG_1);

	rc |= icm506xx_edmp_get_wom_parameters(s, &wom_parameters);	
	wom_parameters.wom_threshold_wom_x = DEFAULT_WOM_THS_LSB;
	wom_parameters.wom_threshold_wom_y = DEFAULT_WOM_THS_LSB;
	wom_parameters.wom_threshold_wom_z = DEFAULT_WOM_THS_LSB;
	rc |= icm506xx_edmp_set_wom_parameters(s, &wom_parameters);

	rc |= icm506xx_edmp_enable_wom(s);
	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);

	return rc;
}

int icm506xx_apex_enable_tap(inv_imu_device_t *s)
{
	int rc = 0;
	inv_imu_edmp_tap_parameters_t tap_parameters;

	rc = icm506xx_edmp_tap_load_ram_image(s);
	rc |= icm506xx_edmp_init_apex(s);

	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_OFF);
	rc |= icm506xx_set_accel_frequency(s, ACCEL_CONFIG0_ACCEL_ODR_800_HZ);
	rc |= icm506xx_set_accel_ln_bw(s, IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_4);
	rc |= icm506xx_select_accel_lp_clk(s, PWR_MGMT_0_ACCEL_LP_CLK_WUOSC);
	rc |= icm506xx_set_accel_lp_avg(s, IPREG_SYS2_REG_8_ACCEL_LP_AVG_1);

	rc |= icm506xx_edmp_tap_get_parameters(s, &tap_parameters);	
	tap_parameters.tap_max_tap = 3;
	tap_parameters.tap_min_tap = 1;
	rc |= icm506xx_edmp_tap_set_parameters(s, &tap_parameters);

	rc |= icm506xx_edmp_tap_enable(s);
	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);

	return rc;
}

int icm506xx_apex_enable_ff(inv_imu_device_t *s)
{
	int rc = 0;

	rc = icm506xx_edmp_init_apex(s);

	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_OFF);
	rc |= icm506xx_set_accel_frequency(s, ACCEL_CONFIG0_ACCEL_ODR_800_HZ);
	rc |= icm506xx_set_accel_ln_bw(s, IPREG_SYS2_REG_6_ACCEL_LPFBW_DIV_4);
	rc |= icm506xx_select_accel_lp_clk(s, PWR_MGMT_0_ACCEL_LP_CLK_WUOSC);
	rc |= icm506xx_set_accel_lp_avg(s, IPREG_SYS2_REG_8_ACCEL_LP_AVG_1);

	rc |= icm506xx_edmp_enable_ff(s);
	rc |= icm506xx_set_accel_mode(s, PWR_MGMT0_ACCEL_MODE_LN);

	return rc;
}


