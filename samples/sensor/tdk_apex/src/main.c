/*
 * Copyright (c) 2024 TDK Invensense
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/tdk_apex.h>
#include <stdio.h>

/** @brief Tap number definition */
typedef enum {
	TAP_TRIPLE = 0x03,
	TAP_DOUBLE = 0x02,
	TAP_SINGLE = 0x01,
} tap_num_t;

static struct sensor_trigger data_trigger;

/* Flag set from IMU device irq handler */
static volatile int irq_from_device;

/*
 * Get a device structure from a devicetree node from alias
 * "tdk_apex_sensor0".
 */
static const struct device *get_tdk_apex_device(void)
{
	const struct device *const dev = DEVICE_DT_GET(DT_ALIAS(tdk_apex_sensor0));

	if (!device_is_ready(dev)) {
		printk("\nError: Device \"%s\" is not ready; "
		       "check the driver initialization logs for errors.\n",
		       dev->name);
		return NULL;
	}

	printk("Found device \"%s\", getting sensor data\n", dev->name);
	return dev;
}

static const char *now_str(void)
{
	static char buf[16]; /* ...HH:MM:SS.MMM */
	uint32_t now = k_uptime_get_32();
	unsigned int ms = now % MSEC_PER_SEC;
	unsigned int s;
	unsigned int min;
	unsigned int h;

	now /= MSEC_PER_SEC;
	s = now % 60U;
	now /= 60U;
	min = now % 60U;
	now /= 60U;
	h = now;

	snprintf(buf, sizeof(buf), "%u:%02u:%02u.%03u", h, min, s, ms);
	return buf;
}

static void handle_tdk_apex_drdy(const struct device *dev, const struct sensor_trigger *trig)
{
	int rc = sensor_sample_fetch_chan(dev, trig->chan);

	if (rc < 0) {
		printf("sample fetch failed: %d\n", rc);
		printf("cancelling trigger due to failure: %d\n", rc);
		(void)sensor_trigger_set(dev, trig, NULL);
		return;
	} else if (rc == 0) {
		irq_from_device = 1;
	}
}

int main(void)
{
	const struct device *dev = get_tdk_apex_device();
	enum sensor_trigger_type trig_type;

	if (dev == NULL) {
		return 0;
	}

	trig_type = SENSOR_TRIG_TDK_APEX_STEP;

	data_trigger = (struct sensor_trigger){
		.type = trig_type,
		.chan = SENSOR_CHAN_APEX_MOTION,
	};
	if (sensor_trigger_set(dev, &data_trigger, handle_tdk_apex_drdy) < 0) {
		printf("Cannot configure data trigger!!!\n");
		return 0;
	}

	printf("Configured for APEX data collecting.\n");

	k_sleep(K_MSEC(1000));

	while (1) {
		if (irq_from_device) {
			switch ((int)trig_type) {
			case SENSOR_TRIG_TDK_APEX_STEP: {
				struct sensor_value apex_pedometer[3];

				sensor_channel_get(dev, SENSOR_CHAN_APEX_MOTION, apex_pedometer);

				printf("[%s]: STEP_DET     count: %d steps  cadence: %.1f steps/s  "
					   "activity: %s\n",
					   now_str(), apex_pedometer[0].val1,
					   sensor_value_to_double(&apex_pedometer[2]),
					   apex_pedometer[1].val1 == 1   ? "Walk"
					   : apex_pedometer[1].val1 == 2 ? "Run"
									 : "Unknown");
				break;
			}
			case SENSOR_TRIG_TILT: {
				struct sensor_value apex_tilt;

				sensor_channel_get(dev, SENSOR_CHAN_APEX_MOTION, &apex_tilt);

				printf("[%s]: %s\n", now_str(),
					   apex_tilt.val1 ? "TILT" : "Unknown trig");
				break;
			}
			case SENSOR_TRIG_MOTION: {
				struct sensor_value apex_wom[3];

				sensor_channel_get(dev, SENSOR_CHAN_APEX_MOTION, apex_wom);

				printf("[%s]: WOM x=%d y=%d z=%d\n", now_str(), apex_wom[0].val1,
					   apex_wom[1].val1, apex_wom[2].val1);
				break;
			}
			case SENSOR_TRIG_TDK_APEX_SMD: {
				struct sensor_value apex_smd;

				sensor_channel_get(dev, SENSOR_CHAN_APEX_MOTION, &apex_smd);

				printf("[%s]: %s\n", now_str(),
					   apex_smd.val1 ? "SMD" : "Unknown trig");
				break;
			}
			case SENSOR_TRIG_TAP: {
				struct sensor_value apex_tap;

				sensor_channel_get(dev, SENSOR_CHAN_APEX_MOTION, &apex_tap);

				if (apex_tap.val1 == TAP_SINGLE) {
					printf("[%s]: Single TAP\n", now_str());
				} else if (apex_tap.val1 == TAP_DOUBLE) {
					printf("[%s]: Double TAP\n", now_str());
				} else if (apex_tap.val1 == TAP_TRIPLE) {
					printf("[%s]: Triple TAP\n", now_str());
				} else {
					printf("[%s]: Unknown trig\n", now_str());
				}
				break;
			}
			default:
				break;
			}
			irq_from_device = 0;
		}
	}
	return 0;
}
