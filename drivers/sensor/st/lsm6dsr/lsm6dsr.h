/* sensor_lsm6dsr.h - header file for LSM6DSR accelerometer, gyroscope and
 * temperature sensor driver
 */

/*
 * Copyright (c) 2025 Helbling Technik AG
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_LSM6DSR_LSM6DSR_H_
#define ZEPHYR_DRIVERS_SENSOR_LSM6DSR_LSM6DSR_H_

#include <zephyr/drivers/sensor.h>
#include <zephyr/types.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <stmemsc.h>
#include "lsm6dsr_reg.h"

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)
#include <zephyr/drivers/spi.h>
#endif /* DT_ANY_INST_ON_BUS_STATUS_OKAY(spi) */

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)
#include <zephyr/drivers/i2c.h>
#endif /* DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c) */

/* Accel sensor sensitivity grain is 61 ug/LSB */
#define SENSI_GRAIN_XL 61LL

/* Gyro sensor sensitivity grain is 4375 udps/LSB */
#define SENSI_GRAIN_G 4375LL

#if CONFIG_LSM6DSR_ACCEL_FS == 0
#define LSM6DSR_ACCEL_FS_RUNTIME          1
#define LSM6DSR_DEFAULT_ACCEL_FULLSCALE   0
#define LSM6DSR_DEFAULT_ACCEL_SENSITIVITY SENSI_GRAIN_XL
#elif CONFIG_LSM6DSR_ACCEL_FS == 2
#define LSM6DSR_DEFAULT_ACCEL_FULLSCALE   0
#define LSM6DSR_DEFAULT_ACCEL_SENSITIVITY SENSI_GRAIN_XL
#elif CONFIG_LSM6DSR_ACCEL_FS == 4
#define LSM6DSR_DEFAULT_ACCEL_FULLSCALE   2
#define LSM6DSR_DEFAULT_ACCEL_SENSITIVITY (2.0 * SENSI_GRAIN_XL)
#elif CONFIG_LSM6DSR_ACCEL_FS == 8
#define LSM6DSR_DEFAULT_ACCEL_FULLSCALE   3
#define LSM6DSR_DEFAULT_ACCEL_SENSITIVITY (4.0 * SENSI_GRAIN_XL)
#elif CONFIG_LSM6DSR_ACCEL_FS == 16
#define LSM6DSR_DEFAULT_ACCEL_FULLSCALE   1
#define LSM6DSR_DEFAULT_ACCEL_SENSITIVITY (8.0 * SENSI_GRAIN_XL)
#endif

#if (CONFIG_LSM6DSR_ACCEL_ODR == 0)
#define LSM6DSR_ACCEL_ODR_RUNTIME 1
#endif

#if CONFIG_LSM6DSR_GYRO_FS == 0
#define LSM6DSR_GYRO_FS_RUNTIME          1
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   4
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY SENSI_GRAIN_G
#elif CONFIG_LSM6DSR_GYRO_FS == 125
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   4
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY SENSI_GRAIN_G
#elif CONFIG_LSM6DSR_GYRO_FS == 250
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   0
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY (2.0 * SENSI_GRAIN_G)
#elif CONFIG_LSM6DSR_GYRO_FS == 500
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   1
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY (4.0 * SENSI_GRAIN_G)
#elif CONFIG_LSM6DSR_GYRO_FS == 1000
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   2
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY (8.0 * SENSI_GRAIN_G)
#elif CONFIG_LSM6DSR_GYRO_FS == 2000
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   3
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY (16.0 * SENSI_GRAIN_G)
#elif CONFIG_LSM6DSR_GYRO_FS == 4000
#define LSM6DSR_DEFAULT_GYRO_FULLSCALE   5
#define LSM6DSR_DEFAULT_GYRO_SENSITIVITY (32.0 * SENSI_GRAIN_G)
#endif

#if (CONFIG_LSM6DSR_GYRO_ODR == 0)
#define LSM6DSR_GYRO_ODR_RUNTIME 1
#endif


struct lsm6dsr_config {
	stmdev_ctx_t ctx;
	union {
#if DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)
		const struct i2c_dt_spec i2c;
#endif
#if DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)
		const struct spi_dt_spec spi;
#endif
	} stmemsc_cfg;
#ifdef CONFIG_LSM6DSR_TRIGGER
	struct gpio_dt_spec int_gpio;
#endif
};

struct lsm6dsr_data {
	const struct device *dev;
	int accel_sample_x;
	int accel_sample_y;
	int accel_sample_z;
	float accel_sensitivity;
	int gyro_sample_x;
	int gyro_sample_y;
	int gyro_sample_z;
	float gyro_sensitivity;
	uint16_t accel_freq;
	uint16_t gyro_freq;

#ifdef CONFIG_LSM6DSR_TRIGGER
	struct gpio_callback gpio_cb;

	const struct sensor_trigger *data_ready_trigger;
	sensor_trigger_handler_t data_ready_handler;

#if defined(CONFIG_LSM6DSR_TRIGGER_OWN_THREAD)
	K_KERNEL_STACK_MEMBER(thread_stack, CONFIG_LSM6DSR_THREAD_STACK_SIZE);
	struct k_thread thread;
	struct k_sem gpio_sem;
#elif defined(CONFIG_LSM6DSR_TRIGGER_GLOBAL_THREAD)
	struct k_work work;
#endif

#endif /* CONFIG_LSM6DSR_TRIGGER */
};

int lsm6dsr_spi_init(const struct device *dev);
int lsm6dsr_i2c_init(const struct device *dev);

#ifdef CONFIG_LSM6DSR_TRIGGER
int lsm6dsr_trigger_set(const struct device *dev, const struct sensor_trigger *trig,
			sensor_trigger_handler_t handler);

int lsm6dsr_init_interrupt(const struct device *dev);
#endif

#endif /* ZEPHYR_DRIVERS_SENSOR_LSM6DSR_LSM6DSR_H_ */
