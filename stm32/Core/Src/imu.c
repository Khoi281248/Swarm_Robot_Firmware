/**
 * @file    : imu.c
 * @brief   : IMU task (sensor block): ICM-42670-P on I2C2, gyro z only.
 * Calibrates the gyro bias at start-up (the robot must stay still), then
 * integrates the yaw rate every IMU_PERIOD_MS into thetac.
 *
 * Polled (no data-ready interrupt): the gyro runs at 200 Hz and is read every
 * 5 ms. Only this task uses I2C2.
 *
 * If the IMU does not answer, imu_ok stays 0 and the encoder task integrates
 * the heading from the wheels instead.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include "app_tasks.h"
#include "i2c.h"
#include "robot_config.h"
#include "robot_state.h"

#define IMU_ADDR		(0x68 << 1)	/* AD0 = GND */
#define REG_SIGNAL_PATH_RESET	0x02
#define REG_INT_CONFIG		0x06
#define REG_GYRO_DATA_Z1	0x15		/* Z1 = high byte, Z0 = 0x16 */
#define REG_PWR_MGMT0		0x1F
#define REG_GYRO_CONFIG0	0x20
#define REG_WHO_AM_I		0x75
#define WHO_AM_I_VALUE		0x67

#define GYRO_FS_500_ODR_200	((2u << 5) | 0x8u)	/* +/-500 dps, 200 Hz */
#define GYRO_LSB_PER_DPS	65.5f
#define DEG2RAD			0.017453293f
#define CALIB_SAMPLES		200			/* 1 s at IMU_PERIOD_MS */

volatile uint8_t imu_ok;
volatile float imu_gyro_bias;		/* raw LSB, for debugging */
volatile float imu_yaw_rate;		/* rad/s, for debugging */

static void imu_task(void *arg);

void imu_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(imu_task, "imu", 256, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

static int reg_write(uint8_t reg, uint8_t val)
{
	return HAL_I2C_Mem_Write(&hi2c2, IMU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
				 &val, 1, 5) == HAL_OK ? 0 : -1;
}

static int read_gyro_z(int16_t *gz)
{
	uint8_t b[2];

	if (HAL_I2C_Mem_Read(&hi2c2, IMU_ADDR, REG_GYRO_DATA_Z1, I2C_MEMADD_SIZE_8BIT,
			     b, 2, 5) != HAL_OK)
		return -1;
	*gz = (int16_t)((b[0] << 8) | b[1]);
	return 0;
}

static int imu_configure(void)
{
	uint8_t who = 0;

	if (HAL_I2C_Mem_Read(&hi2c2, IMU_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
			     &who, 1, 5) != HAL_OK || who != WHO_AM_I_VALUE)
		return -1;
	if (reg_write(REG_SIGNAL_PATH_RESET, 0x10) != 0)	/* soft reset */
		return -1;
	vTaskDelay(pdMS_TO_TICKS(2));
	/* INT1 push-pull, active high: the INT line has no pull-up (CAU_HINH 9) */
	if (reg_write(REG_INT_CONFIG, 0x03) != 0 ||
	    reg_write(REG_GYRO_CONFIG0, GYRO_FS_500_ODR_200) != 0 ||
	    reg_write(REG_PWR_MGMT0, 0x0C) != 0)		/* gyro low noise */
		return -1;
	vTaskDelay(pdMS_TO_TICKS(100));				/* gyro start-up >= 45 ms */
	return 0;
}

static void imu_task(void *arg)
{
	(void)arg;
	int16_t gz;

	if (imu_configure() != 0)
		vTaskDelete(NULL);			/* imu_ok = 0: wheel heading */

	/* bias: mean of CALIB_SAMPLES readings while the robot stands still */
	int32_t sum = 0, n = 0;
	TickType_t tick = xTaskGetTickCount();
	for (int i = 0; i < CALIB_SAMPLES; i++) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(IMU_PERIOD_MS));
		if (read_gyro_z(&gz) == 0) {
			sum += gz;
			n++;
		}
	}
	if (n < CALIB_SAMPLES / 2)
		vTaskDelete(NULL);
	imu_gyro_bias = (float)sum / (float)n;
	imu_ok = 1;

	const float scale = GYRO_Z_SIGN * DEG2RAD / GYRO_LSB_PER_DPS;
	TickType_t last = xTaskGetTickCount();
	for (;;) {
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(IMU_PERIOD_MS));
		if (read_gyro_z(&gz) != 0)
			continue;
		TickType_t now = xTaskGetTickCount();
		float dt = (now - last) / (float)configTICK_RATE_HZ;
		last = now;
		float rate = ((float)gz - imu_gyro_bias) * scale;
		imu_yaw_rate = rate;

		if (xSemaphoreTake(posture_mutex, portMAX_DELAY) == pdTRUE) {
			thetac += rate * dt;
			xSemaphoreGive(posture_mutex);
		}
	}
}
