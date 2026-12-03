/**
 * @file    : circle_demo.c
 * @brief   : Stand-alone circle test for the tracking controller (no ESP32).
 * Built only with -DCIRCLE_DEMO=ON; the UART protocol task is then not started.
 *
 * Sequence after reset:
 *   1. START_DELAY_MS countdown, LED blinks. Keep the robot still: the IMU
 *      calibrates its gyro bias in this time.
 *   2. The pose is reset to (0, 0, 0): the robot's start pose is the origin,
 *      facing +x. The circle is to the left (counter-clockwise), centre (0, R).
 *   3. The reference moves along the circle, the speed ramps up and down over
 *      RAMP_S, for LAPS laps. LED on while driving.
 *   4. Stop (CMD_IDLE). LED off.
 *
 * Safety: if the tracking error exceeds ABORT_POS_M or ABORT_THETA_RAD the run
 * stops at once and the LED blinks fast (e.g. wrong wheel or gyro sign).
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include <math.h>
#include "main.h"
#include "app_tasks.h"
#include "hardware_protocol.h"
#include "robot_config.h"
#include "robot_state.h"

#define START_DELAY_MS		5000
#define CIRCLE_R		0.30f		/* m */
#define CIRCLE_V		0.15f		/* m/s, wheels ~7.7 and ~9.9 rad/s */
#define LAPS			2
#define RAMP_S			1.0f		/* s, speed ramp at start and end */
#define ABORT_POS_M		0.30f
#define ABORT_THETA_RAD		1.57f

extern volatile float xe, ye, thetae;	/* tracking.c */

/* for debugging (read with gdb): 0 wait, 1 run, 2 done, 3 aborted */
volatile uint8_t circle_state;
volatile float circle_s;		/* arc length done [m] */

static void circle_task(void *arg);

void circle_demo_task_start(unsigned portBASE_TYPE prior)
{
	if (xTaskCreate(circle_task, "circle", 192, NULL, prior, NULL) != pdPASS)
		Error_Handler();
}

static void set_reference(uint8_t cmd, float s, float v)
{
	float th = s / CIRCLE_R;

	if (xSemaphoreTake(ref_pos_mutex, portMAX_DELAY) == pdTRUE) {
		xr = CIRCLE_R * sinf(th);
		yr = CIRCLE_R * (1.0f - cosf(th));
		thetar = th;
		vr = v;
		omegar = v / CIRCLE_R;
		command = cmd;
		xSemaphoreGive(ref_pos_mutex);
	}
}

static void led(int on)
{
	/* LED on PC13 is active low */
	HAL_GPIO_WritePin(LED_STM_GPIO_Port, LED_STM_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void circle_task(void *arg)
{
	(void)arg;
	const float s_end = LAPS * 6.2831853f * CIRCLE_R;
	TickType_t tick;

	circle_state = 0;
	set_reference(CMD_IDLE, 0.0f, 0.0f);
	for (int i = 0; i < START_DELAY_MS / 250; i++) {
		HAL_GPIO_TogglePin(LED_STM_GPIO_Port, LED_STM_Pin);
		vTaskDelay(pdMS_TO_TICKS(250));
	}

	/* start pose = origin */
	if (xSemaphoreTake(posture_mutex, portMAX_DELAY) == pdTRUE) {
		xc = yc = thetac = 0.0f;
		xSemaphoreGive(posture_mutex);
	}
	led(1);
	circle_state = 1;

	float s = 0.0f, t = 0.0f;
	tick = xTaskGetTickCount();
	while (s < s_end) {
		/* trapezoid speed: ramp up over RAMP_S, ramp down over the last
		 * CIRCLE_V * RAMP_S / 2 metres */
		float v = CIRCLE_V * fminf(t / RAMP_S, 1.0f);
		float left = s_end - s;
		float v_end = sqrtf(2.0f * (CIRCLE_V / RAMP_S) * left);
		v = fminf(v, v_end);
		if (v < 0.01f && t > RAMP_S)
			break;

		set_reference(GO_TO_POINT_FAST, s, v);
		s += v * CONTROL_PERIOD_S;
		t += CONTROL_PERIOD_S;
		circle_s = s;

		if (fabsf(xe) > ABORT_POS_M || fabsf(ye) > ABORT_POS_M ||
		    fabsf(thetae) > ABORT_THETA_RAD) {
			circle_state = 3;
			break;
		}
		vTaskDelayUntil(&tick, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
	}

	set_reference(CMD_IDLE, s, 0.0f);
	if (circle_state != 3)
		circle_state = 2;

	for (;;) {
		if (circle_state == 3) {
			HAL_GPIO_TogglePin(LED_STM_GPIO_Port, LED_STM_Pin);
			vTaskDelay(pdMS_TO_TICKS(100));
		} else {
			led(0);
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
	}
}
