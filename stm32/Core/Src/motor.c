/**
 * @file    : motor.c
 * @brief   : DRV8833 motor output (TIM3 PWM) and encoder counters (TIM2, TIM4),
 * mapped to the left / right wheel with robot_config.h.
 *
 * PWM is fast decay, as in the motor identification tests:
 * forward xIN1 = PWM, xIN2 = 0; reverse xIN1 = 0, xIN2 = PWM.
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#include "motor.h"
#include "robot_config.h"
#include "tim.h"

typedef struct {
	uint32_t in1, in2;		/* TIM3 channels */
	TIM_HandleTypeDef *enc;		/* encoder timer */
	int sign;			/* robot forward = sign * electrical forward */
	uint16_t last;			/* last encoder counter value */
} motor_hw_t;

#if MOTOR_LEFT_IS_A
#define HW_A 0
#define HW_B 1
#else
#define HW_A 1
#define HW_B 0
#endif

static motor_hw_t s_hw[2] = {
	[HW_A] = { TIM_CHANNEL_1, TIM_CHANNEL_2, &htim2, MOTOR_A_DIR, 0 },
	[HW_B] = { TIM_CHANNEL_4, TIM_CHANNEL_3, &htim4, MOTOR_B_DIR, 0 },
};

int motor_init(void)
{
	if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
	    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
		return -1;
	for (int i = 0; i < 2; i++) {
		__HAL_TIM_SET_COMPARE(&htim3, s_hw[i].in1, 0);
		__HAL_TIM_SET_COMPARE(&htim3, s_hw[i].in2, 0);
		if (HAL_TIM_PWM_Start(&htim3, s_hw[i].in1) != HAL_OK ||
		    HAL_TIM_PWM_Start(&htim3, s_hw[i].in2) != HAL_OK)
			return -1;
		s_hw[i].last = (uint16_t)__HAL_TIM_GET_COUNTER(s_hw[i].enc);
	}
	return 0;
}

void motor_set_duty(int wheel, float duty)
{
	const motor_hw_t *m = &s_hw[wheel];
	float d = duty * (float)m->sign;
	uint32_t top = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1;

	if (d > 1.0f)
		d = 1.0f;
	else if (d < -1.0f)
		d = -1.0f;

	if (d >= 0.0f) {
		__HAL_TIM_SET_COMPARE(&htim3, m->in2, 0);
		__HAL_TIM_SET_COMPARE(&htim3, m->in1, (uint32_t)(d * top));
	} else {
		__HAL_TIM_SET_COMPARE(&htim3, m->in1, 0);
		__HAL_TIM_SET_COMPARE(&htim3, m->in2, (uint32_t)(-d * top));
	}
}

void motor_stop_all(void)
{
	for (int i = 0; i < 2; i++)
		motor_set_duty(i, 0.0f);
}

int32_t motor_encoder_delta(int wheel)
{
	motor_hw_t *m = &s_hw[wheel];
	uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(m->enc);
	int16_t d = (int16_t)(now - m->last);	/* handles 16 bit wrap around */

	m->last = now;
	return (int32_t)d * m->sign;
}
