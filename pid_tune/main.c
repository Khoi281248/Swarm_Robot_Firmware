/**
 * @file    : main.c
 * @brief   : Open-loop step response test. Drive both motors forward at a fixed
 * duty and log both encoders, for motor model identification and PID tuning.
 * Bare metal, no RTOS. TIM1 gives the exact sampling period.
 *
 * !!! Motors start by themselves START_DELAY_MS after every reset.
 * !!! Keep the wheels off the ground.
 */

#include "main.h"
#include "tim.h"

#ifndef DUTY_PERCENT
#define DUTY_PERCENT    100
#endif
#define START_DELAY_MS  3000
#define SAMPLE_MS       5
#define TEST_MS         5000
#define LOG_SAMPLES     (TEST_MS / SAMPLE_MS + 1)   /* t = 0 ... TEST_MS */

/* columns: time [ms] | encoder 1 (TIM2) [counts] | encoder 2 (TIM4) [counts] */
float g_log[LOG_SAMPLES][3];

volatile uint32_t g_log_count;      /* rows written */
volatile uint32_t g_fault_samples;  /* samples where DRV8833 nFAULT was low */
volatile uint32_t g_elapsed_ms;     /* test length measured with the HAL tick */

TIM_HandleTypeDef htim1;            /* sampling timer */

static uint16_t s_last1, s_last2;
static int32_t  s_pos1, s_pos2;

static void SystemClock_Config(void);
static void board_gpio_init(void);
static void sample_timer_init(void);

static void motors_set(uint32_t percent)
{
	/* Forward on both: AIN1 = CH1, BIN1 = CH4 (swapped on the PCB). */
	uint32_t pulse = (__HAL_TIM_GET_AUTORELOAD(&htim3) + 1) * percent / 100;

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse);
}

/* Empty hook: put a breakpoint here to dump g_log. */
__attribute__((noinline)) void log_ready(void)
{
	__NOP();
}

int main(void)
{
	HAL_Init();
	SystemClock_Config();
	board_gpio_init();

	MX_TIM2_Init();     /* encoder 1 */
	MX_TIM3_Init();     /* PWM 20 kHz */
	MX_TIM4_Init();     /* encoder 2 */
	sample_timer_init();

	if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
	    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK ||
	    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK ||
	    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK ||
	    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK ||
	    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
		Error_Handler();

	/* wait a bit, LED blinking */
	for (uint32_t i = 0; i < START_DELAY_MS / 250; i++) {
		HAL_GPIO_TogglePin(LED_STM_GPIO_Port, LED_STM_Pin);
		HAL_Delay(250);
	}
	HAL_GPIO_WritePin(LED_STM_GPIO_Port, LED_STM_Pin, GPIO_PIN_RESET);  /* on */

	/* row 0 is the state at the instant the step is applied */
	s_last1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	s_last2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	g_log_count = 1;

	uint32_t start = HAL_GetTick();
	motors_set(DUTY_PERCENT);
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	HAL_TIM_Base_Start_IT(&htim1);

	while (g_log_count < LOG_SAMPLES)
		__NOP();    /* no WFI, keeps SWD attach simple */

	g_elapsed_ms = HAL_GetTick() - start;
	HAL_GPIO_WritePin(LED_STM_GPIO_Port, LED_STM_Pin, GPIO_PIN_SET);    /* off */
	log_ready();

	while (1) {
	}
}

/* every SAMPLE_MS */
void TIM1_UP_IRQHandler(void)
{
	__HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

	uint32_t n = g_log_count;
	if (n >= LOG_SAMPLES)
		return;

	uint16_t c1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	uint16_t c2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	/* signed 16 bit difference handles counter wrap around */
	s_pos1 += (int16_t)(c1 - s_last1);
	s_pos2 += (int16_t)(c2 - s_last2);
	s_last1 = c1;
	s_last2 = c2;

	g_log[n][0] = (float)(n * SAMPLE_MS);
	g_log[n][1] = (float)s_pos1;
	g_log[n][2] = (float)s_pos2;

	if (HAL_GPIO_ReadPin(MOTOR_nFAULT_GPIO_Port, MOTOR_nFAULT_Pin) == GPIO_PIN_RESET)
		g_fault_samples++;

	g_log_count = ++n;
	if (n >= LOG_SAMPLES) {
		/* stop here so the motors stop even if main is stuck */
		motors_set(0);
		HAL_TIM_Base_Stop_IT(&htim1);
	}
}

static void sample_timer_init(void)
{
	__HAL_RCC_TIM1_CLK_ENABLE();

	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 72 - 1;                  /* 72 MHz -> 1 MHz */
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim1.Init.Period = SAMPLE_MS * 1000 - 1;
	htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim1.Init.RepetitionCounter = 0;
	htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
		Error_Handler();

	__HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);  /* set by init */
	HAL_NVIC_SetPriority(TIM1_UP_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
}

/* Only LED and nFAULT. TIM pins are configured by tim.c, no EXTI is used. */
static void board_gpio_init(void)
{
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();

	HAL_GPIO_WritePin(LED_STM_GPIO_Port, LED_STM_Pin, GPIO_PIN_SET);
	gpio.Pin = LED_STM_Pin;
	gpio.Mode = GPIO_MODE_OUTPUT_PP;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(LED_STM_GPIO_Port, &gpio);

	gpio.Pin = MOTOR_nFAULT_Pin;
	gpio.Mode = GPIO_MODE_INPUT;
	gpio.Pull = GPIO_NOPULL;                        /* R28 pulls up */
	HAL_GPIO_Init(MOTOR_nFAULT_GPIO_Port, &gpio);
}

/* same as stm32/: HSE 16 MHz / 2 * 9 = 72 MHz */
static void SystemClock_Config(void)
{
	RCC_OscInitTypeDef osc = {0};
	RCC_ClkInitTypeDef clk = {0};

	osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	osc.HSEState = RCC_HSE_ON;
	osc.HSEPredivValue = RCC_HSE_PREDIV_DIV2;
	osc.HSIState = RCC_HSI_ON;
	osc.PLL.PLLState = RCC_PLL_ON;
	osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	osc.PLL.PLLMUL = RCC_PLL_MUL9;
	if (HAL_RCC_OscConfig(&osc) != HAL_OK)
		Error_Handler();

	clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
	                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
	clk.APB1CLKDivider = RCC_HCLK_DIV2;
	clk.APB2CLKDivider = RCC_HCLK_DIV1;
	if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
		Error_Handler();
}

void SysTick_Handler(void)
{
	HAL_IncTick();
}

static void motors_kill(void)
{
	TIM3->CCR1 = TIM3->CCR2 = TIM3->CCR3 = TIM3->CCR4 = 0;
	TIM3->EGR = TIM_EGR_UG;     /* load the preloaded compare values now */
}

void HardFault_Handler(void)
{
	motors_kill();
	while (1) {
	}
}

void Error_Handler(void)
{
	__disable_irq();
	if (__HAL_RCC_TIM3_IS_CLK_ENABLED())
		motors_kill();
	while (1) {
	}
}
