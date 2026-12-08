/**
 * @file    : main.c
 * @brief   : Open-loop step response test. Drive both motors forward at a fixed
 * duty and log both encoders, for motor model identification and PID tuning.
 * Bare metal, no RTOS. TIM1 gives the exact sampling period.
 *
 * BASE_DUTY = 0 : step from rest, 0 -> DUTY_PERCENT at t = 0.
 * BASE_DUTY > 0 : step while running. The motors are kicked at KICK_DUTY to
 * break static friction, settle at BASE_DUTY, then logging starts and the
 * duty steps BASE_DUTY -> DUTY_PERCENT at t = PRE_MS.
 *
 * CLOSED_LOOP = 1 or 2 : closed-loop speed test with the digital PID of the
 * report (tune_pid.py), 1 = fixed design-point gains, 2 = gains scheduled on
 * max(setpoint, measured speed) (sim_schedule.py).  The motors are kicked,
 * held at 9 rad/s, then the setpoint follows PROFILE while logging.
 * CLOSED_LOOP = 3 : gains of the report (pid_controller.tex), GA12-N20
 * 100 rpm with the measured 3900 counts/rev: Kp = 0.4803, Ki = 25.16, Kd = 0,
 * at T = 1 ms. Setpoints 3 -> 5 -> 7 -> 9 -> 3 rad/s, below the rated
 * 10.47 rad/s. The speed is measured over a sliding WIN_MS window, updated
 * every 1 ms. The log is still every 10 ms.
 * (Modes 1 and 2 are the older 1400 counts/rev tests, kept as they were.)
 *
 * !!! Motors start by themselves START_DELAY_MS after every reset.
 * !!! Keep the wheels off the ground.
 */

#include "main.h"
#include "tim.h"

#ifndef DUTY_PERCENT
#define DUTY_PERCENT    100
#endif
#ifndef BASE_DUTY
#define BASE_DUTY       0
#endif
#define START_DELAY_MS  3000
#define KICK_DUTY       80      /* above the 57-59 % breakaway duty */
#define KICK_MS         300
#define SETTLE_MS       2000    /* > 5 tau at low duty */
#define PRE_MS          ((BASE_DUTY) > 0 ? 500 : 0)   /* logged before the step */
#ifndef CLOSED_LOOP
#define CLOSED_LOOP     0
#endif
#if CLOSED_LOOP == 3
#define PID_MS          1       /* = PID period T of the report */
#define SAMPLE_MS       10      /* log period */
#define WIN_MS          5       /* speed window: 10 ms is marginal at 100 % */
#elif CLOSED_LOOP
#define PID_MS          10
#define SAMPLE_MS       10      /* = PID period T */
#define WIN_MS          10
#else
#define SAMPLE_MS       5
#endif
#define TEST_MS         5000
#define LOG_SAMPLES     (TEST_MS / SAMPLE_MS + 1)   /* t = 0 ... TEST_MS */

/* columns: time [ms] | encoder 1 (TIM2) [counts] | encoder 2 (TIM4) [counts] */
float g_log[LOG_SAMPLES][3];

#if CLOSED_LOOP
/* duty applied to motor 1 and 2 during each logged period, 0..1 */
float g_duty[LOG_SAMPLES][2];

#if CLOSED_LOOP == 3
#define COUNTS_PER_REV  3900.0f                 /* measured, 19498 counts / 5 turns */
#define HOLD_RAD_S      3.0f                    /* setpoint before logging */
#else
#define COUNTS_PER_REV  1400.0f                 /* old assumption, 7 PPR x4, 1:50 */
#define HOLD_RAD_S      9.0f
#endif
#define TO_RAD_S        (6.2831853f / COUNTS_PER_REV / (WIN_MS / 1000.0f))
#define LOG_DIV         (SAMPLE_MS / PID_MS)    /* PID steps per log row */

/* setpoint [rad/s] from t [ms] while logging */
static float profile(uint32_t t_ms)
{
#if CLOSED_LOOP == 3
	if (t_ms < 500)  return 3.0f;
	if (t_ms < 1500) return 5.0f;
	if (t_ms < 2500) return 7.0f;
	if (t_ms < 3500) return 9.0f;
	return 3.0f;
#else
	if (t_ms < 500)  return 9.0f;
	if (t_ms < 1500) return 13.0f;
	if (t_ms < 2500) return 20.0f;
	if (t_ms < 3500) return 28.0f;
	return 9.0f;
#endif
}

/* u(k) = u(k-1) + b0 e(k) + b1 e(k-1) + b2 e(k-2), duty per rad/s.
 * Pole placement, double pole at tc = 50 ms (tune_pid.py, sim_schedule.py). */
typedef struct { float bound, b0, b1, b2; } gains_t;
#if CLOSED_LOOP == 3
/* report: b0 = Kp + T Ki / 2 + Kd / T, b1 = -Kp + T Ki / 2 - 2 Kd / T,
 * b2 = Kd / T, with Kp = 0.4803, Ki = 25.16, Kd = 0, T = 1 ms
 * (= 0.1724, 9.032 at 1400 counts/rev, times 3900 / 1400) */
static const gains_t GAINS[] = {
	{ 1e9f, 0.492837f, -0.467677f, 0.0f },
};
#else
static const gains_t GAINS[] = {
	{ 14.0f, 0.21867f, -0.21325f, 0.01415f },   /* plant 50->65 %, design point */
	{ 22.0f, 0.03764f, -0.03510f, 0.00193f },   /* plant 65->80 % */
	{ 1e9f,  0.00537f, -0.00352f, 0.00007f },   /* plant 85->100 % */
};
#endif

typedef struct { float u, u_applied, e1, e2; } pid_t_;
static pid_t_ s_pid[2];
static volatile uint32_t s_logging;
static uint32_t s_tick;
static uint32_t s_sub;                       /* PID steps since the last log row */
static int16_t  s_win[2][WIN_MS / PID_MS];   /* counts of the last steps */
static int32_t  s_win_sum[2];
static uint32_t s_win_i;
static float    s_duty_sum[2];               /* duty summed over a log period */

static const gains_t *gains_for(float sp, float w)
{
#if CLOSED_LOOP == 2
	float v = (sp > w) ? sp : w;
	const gains_t *g = GAINS;
	while (v >= g->bound)
		g++;
	return g;
#else
	(void)sp; (void)w;
	return &GAINS[0];
#endif
}

static float pid_step(pid_t_ *p, float sp, float w)
{
	const gains_t *g = gains_for(sp, w);
	float e = sp - w;
	float u = p->u + g->b0 * e + g->b1 * p->e1 + g->b2 * p->e2;

	u = (u > 1.0f) ? 1.0f : (u < 0.0f) ? 0.0f : u;   /* clamp = anti-windup */
	p->e2 = p->e1;
	p->e1 = e;
	p->u = u;
	return u;
}
#endif

volatile uint32_t g_log_count;      /* rows written */
volatile uint32_t g_fault_samples;  /* samples where DRV8833 nFAULT was low */
volatile uint32_t g_elapsed_ms;     /* test length measured with the HAL tick */

TIM_HandleTypeDef htim1;            /* sampling timer */

static uint16_t s_last1, s_last2;
static int32_t  s_pos1, s_pos2;

static void SystemClock_Config(void);
static void motors_set_duty(float d1, float d2) __attribute__((unused));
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

#if CLOSED_LOOP
	/* kick, then the PID holds HOLD_RAD_S before logging starts */
	motors_set(KICK_DUTY);
	HAL_Delay(KICK_MS);
	s_pid[0].u = s_pid[1].u = KICK_DUTY / 100.0f;
	s_pid[0].u_applied = s_pid[1].u_applied = KICK_DUTY / 100.0f;
	s_last1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	s_last2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	HAL_TIM_Base_Start_IT(&htim1);
	HAL_Delay(SETTLE_MS);
	__disable_irq();
	s_pos1 = s_pos2 = 0;
	s_tick = 0;
	s_sub = 0;
	s_duty_sum[0] = s_duty_sum[1] = 0.0f;
	g_log_count = 1;
	s_logging = 1;
	__enable_irq();
	uint32_t start = HAL_GetTick();
#else
	if (BASE_DUTY > 0) {
		motors_set(KICK_DUTY);
		HAL_Delay(KICK_MS);
		motors_set(BASE_DUTY);
		HAL_Delay(SETTLE_MS);
	}

	/* row 0 is the state at the instant the step is applied */
	s_last1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	s_last2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	g_log_count = 1;

	uint32_t start = HAL_GetTick();
	if (PRE_MS == 0)
		motors_set(DUTY_PERCENT);
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	HAL_TIM_Base_Start_IT(&htim1);
#endif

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
	int16_t d1 = (int16_t)(c1 - s_last1);
	int16_t d2 = (int16_t)(c2 - s_last2);
	s_pos1 += d1;
	s_pos2 += d2;
	s_last1 = c1;
	s_last2 = c2;

#if CLOSED_LOOP
	/* z^-1: apply the output computed in the previous period, then compute */
	motors_set_duty(s_pid[0].u, s_pid[1].u);
	s_duty_sum[0] += s_pid[0].u_applied;        /* duty during the past period */
	s_duty_sum[1] += s_pid[1].u_applied;

	/* speed over the last WIN_MS */
	uint32_t w = s_win_i;
	s_win_sum[0] += d1 - s_win[0][w];
	s_win_sum[1] += d2 - s_win[1][w];
	s_win[0][w] = d1;
	s_win[1][w] = d2;
	s_win_i = (w + 1) % (WIN_MS / PID_MS);

	float sp = s_logging ? profile(s_tick * PID_MS) : HOLD_RAD_S;
	s_pid[0].u_applied = s_pid[0].u;
	s_pid[1].u_applied = s_pid[1].u;
	pid_step(&s_pid[0], sp, s_win_sum[0] * TO_RAD_S);
	pid_step(&s_pid[1], sp, s_win_sum[1] * TO_RAD_S);
	if (!s_logging) {
		s_duty_sum[0] = s_duty_sum[1] = 0.0f;
		return;
	}
	s_tick++;
	if (++s_sub < LOG_DIV)
		return;
	s_sub = 0;
	g_duty[n - 1][0] = s_duty_sum[0] / LOG_DIV;  /* mean duty over the row */
	g_duty[n - 1][1] = s_duty_sum[1] / LOG_DIV;
	s_duty_sum[0] = s_duty_sum[1] = 0.0f;
	g_log[n][0] = (float)(s_tick * PID_MS);
#endif

#if !CLOSED_LOOP
	g_log[n][0] = (float)(n * SAMPLE_MS);
#endif
	g_log[n][1] = (float)s_pos1;
	g_log[n][2] = (float)s_pos2;

	if (HAL_GPIO_ReadPin(MOTOR_nFAULT_GPIO_Port, MOTOR_nFAULT_Pin) == GPIO_PIN_RESET)
		g_fault_samples++;

	g_log_count = ++n;
	if (PRE_MS > 0 && n == PRE_MS / SAMPLE_MS + 1)
		motors_set(DUTY_PERCENT);   /* row n - 1 is the last one before the step */
	if (n >= LOG_SAMPLES) {
		/* stop here so the motors stop even if main is stuck */
		motors_set(0);
		HAL_TIM_Base_Stop_IT(&htim1);
	}
}

static void motors_set_duty(float d1, float d2)
{
	uint32_t top = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1;

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)(d1 * top));
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)(d2 * top));
}

static void sample_timer_init(void)
{
	__HAL_RCC_TIM1_CLK_ENABLE();

	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 72 - 1;                  /* 72 MHz -> 1 MHz */
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
#if CLOSED_LOOP
	htim1.Init.Period = PID_MS * 1000 - 1;
#else
	htim1.Init.Period = SAMPLE_MS * 1000 - 1;
#endif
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
