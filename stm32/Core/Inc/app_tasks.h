/**
 * @file    : app_tasks.h
 * @brief   : Declare application task config function
 *
 * @Author  : Loiturong
 * @License : GNU GENERAL PUBLIC LICENSE
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

void encoder_task_start(unsigned portBASE_TYPE prior);
void imu_task_start(unsigned portBASE_TYPE prior);
void pid_loop_task_start(unsigned portBASE_TYPE prior);
/* encoder counts since the last call, per wheel (from the 1 ms PID task) */
void pid_take_counts(int32_t counts[2]);
void tracking_task_start(unsigned portBASE_TYPE prior);
void interpolation_task_start(unsigned portBASE_TYPE prior);
void circle_demo_task_start(unsigned portBASE_TYPE prior);

#include "usart.h"
#include "hardware_protocol.h"

/* one received package, UART ISR -> protocol task */
typedef struct {
	proto_result_t result;
	proto_msg_t msg;
} protocol_rx_t;

void protocol_task_start(UART_HandleTypeDef* huart, unsigned portBASE_TYPE prior);
void protocol_receive_init(UART_HandleTypeDef* huart);

#endif /* APP_TASKS_H */
