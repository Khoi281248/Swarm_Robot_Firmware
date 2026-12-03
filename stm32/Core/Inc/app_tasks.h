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
void tracking_task_start(unsigned portBASE_TYPE prior);
void circle_demo_task_start(unsigned portBASE_TYPE prior);

#include "usart.h"
void protocol_task_start(UART_HandleTypeDef* huart, unsigned portBASE_TYPE prior);

#endif /* APP_TASKS_H */
