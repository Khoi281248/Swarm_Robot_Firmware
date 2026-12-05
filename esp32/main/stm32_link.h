/**
 * @file    : stm32_link.h
 * @brief   : UART task: protocol master towards the STM32.
 */

#ifndef STM32_LINK_H
#define STM32_LINK_H

#include "robot_msg.h"

/* Init UART1 and create the link task */
void stm32_link_start(unsigned priority);

/* New target from the server. It expires after CONFIG_SWARM_TARGET_TIMEOUT_MS,
 * then the link commands the robot to idle */
void stm32_link_set_target(const robot_target_msg_t *target);

/* Latest posture reported by the STM32 */
void stm32_link_get_state(robot_state_msg_t *state);

#endif /* STM32_LINK_H */
