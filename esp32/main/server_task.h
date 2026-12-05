/**
 * @file    : server_task.h
 * @brief   : Exchange robot state and target with the server over the mesh.
 */

#ifndef SERVER_TASK_H
#define SERVER_TASK_H

/* Call after stm32_link_start() and mesh_net_start() */
void server_task_start(unsigned priority);

#endif /* SERVER_TASK_H */
