/**
 * @file    : mesh_net.h
 * @brief   : ESP-WIFI-MESH bring up.
 */

#ifndef MESH_NET_H
#define MESH_NET_H

#include <stdbool.h>

/* Init Wi-Fi and join (or form) the mesh. Returns without waiting */
void mesh_net_start(void);

/* Has a parent: the router for the root, another node otherwise */
bool mesh_net_connected(void);

/* The root has an IP address, it can reach the server */
bool mesh_net_has_ip(void);

#endif /* MESH_NET_H */
