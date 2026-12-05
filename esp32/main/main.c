#include "sdkconfig.h"
#include "mesh_net.h"
#include "proto_test.h"
#include "server_task.h"
#include "stm32_link.h"

void app_main(void)
{
#if CONFIG_SWARM_PROTO_TEST
	/* protocol test firmware (test/proto_hw_test.py), no Wi-Fi */
	proto_test_start();
	return;
#endif
	stm32_link_start(5);
	mesh_net_start();
	server_task_start(4);
}
