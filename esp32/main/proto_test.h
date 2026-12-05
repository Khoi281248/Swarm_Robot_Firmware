/**
 * @file    : proto_test.h
 * @brief   : Hardware test of the STM32 <-> ESP32 protocol (report test plan),
 * built instead of the robot firmware with CONFIG_SWARM_PROTO_TEST.
 * Driven from the PC by test/proto_hw_test.py.
 */

#ifndef PROTO_TEST_H
#define PROTO_TEST_H

void proto_test_start(void);

#endif /* PROTO_TEST_H */
