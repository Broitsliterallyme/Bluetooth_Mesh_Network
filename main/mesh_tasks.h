#ifndef MESH_TASKS_H
#define MESH_TASKS_H

#include <stdint.h>
#include "mesh_config.h"

/* Called from the GAP scan callback (ble_transport.c) whenever a
 * discovery beacon / data packet is received off the air. Must stay
 * fast and non-blocking - it only pushes onto a queue. */
void mesh_tasks_on_discovery_rx(const mesh_discovery_t *pkt, int8_t rssi);
void mesh_tasks_on_data_rx(const mesh_data_t *pkt);
void mesh_tasks_on_ack_rx(const mesh_ack_t *pkt);

/* Starts the four mesh tasks (radio/adv, discovery, forwarding,
 * housekeeping). Call once from app_main(), after ble_transport_init()
 * and mesh_state_init(). */
void mesh_tasks_start(void);

/* Injects a locally-generated application payload into the outgoing
 * pipeline - this is what your sensor-reading code calls. Drops (with
 * a log) if we don't have a route to dst_id yet. */
void mesh_tasks_send_app_data(uint8_t dst_id, const uint8_t *payload, uint8_t len);

#endif /* MESH_TASKS_H */
