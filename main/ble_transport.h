#ifndef BLE_TRANSPORT_H
#define BLE_TRANSPORT_H

#include "mesh_config.h"

/* Brings up the BT controller + Bluedroid host, registers the GAP
 * callback, configures scan parameters, and starts continuous passive
 * scanning. Call once from app_main(), before mesh_tasks_start(). */
void ble_transport_init(void);

/* Blocking. Builds one discovery adv payload, transmits a single
 * advertising burst (config -> start -> hold -> stop), then returns.
 * Only ever call this from the radio ("ble") task - a single physical
 * radio can't run two adv/scan config sequences at once. */
void ble_transport_send_discovery(const mesh_discovery_t *pkt);

/* Same idea, for a data/forwarding packet. */
void ble_transport_send_data(const mesh_data_t *pkt);

/* Same idea, for an ack. Kept separate/tiny since acks need to go out
 * promptly and are never themselves retried by the transport layer. */
void ble_transport_send_ack(const mesh_ack_t *pkt);

#endif /* BLE_TRANSPORT_H */
