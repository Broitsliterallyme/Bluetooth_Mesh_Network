#ifndef MESH_STATE_H
#define MESH_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "mesh_config.h"

typedef struct {
    bool     valid;
    uint8_t  dest_id;
    uint8_t  next_hop;
    uint8_t  hop_count;
    int8_t   min_rssi;
    uint16_t seq;             /* doubles as the flood-dedup sequence for this origin */
    int64_t  last_updated_us;
} mesh_route_t;

/* Reads this node's ID from its own BT MAC address (every board runs
 * identical firmware, so there's no manual per-node config) and prepares
 * the routing table. Call once, before mesh_tasks_start(). */
void      mesh_state_init(mesh_route_metric_t metric);
uint8_t   mesh_state_get_node_id(void);

/* True if `seq` is new information for `origin` and should be flooded
 * onward. Always updates the dedup record as a side effect. Thread-safe. */
bool      mesh_state_seq_is_fresh(uint8_t origin, uint16_t seq);

/* True if (src_id, msg_id) hasn't been handled (delivered or forwarded)
 * by this node recently. A data packet is re-acked every time it's
 * received (the sender may be retrying because a previous ack was
 * lost), but should only be delivered/forwarded once - this is what
 * gates that. Always updates the dedup record as a side effect, so it's
 * a "check and mark seen" call, meant to be called at most once per
 * received data packet. Thread-safe. */
bool      mesh_state_msg_is_fresh(uint8_t src_id, uint16_t msg_id);

/* Thread-safe route table accessors. */
bool      mesh_route_lookup(uint8_t dest, mesh_route_t *out);
void      mesh_route_offer(uint8_t dest, uint8_t next_hop, uint8_t hop_count,
                            int8_t min_rssi, uint16_t seq);
void      mesh_route_age_out(void);
void      mesh_route_print_table(void);

#endif /* MESH_STATE_H */
