#ifndef MESH_STORE_H
#define MESH_STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "mesh_config.h"

/* Store-and-forward buffer. One entry = one message (originated by us,
 * or handed to us to relay) that still needs to reach dst_id. An entry
 * is removed when the specific next hop we most recently sent it to
 * acks it, or when it expires (too old / too many attempts). While an
 * entry has no known route to dst_id, it just sits here - it isn't
 * dropped for lack of a route the way the earlier design did.
 *
 * This module owns storage and timing decisions only; it never touches
 * the radio or any queue directly. mesh_tasks.c's store_task drives it:
 * calls mesh_store_next_ready() to pull entries that should be (re)sent
 * right now and puts them on the tx queue itself. */

typedef struct {
    uint8_t  src_id;
    uint8_t  dst_id;
    uint16_t msg_id;
    uint8_t  ttl;
    uint8_t  payload_len;
    uint8_t  payload[MESH_PAYLOAD_MAX]; /* already-encrypted; store never touches content */
} mesh_store_msg_t;

void mesh_store_init(void);

/* Adds a message to the store, tracked under (src_id, msg_id). If that
 * pair is already present (e.g. a duplicate relay request that slipped
 * through), this is a no-op - the existing entry keeps its attempt
 * history rather than being reset. Always succeeds: if the store is
 * full, the oldest entry is evicted and logged as dropped-for-space. */
void mesh_store_add(const mesh_store_msg_t *msg);

/* Call when an ack arrives. Removes the matching entry only if
 * (src_id, msg_id) is present AND ack_from equals the next hop that
 * entry was MOST RECENTLY sent to - guards against a stray or
 * out-of-date ack clearing an entry that's since moved to a different
 * next hop after a route change. */
void mesh_store_on_ack(uint8_t src_id, uint16_t msg_id, uint8_t ack_from);

/* Finds one entry that's due for a (re)send attempt - enough time has
 * passed since its last attempt (or it's never been attempted) AND a
 * route to its dst_id currently exists - fills *out with a complete,
 * ready-to-transmit packet (next_hop taken from the current route,
 * prev_hop set to us), and records the attempt internally. Returns
 * false if nothing is ready right now. Call in a loop to drain
 * everything ready in one scan (bounded by the caller). */
bool mesh_store_next_ready(mesh_data_t *out);

/* Drops entries older than MESH_STORE_MAX_AGE_MS or with
 * MESH_STORE_MAX_ATTEMPTS or more attempts already made, logging each
 * as undeliverable. Call periodically (store_task does this once per
 * scan, before pulling ready entries). */
void mesh_store_expire(void);

#endif /* MESH_STORE_H */
