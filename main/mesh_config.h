#ifndef MESH_CONFIG_H
#define MESH_CONFIG_H

#include <stdint.h>

/* ---- Mesh protocol tunables (mirror the design in the project proposal) --- */
#define MESH_MAX_ROUTES         16     /* sparse routing table capacity        */
#define MESH_PAYLOAD_MAX         12    /* bytes, keeps the adv packet <31B     */
#define MESH_TTL_DEFAULT          6    /* max hops for a data packet           */
#define MESH_ADV_INTERVAL_MS    500    /* periodic self-beacon interval        */
#define MESH_ADV_BURST_MS        60    /* how long each single adv burst lasts */
#define MESH_ROUTE_TIMEOUT_MS   4000   /* route considered stale after this    */
#define MESH_HOUSEKEEPING_MS    1000   /* housekeeping task period             */
#define MESH_RSSI_TRADEOFF_DB      6   /* dB gain needed to accept +1 hop      */
#define MESH_TX_QUEUE_LEN          8
#define MESH_RX_QUEUE_LEN         16

/* ---- Hop-by-hop ACK tunables ------------------------------------------ */
#define MESH_ACK_TX_QUEUE_LEN      4   /* outgoing acks jump this queue, not s_tx_req_q */
#define MESH_ACK_RX_QUEUE_LEN      4

/* ---- Store-and-forward tunables ---------------------------------------
 * Every message we originate or relay lives in the store (mesh_store.c)
 * until it's acked by the specific next hop we last sent it to, or it
 * expires. A dedicated task retries store entries on a fixed interval
 * whenever a route to the destination exists - so a message with no
 * current route just waits, rather than being dropped, and starts
 * moving again the moment discovery finds a path. */
#define MESH_STORE_SIZE            12  /* max messages buffered at once, across origin+relay */
#define MESH_STORE_SCAN_MS        300  /* how often store_task looks for ready entries */
#define MESH_STORE_RETRY_MS       500  /* min gap between (re)send attempts for one entry */
#define MESH_STORE_MAX_ATTEMPTS    10  /* give up after this many attempts even if not expired */
#define MESH_STORE_MAX_AGE_MS    30000 /* give up after this long even if attempts remain */
#define MESH_STORE_MAX_BURST        4  /* cap sends per scan so one round can't flood s_tx_req_q */

/* Message dedup cache: lets a node re-ack a data packet it already
 * handled (because the sender's previous ack got lost and it's
 * retrying) without re-delivering it to the app or re-storing/re-forwarding it. */
#define MESH_MSG_DEDUP_SIZE       16
#define MESH_MSG_DEDUP_TIMEOUT_MS 8000

/* ---- Payload encryption ------------------------------------------------
 * AES-128-CTR over the payload only. Routing fields (src_id, dst_id,
 * next_hop, prev_hop) stay in cleartext - relays need them to route and
 * CTR-encrypting them would break that. This keeps outside listeners
 * (anyone scanning without MESH_NET_KEY) from reading payloads and keeps
 * forwarding code payload-blind by construction. It does NOT hide
 * content from another node running this same firmware/key, since every
 * board is flashed identically - that would need per-pair keys or
 * public-key crypto, not just a shared network key.
 *
 * REPLACE THIS KEY before this goes anywhere near production or other
 * people's hardware - it's a placeholder, same spirit as MESH_COMPANY_ID
 * above. Ideally provision it per-deployment via NVS rather than baking
 * it into the flashed binary at all. */
#define MESH_NET_KEY_LEN 16
#define MESH_NET_KEY { 0x4d, 0x65, 0x73, 0x68, 0x44, 0x65, 0x6d, 0x6f, \
                        0x4b, 0x65, 0x79, 0x21, 0x21, 0x21, 0x21, 0x21 }

/* Manufacturer-specific "company ID" used to tag our custom adv payload.
 * 0xFFFF is reserved by the Bluetooth SIG for testing/prototyping ONLY -
 * swap in a real assigned company ID (or Espressif's 0x02E5, if this stays
 * an Espressif-only prototype) before this ever leaves the lab. */
#define MESH_COMPANY_ID          0xFFFF

typedef enum {
    MESH_PKT_DISCOVERY = 0,
    MESH_PKT_DATA      = 1,
    MESH_PKT_ACK       = 2
} mesh_pkt_type_t;

typedef enum {
    MESH_METRIC_HOP_COUNT     = 0,
    MESH_METRIC_RSSI_WEIGHTED = 1
} mesh_route_metric_t;

/* Decoded discovery beacon, after parsing off the air.
 * Wire layout (manufacturer data, 9 bytes):
 *   [0:1] company_id (LE)  [2] pkt_type=0  [3] src_id  [4] relay_id
 *   [5:6] seq (LE)         [7] hop_count   [8] path_rssi (int8) */
typedef struct {
    uint8_t  src_id;
    uint8_t  relay_id;
    uint16_t seq;
    uint8_t  hop_count;
    int8_t   path_rssi;   /* worst link RSSI seen so far along the path, dBm */
} mesh_discovery_t;

/* Decoded data packet, after parsing off the air.
 * Wire layout (manufacturer data, 11 + payload_len bytes, max 23B - well
 * under the 26B budget the 31B legacy adv payload leaves after the flags
 * AD structure and the mfg-data AD header):
 *   [0:1] company_id (LE)  [2] pkt_type=1  [3] src_id  [4] dst_id
 *   [5] next_hop  [6] prev_hop  [7:8] msg_id (LE)  [9] ttl
 *   [10] payload_len  [11..] payload (AES-128-CTR ciphertext)
 *
 * next_hop matters because the medium is a broadcast, not a point-to-point
 * link: every node in range overhears every packet, so next_hop tells
 * everyone except the intended relay to just ignore it instead of also
 * trying to forward it.
 *
 * prev_hop identifies who actually transmitted THIS specific hop (the
 * original sender on hop 1, whichever relay forwarded it on later hops)
 * so the receiver knows who to send the ack back to. */
typedef struct {
    uint8_t  src_id;
    uint8_t  dst_id;
    uint8_t  next_hop;
    uint8_t  prev_hop;
    uint16_t msg_id;
    uint8_t  ttl;
    uint8_t  payload_len;
    uint8_t  payload[MESH_PAYLOAD_MAX];
} mesh_data_t;

/* Decoded ack packet, after parsing off the air.
 * Wire layout (manufacturer data, 8 bytes):
 *   [0:1] company_id (LE)  [2] pkt_type=2  [3] ack_from  [4] ack_to
 *   [5] src_id (of the ORIGINAL message being acked)  [6:7] msg_id (LE)
 *
 * src_id matters because msg_id alone is only unique per originating
 * node (it's a local counter, mesh_tasks.c's s_next_msg_id) - two
 * different nodes can be using the same msg_id value at the same time
 * for unrelated messages. (src_id, msg_id) together is what's actually
 * unique mesh-wide, and it's what mesh_store.c keys its entries on, so
 * the ack needs to carry both to match the right one.
 *
 * Acks are per-hop, not end-to-end: ack_from is whoever just received a
 * data packet addressed to them as next_hop, ack_to is the prev_hop that
 * sent it. Acks are never themselves acked (that would recurse forever);
 * a lost ack just means the store retries the send later, and the
 * dedup cache keeps that retransmit from being re-delivered or
 * re-forwarded twice (it still gets re-acked though). */
typedef struct {
    uint8_t  ack_from;
    uint8_t  ack_to;
    uint8_t  src_id;
    uint16_t msg_id;
} mesh_ack_t;

#endif /* MESH_CONFIG_H */
