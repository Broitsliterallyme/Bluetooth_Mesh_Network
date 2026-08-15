#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "mesh_tasks.h"
#include "mesh_state.h"
#include "ble_transport.h"
#include "mesh_crypto.h"
#include "mesh_store.h"

static const char *TAG = "mesh_tasks";

/* A single physical radio means every outbound transmission - our own
 * periodic beacon, a flooded discovery rebroadcast, or a forwarded data
 * packet - must be serialized through one task. Other tasks just drop
 * a request on this queue; the radio task drains it. */
typedef struct {
    bool is_discovery;
    union {
        mesh_discovery_t discovery;
        mesh_data_t      data;
    } u;
} tx_request_t;

typedef struct {
    mesh_discovery_t pkt;
    int8_t           rssi; /* RSSI of THIS hop, measured fresh at scan time */
} disc_rx_item_t;

static QueueHandle_t s_disc_rx_q;
static QueueHandle_t s_data_rx_q;
static QueueHandle_t s_tx_req_q;
static QueueHandle_t s_ack_rx_q;   /* acks received off the air, consumed by ack_task */
static QueueHandle_t s_ack_tx_q;   /* acks we owe someone, jumps ahead of s_tx_req_q in ble_task */
static uint16_t      s_next_msg_id = 1;

void mesh_tasks_on_discovery_rx(const mesh_discovery_t *pkt, int8_t rssi)
{
    disc_rx_item_t item = { .pkt = *pkt, .rssi = rssi };
    xQueueSend(s_disc_rx_q, &item, 0); /* never block the GAP callback */
}

void mesh_tasks_on_data_rx(const mesh_data_t *pkt)
{
    xQueueSend(s_data_rx_q, pkt, 0);
}

void mesh_tasks_on_ack_rx(const mesh_ack_t *pkt)
{
    xQueueSend(s_ack_rx_q, pkt, 0); /* never block the GAP callback */
}

/* ----------------------------- ble_task -------------------------------
 * Owns the radio for transmission. Priority order each loop iteration:
 *   1. Any ack we owe someone (s_ack_tx_q) - small, latency-sensitive.
 *   2. Whatever's next in s_tx_req_q (discovery re-floods, our own
 *      beacon, and data packets that store_task decided are ready).
 *   3. If both are empty for a while, our own periodic discovery beacon.
 *
 * This task is deliberately dumb and non-blocking now: it just
 * transmits whatever it's handed, once, and moves on. Reliability for
 * data packets - waiting for an ack, retrying, eventually giving up -
 * is entirely store_task's job (see mesh_store.c). Splitting it this
 * way means one slow/unreachable neighbour can no longer stall this
 * node's radio for hundreds of ms at a time the way an inline
 * blocking retry loop would.
 *
 * Discovery beacons are deliberately NOT ack'd - they're meant to be
 * overheard by everyone in range, not delivered to one recipient, and
 * their own periodic re-transmission already covers loss.
 * ---------------------------------------------------------------------*/
static void ble_task(void *arg)
{
    (void)arg;
    TickType_t last_tx_time = xTaskGetTickCount();

    while (1) {
        mesh_ack_t owed_ack;
        if (xQueueReceive(s_ack_tx_q, &owed_ack, 0) == pdTRUE) {
            ble_transport_send_ack(&owed_ack);
            last_tx_time = xTaskGetTickCount();
            continue;
        }

        tx_request_t req;
        if (xQueueReceive(s_tx_req_q, &req, pdMS_TO_TICKS(20)) == pdTRUE) {
            last_tx_time = xTaskGetTickCount();
            if (req.is_discovery) {
                ble_transport_send_discovery(&req.u.discovery);
            } else {
                ble_transport_send_data(&req.u.data);
            }
            continue;
        }

        /* both queues empty for a while -> emit our own beacon */
        if ((xTaskGetTickCount() - last_tx_time) >= pdMS_TO_TICKS(MESH_ADV_INTERVAL_MS)) {
            last_tx_time = xTaskGetTickCount();
            static uint16_t my_seq = 0;
            uint8_t my_id = mesh_state_get_node_id();
            mesh_discovery_t beacon = {
                .src_id    = my_id,
                .relay_id  = my_id,
                .seq       = ++my_seq,
                .hop_count = 0,
                .path_rssi = 0, /* neutral sentinel; discovery_task special-cases hop_count==0 */
            };
            ble_transport_send_discovery(&beacon);
        }
    }
}

/* -------------------------- discovery_task -----------------------------
 * Consumes received beacons, updates the routing table, and re-floods
 * anything new by handing it back to ble_task via s_tx_req_q.
 * ---------------------------------------------------------------------*/
static void discovery_task(void *arg)
{
    (void)arg;
    disc_rx_item_t item;
    while (1) {
        if (xQueueReceive(s_disc_rx_q, &item, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue; /* timeout - loop back around, nothing to do */
        }

        const mesh_discovery_t *pkt = &item.pkt;
        uint8_t my_id = mesh_state_get_node_id();
        if (pkt->src_id == my_id) {
            continue; /* our own beacon, bounced back by a neighbour */
        }

        /* Combine the worst link seen so far (pkt->path_rssi) with the
         * RSSI we personally just measured for this hop. */
        int8_t combined_rssi = (pkt->hop_count == 0)
                                    ? item.rssi
                                    : ((pkt->path_rssi < item.rssi) ? pkt->path_rssi : item.rssi);
        uint8_t cand_hop = pkt->hop_count + 1;

        bool fresh = mesh_state_seq_is_fresh(pkt->src_id, pkt->seq);

        mesh_route_offer(pkt->src_id, pkt->relay_id, cand_hop, combined_rssi, pkt->seq);

        if (fresh) {
            tx_request_t req = { .is_discovery = true };
            req.u.discovery            = *pkt;
            req.u.discovery.hop_count  = cand_hop;
            req.u.discovery.relay_id   = my_id;      /* we are now the relay */
            req.u.discovery.path_rssi  = combined_rssi;
            if (xQueueSend(s_tx_req_q, &req, 0) != pdTRUE) {
                ESP_LOGW(TAG, "tx queue full, dropped a re-flood for origin %u", pkt->src_id);
            }
        }
    }
}

/* -------------------------- forwarding_task -----------------------------
 * Handles packets addressed to US AS THIS SPECIFIC HOP (next_hop == our
 * id) - whether we're the final destination (deliver) or an intermediate
 * relay (decrement TTL, look up a fresh next hop, hand back to ble_task).
 * Anything where next_hop isn't us is silently ignored, since the medium
 * is a broadcast every neighbour overhears regardless of who it's for.
 *
 * We ack every packet addressed to us as next_hop BEFORE checking
 * dedup, and unconditionally - the sender may be retrying precisely
 * because our first ack got lost, and they need a fresh one regardless
 * of whether we act on the packet again. Dedup only gates whether we
 * re-deliver/re-forward, not whether we re-ack.
 * ---------------------------------------------------------------------*/
static void forwarding_task(void *arg)
{
    (void)arg;
    mesh_data_t pkt;
    while (1) {
        if (xQueueReceive(s_data_rx_q, &pkt, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }

        uint8_t my_id = mesh_state_get_node_id();

        if (pkt.next_hop != my_id) {
            continue; /* overheard, but not addressed to us this hop */
        }

        mesh_ack_t ack = { .ack_from = my_id, .ack_to = pkt.prev_hop, .src_id = pkt.src_id, .msg_id = pkt.msg_id };
        if (xQueueSend(s_ack_tx_q, &ack, 0) != pdTRUE) {
            ESP_LOGW(TAG, "ack tx queue full, dropped ack for msg #%u to node %u",
                     pkt.msg_id, pkt.prev_hop);
        }

        if (!mesh_state_msg_is_fresh(pkt.src_id, pkt.msg_id)) {
            continue; /* already delivered/queued-for-relay - just needed the re-ack above */
        }

        if (pkt.dst_id == my_id) {
            uint8_t plain[MESH_PAYLOAD_MAX];
            mesh_crypto_decrypt_payload(pkt.src_id, pkt.msg_id, pkt.payload, pkt.payload_len, plain);
            ESP_LOGI(TAG, "DELIVERED msg #%u from node %u: \"%.*s\"",
                     pkt.msg_id, pkt.src_id, pkt.payload_len, (const char *)plain);
            continue;
        }

        if (pkt.ttl == 0) {
            ESP_LOGW(TAG, "dropping msg #%u (TTL expired)", pkt.msg_id);
            continue;
        }

        /* Hand it to the store rather than looking up a route and
         * sending right here: if no route to dst_id exists at this
         * exact instant, we still want to hold onto it and try again
         * once one appears, instead of dropping it. store_task does
         * the actual (re)sending. */
        mesh_store_msg_t msg = {
            .src_id      = pkt.src_id,
            .dst_id      = pkt.dst_id,
            .msg_id      = pkt.msg_id,
            .ttl         = (uint8_t)(pkt.ttl - 1),
            .payload_len = pkt.payload_len,
        };
        memcpy(msg.payload, pkt.payload, pkt.payload_len);
        mesh_store_add(&msg);
        ESP_LOGI(TAG, "queued msg #%u toward node %u for store-and-forward relay", pkt.msg_id, pkt.dst_id);
    }
}

/* -------------------------- housekeeping_task ---------------------------
 * Periodically ages out stale routes and logs the current table.
 * ---------------------------------------------------------------------*/
static void housekeeping_task(void *arg)
{
    (void)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(MESH_HOUSEKEEPING_MS));
        mesh_route_age_out();
        mesh_route_print_table();
    }
}

/* -------------------------- ack_task ------------------------------------
 * Drains acks received off the air and applies them to the store. Kept
 * separate from forwarding_task/store_task so an ack is processed the
 * instant it arrives, not whenever those tasks next get around to it.
 * ---------------------------------------------------------------------*/
static void ack_task(void *arg)
{
    (void)arg;
    mesh_ack_t ack;
    while (1) {
        if (xQueueReceive(s_ack_rx_q, &ack, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }
        mesh_store_on_ack(ack.src_id, ack.msg_id, ack.ack_from);
    }
}

/* -------------------------- store_task -----------------------------------
 * Owns retry timing for store-and-forward. Every MESH_STORE_SCAN_MS it
 * expires anything too old/over-attempted, then pulls up to
 * MESH_STORE_MAX_BURST ready entries (route known, backoff elapsed) and
 * hands them to ble_task for transmission. This is the entire "keep
 * storing it and attempting to send it until acked" mechanism - it
 * applies identically whether the message originated here
 * (mesh_tasks_send_app_data) or arrived here to be relayed
 * (forwarding_task).
 * ---------------------------------------------------------------------*/
static void store_task(void *arg)
{
    (void)arg;
    while (1) {
        mesh_store_expire();

        mesh_data_t pkt;
        int sent = 0;
        while (sent < MESH_STORE_MAX_BURST && mesh_store_next_ready(&pkt)) {
            tx_request_t req = { .is_discovery = false };
            req.u.data = pkt;
            if (xQueueSend(s_tx_req_q, &req, 0) != pdTRUE) {
                /* tx queue momentarily full - fine, this entry's
                 * last_attempt_us was already stamped, so it'll just be
                 * picked up again next scan after the normal backoff. */
                ESP_LOGW(TAG, "tx queue full, msg #%u will retry next scan", pkt.msg_id);
            }
            sent++;
        }

        vTaskDelay(pdMS_TO_TICKS(MESH_STORE_SCAN_MS));
    }
}

void mesh_tasks_send_app_data(uint8_t dst_id, const uint8_t *payload, uint8_t len)
{
    uint8_t  my_id  = mesh_state_get_node_id();
    uint16_t msg_id = s_next_msg_id++;
    uint8_t  plen   = len > MESH_PAYLOAD_MAX ? MESH_PAYLOAD_MAX : len;

    mesh_store_msg_t msg = {
        .src_id      = my_id,
        .dst_id      = dst_id,
        .msg_id      = msg_id,
        .ttl         = MESH_TTL_DEFAULT,
        .payload_len = plen,
    };
    /* Encrypt now, at the point of origin - every relay from here on
     * only ever sees/forwards ciphertext, and only the final dst_id
     * decrypts it (see forwarding_task). */
    mesh_crypto_encrypt_payload(my_id, msg_id, payload, plen, msg.payload);

    /* No route lookup here on purpose - mesh_store_add() just buffers
     * it. store_task will send it the moment a route to dst_id exists,
     * whether that's immediately or after the next discovery round. */
    mesh_store_add(&msg);
    ESP_LOGI(TAG, "queued msg #%u to node %u (%u bytes) for store-and-forward delivery",
             msg_id, dst_id, plen);
}

void mesh_tasks_start(void)
{
    s_disc_rx_q = xQueueCreate(MESH_RX_QUEUE_LEN, sizeof(disc_rx_item_t));
    s_data_rx_q = xQueueCreate(MESH_RX_QUEUE_LEN, sizeof(mesh_data_t));
    s_tx_req_q  = xQueueCreate(MESH_TX_QUEUE_LEN, sizeof(tx_request_t));
    s_ack_rx_q  = xQueueCreate(MESH_ACK_RX_QUEUE_LEN, sizeof(mesh_ack_t));
    s_ack_tx_q  = xQueueCreate(MESH_ACK_TX_QUEUE_LEN, sizeof(mesh_ack_t));
    mesh_store_init();

    xTaskCreate(ble_task,          "mesh_ble",   4096, NULL, 6, NULL);
    xTaskCreate(discovery_task,    "mesh_disc",  4096, NULL, 5, NULL);
    xTaskCreate(forwarding_task,   "mesh_fwd",   4096, NULL, 5, NULL);
    xTaskCreate(ack_task,          "mesh_ack",   3072, NULL, 5, NULL);
    xTaskCreate(store_task,        "mesh_store", 4096, NULL, 4, NULL);
    xTaskCreate(housekeeping_task, "mesh_house", 3072, NULL, 3, NULL);
}
