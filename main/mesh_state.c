#include <string.h>
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "mesh_state.h"

static const char *TAG = "mesh_state";

typedef struct {
    bool     valid;
    uint8_t  src_id;
    uint16_t msg_id;
    int64_t  seen_at_us;
} msg_dedup_entry_t;

static SemaphoreHandle_t   s_rt_mutex;
static mesh_route_t        s_routes[MESH_MAX_ROUTES];
static uint16_t            s_last_seen_seq[256]; /* per-origin flood dedup, by node id */
static msg_dedup_entry_t   s_msg_dedup[MESH_MSG_DEDUP_SIZE];
static uint8_t             s_node_id;
static mesh_route_metric_t s_metric;

uint8_t mesh_state_get_node_id(void)
{
    return s_node_id;
}

void mesh_state_init(mesh_route_metric_t metric)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    s_node_id = mac[5]; /* identical firmware on every board; low MAC byte
                            becomes the mesh node ID */
    s_metric  = metric;

    memset(s_routes, 0, sizeof(s_routes));
    memset(s_last_seen_seq, 0, sizeof(s_last_seen_seq));
    memset(s_msg_dedup, 0, sizeof(s_msg_dedup));
    s_rt_mutex = xSemaphoreCreateMutex();

    ESP_LOGI(TAG, "node id = %u, metric = %s", s_node_id,
             metric == MESH_METRIC_HOP_COUNT ? "hop-count" : "rssi-weighted");
}

bool mesh_state_seq_is_fresh(uint8_t origin, uint16_t seq)
{
    bool fresh;
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);
    fresh = (s_last_seen_seq[origin] == 0) ||
            ((int16_t)(seq - s_last_seen_seq[origin]) > 0);
    if (fresh) {
        s_last_seen_seq[origin] = seq;
    }
    xSemaphoreGive(s_rt_mutex);
    return fresh;
}

bool mesh_state_msg_is_fresh(uint8_t src_id, uint16_t msg_id)
{
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);

    msg_dedup_entry_t *free_slot = NULL;
    msg_dedup_entry_t *oldest    = NULL;
    for (int i = 0; i < MESH_MSG_DEDUP_SIZE; i++) {
        msg_dedup_entry_t *e = &s_msg_dedup[i];
        if (e->valid && e->src_id == src_id && e->msg_id == msg_id &&
            (now - e->seen_at_us) < (int64_t)MESH_MSG_DEDUP_TIMEOUT_MS * 1000) {
            xSemaphoreGive(s_rt_mutex);
            return false; /* already handled this one recently */
        }
        if (!e->valid && !free_slot) {
            free_slot = e;
        }
        if (!oldest || e->seen_at_us < oldest->seen_at_us) {
            oldest = e;
        }
    }

    msg_dedup_entry_t *slot = free_slot ? free_slot : oldest;
    slot->valid      = true;
    slot->src_id     = src_id;
    slot->msg_id     = msg_id;
    slot->seen_at_us = now;

    xSemaphoreGive(s_rt_mutex);
    return true;
}

/* Caller must hold s_rt_mutex. */
static mesh_route_t *find_slot_locked(uint8_t dest)
{
    mesh_route_t *free_slot = NULL;
    mesh_route_t *oldest    = NULL;
    for (int i = 0; i < MESH_MAX_ROUTES; i++) {
        if (s_routes[i].valid && s_routes[i].dest_id == dest) {
            return &s_routes[i];
        }
        if (!s_routes[i].valid && !free_slot) {
            free_slot = &s_routes[i];
        }
        if (s_routes[i].valid &&
            (!oldest || s_routes[i].last_updated_us < oldest->last_updated_us)) {
            oldest = &s_routes[i];
        }
    }
    return free_slot ? free_slot : oldest; /* table full: evict oldest route */
}

/* Caller must hold s_rt_mutex. */
static bool candidate_is_better(const mesh_route_t *existing, uint8_t cand_hop,
                                 int8_t cand_rssi)
{
    if (!existing->valid) return true;
    if (s_metric == MESH_METRIC_HOP_COUNT) {
        return cand_hop < existing->hop_count;
    }
    /* MESH_METRIC_RSSI_WEIGHTED */
    if (cand_hop < existing->hop_count) return true;
    if (cand_hop == existing->hop_count && cand_rssi > existing->min_rssi) return true;
    if (cand_hop == existing->hop_count + 1 &&
        cand_rssi > existing->min_rssi + MESH_RSSI_TRADEOFF_DB) return true;
    return false;
}

bool mesh_route_lookup(uint8_t dest, mesh_route_t *out)
{
    bool found = false;
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);
    for (int i = 0; i < MESH_MAX_ROUTES; i++) {
        if (s_routes[i].valid && s_routes[i].dest_id == dest) {
            *out = s_routes[i];
            found = true;
            break;
        }
    }
    xSemaphoreGive(s_rt_mutex);
    return found;
}

void mesh_route_offer(uint8_t dest, uint8_t next_hop, uint8_t hop_count,
                       int8_t min_rssi, uint16_t seq)
{
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);
    mesh_route_t *slot = find_slot_locked(dest);
    if (slot != NULL &&
        (candidate_is_better(slot, hop_count, min_rssi) ||
         (slot->valid && slot->next_hop == next_hop))) {
        slot->valid           = true;
        slot->dest_id         = dest;
        slot->next_hop        = next_hop;
        slot->hop_count       = hop_count;
        slot->min_rssi        = min_rssi;
        slot->seq             = seq;
        slot->last_updated_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_rt_mutex);
}

void mesh_route_age_out(void)
{
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);
    for (int i = 0; i < MESH_MAX_ROUTES; i++) {
        if (s_routes[i].valid &&
            (now - s_routes[i].last_updated_us) > (int64_t)MESH_ROUTE_TIMEOUT_MS * 1000) {
            ESP_LOGI(TAG, "route to node %u aged out", s_routes[i].dest_id);
            s_routes[i].valid = false;
        }
    }
    xSemaphoreGive(s_rt_mutex);
}

void mesh_route_print_table(void)
{
    xSemaphoreTake(s_rt_mutex, portMAX_DELAY);
    ESP_LOGI(TAG, "---- routing table (node %u) ----", s_node_id);
    bool any = false;
    for (int i = 0; i < MESH_MAX_ROUTES; i++) {
        if (!s_routes[i].valid) continue;
        any = true;
        ESP_LOGI(TAG, "  dest=%u via=%u hops=%u rssi=%d seq=%u",
                 s_routes[i].dest_id, s_routes[i].next_hop,
                 s_routes[i].hop_count, s_routes[i].min_rssi, s_routes[i].seq);
    }
    if (!any) {
        ESP_LOGI(TAG, "  (empty)");
    }
    xSemaphoreGive(s_rt_mutex);
}
