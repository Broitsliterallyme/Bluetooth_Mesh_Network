#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "mesh_store.h"
#include "mesh_state.h"

static const char *TAG = "mesh_store";

typedef struct {
    bool     valid;
    uint8_t  src_id;
    uint8_t  dst_id;
    uint16_t msg_id;
    uint8_t  ttl;
    uint8_t  payload_len;
    uint8_t  payload[MESH_PAYLOAD_MAX];
    uint8_t  last_next_hop;   /* who we most recently sent to; 0 = never attempted */
    int64_t  created_at_us;
    int64_t  last_attempt_us; /* 0 = never attempted, so first scan sends it right away */
    uint16_t attempts;
} store_entry_t;

static SemaphoreHandle_t s_mutex;
static store_entry_t     s_entries[MESH_STORE_SIZE];

void mesh_store_init(void)
{
    memset(s_entries, 0, sizeof(s_entries));
    s_mutex = xSemaphoreCreateMutex();
}

void mesh_store_add(const mesh_store_msg_t *msg)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);

    for (int i = 0; i < MESH_STORE_SIZE; i++) {
        if (s_entries[i].valid && s_entries[i].src_id == msg->src_id &&
            s_entries[i].msg_id == msg->msg_id) {
            xSemaphoreGive(s_mutex); /* already tracked - keep its attempt history */
            return;
        }
    }

    store_entry_t *slot   = NULL;
    store_entry_t *oldest = NULL;
    for (int i = 0; i < MESH_STORE_SIZE; i++) {
        if (!s_entries[i].valid) {
            slot = &s_entries[i];
            break;
        }
        if (!oldest || s_entries[i].created_at_us < oldest->created_at_us) {
            oldest = &s_entries[i];
        }
    }
    if (!slot) {
        slot = oldest;
        ESP_LOGW(TAG, "store full, evicting msg #%u (src %u) for msg #%u (src %u)",
                 slot->msg_id, slot->src_id, msg->msg_id, msg->src_id);
    }

    slot->valid          = true;
    slot->src_id         = msg->src_id;
    slot->dst_id         = msg->dst_id;
    slot->msg_id         = msg->msg_id;
    slot->ttl            = msg->ttl;
    slot->payload_len    = msg->payload_len;
    memcpy(slot->payload, msg->payload, msg->payload_len);
    slot->last_next_hop  = 0;
    slot->created_at_us  = esp_timer_get_time();
    slot->last_attempt_us = 0;
    slot->attempts       = 0;

    xSemaphoreGive(s_mutex);
}

void mesh_store_on_ack(uint8_t src_id, uint16_t msg_id, uint8_t ack_from)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < MESH_STORE_SIZE; i++) {
        store_entry_t *e = &s_entries[i];
        if (e->valid && e->src_id == src_id && e->msg_id == msg_id) {
            if (e->last_next_hop == ack_from) {
                ESP_LOGI(TAG, "msg #%u (src %u) acked by node %u after %u attempt(s), removing from store",
                         msg_id, src_id, ack_from, e->attempts);
                e->valid = false;
            } else {
                ESP_LOGW(TAG, "stray ack for msg #%u (src %u) from node %u, expected node %u - ignoring",
                         msg_id, src_id, ack_from, e->last_next_hop);
            }
            break;
        }
    }
    xSemaphoreGive(s_mutex);
}

bool mesh_store_next_ready(mesh_data_t *out)
{
    int64_t now = esp_timer_get_time();
    uint8_t my_id = mesh_state_get_node_id();

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < MESH_STORE_SIZE; i++) {
        store_entry_t *e = &s_entries[i];
        if (!e->valid) {
            continue;
        }
        if (e->last_attempt_us != 0 &&
            (now - e->last_attempt_us) < (int64_t)MESH_STORE_RETRY_MS * 1000) {
            continue; /* attempted recently, not due yet */
        }

        mesh_route_t route;
        if (!mesh_route_lookup(e->dst_id, &route)) {
            continue; /* no route yet - leave it buffered, try the next entry */
        }

        out->src_id      = e->src_id;
        out->dst_id      = e->dst_id;
        out->next_hop    = route.next_hop;
        out->prev_hop    = my_id;
        out->msg_id      = e->msg_id;
        out->ttl         = e->ttl;
        out->payload_len = e->payload_len;
        memcpy(out->payload, e->payload, e->payload_len);

        e->last_next_hop  = route.next_hop;
        e->last_attempt_us = now;
        e->attempts++;

        xSemaphoreGive(s_mutex);
        return true;
    }
    xSemaphoreGive(s_mutex);
    return false;
}

void mesh_store_expire(void)
{
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < MESH_STORE_SIZE; i++) {
        store_entry_t *e = &s_entries[i];
        if (!e->valid) {
            continue;
        }
        bool too_old  = (now - e->created_at_us) > (int64_t)MESH_STORE_MAX_AGE_MS * 1000;
        bool too_many = e->attempts >= MESH_STORE_MAX_ATTEMPTS;
        if (too_old || too_many) {
            ESP_LOGW(TAG, "undeliverable: dropping msg #%u (src %u -> dst %u), age=%lldms attempts=%u",
                     e->msg_id, e->src_id, e->dst_id,
                     (long long)((now - e->created_at_us) / 1000), e->attempts);
            e->valid = false;
        }
    }
    xSemaphoreGive(s_mutex);
}
