#include <string.h>
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "ble_transport.h"
#include "mesh_config.h"
#include "mesh_tasks.h"

/* NOTE: this targets the classic Bluedroid GAP API (esp_gap_ble_api.h),
 * as used in ESP-IDF's bluedroid/ble examples. Struct/enum field names
 * have shifted slightly between IDF v4.x and v5.x - if `idf.py build`
 * complains about a missing field, check esp_gap_ble_api.h for your
 * installed IDF version and adjust; the logic/flow will still be right. */

static const char *TAG = "ble_transport";

static SemaphoreHandle_t s_adv_data_done;
static SemaphoreHandle_t s_adv_start_done;
static SemaphoreHandle_t s_adv_stop_done;

static esp_ble_adv_params_t s_adv_params = {
    .adv_int_min       = 0x20,
    .adv_int_max       = 0x40,
    .adv_type          = ADV_TYPE_NONCONN_IND,   /* broadcast only, no connections */
    .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

/* ---------------------------------------------------------------------
 * GAP event handler. Runs in the Bluedroid host's own task context, NOT
 * an ISR - but it must still stay fast and non-blocking, so all it does
 * is parse a packet and hand it to a queue via mesh_tasks_on_*_rx().
 * ------------------------------------------------------------------- */
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        xSemaphoreGive(s_adv_data_done);
        break;

    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        xSemaphoreGive(s_adv_start_done);
        break;

    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        xSemaphoreGive(s_adv_stop_done);
        break;

    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        /* 0 = scan continuously until esp_ble_gap_stop_scanning() is
         * called. On some IDF versions this means "forever"; on others
         * you may need to pass a large duration and periodically
         * restart scanning - check your version's docs if scanning
         * appears to stop on its own. */
        esp_ble_gap_start_scanning(0);
        break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
        struct ble_scan_result_evt_param *scan = &param->scan_rst;
        if (scan->search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) {
            break;
        }

        uint8_t adv_len = 0;
        uint8_t *mfg = esp_ble_resolve_adv_data(scan->ble_adv,
                                                 ESP_BLE_AD_MANUFACTURER_SPECIFIC_TYPE,
                                                 &adv_len);
        if (mfg == NULL || adv_len < 3) {
            break; /* not one of our packets */
        }

        uint16_t company = (uint16_t)(mfg[0] | (mfg[1] << 8));
        if (company != MESH_COMPANY_ID) {
            break; /* some other beacon / iBeacon / etc. */
        }

        int8_t  rssi     = scan->rssi;
        uint8_t pkt_type = mfg[2];

        if (pkt_type == MESH_PKT_DISCOVERY && adv_len >= 9) {
            mesh_discovery_t d = {
                .src_id    = mfg[3],
                .relay_id  = mfg[4],
                .seq       = (uint16_t)(mfg[5] | (mfg[6] << 8)),
                .hop_count = mfg[7],
                .path_rssi = (int8_t)mfg[8],
            };
            mesh_tasks_on_discovery_rx(&d, rssi);

        } else if (pkt_type == MESH_PKT_DATA && adv_len >= 11) {
            uint8_t plen = mfg[10];
            if (plen > MESH_PAYLOAD_MAX) {
                plen = MESH_PAYLOAD_MAX;
            }
            if (adv_len >= (uint8_t)(11 + plen)) {
                mesh_data_t d = {
                    .src_id      = mfg[3],
                    .dst_id      = mfg[4],
                    .next_hop    = mfg[5],
                    .prev_hop    = mfg[6],
                    .msg_id      = (uint16_t)(mfg[7] | (mfg[8] << 8)),
                    .ttl         = mfg[9],
                    .payload_len = plen,
                };
                memcpy(d.payload, &mfg[11], plen);
                mesh_tasks_on_data_rx(&d);
            }

        } else if (pkt_type == MESH_PKT_ACK && adv_len >= 8) {
            mesh_ack_t a = {
                .ack_from = mfg[3],
                .ack_to   = mfg[4],
                .src_id   = mfg[5],
                .msg_id   = (uint16_t)(mfg[6] | (mfg[7] << 8)),
            };
            mesh_tasks_on_ack_rx(&a);
        }
        break;
    }

    default:
        break;
    }
}

void ble_transport_init(void)
{
    s_adv_data_done  = xSemaphoreCreateBinary();
    s_adv_start_done = xSemaphoreCreateBinary();
    s_adv_stop_done  = xSemaphoreCreateBinary();

    /* We never use classic BT, so free its memory before enabling BLE. */
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    /* IDF v5.x+ Bluedroid init takes an explicit config struct (older
     * examples you may find online still show the no-arg
     * esp_bluedroid_init(), which was superseded by this). */
    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));

    esp_ble_scan_params_t scan_params = {
        .scan_type          = BLE_SCAN_TYPE_PASSIVE,
        .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
        .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_interval      = 0x50,
        .scan_window        = 0x30,
        /* Every one of our beacons carries a NEW seq/payload each burst,
         * so the controller's dedup-by-address filter must be off, or
         * we'd only ever see each neighbour's very first advertisement. */
        .scan_duplicate     = BLE_SCAN_DUPLICATE_DISABLE,
    };
    ESP_ERROR_CHECK(esp_ble_gap_set_scan_params(&scan_params));
    ESP_LOGI(TAG, "BLE transport up, scanning enabled");
}

static void do_adv_burst(const uint8_t *mfg_data, uint16_t mfg_len)
{
    esp_ble_adv_data_t adv_data = {
        .set_scan_rsp        = false,
        .include_name        = false,
        .include_txpower     = false,
        .min_interval        = 0,
        .max_interval        = 0,
        .appearance          = 0,
        .manufacturer_len    = mfg_len,
        .p_manufacturer_data = (uint8_t *)mfg_data,
        .service_data_len    = 0,
        .p_service_data      = NULL,
        .service_uuid_len    = 0,
        .p_service_uuid      = NULL,
        .flag                = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT,
    };

    esp_ble_gap_config_adv_data(&adv_data);
    xSemaphoreTake(s_adv_data_done, portMAX_DELAY);

    esp_ble_gap_start_advertising(&s_adv_params);
    xSemaphoreTake(s_adv_start_done, portMAX_DELAY);

    vTaskDelay(pdMS_TO_TICKS(MESH_ADV_BURST_MS));

    esp_ble_gap_stop_advertising();
    xSemaphoreTake(s_adv_stop_done, portMAX_DELAY);
}

void ble_transport_send_discovery(const mesh_discovery_t *pkt)
{
    uint8_t buf[9];
    buf[0] = (uint8_t)(MESH_COMPANY_ID & 0xFF);
    buf[1] = (uint8_t)((MESH_COMPANY_ID >> 8) & 0xFF);
    buf[2] = MESH_PKT_DISCOVERY;
    buf[3] = pkt->src_id;
    buf[4] = pkt->relay_id;
    buf[5] = (uint8_t)(pkt->seq & 0xFF);
    buf[6] = (uint8_t)((pkt->seq >> 8) & 0xFF);
    buf[7] = pkt->hop_count;
    buf[8] = (uint8_t)pkt->path_rssi;
    do_adv_burst(buf, sizeof(buf));
}

void ble_transport_send_data(const mesh_data_t *pkt)
{
    uint8_t buf[11 + MESH_PAYLOAD_MAX];
    uint8_t plen = pkt->payload_len > MESH_PAYLOAD_MAX ? MESH_PAYLOAD_MAX : pkt->payload_len;

    buf[0]  = (uint8_t)(MESH_COMPANY_ID & 0xFF);
    buf[1]  = (uint8_t)((MESH_COMPANY_ID >> 8) & 0xFF);
    buf[2]  = MESH_PKT_DATA;
    buf[3]  = pkt->src_id;
    buf[4]  = pkt->dst_id;
    buf[5]  = pkt->next_hop;
    buf[6]  = pkt->prev_hop;
    buf[7]  = (uint8_t)(pkt->msg_id & 0xFF);
    buf[8]  = (uint8_t)((pkt->msg_id >> 8) & 0xFF);
    buf[9]  = pkt->ttl;
    buf[10] = plen;
    memcpy(&buf[11], pkt->payload, plen);

    do_adv_burst(buf, (uint16_t)(11 + plen));
}

void ble_transport_send_ack(const mesh_ack_t *pkt)
{
    uint8_t buf[8];
    buf[0] = (uint8_t)(MESH_COMPANY_ID & 0xFF);
    buf[1] = (uint8_t)((MESH_COMPANY_ID >> 8) & 0xFF);
    buf[2] = MESH_PKT_ACK;
    buf[3] = pkt->ack_from;
    buf[4] = pkt->ack_to;
    buf[5] = pkt->src_id;
    buf[6] = (uint8_t)(pkt->msg_id & 0xFF);
    buf[7] = (uint8_t)((pkt->msg_id >> 8) & 0xFF);
    do_adv_burst(buf, sizeof(buf));
}
