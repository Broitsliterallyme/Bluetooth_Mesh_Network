#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mesh_config.h"
#include "mesh_state.h"
#include "ble_transport.h"
#include "mesh_tasks.h"

static const char *TAG = "app_main";

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Every board runs this exact same image - metric choice, node ID
     * derivation, task structure, all identical. Swap METRIC_RSSI_WEIGHTED
     * for MESH_METRIC_HOP_COUNT here to compare the two path-cost metrics
     * from the proposal's evaluation plan. */
    mesh_state_init(MESH_METRIC_RSSI_WEIGHTED);
    ble_transport_init();
    mesh_tasks_start();

    ESP_LOGI(TAG, "mesh node %u is up", mesh_state_get_node_id());

    /* Demo traffic generator - stand-in for a real sensor. Replace this
     * loop with whatever actually produces your application data; the
     * mesh_tasks_send_app_data() call is the only thing that matters. */
    const uint8_t demo_dst = 0x2A;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        const char *msg = "temp=21.4C";
        mesh_tasks_send_app_data(demo_dst, (const uint8_t *)msg, (uint8_t)strlen(msg));
    }
}
