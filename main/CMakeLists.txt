idf_component_register(
    SRCS "app_main.c" "ble_transport.c" "mesh_state.c" "mesh_tasks.c" "mesh_crypto.c" "mesh_store.c"
    INCLUDE_DIRS "."
    REQUIRES bt nvs_flash esp_timer mbedtls
)
