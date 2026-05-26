set(COMPONENT_SRCS "src/reeva.c"
                   "src/ota.c"
                   "src/cloud.c"
                   "src/device.c"
                   "src/ble_server.c"
                   "src/light.c"
                   "src/hlw_uart.c")

set(COMPONENT_ADD_INCLUDEDIRS "include")

set(COMPONENT_PRIV_REQUIRES reeva_init reeva_nvs light_driver bt nvs_flash mqtt esp_https_ota json driver esp_timer)

register_component()