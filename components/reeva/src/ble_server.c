/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "cJSON.h"
#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_lighting_model_api.h"
#include "esp_ble_mesh_time_scene_model_api.h"
#include "esp_ble_mesh_local_data_operation_api.h"
#include "esp_ble_mesh_proxy_api.h"
#include <inttypes.h>
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "mesh_main.h"
#include "foundation.h"
#include "ble_mesh_reeva_init.h"
#include "ble_mesh_reeva_nvs.h"
#include "reeva.h"
#include "driver_conf.h"
#include "ble_server.h"
#include "light.h"
#include "device.h"

#ifdef CONFIG_STREET_LIGHT_SLC
#include "hlw_uart.h"
extern light_energy_meter_t slc_meter;

extern uint32_t pf_offset;      
extern uint32_t overflow_count;
extern uint8_t  prev_bit7;     
extern uint16_t last_pf_reg ; 
#endif

#define TAG "REEVA_BLE"
uint16_t total_watt = 0xffff, operating_watt = 0xffff;
uint8_t operating_max_percent = 100;
uint8_t smooth_start = 2;
uint8_t fade_time = 2;
#if defined(CONFIG_NON_ISOLATED)
#define MINIMUM_BRIGHTNESS 1
#elif defined(CONFIG_ISOLATED)
#define MINIMUM_BRIGHTNESS 6
#elif defined(CONFIG_CVCCT_WROOM3)
#define MINIMUM_BRIGHTNESS 10
#elif defined(CONFIG_DIMMER) || defined(CONFIG_DIMMER_WROOM3)
#define MINIMUM_BRIGHTNESS 6
#else
#define MINIMUM_BRIGHTNESS 1
#endif
#if defined(DIMMER) || defined(COB_DIMMER)
uint8_t default_on_level = 0xff, minimum_brightness = MINIMUM_BRIGHTNESS;
#elif defined(CCT) || defined(CVCCT)
uint8_t default_on_level = 0xff, default_color = 0xff, minimum_brightness = MINIMUM_BRIGHTNESS, cct_color_reversed = 0;
uint16_t min_color_spectrum = 2700, max_color_spectrum = 6500;
#elif defined(RGB)
uint8_t default_r = 255, default_g = 255, default_b = 255;
#endif
//  COMPANY ID FOR BLE MESH
#define CID_REEVA 0x0C03
// mesh information
static struct mesh_info_store
{
    uint16_t net_idx;      /* NetKey Index    */
    uint16_t app_idx;      /* AppKey Index    */
    uint16_t group_addr;   /* Group Address   */
    uint16_t gateway_addr; /* Gateway Address   */
} __attribute__((packed)) store = {
    .net_idx = ESP_BLE_MESH_KEY_UNUSED,
    .app_idx = ESP_BLE_MESH_KEY_UNUSED,
    .group_addr = 0x0,
    .gateway_addr = 0x0,
};

// heartbeat information
static struct heartbeat_info_store
{
    uint16_t heartbeat_time_int; /* Heartbeat time interval */
    uint16_t net_idx;            /* NetKey Index    */
    uint16_t app_idx;            /* AppKey Index    */
    uint16_t gateway_addr;       /* Gateway Address   */
} __attribute__((packed)) heartbeat = {
    .heartbeat_time_int = 600,
    .net_idx = ESP_BLE_MESH_KEY_UNUSED,
    .app_idx = ESP_BLE_MESH_KEY_UNUSED,
    .gateway_addr = 0x0,
};

static bool BLE_EMERGENCY_MODE = false;

#define NVS_KEY "BLE_LYT_DATA"
#define HEARTBEAT_KEY "HEART_TIME"
nvs_handle_t NVS_HANDLE;
nvs_handle_t custom_nvs;
// Device UUID
static uint8_t dev_uuid[16] = {UUID_PREFIX1, UUID_PREFIX2};

// BLE MESH Configuration Server
static esp_ble_mesh_cfg_srv_t config_server = {
    .relay = ESP_BLE_MESH_RELAY_ENABLED,
    .beacon = ESP_BLE_MESH_BEACON_ENABLED,
#if defined(CONFIG_BLE_MESH_FRIEND)
    .friend_state = ESP_BLE_MESH_FRIEND_ENABLED,
#else
    .friend_state = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
#endif
#if defined(CONFIG_BLE_MESH_GATT_PROXY_SERVER)
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
#else
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_NOT_SUPPORTED,
#endif
    .default_ttl = 8,
    /* 3 transmissions with 20ms interval */
    .net_transmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
};

#if defined(CCT) || defined(CVCCT)
// ctl state
static esp_ble_mesh_light_ctl_state_t ctl_state = {
    .lightness = 65535,
    .temperature = 20000,
    .delta_uv = 0,
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(ctl_pub, 2 + 9, ROLE_NODE);
// ctl server
static esp_ble_mesh_light_ctl_srv_t ctl_server = {
    // Auto Response
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .state = &ctl_state,
};

// ctl temperature server
ESP_BLE_MESH_MODEL_PUB_DEFINE(ctl_temp_pub, 2 + 6, ROLE_NODE);
static esp_ble_mesh_light_ctl_temp_srv_t ctl_temp_server = {
    // Auto Response
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &ctl_state,
};

// ctl setup server
ESP_BLE_MESH_MODEL_PUB_DEFINE(ctl_setup_pub, 2 + 6, ROLE_NODE);
static esp_ble_mesh_light_ctl_setup_srv_t ctl_setup_server = {
    // Auto Response
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &ctl_state,
};

#elif defined(DIMMER) || defined(COB_DIMMER)
static esp_ble_mesh_light_lightness_state_t light_state = {
    .lightness_linear = 0xFFFF,
    .lightness_actual = 0xFFFF,
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(level_pub_0, 2 + 5, ROLE_NODE);
static esp_ble_mesh_light_lightness_srv_t level_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .state = &light_state,
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(light_setup_pub, 2 + 5, ROLE_NODE);
static esp_ble_mesh_light_lightness_setup_srv_t light_setup_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &light_state,
};

#elif defined(RGB)
ESP_BLE_MESH_MODEL_PUB_DEFINE(HSL_HUE_SRV_pub, 2 + 5, ROLE_NODE);
ESP_BLE_MESH_MODEL_PUB_DEFINE(HSL_SAT_SRV_pub, 2 + 5, ROLE_NODE);
ESP_BLE_MESH_MODEL_PUB_DEFINE(HSL_SETUP_SRV_pub, 2 + 9, ROLE_NODE);
ESP_BLE_MESH_MODEL_PUB_DEFINE(HSL_SRV_pub, 2 + 9, ROLE_NODE);

static esp_ble_mesh_light_hsl_state_t hsl_state = {
    .lightness = 0,
    .hue = 0,
    .saturation = 0,
};

static esp_ble_mesh_light_hsl_hue_srv_t hsl_hue_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &hsl_state,
};

static esp_ble_mesh_light_hsl_sat_srv_t hsl_sat_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &hsl_state,
};

static esp_ble_mesh_light_hsl_setup_srv_t hsl_setup_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &hsl_state,
};

static esp_ble_mesh_light_hsl_srv_t hsl_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .state = &hsl_state,
};
#endif

static esp_ble_mesh_scene_register_t scenes[50] = {
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)},
    {.scene_value = NET_BUF_SIMPLE(10)}};

static esp_ble_mesh_scenes_state_t scene_state = {
    .scene_count = ARRAY_SIZE(scenes),
    .scenes = scenes,
};

#define SCENE_NVS_KEY "SCENE_STATE"
#define SCENE_ADDR "SCENE_ADDR"
#define SCENE_DATA "SCENE_DATA"

ESP_BLE_MESH_MODEL_PUB_DEFINE(SCENE_SETUP_SRV_pub, 1 + 6, ROLE_NODE);
static esp_ble_mesh_scene_setup_srv_t scene_setup_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &scene_state,
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(SCENE_SRV_pub, 1 + 6, ROLE_NODE);
static esp_ble_mesh_scene_srv_t scene_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_AUTO_RSP,
    .state = &scene_state,
};

// models for Light
static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&config_server),
    ESP_BLE_MESH_MODEL_SCENE_SETUP_SRV(&SCENE_SETUP_SRV_pub, &scene_setup_server),
    ESP_BLE_MESH_MODEL_SCENE_SRV(&SCENE_SRV_pub, &scene_server),
#if defined(CCT) || defined(CVCCT)
    ESP_BLE_MESH_MODEL_LIGHT_CTL_SETUP_SRV(&ctl_setup_pub, &ctl_setup_server),
    ESP_BLE_MESH_MODEL_LIGHT_CTL_TEMP_SRV(&ctl_temp_pub, &ctl_temp_server),
    ESP_BLE_MESH_MODEL_LIGHT_CTL_SRV(&ctl_pub, &ctl_server),
#elif defined(DIMMER) || defined(COB_DIMMER)
    ESP_BLE_MESH_MODEL_LIGHT_LIGHTNESS_SETUP_SRV(&light_setup_pub, &light_setup_server),
    ESP_BLE_MESH_MODEL_LIGHT_LIGHTNESS_SRV(&level_pub_0, &level_server),
#elif defined(RGB)
    ESP_BLE_MESH_MODEL_LIGHT_HSL_HUE_SRV(&HSL_HUE_SRV_pub, &hsl_hue_server),
    ESP_BLE_MESH_MODEL_LIGHT_HSL_SAT_SRV(&HSL_SAT_SRV_pub, &hsl_sat_server),
    ESP_BLE_MESH_MODEL_LIGHT_HSL_SETUP_SRV(&HSL_SETUP_SRV_pub, &hsl_setup_server),
    ESP_BLE_MESH_MODEL_LIGHT_HSL_SRV(&HSL_SRV_pub, &hsl_server),
#endif
};

// Register vendor model opcodes
static esp_ble_mesh_model_op_t vnd1_op[] = {
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_OTA_INIT, 1),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_OTA_GET_STATUS, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_OTA_ABORT, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_MANUAL_OPERATION, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK, 0),
    ESP_BLE_MESH_MODEL_OP(ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE, 2),
    ESP_BLE_MESH_MODEL_OP_END,
};

// add vendor model ID
static esp_ble_mesh_model_t vnd_models[] = {
    ESP_BLE_MESH_VENDOR_MODEL(CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER1,
                              vnd1_op, NULL, NULL),
#if defined(CONFIG_STREET_LIGHT_SLC)
    ESP_BLE_MESH_VENDOR_MODEL(CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER2,
                              vnd1_op, NULL, NULL),
#endif
};

// elements of ble mesh
static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, vnd_models),
};

// Composition data
static esp_ble_mesh_comp_t composition = {
    .cid = CID_REEVA,
    .pid = BLE_PID,
    .vid = BLE_VID,
    .elements = elements,
    .element_count = ARRAY_SIZE(elements),
};

// KEY for static OOB
#if defined(CONFIG_LYTIVA)
uint8_t key_val[16] = {0x6F, 0xFF, 0x53, 0x25, 0x29, 0x2C, 0x55, 0x71, 0xA3, 0xE0, 0x66, 0xE9, 0xA4, 0x7A, 0xB7, 0xEB};
#elif defined(CONFIG_ALLIEE)
uint8_t key_val[16] = {0x7E, 0x70, 0x8A, 0x64, 0x26, 0xA5, 0xBB, 0xE7, 0x91, 0xB1, 0xF2, 0xC6, 0x95, 0x3C, 0xD1, 0x84};
#elif defined(CONFIG_LUMIFIC)
uint8_t key_val[16] = {0x05, 0xB4, 0x4F, 0xF3, 0x25, 0x9A, 0xC4, 0x25, 0xDA, 0x5C, 0x29, 0xDB, 0x97, 0x0C, 0x08, 0x3A};
#elif defined(CONFIG_LUMIQ)
uint8_t key_val[16] = {0x52, 0x3C, 0x68, 0x59, 0x58, 0xF7, 0xF9, 0xD1, 0x15, 0x7D, 0xEC, 0x76, 0xCE, 0x3E, 0x4E, 0x8F};
#elif defined(CONFIG_BAJAJ)
uint8_t key_val[16] = {0x32, 0x37, 0x77, 0x72, 0x65, 0x6A, 0x76, 0x76, 0x35, 0x37, 0x70, 0x39, 0x33, 0x78, 0x39, 0x73};
#elif defined(CONFIG_OLD_LYTIVA)
uint8_t key_val[16] = {0x43, 0x4f, 0x4e, 0x56, 0x41, 0x53, 0x59, 0x53, 0x57, 0x73, 0x78, 0x21, 0x63, 0x64, 0x65, 0x33};
#endif
static esp_ble_mesh_prov_t provision = {
    .uuid = dev_uuid,
    .oob_info = ESP_BLE_MESH_PROV_OOB_NUMBER,
    .static_val = key_val,
    .static_val_len = 16,
    .output_size = 0,
    .output_actions = 0,
};

typedef struct
{
#if defined(CCT) || defined(CVCCT)
    uint8_t dimming;
    uint8_t color;
#elif defined(DIMMER) || defined(COB_DIMMER)
    uint8_t dimming;
#elif defined(RGB)
    uint8_t r;
    uint8_t g;
    uint8_t b;
#endif
} scene_data_t;

static scene_data_t scenes_data[50];

// Store BLE Configuration
static void mesh_scene_store(void)
{
    ble_mesh_nvs_store(NVS_HANDLE, SCENE_NVS_KEY, &scene_state, sizeof(scene_state));
    ble_mesh_nvs_store(NVS_HANDLE, SCENE_ADDR, scenes, sizeof(esp_ble_mesh_scene_register_t) * scene_state.scene_count);
    ble_mesh_nvs_store(NVS_HANDLE, SCENE_DATA, scenes_data, sizeof(scene_data_t) * scene_state.scene_count);
}

// Restore BLE Configuration
static void mesh_scene_restore(void)
{
    esp_err_t err = ESP_OK;
    bool exist = false;

    err = ble_mesh_nvs_restore(NVS_HANDLE, SCENE_NVS_KEY, &scene_state, sizeof(scene_state), &exist);
    if (err != ESP_OK)
    {
        return;
    }

    if (exist)
    {
        ESP_LOGI(TAG, "Restored SCENE_STATES");
    }

    err = ble_mesh_nvs_restore(NVS_HANDLE, SCENE_ADDR, scenes, sizeof(esp_ble_mesh_scene_register_t) * scene_state.scene_count, &exist);
    if (err != ESP_OK)
    {
        return;
    }

    if (exist)
    {
        ESP_LOGI(TAG, "Restored SCENE_ADDR");
    }

    memset(scenes_data, 0xff, sizeof(scene_data_t) * scene_state.scene_count);
    err = ble_mesh_nvs_restore(NVS_HANDLE, SCENE_DATA, scenes_data, sizeof(scene_data_t) * scene_state.scene_count, &exist);
    if (err != ESP_OK)
    {
        return;
    }

    if (exist)
    {
        ESP_LOGI(TAG, "Restored SCENE_DATA");
    }
}

// return true if emergency mode is enabled else false
bool reeva_ble_check_emergency_mode()
{
    return BLE_EMERGENCY_MODE;
}

// Store BLE Configuration
static void mesh_info_store(void)
{
    ble_mesh_nvs_store(NVS_HANDLE, NVS_KEY, &store, sizeof(store));
}

// Restore BLE Configuration
static void mesh_info_restore(void)
{
    esp_err_t err = ESP_OK;
    bool exist = false;

    err = ble_mesh_nvs_restore(NVS_HANDLE, NVS_KEY, &store, sizeof(store), &exist);
    if (err != ESP_OK)
    {
        return;
    }

    if (exist)
    {
        ESP_LOGI(TAG, "Restore, net_idx 0x%04x, app_idx 0x%04x",
                 store.net_idx, store.app_idx);
    }
}

#if defined(CONFIG_STREET_LIGHT_SLC)
#define LIGHT_EM_KEY "EM_KEY"
// light energy meter information
// struct light_energy_meter_t
// {
//     uint16_t voltage;             // Voltage in deci-volts (0.1 V units), max ~400.0 V
//     uint16_t current;             // Current in centi-amps (0.01 A units), max ~20.00 A
//     uint16_t active_power;          // Power in deci-watts (0.1 W units), max ~500.0 W
//     uint16_t apparent_power;      
//     uint32_t active_energy_Wh;    // Active energy in Wh, max ~4.29e9 Wh (~4.29 MWh)
//     uint32_t apparent_energy_VAh; // Apparent energy in VAh
//     uint32_t usage_minutes;       // Total usage minutes, max ~4.29e9 h
//     uint32_t active_energy; 
//     uint32_t apparent_energy;
// } __attribute__((packed)) slc_meter = {
//     .voltage = 0,
//     .current = 0,
//     .active_power = 0,
//     .apparent_power= 0,
//     .active_energy_Wh = 0,
//     .apparent_energy_VAh = 0,
//     .usage_minutes = 0,
//     .active_energy = 0,
//     .apparent_energy = 0,
// };

static struct light_energy_meter_nvs_data_t
{
    uint32_t active_energy_Wh;      /* ×100 fixed-point */
    uint32_t apparent_energy_VAh;   /* ×100 fixed-point */
    uint32_t usage_minutes;
    uint32_t pf_pulse_total;        /* total HLW8032 pulses ever seen   */
} __attribute__((packed)) slc_data = {
    .active_energy_Wh    = 0,
    .apparent_energy_VAh = 0,
    .usage_minutes       = 0,
    .pf_pulse_total      = 0,
};

// Store BLE Configuration
static void light_energy_meter_info_store(void)
{

    ble_mesh_nvs_store(NVS_HANDLE, LIGHT_EM_KEY, &slc_data, sizeof(slc_data));
}

// Restore BLE Configuration
static void light_energy_meter_info_restore(void)
{
    esp_err_t err = ESP_OK;
    bool exist = false;
    err = ble_mesh_nvs_restore(NVS_HANDLE, LIGHT_EM_KEY, &slc_data, sizeof(slc_data), &exist);
    if (err != ESP_OK)
    {
        return;
    }
    if (exist)
    {
        ESP_LOGI(TAG, "Restored light energy meter data");
        ESP_LOGI(TAG, "Light active energy: %ld Wh", (uint32_t)round(slc_data.active_energy_Wh / 1000.0));
        ESP_LOGI(TAG, "Light apparent energy: %ld VAh", (uint32_t)round(slc_data.apparent_energy_VAh / 1000.0));
        ESP_LOGI(TAG, "Light usage minutes: %ld", slc_data.usage_minutes);
        slc_meter.active_energy_Wh = slc_data.active_energy_Wh;
        slc_meter.apparent_energy_VAh = slc_data.apparent_energy_VAh;
        slc_meter.usage_minutes = slc_data.usage_minutes;

        /* Restore pulse baseline so energy counting continues seamlessly */
        pf_offset      = slc_data.pf_pulse_total;
        overflow_count = 0;      /* only count NEW overflows this session */
        prev_bit7      = 0xFF;   /* sentinel — first frame sets this      */
    }
}

static esp_timer_handle_t usage_timer;
static void reeva_light_slc_usage_timer_cb(void *arg)
{
    static uint8_t save_seconds = 0;
    if (light_status.brightness > 0)
        save_seconds++;
    else
    {
        save_seconds = 0;
        slc_data.active_energy_Wh += (slc_meter.active_power * 100) / 60;
        if (total_watt > 0 && total_watt != 0xffff)
        {
            slc_meter.active_power = 0.7;
            slc_meter.voltage = 230;
            slc_meter.current = 0;
        }
    }
    if (save_seconds >= 60) // update every 60 seconds
    {
        save_seconds = 0;
        slc_data.usage_minutes++;
        slc_data.pf_pulse_total = pf_offset + (overflow_count * 65536UL) + (uint32_t)last_pf_reg;
        slc_data.apparent_energy_VAh += (slc_meter.apparent_power ) / 60; // in VAh
        slc_data.active_energy_Wh = slc_meter.active_energy_Wh;

        light_energy_meter_info_store();
        ESP_LOGI(TAG, "Light usage minutes: %ld", slc_data.usage_minutes);
        slc_meter.active_energy_Wh = slc_data.active_energy_Wh;
        slc_meter.apparent_energy_VAh = slc_data.apparent_energy_VAh;
        slc_meter.usage_minutes = slc_data.usage_minutes;

        ESP_LOGI(TAG, "Light active energy: %f Wh", (slc_data.active_energy_Wh / 1000.0));
        ESP_LOGI(TAG, "Light apparent energy: %f VAh", (slc_data.apparent_energy_VAh / 1000.0));
        ESP_LOGI(TAG, "Light active power: %d W", slc_meter.active_power);
        ESP_LOGI(TAG, "Light voltage: %d V", slc_meter.voltage);
        ESP_LOGI(TAG, "Light current: %d mA", slc_meter.current);
    }
}
#endif

/**
 * @brief BLE MESH Provisioning complete
 */
static void prov_complete(uint16_t net_idx, uint16_t addr, uint8_t flags, uint32_t iv_index)
{
    ESP_LOGI(TAG, "net_idx: 0x%04x, addr: 0x%04x", net_idx, addr);
    ESP_LOGI(TAG, "flags: 0x%02x, iv_index: 0x%08" PRIx32, flags, iv_index);
    // store.net_idx = net_idx;
}
// Clear data from nvs then erase flash
void reeva_clear_data()
{
    memset(&store, '\0', sizeof(mesh_info_store));
    mesh_info_store();
    memset(&light_status, '\0', sizeof(light_status_t));
    light_info_store();
    ble_mesh_nvs_erase(NVS_HANDLE, SCENE_NVS_KEY);
    ble_mesh_nvs_erase(NVS_HANDLE, SCENE_ADDR);
    ble_mesh_nvs_erase(NVS_HANDLE, SCENE_DATA);
    ble_mesh_nvs_erase(NVS_HANDLE, NVS_KEY);
    light_info_delete();
#if defined(CONFIG_STREET_LIGHT_SLC)
    ble_mesh_nvs_erase(NVS_HANDLE, LIGHT_EM_KEY);
#endif
    ble_mesh_nvs_erase(custom_nvs, "OP_MAX_PER");
    ble_mesh_nvs_erase(custom_nvs, "SMOOTH_START");
    ble_mesh_nvs_erase(custom_nvs, "FADE_TIME");
#if defined(DIMMER) || defined(COB_DIMMER)
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_LEVEL");
#elif defined(CCT) || defined(CVCCT)
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_LEVEL");
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_COLOR");
#elif defined(RGB)
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_R");
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_G");
    ble_mesh_nvs_erase(custom_nvs, "DEFAULT_B");
#endif
    ble_mesh_nvs_erase(custom_nvs, "EMER_SETTINGS");
    nvs_commit(custom_nvs);
    heartbeat.heartbeat_time_int = 600;
    heartbeat.net_idx = ESP_BLE_MESH_KEY_UNUSED;
    heartbeat.app_idx = ESP_BLE_MESH_KEY_UNUSED;
    heartbeat.gateway_addr = 0x0;
    ble_mesh_nvs_store(NVS_HANDLE, HEARTBEAT_KEY, &heartbeat, sizeof(heartbeat));
    esp_ble_mesh_node_local_reset();
    // nvs_flash_erase();
    set_prov_mode();
}

esp_timer_handle_t heartbeat_timer;
// Heartbeat timer callback
static void heartbeat_timer_callback(void *arg)
{
    ESP_LOGI(TAG, "%s", __func__);
#if defined(DIMMER) || defined(COB_DIMMER)
    uint8_t data[] = {0x01, round(light_status.brightness / 10.0), total_watt & 0xff, total_watt >> 8, operating_watt & 0xff, operating_watt >> 8};
#elif defined(CCT) || defined(CVCCT)
    uint8_t data[] = {0x02, round(light_status.brightness / 10.0), round(light_status.color_temperature / 10.0),
                      total_watt & 0xff, total_watt >> 8, operating_watt & 0xff, operating_watt >> 8};
#elif defined(RGB)
    uint8_t data[] = {0x03, light_status.channel1, light_status.channel2, light_status.channel3, total_watt & 0xff, total_watt >> 8, operating_watt & 0xff, operating_watt >> 8};
#endif
    esp_ble_mesh_msg_ctx_t heartbeat_ctx = {
        .net_idx = heartbeat.net_idx,
        .app_idx = heartbeat.app_idx,
        .addr = heartbeat.gateway_addr,
        .send_ttl = 10,
    };
    esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                       &heartbeat_ctx, ESP_BLE_MESH_VND_MODEL_OP_SEND_HEARTBEAT,
                                                       sizeof(data), data);
    if (err)
    {
        ESP_LOGE(TAG, "Failed to send message 0x%06x err=%s", ESP_BLE_MESH_VND_MODEL_OP_SEND_HEARTBEAT, esp_err_to_name(err));
    }
    esp_timer_stop(heartbeat_timer);
    ESP_ERROR_CHECK(esp_timer_start_periodic(heartbeat_timer, heartbeat.heartbeat_time_int * 1000000));
}

#if defined(LIVE_STATUS)
void reeva_ble_ask_heartbeat_info_in_network()
{
    if (ESP_BLE_MESH_ADDR_IS_UNICAST(heartbeat.gateway_addr) == false && store.app_idx != ESP_BLE_MESH_KEY_UNUSED &&
        store.net_idx != ESP_BLE_MESH_KEY_UNUSED && store.group_addr > 0)
    {
        esp_ble_mesh_msg_ctx_t ctx = {0};
        ctx.net_idx = store.net_idx;
        ctx.app_idx = store.app_idx;
        ctx.addr = store.group_addr;
        ctx.send_ttl = 20;
        ctx.send_rel = false;

        uint8_t data[2];
        data[0] = 0x00;
        data[1] = 0x40;
        esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0], &ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                           2, data);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to send vendor message 0x%06x err=%s", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE, esp_err_to_name(err));
            return;
        }
    }
}

static void gateway_timer_callback(void *arg)
{
    reeva_ble_ask_heartbeat_info_in_network();
}
#endif

/**
 * @brief BLE MESH Provisioning callback
 */
static void reeva_ble_mesh_provisioning_cb(esp_ble_mesh_prov_cb_event_t event,
                                           esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event)
    {
    case ESP_BLE_MESH_PROV_REGISTER_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_PROV_REGISTER_COMP_EVT, err_code %d", param->prov_register_comp.err_code);
        mesh_info_restore();
        break;
    case ESP_BLE_MESH_NODE_PROV_ENABLE_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_ENABLE_COMP_EVT, err_code %d", param->node_prov_enable_comp.err_code);
        break;
    case ESP_BLE_MESH_NODE_PROV_DISABLE_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_DISABLE_COMP_EVT, err_code %d", param->node_prov_disable_comp.err_code);
        break;
    case ESP_BLE_MESH_NODE_PROV_LINK_OPEN_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_LINK_OPEN_EVT, bearer %s",
                 param->node_prov_link_open.bearer == ESP_BLE_MESH_PROV_ADV ? "PB-ADV" : "PB-GATT");
        break;
    case ESP_BLE_MESH_NODE_PROV_LINK_CLOSE_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_LINK_CLOSE_EVT, bearer %s",
                 param->node_prov_link_close.bearer == ESP_BLE_MESH_PROV_ADV ? "PB-ADV" : "PB-GATT");
        break;
    case ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT");
        prov_complete(param->node_prov_complete.net_idx, param->node_prov_complete.addr,
                      param->node_prov_complete.flags, param->node_prov_complete.iv_index);
        break;
    case ESP_BLE_MESH_NODE_PROV_RESET_EVT:
        if (reeva_is_wifi_on() == false)
        {
            ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_RESET_EVT");
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
            reeva_led_write(light_status.color_temperature, 0, 2);
#elif defined(RGB)
            reeva_led_write(0, 0, 0);
#endif
            vTaskDelay(3000 / portTICK_PERIOD_MS);
            reeva_clear_data();
            esp_restart();
        }
        break;
    case ESP_BLE_MESH_NODE_SET_UNPROV_DEV_NAME_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_SET_UNPROV_DEV_NAME_COMP_EVT, err_code %d", param->node_set_unprov_dev_name_comp.err_code);
        break;
    case ESP_BLE_MESH_PROXY_SERVER_CONNECTED_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_PROXY_SERVER_CONNECTED_EVT");
        break;
    case ESP_BLE_MESH_PROXY_SERVER_DISCONNECTED_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_PROXY_SERVER_DISCONNECTED_EVT");
        break;
    case ESP_BLE_MESH_NODE_PROXY_GATT_ENABLE_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROXY_GATT_ENABLE_COMP_EVT");
        break;
    case ESP_BLE_MESH_NODE_PROXY_GATT_DISABLE_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROXY_GATT_DISABLE_COMP_EVT");
        break;
    default:
        break;
    }
}

/**
 * @brief BLE MESH Scene server callback
 */
static void reeva_ble_mesh_scene_server_cb(esp_ble_mesh_time_scene_server_cb_event_t event,
                                           esp_ble_mesh_time_scene_server_cb_param_t *param)
{
    ESP_LOGI(TAG, "event 0x%02x, opcode 0x%04" PRIx32 ", src 0x%04x, dst 0x%04x",
             event, param->ctx.recv_op, param->ctx.addr, param->ctx.recv_dst);
    switch (event)
    {
    case ESP_BLE_MESH_TIME_SCENE_SERVER_STATE_CHANGE_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_TIME_SCENE_SERVER_STATE_CHANGE_EVT");
        switch (param->ctx.recv_op)
        {
        case ESP_BLE_MESH_MODEL_OP_SCENE_STORE:
        case ESP_BLE_MESH_MODEL_OP_SCENE_STORE_UNACK:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_STORE 0x%04x", param->value.state_change.scene_store.scene_number);
            for (uint8_t i = 0; i < scene_state.scene_count; i++)
            {
                if (scenes[i].scene_number == param->value.state_change.scene_store.scene_number)
                {
                    scenes[i].scene_number = param->value.state_change.scene_store.scene_number;
                    memset(&scenes_data[i], 0xff, sizeof(scene_data_t));
                    break;
                }
            }
            mesh_scene_store();
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_DELETE:
        case ESP_BLE_MESH_MODEL_OP_SCENE_DELETE_UNACK:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_DELETE 0x%04x", param->value.state_change.scene_delete.scene_number);
            mesh_scene_store();
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_GET:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_GET");
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_RECALL:
        case ESP_BLE_MESH_MODEL_OP_SCENE_RECALL_UNACK:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_RECALL 0x%04x", param->value.state_change.scene_recall.scene_number);

            for (uint8_t i = 0; i < scene_state.scene_count; i++)
            {
                if (scenes[i].scene_number == param->value.state_change.scene_recall.scene_number)
                {
                    ESP_LOG_BUFFER_HEX("SCENE DATA", &scenes_data[i], sizeof(scenes_data[i]));
#if defined(CCT) || defined(CVCCT)
                    // change dimming and cct level
                    if (scenes_data[i].color < 0xff && scenes_data[i].dimming < 0xff)
                    {
                        ESP_LOGI(TAG, "scene no 0x%04x Dimming %d color %d", scenes[i].scene_number, scenes_data[i].dimming, scenes_data[i].color);
                        reeva_led_write(scenes_data[i].color * 10, scenes_data[i].dimming * 10, 2);
                        // update lightness & temperature in model using brightness & temperature saved in nvs
                        ctl_server.state->lightness = GET_BRIGHT(scenes_data[i].dimming * 10);
                        ctl_server.state->temperature = GET_TEMP(scenes_data[i].color * 10);
                    }
                    // change dimming level only
                    else if (scenes_data[i].color == 0xff && scenes_data[i].dimming < 0xff)
                    {
                        ESP_LOGI(TAG, "scene no 0x%04x Dimming %d color %d", scenes[i].scene_number, scenes_data[i].dimming, scenes_data[i].color);
                        reeva_led_write(light_status.color_temperature, scenes_data[i].dimming * 10, 2);
                        // update lightness & temperature in model using brightness & temperature saved in nvs
                        ctl_server.state->lightness = GET_BRIGHT(scenes_data[i].dimming * 10);
                    }
                    // change cct level only
                    else if (scenes_data[i].color < 0xff && scenes_data[i].dimming == 0xff)
                    {
                        ESP_LOGI(TAG, "scene no 0x%04x Dimming %d color %d", scenes[i].scene_number, scenes_data[i].dimming, scenes_data[i].color);
                        reeva_led_write(scenes_data[i].color * 10, light_status.brightness, 2);
                        // update lightness & temperature in model using brightness & temperature saved in nvs
                        ctl_server.state->temperature = GET_TEMP(scenes_data[i].color * 10);
                    }
                    ble_add_queue_data(1);
#elif defined(DIMMER) || defined(COB_DIMMER)
                    if (scenes_data[i].dimming < 0xff)
                    {
                        ESP_LOGI(TAG, "scene no 0x%04x Dimming %d", scenes[i].scene_number, scenes_data[i].dimming);
                        reeva_led_write(light_status.color_temperature, scenes_data[i].dimming * 10, 2);
                        // update lightness in model using brightness saved in nvs
                        light_setup_server.state->lightness_linear = GET_BRIGHT(scenes_data[i].dimming * 10);
                        light_setup_server.state->lightness_actual = GET_BRIGHT(scenes_data[i].dimming * 10);
                        ble_add_queue_data(1);
                    }
#elif defined(RGB)
                    ESP_LOGI(TAG, "scene no 0x%04x r %d g %d b %d", scenes[i].scene_number, scenes_data[i].r, scenes_data[i].g, scenes_data[i].b);
                    reeva_led_write(scenes_data[i].r, scenes_data[i].g, scenes_data[i].b);
                    // update HSL server state in model using data saved in nvs
                    hsl_server.state->lightness = scenes_data[i].r;
                    hsl_server.state->hue = scenes_data[i].g;
                    hsl_server.state->saturation = scenes_data[i].b;
                    ble_add_queue_data(1);
#endif
                    break;
                }
            }
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_STATUS:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_STATUS");
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_REGISTER_GET:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_REGISTER_GET");
            break;
        case ESP_BLE_MESH_MODEL_OP_SCENE_REGISTER_STATUS:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_SCENE_REGISTER_STATUS");
            break;
        default:
            break;
        }
        break;
    case ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_GET_MSG_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_GET_MSG_EVT");
        break;
    case ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_SET_MSG_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_SET_MSG_EVT");
        break;
    case ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_STATUS_MSG_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_TIME_SCENE_SERVER_RECV_STATUS_MSG_EVT");
        break;
    case ESP_BLE_MESH_TIME_SCENE_SERVER_EVT_MAX:
        ESP_LOGI(TAG, "ESP_BLE_MESH_TIME_SCENE_SERVER_EVT_MAX");
        break;
    default:
        break;
    }
}

/**
 * @brief BLE MESH Lighting server callback
 */
static void reeva_ble_mesh_lighting_server_cb(esp_ble_mesh_lighting_server_cb_event_t event,
                                              esp_ble_mesh_lighting_server_cb_param_t *param)
{
    ESP_LOGI(TAG, "event 0x%02x, opcode 0x%04" PRIx32 ", src 0x%04x, dst 0x%04x",
             event, param->ctx.recv_op, param->ctx.addr, param->ctx.recv_dst);

    switch (event)
    {
    case ESP_BLE_MESH_LIGHTING_SERVER_RECV_SET_MSG_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_LIGHTING_SERVER_RECV_SET_MSG_EVT");
        ESP_LOGI(TAG, "net_idx = 0x%04x app_idx = 0x%04x", param->ctx.net_idx, param->ctx.app_idx);
        uint8_t trans_time = 2;
        switch (param->ctx.recv_op)
        {
        case ESP_BLE_MESH_MODEL_OP_LIGHT_LIGHTNESS_SET:
        case ESP_BLE_MESH_MODEL_OP_LIGHT_LIGHTNESS_SET_UNACK:
            /* Light Lightness Server Model - Primary Element */
            ESP_LOGI(TAG, "lightness actual 0x%04x", param->value.set.lightness.lightness);
            if (param->value.set.lightness.op_en)
            {
                ESP_LOGI(TAG, "trans_time %d", param->value.set.lightness.trans_time);
                if (param->value.set.lightness.trans_time > 0)
                    trans_time = param->value.set.lightness.trans_time;
            }
#if defined(DIMMER) || defined(COB_DIMMER)
            int code = param->value.set.lightness.lightness;
            if (code == 10)
            {
                // For Color Temperature Change only
                param->value.set.lightness.lightness = GET_BRIGHT(light_status.brightness);
            }
            else if ((code >= 101 && code <= 105) || (code >= 201 && code <= 205))
            {
                int step = (code % 100) * 100;
                int new_brightness = light_status.brightness + ((code < 200) ? step : -step);
                if (new_brightness > 1000)
                    new_brightness = 1000;
                if (new_brightness < 0)
                    new_brightness = 0;
                param->value.set.lightness.lightness = GET_BRIGHT(new_brightness);
            }
            esp_ble_mesh_light_lightness_srv_t *srv = NULL;
            srv = param->model->user_data;
            srv->state->lightness_linear = param->value.set.lightness.lightness;
            srv->state->lightness_actual = param->value.set.lightness.lightness;
            param->value.set.lightness.lightness = (param->value.set.lightness.lightness < 65535) ? param->value.set.lightness.lightness + 1 : param->value.set.lightness.lightness;
            reeva_led_write(light_status.color_temperature,
                            MAP_BRIGHT(param->value.set.lightness.lightness), trans_time);

            if (param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_LIGHT_LIGHTNESS_SET)
            {
                uint8_t msg[2];
                msg[0] = srv->state->lightness_actual & 0xff;
                msg[1] = (srv->state->lightness_actual >> 8);
                esp_ble_mesh_server_model_send_msg(param->model, &param->ctx, ESP_BLE_MESH_MODEL_OP_LIGHT_LIGHTNESS_STATUS,
                                                   sizeof(msg), (uint8_t *)msg);
            }
            ble_add_queue_data(1);
#endif
            break;
        case ESP_BLE_MESH_MODEL_OP_LIGHT_CTL_SET:
        case ESP_BLE_MESH_MODEL_OP_LIGHT_CTL_SET_UNACK:
            ESP_LOGI(TAG, "lightness %d, temperature %d, delta uv %d",
                     param->value.set.ctl.lightness,
                     param->value.set.ctl.temperature,
                     param->value.set.ctl.delta_uv);
            if (param->value.set.ctl.op_en)
            {
                ESP_LOGI(TAG, "trans_time %d", param->value.set.ctl.trans_time);
                if (param->value.set.ctl.trans_time > 0)
                    trans_time = param->value.set.ctl.trans_time;
            }
#if defined(CCT) || defined(CVCCT)
            int code = param->value.set.ctl.lightness;
            if (code == 10)
            {
                // For Color Temperature Change only
                param->value.set.ctl.lightness = GET_BRIGHT(light_status.brightness);
            }
            else if ((code >= 101 && code <= 105) || (code >= 201 && code <= 205))
            {
                int step = (code % 100) * 100;
                int new_brightness = light_status.brightness + ((code < 200) ? step : -step);
                if (new_brightness > 1000)
                    new_brightness = 1000;
                if (new_brightness < 0)
                    new_brightness = 0;
                param->value.set.ctl.lightness = GET_BRIGHT(new_brightness);
            }

            code = param->value.set.ctl.temperature;
            if (code == 810) // For changing only brightness
            {
                param->value.set.ctl.temperature = GET_TEMP(light_status.color_temperature);
            }
            else if (code >= 901 && code <= 905) // 10% to 50% UP
            {
                int temp_step = (code - 900) * 100;
                int new_temp = light_status.color_temperature + temp_step;
                if (new_temp > 1000)
                    new_temp = 1000;
                param->value.set.ctl.temperature = GET_TEMP(new_temp);
            }
            else if (code >= 1111 && code <= 1115) // 10% to 50% DOWN
            {
                int temp_step = (code - 1110) * 100;
                int new_temp = light_status.color_temperature - temp_step;
                if (new_temp < 0)
                    new_temp = 0;
                param->value.set.ctl.temperature = GET_TEMP(new_temp);
            }
            /* Light CTL Server Model - Primary Element */
            esp_ble_mesh_light_ctl_srv_t *srv = NULL;
            srv = param->model->user_data;
            srv->state->lightness = param->value.set.ctl.lightness;
            srv->state->temperature = param->value.set.ctl.temperature;
            srv->state->delta_uv = param->value.set.ctl.delta_uv;

            param->value.set.ctl.lightness = (param->value.set.ctl.lightness < 65535) ? param->value.set.ctl.lightness + 1 : param->value.set.ctl.lightness;
            // Send Data to Led Queues
            reeva_led_write(MAP_TEMP(param->value.set.ctl.temperature),
                            MAP_BRIGHT(param->value.set.ctl.lightness), trans_time);

            if (param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_LIGHT_CTL_SET)
            {
                uint8_t msg[4];
                msg[0] = srv->state->lightness & 0xff;
                msg[1] = (srv->state->lightness >> 8);
                msg[2] = srv->state->temperature & 0xff;
                msg[3] = (srv->state->temperature >> 8);
                esp_ble_mesh_server_model_send_msg(param->model, &param->ctx, ESP_BLE_MESH_MODEL_OP_LIGHT_CTL_STATUS,
                                                   sizeof(msg), (uint8_t *)msg);
            }
            ble_add_queue_data(1);
#endif
            break;
        case ESP_BLE_MESH_MODEL_OP_LIGHT_HSL_SET:
        case ESP_BLE_MESH_MODEL_OP_LIGHT_HSL_SET_UNACK:
            /* Light HSL Server Model - Primary Element */
            ESP_LOGI(TAG, "lightness 0x%04x, hue 0x%04x, saturation 0x%04x",
                     param->value.set.hsl.lightness,
                     param->value.set.hsl.hue,
                     param->value.set.hsl.saturation);
#if defined(RGB)
            esp_ble_mesh_light_hsl_srv_t *srv = NULL;
            srv = param->model->user_data;
            srv->state->lightness = param->value.set.hsl.lightness;
            srv->state->hue = param->value.set.hsl.hue;
            srv->state->saturation = param->value.set.hsl.saturation;
            reeva_led_write(param->value.set.hsl.lightness,
                            param->value.set.hsl.hue,
                            param->value.set.hsl.saturation);

            if (param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_LIGHT_HSL_SET)
            {
                uint8_t msg[6];
                msg[0] = srv->state->lightness & 0xff;
                msg[1] = (srv->state->lightness >> 8);
                msg[2] = srv->state->hue & 0xff;
                msg[3] = (srv->state->hue >> 8);
                msg[4] = srv->state->saturation & 0xff;
                msg[5] = (srv->state->saturation >> 8);
                esp_ble_mesh_server_model_send_msg(param->model, &param->ctx, ESP_BLE_MESH_MODEL_OP_LIGHT_HSL_STATUS,
                                                   sizeof(msg), (uint8_t *)msg);
            }
            ble_add_queue_data(1);
#endif
            break;
        }
        break;
    default:
        ESP_LOGE(TAG, "Unknown Lighting Server event 0x%02x", event);
        break;
    }
}

// Bind all elements
void reeva_ble_mesh_app_bind_to_all_elements(uint16_t app_idx)
{
    uint8_t elem_count = esp_ble_mesh_get_element_count();

    for (uint8_t i = 0; i < elem_count; i++)
    {
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, 0xffff, ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV, app_idx);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SRV) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, 0xffff, ESP_BLE_MESH_MODEL_ID_SCENE_SRV, app_idx);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, 0xffff, ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV, app_idx);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, 0xffff, ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV, app_idx);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, 0xffff, ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV, app_idx);
        if (esp_ble_mesh_find_vendor_model(&elements[i], CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER1) != NULL)
            esp_ble_mesh_node_bind_app_key_to_local_model(elements[i].element_addr, CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER1, app_idx);
    }
}

// Subscribe all elements
void reeva_ble_mesh_subscribe_to_all_elements(uint16_t group_addr)
{
    uint8_t elem_count = esp_ble_mesh_get_element_count();

    for (uint8_t i = 0; i < elem_count; i++)
    {
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, 0xffff,
                                                    ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SRV) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, 0xffff,
                                                    ESP_BLE_MESH_MODEL_ID_SCENE_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, 0xffff,
                                                    ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, 0xffff,
                                                    ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, 0xffff,
                                                    ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV, group_addr);
        if (esp_ble_mesh_find_vendor_model(&elements[i], CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER1) != NULL)
            esp_ble_mesh_model_subscribe_group_addr(elements[i].element_addr, CID_REEVA,
                                                    ESP_BLE_MESH_VND_MODEL_ID_SERVER1, group_addr);
    }
}

// Unsubscribe all elements
void reeva_ble_mesh_unsubscribe_to_all_elements(uint16_t group_addr)
{
    uint8_t elem_count = esp_ble_mesh_get_element_count();

    for (uint8_t i = 0; i < elem_count; i++)
    {
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, 0xffff,
                                                      ESP_BLE_MESH_MODEL_ID_SCENE_SETUP_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_SCENE_SRV) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, 0xffff,
                                                      ESP_BLE_MESH_MODEL_ID_SCENE_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, 0xffff,
                                                      ESP_BLE_MESH_MODEL_ID_LIGHT_LIGHTNESS_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, 0xffff,
                                                      ESP_BLE_MESH_MODEL_ID_LIGHT_CTL_SRV, group_addr);
        if (esp_ble_mesh_find_sig_model(&elements[i], ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, 0xffff,
                                                      ESP_BLE_MESH_MODEL_ID_LIGHT_HSL_SRV, group_addr);
        if (esp_ble_mesh_find_vendor_model(&elements[i], CID_REEVA, ESP_BLE_MESH_VND_MODEL_ID_SERVER1) != NULL)
            esp_ble_mesh_model_unsubscribe_group_addr(elements[i].element_addr, CID_REEVA,
                                                      ESP_BLE_MESH_VND_MODEL_ID_SERVER1, group_addr);
    }
}
/**
 * @brief BLE MESH Configuration server callback
 */
static void reeva_ble_mesh_config_server_cb(esp_ble_mesh_cfg_server_cb_event_t event,
                                            esp_ble_mesh_cfg_server_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT)
    {
        switch (param->ctx.recv_op)
        {
        case ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD");
            ESP_LOGI(TAG, "net_idx 0x%04x, app_idx 0x%04x",
                     param->value.state_change.appkey_add.net_idx,
                     param->value.state_change.appkey_add.app_idx);
            ESP_LOG_BUFFER_HEX("AppKey", param->value.state_change.appkey_add.app_key, 16);
            light_blink_start(3);
            if (store.app_idx == ESP_BLE_MESH_KEY_UNUSED)
            {
                store.app_idx = param->value.state_change.appkey_add.app_idx;
                store.net_idx = param->value.state_change.appkey_add.net_idx;
                mesh_info_store(); /* Store proper mesh info */
            }
            reeva_ble_mesh_app_bind_to_all_elements(param->value.state_change.appkey_add.app_idx);
            break;
        case ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND");
            ESP_LOGI(TAG, "elem_addr 0x%04x, app_idx 0x%04x, cid 0x%04x, mod_id 0x%04x",
                     param->value.state_change.mod_app_bind.element_addr,
                     param->value.state_change.mod_app_bind.app_idx,
                     param->value.state_change.mod_app_bind.company_id,
                     param->value.state_change.mod_app_bind.model_id);
            if (store.app_idx == ESP_BLE_MESH_KEY_UNUSED)
            {
                store.app_idx = param->value.state_change.mod_app_bind.app_idx;
                mesh_info_store(); /* Store proper mesh info */
            }
            reeva_ble_mesh_app_bind_to_all_elements(param->value.state_change.mod_app_bind.app_idx);
            break;
        case ESP_BLE_MESH_MODEL_OP_NET_KEY_ADD:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_NET_KEY_ADD");
            ESP_LOGI(TAG, "net_idx 0x%04x", param->value.state_change.netkey_add.net_idx);
            ESP_LOG_BUFFER_HEX("NetKey", param->value.state_change.netkey_add.net_key, 16);
            break;
        case ESP_BLE_MESH_MODEL_OP_MODEL_SUB_ADD:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_MODEL_SUB_ADD");
            ESP_LOGI(TAG, "elem_addr 0x%04x, sub_addr 0x%04x, cid 0x%04x, mod_id 0x%04x",
                     param->value.state_change.mod_sub_add.element_addr,
                     param->value.state_change.mod_sub_add.sub_addr,
                     param->value.state_change.mod_sub_add.company_id,
                     param->value.state_change.mod_sub_add.model_id);
            if (store.group_addr == 0x0)
            {
                store.group_addr = param->value.state_change.mod_sub_add.sub_addr;
                mesh_info_store(); /* Store proper mesh info */
#if defined(LIVE_STATUS)
                reeva_ble_ask_heartbeat_info_in_network();
#endif
            }
            reeva_ble_mesh_subscribe_to_all_elements(param->value.state_change.mod_sub_add.sub_addr);
            break;
        case ESP_BLE_MESH_MODEL_OP_MODEL_SUB_DELETE:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_MODEL_SUB_DELETE");
            ESP_LOGI(TAG, "elem_addr 0x%04x, sub_addr 0x%04x, cid 0x%04x, mod_id 0x%04x",
                     param->value.state_change.mod_sub_add.element_addr,
                     param->value.state_change.mod_sub_add.sub_addr,
                     param->value.state_change.mod_sub_add.company_id,
                     param->value.state_change.mod_sub_add.model_id);
            if (store.group_addr == param->value.state_change.mod_sub_add.sub_addr)
            {
                store.group_addr = 0x0;
                mesh_info_store(); /* Store proper mesh info */
            }
            reeva_ble_mesh_unsubscribe_to_all_elements(param->value.state_change.mod_sub_add.sub_addr);
            break;
        default:
            break;
        }
    }
}

static void ota_timer_callback(void *arg)
{
    set_wifi_on();
    esp_restart();
}

static void restart_timer_callback(void *arg)
{
    esp_restart();
}

static void reeva_ble_mesh_custom_model_cb(esp_ble_mesh_model_cb_event_t event,
                                           esp_ble_mesh_model_cb_param_t *param)
{
    ESP_LOGI(TAG, "Recv 0x%06" PRIx32, param->model_operation.opcode);
    switch (event)
    {
    case ESP_BLE_MESH_MODEL_OPERATION_EVT:
        if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_OTA_INIT)
        {
            // ota initialization
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_OTA_INIT", ESP_BLE_MESH_VND_MODEL_OP_OTA_INIT);
            esp_log_buffer_char(TAG, param->model_operation.msg, param->model_operation.length);
            uint8_t data[1] = {OTA_FAILED};
            uint8_t ota_state = reeva_get_ota_status();
            // check if already in ota process
            if (reeva_is_wifi_on() == false && (ota_state == 0xff || ota_state == OTA_FAILED || ota_state == OTA_FINISHED))
            {
                cJSON *data_json = cJSON_Parse((char *)param->model_operation.msg);
                // check if proper json formatted data received
                if (data_json != NULL)
                {
                    // check if ssid, password and url received
                    if (cJSON_GetObjectItem(data_json, "ssid") != NULL &&
                        cJSON_GetObjectItem(data_json, "password") != NULL &&
                        cJSON_GetObjectItem(data_json, "url") != NULL)
                    {
                        ESP_LOGI(TAG, "%s\n%s\n%s", cJSON_GetObjectItem(data_json, "ssid")->valuestring,
                                 cJSON_GetObjectItem(data_json, "password")->valuestring,
                                 cJSON_GetObjectItem(data_json, "url")->valuestring);

                        nvs_handle ota_handle = 0;
                        esp_err_t err = nvs_open("ota_init", NVS_READWRITE, &ota_handle);
                        if (err == ESP_OK)
                        {
                            nvs_set_str(ota_handle, "wifi_ssid", cJSON_GetObjectItem(data_json, "ssid")->valuestring);
                            nvs_set_str(ota_handle, "wifi_password", cJSON_GetObjectItem(data_json, "password")->valuestring);
                            nvs_set_str(ota_handle, "ota_url", cJSON_GetObjectItem(data_json, "url")->valuestring);
                            nvs_set_u16(ota_handle, "ota_dest", param->model_operation.ctx->addr);
                            nvs_set_u16(ota_handle, "ota_netidx", param->model_operation.ctx->net_idx);
                            nvs_set_u16(ota_handle, "ota_appidx", param->model_operation.ctx->app_idx);
                            nvs_commit(ota_handle);
                            nvs_close(ota_handle);
                        }
                        cJSON_Delete(data_json);
                        data[0] = OTA_PROCESS_STARTED;
                    }
                }
            }
            // send response
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK,
                                                               sizeof(data), data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK);
            }
            if (data[0] == OTA_PROCESS_STARTED)
            {
                const esp_timer_create_args_t ota_timer_args = {
                    .callback = &ota_timer_callback,
                    .name = "ota-timer"};
                esp_timer_handle_t ota_timer;
                ESP_ERROR_CHECK(esp_timer_create(&ota_timer_args, &ota_timer));
                ESP_ERROR_CHECK(esp_timer_start_once(ota_timer, 500000));
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_OTA_GET_STATUS)
        {
            // send ota response
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_OTA_GET_STATUS", ESP_BLE_MESH_VND_MODEL_OP_OTA_GET_STATUS);
            uint8_t rsp_data[] = {reeva_get_ota_status()};
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK,
                                                               sizeof(rsp_data), rsp_data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK);
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_OTA_ABORT)
        {
            // Cancel ota if alredy in progress
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_OTA_ABORT", ESP_BLE_MESH_VND_MODEL_OP_OTA_ABORT);
            uint8_t rsp_data[] = {OTA_ABORT};
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK,
                                                               sizeof(rsp_data), rsp_data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK);
            }

            // erase wifi count and wifi data
            set_wifi_off();

            const esp_timer_create_args_t restart_timer_args = {
                .callback = &restart_timer_callback,
                .name = "restart-timer"};
            esp_timer_handle_t restart_timer;
            ESP_ERROR_CHECK(esp_timer_create(&restart_timer_args, &restart_timer));
            ESP_ERROR_CHECK(esp_timer_start_once(restart_timer, 500000));
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO)
        {
            // Send device information Product ID, Firmware Version ID and product name
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO", ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO);
            uint8_t len = strlen(CONFIG_REEVA_CLIENT_ID) + 5;
            uint8_t data[len];
            memset(data, 0, len);
            data[0] = BLE_PID >> 8;
            data[1] = BLE_PID & 0xff;
            data[2] = BLE_VID >> 8;
            data[3] = BLE_VID & 0xff;
            memcpy(data + 4, CONFIG_REEVA_CLIENT_ID, strlen(CONFIG_REEVA_CLIENT_ID));
            data[4 + strlen(CONFIG_REEVA_CLIENT_ID)] = 0;
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO_ACK,
                                                               sizeof(data), data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO_ACK);
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS)
        {
            // send status of touch switches
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS", ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS);
#if defined(DIMMER) || defined(COB_DIMMER)
            uint8_t data[] = {round(light_status.brightness / 10.0)};
#elif defined(CCT) || defined(CVCCT)
            uint8_t data[] = {round(light_status.brightness / 10.0), round(light_status.color_temperature / 10.0)};
#elif defined(RGB)
            uint8_t data[] = {light_status.channel1, light_status.channel2, light_status.channel3};
#endif
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS_ACK,
                                                               sizeof(data), data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS_ACK);
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART)
        {
            // device restart request
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART", ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART);
            if (ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
            {
                uint8_t data[1] = {1};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART);
                }
            }
            const esp_timer_create_args_t restart_timer_args = {
                .callback = &restart_timer_callback,
                .name = "restart-timer"};
            esp_timer_handle_t restart_timer;
            ESP_ERROR_CHECK(esp_timer_create(&restart_timer_args, &restart_timer));
            ESP_ERROR_CHECK(esp_timer_start_once(restart_timer, 500000));
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET", ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET);
            esp_log_buffer_hex(TAG, param->model_operation.msg, param->model_operation.length);
            if (param->model_operation.length >= 5)
            {
                total_watt = param->model_operation.msg[0] | (param->model_operation.msg[1] << 8);
                operating_watt = param->model_operation.msg[2] | (param->model_operation.msg[3] << 8);
                operating_max_percent = param->model_operation.msg[4];
                if (total_watt > 0 && operating_watt > 0 && operating_max_percent >= 10 && operating_max_percent <= 100 && operating_watt <= total_watt)
                {
                    ESP_LOGI(TAG, "TOTAL WATT = %d", total_watt);
                    ESP_LOGI(TAG, "OPERATING WATT = %d", operating_watt);
                    ESP_LOGI(TAG, "OPERATING MAX PERCENT = %d", operating_max_percent);
                    esp_err_t err = nvs_set_u16(custom_nvs, "TOTAL_WATT", total_watt);
                    err = nvs_set_u16(custom_nvs, "OPERATE_WATT", operating_watt);
                    err = nvs_set_u8(custom_nvs, "OP_MAX_PER", operating_max_percent);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                    light_blink_start(1);
                }
            }
            if (ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
            {
                uint8_t data[5];
                data[0] = total_watt & 0xff;
                data[1] = total_watt >> 8;
                data[2] = operating_watt & 0xff;
                data[3] = operating_watt >> 8;
                data[4] = operating_max_percent;
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET);
                }
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_MANUAL_OPERATION)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_MANUAL_OPERATION", ESP_BLE_MESH_VND_MODEL_OP_MANUAL_OPERATION);
            esp_log_buffer_hex(TAG, param->model_operation.msg, param->model_operation.length);
            preset_recv_data_t preset = {0};
            memcpy(&preset, param->model_operation.msg, sizeof(preset_recv_data_t));
            ESP_LOGI(TAG, "address = %d\nhours = %d\nminutes = %d\nlightness = %d\ntemperature = %d\ntrans_time=%d",
                     preset.group_address, preset.hours, preset.minutes, preset.lightness, preset.temperature, preset.trans_time);
#if defined(CCT) || defined(CVCCT)
            reeva_led_write(MAP_TEMP(preset.temperature),
                            MAP_BRIGHT(preset.lightness), preset.trans_time);
            ctl_server.state->lightness = preset.lightness;
            ctl_server.state->temperature = preset.temperature;
#endif
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET", ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET);
            if (param->model_operation.msg[0] == 0x01)
            {
                esp_ble_mesh_proxy_gatt_enable();
            }
            else if (param->model_operation.msg[0] == 0x00)
            {
                esp_ble_mesh_proxy_gatt_disable();
            }
            if (ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
            {
                uint8_t data[1] = {param->model_operation.msg[0]};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET);
                }
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL", ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL);
            if (param->model_operation.length > 0)
            {
#if defined(DIMMER) || defined(COB_DIMMER)
                default_on_level = param->model_operation.msg[0];
                esp_err_t err = nvs_set_u8(custom_nvs, "DEFAULT_LEVEL", default_on_level);
                err = nvs_commit(custom_nvs);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                }
#elif defined(CCT) || defined(CVCCT)
                default_on_level = param->model_operation.msg[0];
                default_color = param->model_operation.msg[1];
                esp_err_t err = nvs_set_u8(custom_nvs, "DEFAULT_LEVEL", default_on_level);
                err = nvs_set_u8(custom_nvs, "DEFAULT_COLOR", default_color);
                err = nvs_commit(custom_nvs);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                }
#elif defined(RGB)
                default_r = param->model_operation.msg[0];
                default_g = param->model_operation.msg[1];
                default_b = param->model_operation.msg[2];
                esp_err_t err = nvs_set_u8(custom_nvs, "DEFAULT_R", default_r);
                err = nvs_set_u8(custom_nvs, "DEFAULT_G", default_g);
                err = nvs_set_u8(custom_nvs, "DEFAULT_B", default_b);
                err = nvs_commit(custom_nvs);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                }
#endif
            }
            if (ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
            {
#if defined(DIMMER) || defined(COB_DIMMER)
                uint8_t data[] = {default_on_level};
#elif defined(CCT) || defined(CVCCT)
                uint8_t data[] = {default_on_level, default_color};
#elif defined(RGB)
                uint8_t data[] = {default_r, default_g, default_b};
#endif
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL);
                }
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT", ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT);
            esp_log_buffer_hex(TAG, param->model_operation.msg, param->model_operation.length);

            memset(&heartbeat, '\0', sizeof(heartbeat));
            memcpy(&heartbeat, param->model_operation.msg, sizeof(heartbeat));

            ESP_LOGI(TAG, "HEARTBEAT TIME INTERVAL = %d seconds", heartbeat.heartbeat_time_int);
            ESP_LOGI(TAG, "net_idx = 0x%04x app_idx = 0x%04x Gateway addr = 0x%04x", heartbeat.net_idx, heartbeat.app_idx, heartbeat.gateway_addr);

            esp_err_t err = ble_mesh_nvs_store(NVS_HANDLE, HEARTBEAT_KEY, &heartbeat, sizeof(heartbeat));
            if (err == ESP_OK && ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
            {
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT,
                                                                   param->model_operation.length, param->model_operation.msg);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT);
                }
            }
            store.gateway_addr = heartbeat.gateway_addr;
            mesh_info_store();
            if (heartbeat.heartbeat_time_int > 0 && heartbeat.net_idx != ESP_BLE_MESH_KEY_UNUSED &&
                heartbeat.app_idx != ESP_BLE_MESH_KEY_UNUSED &&
                ESP_BLE_MESH_ADDR_IS_UNICAST(heartbeat.gateway_addr))
            {
                uint16_t total_timeout = (esp_random() % (301));
                if (heartbeat_timer != NULL)
                {
                    esp_timer_stop(heartbeat_timer);
                    ESP_ERROR_CHECK(esp_timer_start_once(heartbeat_timer, total_timeout * 1000000));
                }
                else
                {
                    const esp_timer_create_args_t heartbeat_timer_args = {
                        .callback = heartbeat_timer_callback,
                        .name = "heartbeat timer"};
                    ESP_ERROR_CHECK(esp_timer_create(&heartbeat_timer_args, &heartbeat_timer));
                    ESP_ERROR_CHECK(esp_timer_start_once(heartbeat_timer, total_timeout * 1000000));
                }
                ESP_LOGI(TAG, "total_timeout = %d", total_timeout);
            }
            else if (heartbeat_timer != NULL)
            {
                esp_timer_stop(heartbeat_timer);
                esp_timer_delete(heartbeat_timer);
                heartbeat_timer = NULL;
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT", ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT);
            uint8_t data[sizeof(heartbeat)] = {0};
            memset(data, '\0', sizeof(heartbeat));
            memcpy(data, &heartbeat, sizeof(heartbeat));
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT,
                                                               sizeof(data), data);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT);
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY", ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY);
            esp_log_buffer_hex(TAG, param->model_operation.msg, param->model_operation.length);
            uint8_t data[4] = {0};
            if (param->model_operation.length == 36)
            {
                uint16_t net_index = param->model_operation.msg[0] | (param->model_operation.msg[1] << 8);
                uint8_t net_key[16];
                memcpy(net_key, param->model_operation.msg + 2, 16);
                esp_err_t err = esp_ble_mesh_node_add_local_net_key(net_key, net_index);
                if (err == ESP_OK)
                {
                    uint16_t app_index = param->model_operation.msg[18] | (param->model_operation.msg[19] << 8);
                    uint8_t app_key[16];
                    memcpy(app_key, param->model_operation.msg + 20, 16);
                    err = esp_ble_mesh_node_add_local_app_key(app_key, net_index, app_index);
                    if (err == ESP_OK)
                    {
                        reeva_ble_mesh_app_bind_to_all_elements(app_index);
                        data[0] = param->model_operation.msg[0];
                        data[1] = param->model_operation.msg[1];
                        data[2] = param->model_operation.msg[18];
                        data[3] = param->model_operation.msg[19];
                        if (app_index > store.app_idx)
                        {
                            store.app_idx = app_index;
                            store.net_idx = net_index;
                            mesh_info_store();
                        }
                    }
                }
                err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                         param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY,
                                                         sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY);
                }
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE", ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE);
            uint8_t len = param->model_operation.length;
            uint8_t offset = 0;
            // Determine payload offset based on message length
            if (len == sizeof(scene_data_t) + 3)
            {
                offset = 3;
            }
            else if (len == sizeof(scene_data_t) + 2)
            {
                offset = 2;
            }
            else
            {
                ESP_LOGW(TAG, "Invalid scene data length: %d", len);
                return;
            }
            // Extract scene address & data
            uint16_t scene_addr = param->model_operation.msg[0] | (param->model_operation.msg[1] << 8);
            scene_data_t scene_data = {0};
            memcpy(&scene_data, param->model_operation.msg + offset, sizeof(scene_data_t));
#if defined(CCT) || defined(CVCCT)
            ESP_LOGI(TAG, "scene no 0x%04x Dimming %d color %d", scene_addr, scene_data.dimming, scene_data.color);
#elif defined(DIMMER) || defined(COB_DIMMER)
            ESP_LOGI(TAG, "scene no 0x%04x Dimming %d", scene_addr, scene_data.dimming);
#elif defined(RGB)
            ESP_LOGI(TAG, "scene no 0x%04x r %d g %d b %d", scene_addr, scene_data.r, scene_data.g, scene_data.b);
#endif
            for (uint8_t i = 0; i < scene_state.scene_count; i++)
            {
                if (scenes[i].scene_number == scene_addr)
                {
                    memcpy(&scenes_data[i], &scene_data, sizeof(scene_data));
                    break;
                }
            }
            mesh_scene_store();
            esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                               param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE,
                                                               param->model_operation.length, param->model_operation.msg);
            if (err)
            {
                ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE);
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK", ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK);
            if (param->model_operation.length == 2)
            {
                uint16_t addr = param->model_operation.msg[1] | (param->model_operation.msg[0] << 8);
                ESP_LOGI(TAG, "Gateway addr = 0x%04X", addr);
                store.gateway_addr = addr;
                heartbeat.gateway_addr = addr;
                mesh_info_store();
                ble_mesh_nvs_store(NVS_HANDLE, HEARTBEAT_KEY, &heartbeat, sizeof(heartbeat));
                if (ESP_BLE_MESH_ADDR_IS_UNICAST(param->model_operation.ctx->recv_dst))
                {
                    esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                       param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK,
                                                                       param->model_operation.length, param->model_operation.msg);
                    if (err)
                    {
                        ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK);
                    }
                }
            }
        }
        else if (param->model_operation.opcode == ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE)
        {
            ESP_LOGI(TAG, "Recv 0x%06x ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
            uint16_t msg_code = param->model_operation.msg[1] | (param->model_operation.msg[0] << 8);
            switch (msg_code)
            {
            case POWER_ON_START:
            {
                if (param->model_operation.length == 3)
                {
                    smooth_start = param->model_operation.msg[2];
                    esp_err_t err = nvs_set_u8(custom_nvs, "SMOOTH_START", smooth_start);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                }
                uint8_t data[3] = {param->model_operation.msg[0], param->model_operation.msg[1], smooth_start};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
            case FADE_TIME:
            {
                if (param->model_operation.length == 3)
                {
                    fade_time = param->model_operation.msg[2];
                    esp_err_t err = nvs_set_u8(custom_nvs, "FADE_TIME", fade_time);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
#if defined(RGB)
                    lytiva_set_rgb_fadetime();
#endif
                }
                uint8_t data[3] = {param->model_operation.msg[0], param->model_operation.msg[1], fade_time};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
            case IDENTIFY_LIGHT:
            {
                if (param->model_operation.length == 3)
                {
                    light_blink_start(param->model_operation.msg[2]);
                }
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   param->model_operation.length, param->model_operation.msg);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
            case SET_MINIMUM_BRIGHT:
            {
                uint8_t data[3] = {param->model_operation.msg[0], param->model_operation.msg[1], 0};
                if (param->model_operation.length == 3)
                {
                    minimum_brightness = param->model_operation.msg[2];
                    esp_err_t err = nvs_set_u8(custom_nvs, "MINIMUM_LEVEL", minimum_brightness);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                }
                data[2] = minimum_brightness;
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
#endif
#if defined(CCT) || defined(CVCCT)
            case COLOR_SPECTRUM:
            {
                if (param->model_operation.length == 6)
                {
                    min_color_spectrum = param->model_operation.msg[3] | (param->model_operation.msg[2] << 8);
                    max_color_spectrum = param->model_operation.msg[5] | (param->model_operation.msg[4] << 8);
                    ESP_LOGI(TAG, "min_color_spectrum %d", min_color_spectrum);
                    ESP_LOGI(TAG, "max_color_spectrum %d", max_color_spectrum);
                    esp_err_t err = nvs_set_u16(custom_nvs, "MIN_COLOR", min_color_spectrum);
                    err = nvs_set_u16(custom_nvs, "MAX_COLOR", max_color_spectrum);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                }
                uint8_t data[6] = {param->model_operation.msg[0], param->model_operation.msg[1]};
                data[2] = (min_color_spectrum >> 8);
                data[3] = min_color_spectrum & 0xff;
                data[4] = (max_color_spectrum >> 8);
                data[5] = max_color_spectrum & 0xff;
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
            case CCT_COLOR_REVERSED:
            {
                if (param->model_operation.length == 3)
                {
                    cct_color_reversed = param->model_operation.msg[2];
                    ESP_LOGI(TAG, "cct_color_reversed %d", cct_color_reversed);
                    esp_err_t err = nvs_set_u8(custom_nvs, "CCT_COLOR_REV", cct_color_reversed);
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                }
                uint8_t data[3] = {param->model_operation.msg[0], param->model_operation.msg[1], cct_color_reversed};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
#endif
            case EMERGENCY_SETTINGS:
            {
                if (param->model_operation.length == 4)
                {
                    emegency_light_param.is_enabled = param->model_operation.msg[2];
                    emegency_light_param.minimum_brightness = param->model_operation.msg[3];
                    ESP_LOGI(TAG, "is_enabled %d", emegency_light_param.is_enabled);
                    ESP_LOGI(TAG, "minimum_brightness %d", emegency_light_param.minimum_brightness);
                    esp_err_t err = nvs_set_blob(custom_nvs, "EMER_SETTINGS", &emegency_light_param, sizeof(emegency_light_param_t));
                    err = nvs_commit(custom_nvs);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Store, nvs_commit failed, err %d", err);
                    }
                }
                uint8_t data[4] = {param->model_operation.msg[0], param->model_operation.msg[1], emegency_light_param.is_enabled, emegency_light_param.minimum_brightness};
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
            case SEND_EMERGENCY_SIGNAL:
            {
                if (param->model_operation.length == 3)
                {
                    BLE_EMERGENCY_MODE = param->model_operation.msg[2];
                    ESP_LOGI(TAG, "BLE_EMERGENCY_MODE %d", BLE_EMERGENCY_MODE);
                    if (BLE_EMERGENCY_MODE)
                    {
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
                        reeva_led_write(light_status.color_temperature, 1000, 0);
#endif
#if defined(CCT) || defined(CVCCT)
                        ctl_server.state->lightness = GET_BRIGHT(1000);
                        ctl_server.state->temperature = GET_TEMP(light_status.color_temperature);
#elif defined(DIMMER) || defined(COB_DIMMER)
                        light_setup_server.state->lightness_linear = GET_BRIGHT(1000);
                        light_setup_server.state->lightness_actual = GET_BRIGHT(1000);
#endif
                        ble_add_queue_data(1);
                    }
                }
            }
            break;
#if defined(CONFIG_STREET_LIGHT_SLC)
            case READ_ENERGY_DATA:
            {
                uint8_t data[sizeof(slc_meter) + 2] = {0};
                data[0] = param->model_operation.msg[0];
                data[1] = param->model_operation.msg[1];
                memcpy(data + 2, &slc_meter, sizeof(slc_meter));
                esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                                   param->model_operation.ctx, ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE,
                                                                   sizeof(data), data);
                if (err)
                {
                    ESP_LOGE(TAG, "Failed to send message 0x%06x", ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE);
                }
            }
            break;
#endif
            default:
                break;
            }
        }
        break;
    case ESP_BLE_MESH_MODEL_SEND_COMP_EVT:
        if (param->model_send_comp.err_code)
        {
            ESP_LOGE(TAG, "Failed to send message 0x%06" PRIx32, param->model_send_comp.opcode);
            break;
        }
        // ESP_LOGI(TAG, "Send 0x%06x", param->model_send_comp.opcode);
        break;
    default:
        break;
    }
}

// Send ota status to mobile app
void send_ota_status(uint8_t flag, uint16_t address, uint16_t ota_netidx, uint16_t ota_appidx)
{
    if (address > 0)
    {
        uint8_t data[1] = {flag};
        esp_ble_mesh_msg_ctx_t ota_ctx = {
            .net_idx = ota_netidx,
            .app_idx = ota_appidx,
            .addr = address,
            .send_ttl = 20,
        };
        ESP_LOGI(TAG, "net_idx 0x%04x, app_idx 0x%04x addr 0x%04x", ota_ctx.net_idx, ota_ctx.app_idx,
                 ota_ctx.addr);
        esp_err_t err = esp_ble_mesh_server_model_send_msg(&vnd_models[0],
                                                           &ota_ctx, ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK,
                                                           sizeof(data), data);
        if (err)
        {
            ESP_LOGE(TAG, "Failed to send message 0x%06x err=%s", ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK, esp_err_to_name(err));
        }
    }
}

static void prov_timer_callback(void *arg)
{
    ESP_LOGI(TAG, "prov_timer_callback");
    if (!esp_ble_mesh_node_is_provisioned())
    {
        esp_err_t err = esp_ble_mesh_node_prov_disable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to enable mesh node (err %d)", err);
        }
    }
}

/**
 * @brief ble mesh init
 */
static esp_err_t ble_mesh_init(uint8_t count)
{
    esp_err_t err = ESP_OK;

    // register provisioning callback
    esp_ble_mesh_register_prov_callback(reeva_ble_mesh_provisioning_cb);
    // register configuration server callback
    esp_ble_mesh_register_config_server_callback(reeva_ble_mesh_config_server_cb);
    // register lighting server callback
    esp_ble_mesh_register_lighting_server_callback(reeva_ble_mesh_lighting_server_cb);
    // register custom/vendor model callback
    esp_ble_mesh_register_custom_model_callback(reeva_ble_mesh_custom_model_cb);
    // register scene model callback
    esp_ble_mesh_register_time_scene_server_callback(reeva_ble_mesh_scene_server_cb);

#if defined(CCT) || defined(CVCCT)
    // update lightness & temperature in model using brightness & temperature saved in nvs
    ctl_server.state->lightness = GET_BRIGHT(light_status.brightness);
    ctl_server.state->temperature = GET_TEMP(light_status.color_temperature);
#elif defined(DIMMER) || defined(COB_DIMMER)
    // update lightness in model using brightness saved in nvs
    light_setup_server.state->lightness_linear = GET_BRIGHT(light_status.brightness);
    light_setup_server.state->lightness_actual = GET_BRIGHT(light_status.brightness);
#elif defined(RGB)
    // update HSL server state in model using data saved in nvs
    hsl_server.state->lightness = light_status.channel1;
    hsl_server.state->hue = light_status.channel2;
    hsl_server.state->saturation = light_status.channel3;
#endif
    err = esp_ble_mesh_init(&provision, &composition);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize mesh stack (err %d)", err);
        return err;
    }

    // Device name for scanning
    char *device_name = NULL;
    uint8_t bt_mac[6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(bt_mac, ESP_MAC_BT));
    asprintf(&device_name, "%s-%s~%04X~%02X%02X%02X", BRAND_NAME, SHORT_NAME, BLE_PID, bt_mac[3], bt_mac[4], bt_mac[5]);
    esp_ble_mesh_set_unprovisioned_device_name(device_name);
    free(device_name);

    if (count == 3 || esp_ble_mesh_node_is_provisioned())
    {
        err = esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to enable mesh node (err %d)", err);
            return err;
        }
        if (!esp_ble_mesh_node_is_provisioned())
        {
            const esp_timer_create_args_t prov_timer_args = {
                .callback = &prov_timer_callback,
                .name = "prov-timer"};
            esp_timer_handle_t prov_timer;
            ESP_ERROR_CHECK(esp_timer_create(&prov_timer_args, &prov_timer));
            ESP_ERROR_CHECK(esp_timer_start_once(prov_timer, 300 * 1000000));
        }
    }

    ESP_LOGI(TAG, "BLE Mesh Node initialized");

    if (bt_mesh_gatt_proxy_get() == BLE_MESH_GATT_PROXY_DISABLED)
    {
        esp_ble_mesh_proxy_gatt_disable();
    }

    return err;
}
/**
 * @brief REEVA Fetch data from NVS
 */
void reeva_fetch_nvs_data()
{
    // Initialize custom NVS Partition
    esp_err_t err = ESP_OK;
    err = nvs_flash_init_partition("custom_nvs");
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_flash_init_partition failed, err %s", esp_err_to_name(err));
        nvs_flash_init();
    }
    // Open custom NVS Partition
    err = nvs_open_from_partition("custom_nvs", "WATT_DATA", NVS_READWRITE, &custom_nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_open_from_partition failed, err %s", esp_err_to_name(err));
        nvs_open("WATT_DATA", NVS_READWRITE, &custom_nvs);
    }
    // Read WATT info from NVS
    err = nvs_get_u16(custom_nvs, "TOTAL_WATT", &total_watt);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read WATT failed, err %s", esp_err_to_name(err));
    }
    err = nvs_get_u16(custom_nvs, "OPERATE_WATT", &operating_watt);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read OPERATE_WATT failed, err %s", esp_err_to_name(err));
    }
    err = nvs_get_u8(custom_nvs, "OP_MAX_PER", &operating_max_percent);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read OP_MAX_PER failed, err %s", esp_err_to_name(err));
    }
    // Read default power on start condition (direct on or smooth start)
    err = nvs_get_u8(custom_nvs, "SMOOTH_START", &smooth_start);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read SMOOTH_START failed, err %s", esp_err_to_name(err));
    }
    // Read default fade time
    err = nvs_get_u8(custom_nvs, "FADE_TIME", &fade_time);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read FADE_TIME failed, err %s", esp_err_to_name(err));
    }
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    // Read minimum brightness level(%) info from NVS
    err = nvs_get_u8(custom_nvs, "MINIMUM_LEVEL", &minimum_brightness);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read MINIMUM_LEVEL failed, err %s", esp_err_to_name(err));
    }
    // Read default on level(%) info from NVS
    err = nvs_get_u8(custom_nvs, "DEFAULT_LEVEL", &default_on_level);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read DEFAULT_LEVEL failed, err %s", esp_err_to_name(err));
    }
#if defined(CCT) || defined(CVCCT)
    // Read default on color(%) info from NVS
    err = nvs_get_u8(custom_nvs, "DEFAULT_COLOR", &default_color);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read DEFAULT_COLOR failed, err %s", esp_err_to_name(err));
    }
    // Read minimum color spectrum
    err = nvs_get_u16(custom_nvs, "MIN_COLOR", &min_color_spectrum);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read MIN_COLOR failed, err %s", esp_err_to_name(err));
    }
    // Read maximum color spectrum
    err = nvs_get_u16(custom_nvs, "MAX_COLOR", &max_color_spectrum);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read MAX_COLOR failed, err %s", esp_err_to_name(err));
    }
    // Read CCT color reversed info
    err = nvs_get_u8(custom_nvs, "CCT_COLOR_REV", &cct_color_reversed);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read CCT_COLOR_REV failed, err %s", esp_err_to_name(err));
    }
#endif
#elif defined(RGB)
    // Read default on R(%) info from NVS
    err = nvs_get_u8(custom_nvs, "DEFAULT_R", &default_r);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read DEFAULT_R failed, err %s", esp_err_to_name(err));
    }
    // Read default on G(%) info from NVS
    err = nvs_get_u8(custom_nvs, "DEFAULT_G", &default_g);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read DEFAULT_G failed, err %s", esp_err_to_name(err));
    }
    // Read default on B(%) info from NVS
    err = nvs_get_u8(custom_nvs, "DEFAULT_B", &default_b);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Read DEFAULT_B failed, err %s", esp_err_to_name(err));
    }
#endif
    size_t length = sizeof(emegency_light_param_t);
    err = nvs_get_blob(custom_nvs, "EMER_SETTINGS", &emegency_light_param, &length);
    if (err != ESP_OK)
    {
        ESP_LOGI(TAG, "Read EMER_SETTINGS failed, err %s", esp_err_to_name(err));
    }
}

#if defined(LIVE_STATUS)
static QueueHandle_t led_status_queue = NULL;
// task to send light status to gateway
void reeva_send_light_status_task(void *d)
{
    ESP_LOGI(TAG, "%s", __func__);
    uint8_t data = 0;
    while (1)
    {
        data = 0;
        if (xQueueReceive(led_status_queue, &data, portMAX_DELAY) == pdPASS)
        {
#if defined(DIMMER) || defined(COB_DIMMER)
            light_setup_server.state->lightness_actual = GET_BRIGHT(light_status.brightness);
            light_setup_server.state->lightness_linear = GET_BRIGHT(light_status.brightness);
#if defined(CONFIG_STREET_LIGHT_SLC)
            if (light_status.brightness > 0)
            {
                if (!esp_timer_is_active(usage_timer))
                {
                    ESP_ERROR_CHECK(esp_timer_start_periodic(usage_timer, 1000000)); // 1s
                    ESP_LOGI(TAG, "Active hour Timer STARTED ");
                }
                if (total_watt > 0 && total_watt != 0xffff)
                {
                    slc_meter.active_power = total_watt * light_status.brightness / 1000;
                    slc_meter.voltage = 230;                                   // 230V
                    slc_meter.current = (slc_meter.active_power * 1000) / 230; // in mAmps
                }
            }
            else if (light_status.brightness == 0)
            {
                // if (esp_timer_is_active(usage_timer))
                // {
                //     ESP_ERROR_CHECK(esp_timer_stop(usage_timer));
                //     ESP_LOGI(TAG, "Active hour timer STOPPED");
                //     // Save immediately on stop
                //     light_energy_meter_info_store();
                // }
            }
#endif
#elif defined(CCT) || defined(CVCCT)
            ctl_server.state->lightness = GET_BRIGHT(light_status.brightness);
            ctl_server.state->temperature = GET_TEMP(light_status.color_temperature);
#elif defined(RGB)
            hsl_server.state->lightness = light_status.channel1;
            hsl_server.state->hue = light_status.channel2;
            hsl_server.state->saturation = light_status.channel3;
#endif
            if (ESP_BLE_MESH_ADDR_IS_UNICAST(store.gateway_addr) && data == 1)
            {
                uint16_t total_timeout = (esp_random() % (2000));
                ESP_LOGI(TAG, "time %d", total_timeout);
                vTaskDelay(total_timeout / portTICK_PERIOD_MS);
#if defined(DIMMER) || defined(COB_DIMMER)
                uint8_t msg[2];
                msg[0] = light_setup_server.state->lightness_actual & 0xff;
                msg[1] = (light_setup_server.state->lightness_actual >> 8);
                level_server.model->pub->publish_addr = store.gateway_addr;
                level_server.model->pub->app_idx = store.app_idx;
                esp_ble_mesh_model_publish(level_server.model, ESP_BLE_MESH_MODEL_OP_LIGHT_LIGHTNESS_STATUS,
                                           sizeof(msg), (uint8_t *)msg, ROLE_NODE);
#elif defined(CCT) || defined(CVCCT)
                uint8_t msg[4];
                msg[0] = ctl_server.state->lightness & 0xff;
                msg[1] = (ctl_server.state->lightness >> 8);
                msg[2] = ctl_server.state->temperature & 0xff;
                msg[3] = (ctl_server.state->temperature >> 8);
                ctl_server.model->pub->publish_addr = store.gateway_addr;
                ctl_server.model->pub->app_idx = store.app_idx;
                esp_ble_mesh_model_publish(ctl_server.model, ESP_BLE_MESH_MODEL_OP_LIGHT_CTL_STATUS,
                                           sizeof(msg), (uint8_t *)msg, ROLE_NODE);
#elif defined(RGB)
                uint8_t msg[6];
                msg[0] = hsl_server.state->lightness & 0xff;
                msg[1] = (hsl_server.state->lightness >> 8);
                msg[2] = hsl_server.state->hue & 0xff;
                msg[3] = (hsl_server.state->hue >> 8);
                msg[4] = hsl_server.state->saturation & 0xff;
                msg[5] = (hsl_server.state->saturation >> 8);
                hsl_server.model->pub->publish_addr = store.gateway_addr;
                hsl_server.model->pub->app_idx = store.app_idx;
                esp_ble_mesh_model_publish(hsl_server.model, ESP_BLE_MESH_MODEL_OP_LIGHT_HSL_STATUS,
                                           sizeof(msg), (uint8_t *)msg, ROLE_NODE);
#endif
            }
        }
    }
}
#endif
void ble_add_queue_data(uint8_t node)
{
#if defined(LIVE_STATUS)
    if (led_status_queue != NULL)
    {
        if (xQueueOverwrite(led_status_queue, &node) != pdPASS)
        {
            ESP_LOGI(TAG, "BLE Event Queue Send Failed");
        }
    }
#endif
}

/**
 * @brief REEVA BLE MESH Init
 */
void reeva_ble_init(uint8_t count)
{
    esp_err_t err;

    ESP_LOGI(TAG, "Initializing...");

    err = bluetooth_init();
    if (err)
    {
        ESP_LOGE(TAG, "esp32_bluetooth_init failed (err %d)", err);
        return;
    }

    err = ble_mesh_nvs_open(&NVS_HANDLE);
    if (err)
    {
        return;
    }

    bool exist = false;
    err = ble_mesh_nvs_restore(NVS_HANDLE, HEARTBEAT_KEY, &heartbeat, sizeof(heartbeat), &exist);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "Heartbeat time read failed, err %s", esp_err_to_name(err));
    else
        ESP_LOGI(TAG, "HEARTBEAT TIME INTERVAL = %d seconds", heartbeat.heartbeat_time_int);

    mesh_scene_restore();

    for (uint8_t i = 0; i < scene_state.scene_count; i++)
    {
        scenes[i].scene_value = NET_BUF_SIMPLE(10);
    }
    scene_state.scenes = scenes;

    ble_mesh_get_dev_uuid(dev_uuid);

    /* Initialize the Bluetooth Mesh Subsystem */
    err = ble_mesh_init(count);
    if (err)
    {
        ESP_LOGE(TAG, "Bluetooth mesh init failed (err %d)", err);
    }
#if defined(CONFIG_STREET_LIGHT_SLC)
    light_energy_meter_info_restore();

    /* Initialize HLW8032 UART meter driver */
    hlw_uart_init();

    // Create esp_timer
    const esp_timer_create_args_t timer_args = {
        .callback = &reeva_light_slc_usage_timer_cb,
        .name = "usage_timer"};
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &usage_timer));
    if (light_status.brightness > 0)
    {
        ESP_ERROR_CHECK(esp_timer_start_periodic(usage_timer, 1000000)); // 1s
        ESP_LOGI(TAG, "Active hour timer STARTED");
    }
#endif
#if defined(LIVE_STATUS)
    if (heartbeat.heartbeat_time_int > 0 && heartbeat.net_idx != ESP_BLE_MESH_KEY_UNUSED &&
        heartbeat.app_idx != ESP_BLE_MESH_KEY_UNUSED &&
        ESP_BLE_MESH_ADDR_IS_UNICAST(heartbeat.gateway_addr))
    {
        uint16_t total_timeout = (esp_random() % (301));
        if (heartbeat_timer != NULL)
        {
            esp_timer_stop(heartbeat_timer);
            esp_timer_delete(heartbeat_timer);
        }
        const esp_timer_create_args_t heartbeat_timer_args = {
            .callback = heartbeat_timer_callback,
            .name = "heartbeat timer"};
        ESP_ERROR_CHECK(esp_timer_create(&heartbeat_timer_args, &heartbeat_timer));
        ESP_ERROR_CHECK(esp_timer_start_once(heartbeat_timer, total_timeout * 1000000));
        ESP_LOGI(TAG, "total_timeout = %d", total_timeout);
    }

    led_status_queue = xQueueCreate(1, sizeof(uint8_t));
    if (led_status_queue == NULL)
    {
        return;
    }
    // task to send light status to gateway
    xTaskCreate(reeva_send_light_status_task, "send_light_status_task", 2048, NULL, 4, NULL);
    ble_add_queue_data(1);

    if (ESP_BLE_MESH_ADDR_IS_UNICAST(heartbeat.gateway_addr) == false)
    {
        // ask for gateway address if not assigned
        // send request to group address
        uint8_t random_time = (esp_random() % (11));
        const esp_timer_create_args_t gateway_timer_args = {
            .callback = &gateway_timer_callback,
            .name = "gateway-timer"};
        esp_timer_handle_t gateway_timer;
        ESP_ERROR_CHECK(esp_timer_create(&gateway_timer_args, &gateway_timer));
        ESP_ERROR_CHECK(esp_timer_start_once(gateway_timer, (uint64_t)random_time * 1000000));
    }
#endif
}