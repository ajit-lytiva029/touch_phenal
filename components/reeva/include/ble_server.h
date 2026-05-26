/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef BLE_SERVER_H_
#define BLE_SERVER_H_

#ifdef __cplusplus
extern "C"
{
#endif

#define BLE_VID 0x0270

#define C1 "BLE_"

#if defined(CONFIG_BASIC)
#define UUID_PREFIX2 0xCC
#elif defined(CONFIG_STANDARD)
#define UUID_PREFIX2 0xBB
#elif defined(CONFIG_PREMIUM)
#define UUID_PREFIX2 0xAA
#endif

#if defined(CONFIG_LYTIVA) || defined(CONFIG_ALLIEE) || defined(CONFIG_LUMIFIC) || defined(CONFIG_LUMIQ) || defined(CONFIG_OLD_LYTIVA)
    #if defined(CONFIG_LYTIVA)
        #define BRAND_NAME "LYT"
        #define COMPANY_NAME "LYTIVA"
        #define UUID_PREFIX1 0x12
    #elif defined(CONFIG_ALLIEE)
        #define BRAND_NAME "ALE"
        #define COMPANY_NAME "ALLIEE"
        #define UUID_PREFIX1 0x16
    #elif defined(CONFIG_LUMIFIC)
        #define UUID_PREFIX1 0x21
        #define BRAND_NAME "LFC"
        #define COMPANY_NAME "LUMIFIC"
    #elif defined(CONFIG_LUMIQ)
        #define UUID_PREFIX1 0x20
        #define BRAND_NAME "LMQ"
        #define COMPANY_NAME "LUMIQ"
    #elif defined(CONFIG_OLD_LYTIVA)
        #define BRAND_NAME "LYT"
        #define COMPANY_NAME "LYT"
        #define UUID_PREFIX1 0xBB
        #define LIVE_STATUS 1
    #endif

    #if defined(CONFIG_CCT100)
        #define PRODUCT_NAME "CCT"
        #define BLE_PID 0x1015
        #define SHORT_NAME "LC"
        #define CCT 1

    #elif defined(CONFIG_CVCCT)
        #define PRODUCT_NAME "CVCCT"
        #define BLE_PID 0x1045
        #define SHORT_NAME "LC"
        #define CVCCT 1

    #elif defined(CONFIG_DIMMER)
        #define PRODUCT_NAME "LD1"
        #define BLE_PID 0x1013
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_DIMMER_COB)
        #define PRODUCT_NAME "LD2"
        #define BLE_PID 0x1046
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1

    #elif defined(CONFIG_RGB)
        #define PRODUCT_NAME "LR"
        #define BLE_PID 0x1014
        #define SHORT_NAME "LR"
        #define RGB 1

    #elif defined(CONFIG_CCT100_WROOM3)
        #define PRODUCT_NAME "CCT2"
        #define BLE_PID 0x1059
        #define SHORT_NAME "LC"
        #define CCT 1

    #elif defined(CONFIG_CCT100_WROOM3_2306)
        #define PRODUCT_NAME "CCT5"
        #define BLE_PID 0xB050
        #define SHORT_NAME "LC"
        #define CVCCT 1

    #elif defined(CONFIG_CVCCT_WROOM3)
        #define PRODUCT_NAME "CVCCT2"
        #define BLE_PID 0x1063
        #define SHORT_NAME "LC"
        #define CVCCT 1

    #elif defined(CONFIG_DIMMER_WROOM3)
        #define PRODUCT_NAME "LD3"
        #define BLE_PID 0x1064
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_DIMMER_COB_WROOM3_2306)
        #define PRODUCT_NAME "LD8"
        #define BLE_PID 0xB051
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_EMERGENCY_DIMMER_WROOM3)
        #define PRODUCT_NAME "LD11"
        #define BLE_PID 0xB056
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_DIMMER_COB_WROOM3)
        #define PRODUCT_NAME "LD4"
        #define BLE_PID 0x1058
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1

    #elif defined(CONFIG_RGB_WROOM3)
        #define PRODUCT_NAME "LR2"
        #define BLE_PID 0x1069
        #define SHORT_NAME "LR"
        #define RGB 1

    #elif defined(CONFIG_CCT100_WROOM1)
        #define PRODUCT_NAME "CCT3"
        #define BLE_PID 0x1066
        #define SHORT_NAME "LC"
        #define CCT 1

    #elif defined(CONFIG_CVCCT_WROOM1)
        #define PRODUCT_NAME "CVCCT3"
        #define BLE_PID 0x1067
        #define SHORT_NAME "LC"
        #define CVCCT 1

    #elif defined(CONFIG_DIMMER_WROOM1)
        #define PRODUCT_NAME "LD5"
        #define BLE_PID 0x1068
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_DIMMER_COB_WROOM1)
        #define PRODUCT_NAME "LD6"
        #define BLE_PID 0x1065
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1

    #elif defined(CONFIG_RGB_WROOM1)
        #define PRODUCT_NAME "LR3"
        #define BLE_PID 0x1070
        #define SHORT_NAME "LR"
        #define RGB 1

    #elif defined(CONFIG_CCT100_WROOM7)
        #define PRODUCT_NAME "CCT4"
        #define BLE_PID 0x1057
        #define SHORT_NAME "LC"
        #define CVCCT 1

    #elif defined(CONFIG_DIMMER_WROOM7)
        #define PRODUCT_NAME "LD7"
        #define BLE_PID 0x1056
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_0_10V_DRIVER)
        #define PRODUCT_NAME "LD9"
        #define BLE_PID 0xB052
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1

    #elif defined(CONFIG_STREET_LIGHT_SLC)
        #define PRODUCT_NAME "LD12"
        #define BLE_PID 0xB060
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1

    #elif defined(CONFIG_CCT100_WROOM3_MAGNETIC)
        #define PRODUCT_NAME "CCT6"
        #define BLE_PID 0xB053
        #define SHORT_NAME "LC"
        #define CVCCT 1
    
    #elif defined(CONFIG_DIMMER_WROOM3_MAGNETIC)
        #define PRODUCT_NAME "LD10"
        #define BLE_PID 0xB054
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #endif
#elif defined(CONFIG_BAJAJ)
    #define BRAND_NAME "BAJ"
    #define COMPANY_NAME "BAJAJ"
    #define UUID_PREFIX1 0xBA

    #if defined(CONFIG_CCT100_WROOM3)
        #define PRODUCT_NAME "HCL2"
        #define BLE_PID 0x1042
        #define SHORT_NAME "LH"
        #define CCT 1

    #elif defined(CONFIG_DIMMER_WROOM3)
        #define PRODUCT_NAME "LD3"
        #define BLE_PID 0x1064
        #define SHORT_NAME "LD"
        #define DIMMER 1

    #elif defined(CONFIG_DIMMER_COB_WROOM3)
        #define PRODUCT_NAME "LD4"
        #define BLE_PID 0x1058
        #define SHORT_NAME "LD"
        #define COB_DIMMER 1
    #endif
#endif

#define CONFIG_REEVA_CLIENT_ID C1 COMPANY_NAME "_" PRODUCT_NAME

#define ESP_BLE_MESH_VND_MODEL_ID_SERVER1 0x2001
#define ESP_BLE_MESH_VND_MODEL_ID_SERVER2 0x2015

#define ESP_BLE_MESH_VND_MODEL_OP_OTA_INIT ESP_BLE_MESH_MODEL_OP_3(0x03, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_OTA_ACK ESP_BLE_MESH_MODEL_OP_3(0x04, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_OTA_GET_STATUS ESP_BLE_MESH_MODEL_OP_3(0x09, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_OTA_ABORT ESP_BLE_MESH_MODEL_OP_3(0x10, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO ESP_BLE_MESH_MODEL_OP_3(0x05, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_DEVICE_INFO_ACK ESP_BLE_MESH_MODEL_OP_3(0x06, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS ESP_BLE_MESH_MODEL_OP_3(0x07, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_GET_DEVICE_STATUS_ACK ESP_BLE_MESH_MODEL_OP_3(0x08, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_DEVICE_RESTART ESP_BLE_MESH_MODEL_OP_3(0x13, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_MANUAL_OPERATION ESP_BLE_MESH_MODEL_OP_3(0x1c, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_WATT_SET_GET ESP_BLE_MESH_MODEL_OP_3(0x0c, CID_REEVA)

#define ESP_BLE_MESH_VND_MODEL_OP_PROXY_SET ESP_BLE_MESH_MODEL_OP_3(0x21, CID_REEVA)

#define ESP_BLE_MESH_VND_MODEL_OP_SETGET_DEFAULT_ON_LEVEL ESP_BLE_MESH_MODEL_OP_3(0x24, CID_REEVA)

#define ESP_BLE_MESH_VND_MODEL_OP_SET_HEARTBEAT_TIME_INT ESP_BLE_MESH_MODEL_OP_3(0x34, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_GET_HEARTBEAT_TIME_INT ESP_BLE_MESH_MODEL_OP_3(0x35, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_SEND_HEARTBEAT ESP_BLE_MESH_MODEL_OP_3(0x36, CID_REEVA)

#define ESP_BLE_MESH_VND_MODEL_OP_SET_NET_AND_APP_KEY ESP_BLE_MESH_MODEL_OP_3(0x37, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_SET_SCENE_VALUE ESP_BLE_MESH_MODEL_OP_3(0x3f, CID_REEVA)
#define ESP_BLE_MESH_VND_MODEL_OP_SEND_GATEWAY_ADDR_IN_NETWORK ESP_BLE_MESH_MODEL_OP_3(0x3d, CID_REEVA)

#define ESP_BLE_MESH_VND_MODEL_OP_REEVA_VENDOR_MESSAGE ESP_BLE_MESH_MODEL_OP_3(0x27, CID_REEVA)

#define POWER_ON_START          0x0003
#define IDENTIFY_LIGHT          0x0004
#define SET_MINIMUM_BRIGHT      0x0005
#define COLOR_SPECTRUM          0x0010
#define FADE_TIME               0x0024
#define EMERGENCY_SETTINGS      0x002e
#define SEND_EMERGENCY_SIGNAL   0x002f
#define CCT_COLOR_REVERSED      0x003A
#define READ_ENERGY_DATA        0x0041

    typedef enum
    {
        OTA_PROCESS_STARTED = 0,
        WIFI_CONNECTION_STARTED,
        WIFI_CONNECTED,
        WIFI_DISCONNECTED,
        OTA_IN_PROGESS,
        OTA_RETRYING,
        OTA_FINISHED,
        OTA_FAILED,
        OTA_ABORT,
    } reeva_ota_states;

    typedef struct
    {
        uint16_t group_address;
        uint8_t hours;
        uint8_t minutes;
        uint16_t lightness;
        uint16_t temperature;
        uint8_t trans_time;
    } preset_recv_data_t;

    void reeva_ble_init(uint8_t);
    void reeva_fetch_nvs_data(void);
    void send_ota_status(uint8_t flag, uint16_t address, uint16_t ota_netidx, uint16_t ota_appidx);
    void reeva_clear_data();
    void ble_add_queue_data(uint8_t node);
    bool reeva_ble_check_emergency_mode();

#ifdef __cplusplus
}
#endif

#endif // #ifndef BLE_SERVER_H_