/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef CLOUD_H_
#define CLOUD_H_

#include "esp_err.h"

#define REEVA_PRODUCT_ID "RTSXX"
#define REEVA_FIRMWARE_VERSION "0.3"

#define REEVA_MAX_MQTT_TOPIC_SIZE 64
#define REEVA_MAX_MQTT_MESSAGE_SIZE 150

#define MAX_TOPIC_PARAMS 5
#define MAX_TOPIC_PARAMS_SIZE 15

extern const uint8_t mqtt_qkwik_com_start[] asm("_binary_mqtt_qkwik_com_pem_start");
extern const uint8_t mqtt_qkwik_com_end[] asm("_binary_mqtt_qkwik_com_pem_end");

typedef struct
{
    char topic[REEVA_MAX_MQTT_TOPIC_SIZE];
    char message[REEVA_MAX_MQTT_MESSAGE_SIZE]; /**< Received data */
} mqtt_queue_data_t;

#ifdef __cplusplus
extern "C"
{
#endif

    esp_err_t reeva_mqtt_app_start(void);
    esp_err_t mqtt_app_stop(void);

#ifdef __cplusplus
}
#endif

#endif // #ifndef CLOUD_H_