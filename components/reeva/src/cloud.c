/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>
#include <esp_mac.h>
#include <esp_log.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include "ble_server.h"
#include "mqtt_client.h"
#include "cloud.h"
#include "ota.h"

static const char *TAG = "LYT >>> CLOUD:";

static EventGroupHandle_t mqtt_event_group;
static QueueHandle_t mqtt_queue = NULL;
static SemaphoreHandle_t mqtt_connect_handle = NULL;

const static int REEVA_MQTT_CONNECTED = BIT0;
const static int REEVA_MQTT_DATA_AVAILABLE = BIT1;

static bool mqtt_connect_flag = false;
static bool mqtt_start_flag = false;

static esp_mqtt_client_handle_t client = NULL;

char *mac_hex2str(const uint8_t *mac_hex, char *mac_str)
{
    sprintf(mac_str, "%02x%02x%02x%02x%02x%02x", MAC2STR(mac_hex));
    return mac_str;
}

char *get_mac_addr(char *mac_str)
{
    uint8_t mac[6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_BT));
    mac_hex2str(mac, mac_str);
    return strupr(mac_str);
}

static esp_err_t mqtt_send_info(esp_mqtt_client_handle_t client)
{
    char *info_str = NULL;
    char *info_msg = NULL;
    char mac_str[13] = {0};
    wifi_ap_record_t ap_info;
    esp_wifi_sta_get_ap_info(&ap_info);
    // Build Topic String
    asprintf(&info_str, "%s/%s/%s/E/INFO", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));
    asprintf(&info_msg, "%x,%x,%s,%s,%s,%d", BLE_PID, BLE_VID, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str), ap_info.ssid, ap_info.rssi);
    // Publish MQTT message to cloud
    if (client != NULL)
    {
        esp_mqtt_client_publish(client, info_str, info_msg, 0, 0, 0);
    }

    // Free buffer
    free(info_str);
    free(info_msg);

    return ESP_OK;
}

static esp_err_t mqtt_send_status(esp_mqtt_client_handle_t client)
{
    char *status_str = NULL;
    char mac_str[13] = {0};

    // Build Topic String
    asprintf(&status_str, "%s/%s/%s/E/STATUS", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));

    // Publish MQTT message to cloud
    if (client != NULL)
    {
        esp_mqtt_client_publish(client, status_str, "INSV", 0, 0, 0);
    }

    // Free buffer
    free(status_str);

    return ESP_OK;
}

static esp_err_t mqtt_send_offline_status(esp_mqtt_client_handle_t client)
{
    char *status_str = NULL;
    char mac_str[13] = {0};

    // Build Topic String
    asprintf(&status_str, "%s/%s/%s/E/STATUS", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));

    // Publish MQTT message to cloud
    if (client != NULL)
    {
        esp_mqtt_client_publish(client, status_str, "OFFL", 0, 0, 0);
    }

    // Free buffer
    free(status_str);

    return ESP_OK;
}

static esp_err_t mqtt_subscribe_topics(esp_mqtt_client_handle_t client)
{
    char *sub1_str = NULL;
    char *sub2_str = NULL;
    char *sub3_str = NULL;
    char *sub4_str = NULL;
    char *sub5_str = NULL;

    char mac_str[13] = {0};

    asprintf(&sub1_str, "%s/%s/%s/C/+", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));
    asprintf(&sub2_str, "%s/%s/%s/F/+", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));
    asprintf(&sub3_str, "%s/%s/%s/S/+", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));
    asprintf(&sub4_str, "%s/%s/%s/M/+", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));
    asprintf(&sub5_str, "%s/%s/%s/Q/+", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mac_str));

    if (client != NULL)
    {
        esp_mqtt_client_subscribe(client, sub1_str, 0);
        esp_mqtt_client_subscribe(client, sub2_str, 0);
        esp_mqtt_client_subscribe(client, sub3_str, 0);
        esp_mqtt_client_subscribe(client, sub4_str, 0);
        esp_mqtt_client_subscribe(client, sub5_str, 0);
    }

    free(sub1_str);
    free(sub2_str);
    free(sub3_str);
    free(sub4_str);
    free(sub5_str);

    return ESP_OK;
}
/**
 *  MQTT Message Receiver
 */

static void reeva_cloud_recv_handle(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;

    mqtt_queue_data_t *mqtt_data = NULL;

    switch (event->event_id)
    {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "CONNECTED");
        xSemaphoreGive(mqtt_connect_handle);
        xEventGroupSetBits(mqtt_event_group, REEVA_MQTT_CONNECTED);

        mqtt_connect_flag = true;
        mqtt_subscribe_topics(client);
        mqtt_send_status(client);
        break;

    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "DISCONNECTED");
        mqtt_connect_flag = false;
        xEventGroupClearBits(mqtt_event_group, REEVA_MQTT_CONNECTED);
        break;

    case MQTT_EVENT_SUBSCRIBED:
        break;

    case MQTT_EVENT_UNSUBSCRIBED:
        break;

    case MQTT_EVENT_PUBLISHED:
        break;

    case MQTT_EVENT_DATA:

        // Set MQTT Data Available Event for unblocking the recieving task
        xEventGroupSetBits(mqtt_event_group, REEVA_MQTT_DATA_AVAILABLE);

        // Allocate buffer for Queue data
        mqtt_data = (mqtt_queue_data_t *)malloc(sizeof(mqtt_queue_data_t));

        if (mqtt_data != NULL)
        {
            // Clear buffer
            memset(mqtt_data, 0, sizeof(mqtt_queue_data_t));
            // Copy topic
            memcpy(mqtt_data->topic, event->topic, event->topic_len);
            mqtt_data->topic[event->topic_len] = '\0';
            // Copy message
            memcpy(mqtt_data->message, event->data, event->data_len);
            mqtt_data->message[event->data_len] = '\0';

            // Send data to MQTT Queue
            if (mqtt_queue != NULL)
            {
                if (xQueueOverwrite(mqtt_queue, mqtt_data) != pdPASS)
                {
                    ESP_LOGD(TAG, "MQTT DATA SEND QUEUE FAILED ...");
                }
            }

            // Free buffer
            free(mqtt_data);
        }
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGI(TAG, "MQTT_EVENT_ERROR");
        break;
    case MQTT_EVENT_ANY:
        break;
    case MQTT_EVENT_BEFORE_CONNECT:
        break;
    case MQTT_EVENT_DELETED:
        break;
    case MQTT_USER_EVENT:
        break;
    }
}

static esp_err_t mqtt_message_parser(char *topic, char *message)
{
    uint8_t i = 0;

    char params[MAX_TOPIC_PARAMS][MAX_TOPIC_PARAMS_SIZE];

    if (topic != NULL)
    {
        char *token = strtok(topic, "/");
        while (token != NULL)
        {
            strcpy(params[i], token);
            ESP_LOGD(TAG, "PARAMS : %s", params[i]);
            token = strtok(NULL, "/");
            i++;
        }
        free(token);
    }

    char pfx = params[3][0];
    char *command = params[4];
    switch (pfx)
    {
    case 'C':
        
        break;

    case 'M':
        if (strcmp("RESET", command) == 0)
        {
            // Stop MQTT Client if started
            if (mqtt_connect_flag)
            {
                mqtt_app_stop();
            }

            // Restart WiFi Module
            esp_restart();
        }
        else if (strcmp("RECFG", command) == 0)
        {
            // Stop MQTT Client if started
            if (mqtt_connect_flag)
            {
                mqtt_app_stop();
            }

            // Erase default NVS partition
            nvs_flash_erase();

            // Restart WiFi Module
            esp_restart();
        }
        break;

    case 'S':
        
        break;

    case 'Q':
        if (strcmp("STATUS", command) == 0)
        {
            if (client != NULL)
            {
                mqtt_send_status(client);
            }
        }
        else if (strcmp("INFO", command) == 0)
        {
            if (client != NULL)
            {
                mqtt_send_info(client);
            }
        }
        break;

    case 'F':
        ESP_LOGI(TAG, "Firmware Upgrade: Start ");

        mqtt_send_offline_status(client);

        // Stop MQTT CLIENT to free up heap for an upgrade process
        mqtt_app_stop();

        // Firmware Upgrade Start
        // To be fixed :  Message Must be URL & Upgrade status
        if (strlen(message) > 0)
        {
            do_firmware_upgrade(message);
        }

        ESP_LOGI(TAG, "Firmware Upgrade: Finished ");

        ESP_LOGI(TAG, "RESTART");
        // Restart devices after successful upgrade
        esp_restart();

        break;

    default:
        break;
    }
    return ESP_OK;
}

static void reeva_smart_light_send_task(void *pvParameters)
{
    mqtt_queue_data_t *mqtt_data = (mqtt_queue_data_t *)malloc(sizeof(mqtt_queue_data_t));

    for (;;)
    {
        xEventGroupWaitBits(mqtt_event_group, REEVA_MQTT_DATA_AVAILABLE, pdTRUE, pdFALSE, portMAX_DELAY);
        memset(mqtt_data, 0, sizeof(mqtt_queue_data_t));
        if (xQueueReceive(mqtt_queue, mqtt_data, portMAX_DELAY) == pdPASS)
        {
            ESP_LOGI(TAG, "Topic: %s", mqtt_data->topic);
            ESP_LOGI(TAG, "Message: %s", mqtt_data->message);
            mqtt_message_parser(mqtt_data->topic, mqtt_data->message);
        }
    }
    free(mqtt_data);
    vTaskDelete(NULL);
}

esp_err_t reeva_mqtt_app_start(void)
{
    if (mqtt_start_flag)
    {
        return ESP_FAIL;
    }

    mqtt_event_group = xEventGroupCreate();
    mqtt_start_flag = true;
    mqtt_connect_handle = xSemaphoreCreateBinary();
    mqtt_queue = xQueueCreate(1, sizeof(mqtt_queue_data_t));

    if (mqtt_queue == NULL)
    {
        return ESP_FAIL;
    }

    char mqtt_client_id[13] = {0};
    char *lwp_str = NULL;

    asprintf(&lwp_str, "%s/%s/%s/E/STATUS", CONFIG_REEVA_APP_PREFIX, CONFIG_REEVA_CLIENT_ID, get_mac_addr(mqtt_client_id));

    const esp_mqtt_client_config_t mqtt_cfg = {
        .broker = {
            .address.uri = CONFIG_REEVA_MQTT_URL,
            .verification.certificate = (const char *)mqtt_qkwik_com_start},
        .session = {
            .last_will.topic = lwp_str,
            .last_will.msg = "OFFL",
            .last_will.qos = 0,
            .last_will.msg_len = 5,
            .keepalive = 30,
        },
        .credentials = {
            .client_id = get_mac_addr(mqtt_client_id),
        },
    };
    client = esp_mqtt_client_init(&mqtt_cfg);

    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, reeva_cloud_recv_handle, NULL);

    xEventGroupClearBits(mqtt_event_group, REEVA_MQTT_CONNECTED);
    xEventGroupClearBits(mqtt_event_group, REEVA_MQTT_DATA_AVAILABLE);

    esp_mqtt_client_start(client);

    xSemaphoreTake(mqtt_connect_handle, portMAX_DELAY);

    xTaskCreate(reeva_smart_light_send_task, "light_send_task", 4096, NULL, 6, NULL);

    return ESP_OK;
}

esp_err_t mqtt_app_stop()
{
    if (!mqtt_start_flag)
    {
        return ESP_FAIL;
    }

    mqtt_connect_flag = false;
    mqtt_start_flag = false;
    mqtt_queue_data_t q_data = {0x0};

    if (uxQueueMessagesWaiting(mqtt_queue))
    {
        xQueueReceive(mqtt_queue, (void *)&q_data, (TickType_t)0);
    }

    vQueueDelete(mqtt_queue);
    mqtt_queue = NULL;

    vSemaphoreDelete(mqtt_connect_handle);
    mqtt_connect_handle = NULL;

    esp_mqtt_client_stop(client);
    esp_mqtt_client_destroy(client);
    client = NULL;

    return ESP_OK;
}
