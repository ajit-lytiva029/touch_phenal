/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <esp_log.h>
#include <nvs_flash.h>
#include <esp_timer.h>
#include "reeva.h"
#include "cloud.h"
#include "device.h"
#include "ota.h"
#include "ble_server.h"
#include "light.h"

#define MAX_RESET_COUNT 5

static const char *TAG = "REEVA";
#define RESET_BLINK_TIME 20
#define MAX_RETRY 5
/* Signal Wi-Fi events on this event-group */
const int WIFI_CONNECTED_EVENT = BIT0;
static EventGroupHandle_t wifi_event_group;
static bool wifi_connected = false;
// OTA URL
char *ota_url = NULL;
// OTA Status
static uint8_t ota_status = 0xff;
// Destination address for reporting OTA Status
static uint16_t dest_addr = 0, ota_appidx = 0xffff, ota_netidx = 0xffff;
// Wifi on flag
static bool is_wifi_on = false;

/* Event handler for catching system events */
static void reeva_system_event_handler(void *arg, esp_event_base_t event_base,
                                       int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected with IP Address:" IPSTR, IP2STR(&event->ip_info.ip));
        wifi_connected = true;
        if (ota_status < OTA_FINISHED)
        {
            ota_status = WIFI_CONNECTED;
            send_ota_status(ota_status, dest_addr, ota_netidx, ota_appidx);
        }
        /* Signal main application to continue execution */
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_EVENT);
        if (dest_addr == 0)
        {
            reeva_mqtt_app_start();
        }
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        ESP_LOGI(TAG, "Disconnected. Connecting to the AP again...");
        if (ota_status < OTA_FINISHED)
        {
            ota_status = WIFI_DISCONNECTED;
        }
        esp_wifi_connect();
    }
}

// OTA Request Function
esp_err_t do_ota()
{
    if (ota_url != NULL && strcmp(ota_url, "") != 0)
    {
        ota_status = OTA_IN_PROGESS;
        char *deviceURL = NULL;
        asprintf(&deviceURL, "%s?pid=%x&vid=%x&cid=%s&product=%s", ota_url, BLE_PID, BLE_VID, COMPANY_NAME, PRODUCT_NAME);
        esp_err_t err = do_firmware_upgrade(deviceURL);
        free(deviceURL);
        if (err == ESP_OK)
        {
            ota_status = OTA_FINISHED;
            ESP_LOGI(TAG, "OTA FINISHED");
        }
        else
            return err;
    }
    return ESP_OK;
}

// Timer for Wifi Connected or not
static void wifi_not_connected_restart_timercb(void *timer)
{
    if (!wifi_connected)
    {
        ota_status = OTA_FAILED;
    }
}

// Get current ota status
uint8_t reeva_get_ota_status()
{
    return ota_status;
}

// Check if in wifi mode
bool reeva_is_wifi_on()
{
    return is_wifi_on;
}

// Task to send ota status every 3 seconds
static void reeva_send_ota_status_task(void *pvParameters)
{
    for (;;)
    {
        send_ota_status(ota_status, dest_addr, ota_netidx, ota_appidx);
        if (ota_status == OTA_FAILED || ota_status == OTA_FINISHED)
        {
            nvs_handle ota_handle = 0;
            esp_err_t err = nvs_open("ota_status", NVS_READWRITE, &ota_handle);
            if (err == ESP_OK)
            {
                nvs_set_u8(ota_handle, "last_status", ota_status);
                nvs_commit(ota_handle);
            }
            nvs_close(ota_handle);
            esp_restart();
        }
        vTaskDelay(3000 / portTICK_PERIOD_MS);
    }
    // Delete Task
    vTaskDelete(NULL);
}

void reeva_init(void)
{
    /* Initialize NVS partition */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // Check for reset count stored in NVS
    uint8_t rst_count = get_reset_count();
    if (rst_count >= MAX_RESET_COUNT)
    {
        // Turn On wifi and goes in OTA mode

        // Wifi on flag true
        is_wifi_on = true;
        /* Initialize TCP/IP and the event loop */
        ESP_ERROR_CHECK(esp_netif_init());
        ESP_ERROR_CHECK(esp_event_loop_create_default());

        /* Register event handler for Wi-Fi and IP related events */
        ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &reeva_system_event_handler, NULL));
        ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &reeva_system_event_handler, NULL));

        /* Initialize Wi-Fi */
        esp_netif_create_default_wifi_sta();
        // esp_netif_create_default_wifi_ap();
        wifi_event_group = xEventGroupCreate();
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));

        // Fetch OTA Data from NVS
        nvs_handle ota_handle = 0;
        esp_err_t err = nvs_open("ota_init", NVS_READWRITE, &ota_handle);
        bool exist = false;
        char *wifi_name = NULL;
        char *wifi_password = NULL;
        if (err == ESP_OK)
        {
            size_t required_size;
            // Get wifi ssid name
            err = nvs_get_str(ota_handle, "wifi_ssid", NULL, &required_size);
            wifi_name = malloc(required_size);
            err = nvs_get_str(ota_handle, "wifi_ssid", wifi_name, &required_size);
            if (err == ESP_ERR_NVS_NOT_FOUND)
            {
                exist = false;
            }
            else
            {
                exist = true;
                // get wifi password
                err = nvs_get_str(ota_handle, "wifi_password", NULL, &required_size);
                wifi_password = malloc(required_size);
                err = nvs_get_str(ota_handle, "wifi_password", wifi_password, &required_size);
                // Get ota url
                err = nvs_get_str(ota_handle, "ota_url", NULL, &required_size);
                ota_url = malloc(required_size);
                err = nvs_get_str(ota_handle, "ota_url", ota_url, &required_size);
                // Get destination address
                err = nvs_get_u16(ota_handle, "ota_dest", &dest_addr);
                // Get Net idx
                err = nvs_get_u16(ota_handle, "ota_netidx", &ota_netidx);
                // Get App idx
                err = nvs_get_u16(ota_handle, "ota_appidx", &ota_appidx);
                ESP_LOGI(TAG, "wifi_name-%s", wifi_name);
                ESP_LOGI(TAG, "wifi_password-%s", wifi_password);
                ESP_LOGI(TAG, "ota_url-%s", ota_url);
                ESP_LOGI(TAG, "Dest = 0x%04x", dest_addr);

                nvs_set_str(ota_handle, "wifi_ssid", "");
                nvs_commit(ota_handle);
                nvs_set_str(ota_handle, "wifi_password", "");
                nvs_commit(ota_handle);
                nvs_set_str(ota_handle, "ota_url", "");
                nvs_commit(ota_handle);
                nvs_set_u16(ota_handle, "ota_dest", 0);
                nvs_commit(ota_handle);
                nvs_set_u16(ota_handle, "ota_netidx", 0xffff);
                nvs_commit(ota_handle);
                nvs_set_u16(ota_handle, "ota_appidx", 0xffff);
                nvs_commit(ota_handle);
            }
        }
        nvs_close(ota_handle);

        // Wifi configuration structure
        wifi_config_t wifi_config = {
            .sta = {
                .pmf_cfg = {
                    .capable = true,
                    .required = false},
            },
        };

        // Check if wifi name is empty or null
        if (exist && wifi_name != NULL && strcmp(wifi_name, "") != 0)
        {
            memcpy(wifi_config.sta.ssid, wifi_name, strlen(wifi_name));
            memcpy(wifi_config.sta.password, wifi_password, strlen(wifi_password));
            // if wifi password is null, empty or wifi is OPEN Network
            if (wifi_password != NULL && strcmp(wifi_password, "") != 0)
            {
                wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
            }
            else
            {
                wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
            }
        }
        // if wifi name is NULL or Empty in NVS then connect to default wifi name and passwords
        else
        {
            memcpy(wifi_config.sta.ssid, "REEVA_BLE", strlen("REEVA_BLE"));
            memcpy(wifi_config.sta.password, "123456789", strlen("123456789"));
            wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        }
        ESP_LOGI(TAG, "%s-%s", wifi_config.sta.ssid, wifi_config.sta.password);
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());

        ESP_LOGI(TAG, "wifi_init_sta finished.");

        // Send Wifi connection start status
        ota_status = WIFI_CONNECTION_STARTED;
        send_ota_status(ota_status, dest_addr, ota_netidx, ota_appidx);

        // restart after 1 minutes if not connected with wifi
        const esp_timer_create_args_t wifi_timer_args = {
            .callback = &wifi_not_connected_restart_timercb,
            .name = "wifi-timer"};
        esp_timer_handle_t wifi_timer;
        ESP_ERROR_CHECK(esp_timer_create(&wifi_timer_args, &wifi_timer));
        ESP_ERROR_CHECK(esp_timer_start_once(wifi_timer, 1 * 60 * 1000000));

        // fetch data from nvs
        reeva_fetch_nvs_data();
        // led initialize
        led_app_start(rst_count);
        // ble initialize
        reeva_ble_init(rst_count);

        if (rst_count == 8)
        {
            nvs_handle reset_handle = 0;
            nvs_open("reset_count", NVS_READWRITE, &reset_handle);
            nvs_set_u8(reset_handle, "reset_count", 0);
            nvs_commit(reset_handle);
            nvs_close(reset_handle);
            // blink led for reset indication
            light_blink_start(RESET_BLINK_TIME);

            vTaskDelay(20000 / portTICK_PERIOD_MS);
            // if (wifi_connected == false)
            {
                // Clear data from nvs and erase flash
                reeva_clear_data();
                vTaskDelay(500 / portTICK_PERIOD_MS);
                esp_restart();
            }
        }

        // If ota request is received from App then start task to send ota status
        if (dest_addr > 0)
            xTaskCreate(reeva_send_ota_status_task, "reeva_send_ota_status_task", 4096, NULL, 5, NULL);

        // Wait for wifi connection event
        xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_EVENT, false, true, portMAX_DELAY);

        if (ota_url != NULL && strcmp(ota_url, "") != 0)
        {
            uint8_t retry = 0;
            // retry MAX_RETRY times after device connected with wifi
            while (do_ota() != ESP_OK && retry < MAX_RETRY)
            {
                // Change ota status to OTA retrying
                ota_status = OTA_RETRYING;
                vTaskDelay(5000 / portTICK_PERIOD_MS);
                retry++;
            }
            if (retry >= MAX_RETRY)
            {
                ota_status = OTA_FAILED;
            }
        }
    }
    else
    {
        // Get ota status(SUCCESS or FAIL) saved in NVS
        nvs_handle ota_handle = 0;
        esp_err_t err = nvs_open("ota_status", NVS_READWRITE, &ota_handle);
        if (err == ESP_OK)
        {
            uint8_t last_status = 0;
            nvs_get_u8(ota_handle, "last_status", &last_status);
            if (last_status > 0)
            {
                ota_status = last_status;
            }
            nvs_set_u8(ota_handle, "last_status", 0);
            nvs_commit(ota_handle);
        }
        nvs_close(ota_handle);
        // Wifi on flag false
        is_wifi_on = false;
        // fetch data from nvs
        reeva_fetch_nvs_data();
        // led initialize
        led_app_start(rst_count);
        // ble initialize
        reeva_ble_init(rst_count);
    }
}