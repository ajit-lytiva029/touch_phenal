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
#include <freertos/timers.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include <esp_log.h>

#define RESET_ERASE_TIME 5

static const char *TAG = "RESET";

static void reset_count_erase_timercb(void *arg)
{
    nvs_handle handle = 0;
    uint8_t reset_count = 0;

    esp_err_t err = nvs_open("rst_count", NVS_READWRITE, &handle);

    if (err == ESP_OK)
    {
        // nvs_erase_key(handle, "reset_count");
        nvs_set_u8(handle, "reset_count", reset_count);
        ESP_LOGI(TAG, "Erasing Count .....");
        nvs_commit(handle);
        nvs_close(handle);
    }

    err = nvs_open("rst_count", NVS_READWRITE, &handle);
    nvs_get_u8(handle, "reset_count", &reset_count);
    if (reset_count > 0)
    {
        reset_count = 0;
        nvs_set_u8(handle, "reset_count", reset_count);
        nvs_commit(handle);
    }
    nvs_close(handle);
}

uint8_t get_reset_count()
{
    uint8_t reset_count = 0;

    nvs_handle reset_handle = 0;

    esp_err_t err = nvs_open("rst_count", NVS_READWRITE, &reset_handle);

    if (err == ESP_OK)
    {
        nvs_get_u8(reset_handle, "reset_count", &reset_count);

        esp_reset_reason_t reset_type = esp_reset_reason();

        ESP_LOGI(TAG, "REASON : %d ", reset_type);
        ESP_LOGI(TAG, "COUNT : %d ", reset_count);

        if (reset_type == ESP_RST_POWERON)
        {
            reset_count++;
        }

        nvs_set_u8(reset_handle, "reset_count", reset_count);
        nvs_commit(reset_handle);
        nvs_close(reset_handle);

        const esp_timer_create_args_t restart_timer_args = {
            .callback = &reset_count_erase_timercb,
            .name = "restart-timer"};
        esp_timer_handle_t reset_timer;
        ESP_ERROR_CHECK(esp_timer_create(&restart_timer_args, &reset_timer));
        ESP_ERROR_CHECK(esp_timer_start_once(reset_timer, RESET_ERASE_TIME * 1000000));

        return reset_count;
    }
    else
    {
        return reset_count;
    }
}

void set_prov_mode()
{
    nvs_handle reset_handle = 0;
    esp_err_t err = nvs_open("rst_count", NVS_READWRITE, &reset_handle);
    if (err == ESP_OK)
    {
        nvs_set_u8(reset_handle, "reset_count", 3);
        nvs_commit(reset_handle);
    }
    nvs_close(reset_handle);
}

// Set reset count to 20 to turn on wifi
void set_wifi_on()
{
    nvs_handle reset_handle = 0;
    esp_err_t err = nvs_open("rst_count", NVS_READWRITE, &reset_handle);
    if (err == ESP_OK)
    {
        nvs_set_u8(reset_handle, "reset_count", 20);
        nvs_commit(reset_handle);
    }
    nvs_close(reset_handle);
}

// Set reset count to 0 and erase wifi ota data
void set_wifi_off()
{
    nvs_handle reset_handle = 0;
    esp_err_t err = nvs_open("rst_count", NVS_READWRITE, &reset_handle);
    if (err == ESP_OK)
    {
        nvs_set_u8(reset_handle, "reset_count", 0);
        nvs_commit(reset_handle);
    }
    nvs_close(reset_handle);

    nvs_handle ota_handle = 0;
    err = nvs_open("ota_init", NVS_READWRITE, &ota_handle);
    if (err == ESP_OK)
    {
        nvs_set_str(ota_handle, "wifi_ssid", "");
        nvs_commit(ota_handle);
        nvs_set_str(ota_handle, "wifi_password", "");
        nvs_commit(ota_handle);
        nvs_set_str(ota_handle, "ota_url", "");
        nvs_commit(ota_handle);
        nvs_set_u16(ota_handle, "ota_dest", 0);
        nvs_commit(ota_handle);
    }
    nvs_close(ota_handle);
}