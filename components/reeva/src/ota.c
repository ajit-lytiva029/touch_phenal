/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#include <esp_log.h>
#include "esp_https_ota.h"
#include "cloud.h"

esp_err_t do_firmware_upgrade(const char *url)
{
    if (!url)
    {
        return ESP_FAIL;
    }
    esp_http_client_config_t config = {
        .url = url,
        //.cert_pem = (char *)mqtt_qkwik_com_start,
    };
    esp_https_ota_config_t ota_config = {
        .http_config = &config,
    };
    return esp_https_ota(&ota_config);
}