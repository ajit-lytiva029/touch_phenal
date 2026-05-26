/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef _BLE_MESH_REEVA_NVS_H_
#define _BLE_MESH_REEVA_NVS_H_

#include <stdint.h>
#include "esp_err.h"
#include "nvs_flash.h"

esp_err_t ble_mesh_nvs_open(nvs_handle_t *handle);

esp_err_t ble_mesh_nvs_store(nvs_handle_t handle, const char *key, const void *data, size_t length);

esp_err_t ble_mesh_nvs_get_length(nvs_handle_t handle, const char *key, size_t *length);

esp_err_t ble_mesh_nvs_restore(nvs_handle_t handle, const char *key, void *data, size_t length, bool *exist);

esp_err_t ble_mesh_nvs_erase(nvs_handle_t handle, const char *key);

#endif /* _BLE_MESH_REEVA_NVS_H_ */
