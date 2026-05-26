/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef DEVICE_H_
#define DEVICE_H_

#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

    uint8_t get_reset_count();
    void set_wifi_on();
    void set_wifi_off();
    void set_prov_mode();
#ifdef __cplusplus
}
#endif

#endif // #ifndef DEVICE_H_