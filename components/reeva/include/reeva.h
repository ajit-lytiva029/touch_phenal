/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef REEVA_H_
#define REEVA_H_
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C"
{
#endif

    void reeva_init(void);
    uint8_t reeva_get_ota_status();
    bool reeva_is_wifi_on();
#ifdef __cplusplus
}
#endif

#endif // #ifndef REEVA_H_