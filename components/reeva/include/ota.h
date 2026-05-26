/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef OTA_H_
#define OTA_H_

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

 esp_err_t do_firmware_upgrade(const char *url);


#ifdef __cplusplus
}
#endif

#endif // #ifndef OTA_H_