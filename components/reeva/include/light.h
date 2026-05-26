/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef LIGHT_H_
#define LIGHT_H_

#include "esp_err.h"
#include "ble_server.h"
#ifdef __cplusplus
extern "C"
{
#endif

// Smooth transition time
#define SMOOTH_TIMING 2 * 1000

#define DUTY MAX_DUTY / 1000

#define LEDC_LS_TIMER LEDC_TIMER_1
#define LEDC_LS_MODE  LEDC_LOW_SPEED_MODE

#if defined(DIMMER) || defined(CCT) || defined(CVCCT) || defined(COB_DIMMER)
#define TOTAL_CHANNEL 2
#define LEDC_LS_CH0_CHANNEL LEDC_CHANNEL_0
#define LEDC_LS_CH1_CHANNEL LEDC_CHANNEL_1
    typedef struct
    {
        uint16_t brightness;
        uint16_t color_temperature;
        uint8_t trans_time;
    } __attribute__((packed)) light_status_t;
    extern light_status_t light_status;
    esp_err_t reeva_led_write(uint16_t color_temperature, uint16_t brightness, uint8_t trans_time);
#elif defined(RGB)
#define TOTAL_CHANNEL 3
typedef struct
{
    uint16_t channel1;
    uint16_t channel2;
    uint16_t channel3;
} __attribute__((packed)) light_status_t;
extern light_status_t light_status;
esp_err_t reeva_led_write(uint16_t channel1, uint16_t channel2, uint16_t channel3);
void lytiva_set_rgb_fadetime();
#endif
    typedef struct
    {
        bool is_enabled;
        uint8_t minimum_brightness;
    } __attribute__((packed)) emegency_light_param_t;
    extern emegency_light_param_t emegency_light_param;
    esp_err_t led_app_start(uint8_t count);
    void light_blink_start(uint8_t time_sec);
    void light_info_store(void);
    void light_info_delete();
    void lytiva_set_cct(const int color_temperature, const int brightness, uint8_t trans_time, bool check, bool is_saved);
    void lytiva_set_rgb(uint8_t r, uint8_t g, uint8_t b, bool is_saved);

#ifdef __cplusplus
}
#endif

#endif // #ifndef LIGHT_H_