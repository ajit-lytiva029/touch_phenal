/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#ifndef DRIVER_CONF_H_
#define DRIVER_CONF_H_

#include "esp_err.h"
#include "ble_server.h"
#ifdef __cplusplus
extern "C"
{
#endif

#if defined(CONFIG_CCT100_WROOM3_2306)
// CONVERT to PWM
#define MAP_BRIGHT(X) ((X - (0)) * (1000 - 0) / (65535 - (0)) + 0)
#define MAP_TEMP(X) ((X - (800)) * (990 - 10) / (20000 - (800)) + 10)
// PWM to Model data
#define GET_BRIGHT(X) ((X - (0)) * (65535 - 0) / (1000 - (0)) + 0)
#define GET_TEMP(X) ((X - (10)) * (20000 - (800)) / (990 - 10) + 800)

#else

// CONVERT to PWM
#define MAP_BRIGHT(X) ((X - (0)) * (1000 - 0) / (65535 - (0)) + 0)
#define MAP_TEMP(X) ((X - (800)) * (1000 - 0) / (20000 - (800)) + 0)
// PWM to Model data
#define GET_BRIGHT(X) ((X - (0)) * (65535 - 0) / (1000 - (0)) + 0)
#define GET_TEMP(X) ((X - (0)) * (20000 - (800)) / (1000 - 0) + 800)

#endif

#if defined(CONFIG_CCT100) // ESP32C3F
    #define LEDC_LS_CH0_GPIO (3)
    #define LEDC_LS_CH1_GPIO (18)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_CVCCT) // ESP32C3F
    #define LEDC_LS_CH0_GPIO (3)
    #define LEDC_LS_CH1_GPIO (18)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER) // ESP32C3F
    #define LEDC_LS_CH0_GPIO (3)
    #define LEDC_LS_CH1_GPIO (18)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_COB) // ESP32C3F
    #define LEDC_LS_CH0_GPIO (3)
    #define LEDC_LS_CH1_GPIO (18)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_RGB) // ESP32C3F
    #define RGB_CH1 3
    #define RGB_CH2 18
    #define RGB_CH3 4

#elif defined(CONFIG_CCT100_WROOM3) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_CCT100_WROOM3_2306) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_CVCCT_WROOM3) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_WROOM3) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_COB_WROOM3_2306) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_DIMMER_COB_WROOM3) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_EMERGENCY_DIMMER_WROOM3) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_RGB_WROOM3) // WROOM3
    #define RGB_CH1 5
    #define RGB_CH2 4
    #define RGB_CH3 3

#elif defined(CONFIG_CCT100_WROOM1) // WROOM1
    #define LEDC_LS_CH0_GPIO (4)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_CVCCT_WROOM1) // WROOM1
    #define LEDC_LS_CH0_GPIO (4)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_WROOM1) // WROOM1
    #define LEDC_LS_CH0_GPIO (4)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_COB_WROOM1) // WROOM1
    #define LEDC_LS_CH0_GPIO (4)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000
 
#elif defined(CONFIG_RGB_WROOM1) // WROOM1
    #define RGB_CH1 4
    #define RGB_CH2 10
    #define RGB_CH3 5

#elif defined(CONFIG_CCT100_WROOM7) // WROOM7
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_DIMMER_WROOM7) // WRO0M7
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (10)
    #define MAX_DUTY 4095
    #define DUTY_RESOLUTION LEDC_TIMER_12_BIT
    #define PWM_FREQ 16000

#elif defined(CONFIG_0_10V_DRIVER) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_STREET_LIGHT_SLC) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_CCT100_WROOM3_MAGNETIC) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#elif defined(CONFIG_DIMMER_WROOM3_MAGNETIC) // WROOM3
    #define LEDC_LS_CH0_GPIO (5)
    #define LEDC_LS_CH1_GPIO (4)
    #define MAX_DUTY 8191
    #define DUTY_RESOLUTION LEDC_TIMER_13_BIT
    #define PWM_FREQ 1000

#endif

#ifdef __cplusplus
}
#endif

#endif // #ifndef DRIVER_CONF_H_