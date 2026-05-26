/*---------------------------------------------------------------------------------------------------------*/
/*                                                                                                         */
/* Copyright(c) 2017 - 2022 Convasys Technologies Private Limited. All rights reserved.                    */
/*                                                                                                         */
/*---------------------------------------------------------------------------------------------------------*/
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include "driver/ledc.h"
#include "driver/gpio.h"
#include <ble_mesh_reeva_nvs.h>
#include <light_driver.h>
#include "light.h"
#include "reeva.h"
#include "driver_conf.h"
#include "ble_server.h"
// NVS Handle for saving light pwm data
nvs_handle_t LYT_NVS_HANDLE;
#define NVS_KEY "LIGHT_DATA"
#define TAG "LIGHT"
light_status_t light_status = {1000, 1000, 2};
emegency_light_param_t emegency_light_param = {0, 0};
ledc_channel_config_t ledc_channel[TOTAL_CHANNEL];

static QueueHandle_t led_rx_queue = NULL;
extern uint8_t smooth_start, fade_time;
#if defined(DIMMER) || defined(COB_DIMMER)
extern uint8_t default_on_level, operating_max_percent, minimum_brightness;
#elif defined(CCT) || defined(CVCCT)
extern uint8_t default_on_level, default_color, operating_max_percent, minimum_brightness, cct_color_reversed;
#elif defined(RGB)
extern uint8_t default_r, default_g, default_b;
#endif

#if defined(CONFIG_0_10V_DRIVER) || defined(CONFIG_STREET_LIGHT_SLC)
#define RELAY 1 // RELAY of 0-10V Driver
#define GPIO_OUTPUT_PIN_SEL (1ULL << RELAY)
#endif

void light_info_delete()
{
    ble_mesh_nvs_erase(LYT_NVS_HANDLE, NVS_KEY);
}

// Store Light Configuration
void light_info_store(void)
{
    ble_mesh_nvs_store(LYT_NVS_HANDLE, NVS_KEY, &light_status, sizeof(light_status));
}

// Restore Light Configuration
static void light_info_restore(void)
{
    esp_err_t err = ESP_OK;
    bool exist = false;

    err = ble_mesh_nvs_restore(LYT_NVS_HANDLE, NVS_KEY, &light_status, sizeof(light_status), &exist);
    if (err != ESP_OK)
    {
        return;
    }

    if (exist)
    {
        ESP_LOGI(TAG, "Restored...");
    }
}

static TaskHandle_t light_blink_task_handle = NULL;
/**
 * @brief Light blink task for blinking
 */
static void light_blink_task_callback(void *arg)
{
    uint8_t count = (uint8_t)(uintptr_t)arg;
    ESP_LOGI(TAG, "%s- %d", __func__, count);
#if defined(CCT) || defined(COB_DIMMER)
    // uint8_t index = 1;
    uint16_t brightness = light_status.brightness, temperature = light_status.color_temperature;
#elif defined(CVCCT) || defined(DIMMER)
    // uint8_t index = 0;
    uint16_t brightness = light_status.brightness, temperature = light_status.color_temperature;
#elif defined(RGB)
    uint8_t r = light_status.channel1, g = light_status.channel2, b = light_status.channel3;
    light_driver_config(0, 10);
#endif
    for (uint8_t i = 0; i < count; i++)
    {
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
        lytiva_set_cct(temperature, 0, 0, true, false);
        // ledc_set_fade_time_and_start(ledc_channel[index].speed_mode, ledc_channel[index].channel, 0 * DUTY, 0, LEDC_FADE_NO_WAIT);
        vTaskDelay(500 / portTICK_PERIOD_MS);

        lytiva_set_cct(temperature, brightness, 0, true, false);
        // ledc_set_fade_time_and_start(ledc_channel[index].speed_mode, ledc_channel[index].channel, 500 * DUTY, 0, LEDC_FADE_NO_WAIT);
        vTaskDelay(500 / portTICK_PERIOD_MS);
#elif defined(RGB)
        lytiva_set_rgb(0, 0, 0, false);
        vTaskDelay(500 / portTICK_PERIOD_MS);
        lytiva_set_rgb(r, g, b, false);
        vTaskDelay(500 / portTICK_PERIOD_MS);
#endif
    }
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    lytiva_set_cct(temperature, brightness, 1, true, false);
    // ledc_set_fade_time_and_start(ledc_channel[index].speed_mode, ledc_channel[index].channel, 1000 * DUTY, 1000, LEDC_FADE_NO_WAIT);
#elif defined(RGB)
    light_driver_config(fade_time * 1000, 10);
    lytiva_set_rgb(r, g, b, false);
#endif
    light_blink_task_handle = NULL; // Reset the task handle
    vTaskDelete(NULL);
}

/**
 * @brief Light blink start
 */
void light_blink_start(uint8_t time_sec)
{
    static uint8_t blink_count = 0;
    blink_count = time_sec;
    // Stop any existing blink task
    if (light_blink_task_handle != NULL)
    {
        vTaskDelete(light_blink_task_handle);
        light_blink_task_handle = NULL;
    }
    xTaskCreate(light_blink_task_callback, "light_blink_task", 2048,
                (void *)(uintptr_t)blink_count, // pass count as param
                5, &light_blink_task_handle);
}
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
static inline uint16_t light_map_min_max_brightness(int brightness)
{
    // NewValue = (((OldValue - OldMin) * (NewMax - NewMin)) / (OldMax - OldMin)) + NewMin
    return ((brightness - (1)) * (1000 - (minimum_brightness * 10)) / (1000 - (1)) + (minimum_brightness * 10));
}

#if defined(CCT) || defined(COB_DIMMER)
/**
 * @brief Set color-temperature PWM in CCT
 *
 * Parameter name = int color_temperature
 * Parameter range (0,1000)
 *
 * @return void
 */
void light_driver_set_color_temp(int color_temperature, uint8_t trans_time)
{
    if (color_temperature != light_status.color_temperature)
    {
        int16_t diff = color_temperature - light_status.color_temperature;
        diff = (diff < 0) ? -diff : diff;
        diff = diff / 10;
        uint8_t fade = trans_time * diff / 10;
        uint16_t color = color_temperature;
#if defined(CCT)
        if (cct_color_reversed == 1)
        {
            color = 1000 - color_temperature; // Reverse the color temperature if needed
        }
#endif
        ledc_set_fade_time_and_start(ledc_channel[0].speed_mode, ledc_channel[0].channel,
                                     color * DUTY, fade * 1000, LEDC_FADE_NO_WAIT);
        light_status.color_temperature = color_temperature;
    }
}

/**
 * @brief Set brightness PWM in CCT
 *
 * Parameter name = int brightness
 * Parameter range (0,1000)
 *
 * @return void
 */
void light_driver_set_bright(int brightness, uint8_t trans_time, bool check)
{
    if (check || brightness != light_status.brightness)
    {
#if defined(CONFIG_0_10V_DRIVER) || defined(CONFIG_STREET_LIGHT_SLC)
        if (brightness == 0)
        {
            gpio_set_level(RELAY, 0);
        }
        else
        {
            gpio_set_level(RELAY, 1);
        }
#endif
        int16_t diff = brightness - light_status.brightness;
        diff = (diff < 0) ? -diff : diff;
        diff = diff / 10;
        uint8_t fade = trans_time * diff / 10;
        uint16_t duty = 0;
        if (minimum_brightness == 1 || brightness == 0)
            duty = round(brightness * DUTY * operating_max_percent / 100.0);
        else if (minimum_brightness > 1)
        {
            duty = round(light_map_min_max_brightness(brightness) * DUTY * operating_max_percent / 100.0);
        }
        ledc_set_fade_time_and_start(ledc_channel[1].speed_mode, ledc_channel[1].channel,
                                     duty, fade * 1000, LEDC_FADE_NO_WAIT);
        light_status.brightness = brightness;
    }
}
#endif
/**
 * @brief Set PWM in CCT
 *
 * Parameter name = int color_temperature and int brightness
 * Parameter range (0,1000) in both
 *
 * @return void
 */
void lytiva_set_cct(const int color_temperature, int brightness, uint8_t trans_time, bool check, bool is_saved)
{
    ESP_LOGI(TAG,"fading time is %u",trans_time);
    if (emegency_light_param.is_enabled)
    {
        ESP_LOGI(TAG,"value of minimum brightness %d",emegency_light_param.minimum_brightness);
        if (brightness < (emegency_light_param.minimum_brightness * 10))
        {
            if (brightness == 0)
                brightness = 1000;
            else
                brightness = emegency_light_param.minimum_brightness * 10;
        }
    }
    ESP_LOGI(TAG, "color_temperature = %d, brightness = %d", color_temperature, brightness);
#if defined(CCT) || defined(COB_DIMMER)
    light_driver_set_color_temp(color_temperature, trans_time);
    light_driver_set_bright(brightness, trans_time, check);
#elif defined(CVCCT) || defined(DIMMER)
    if (check || brightness != light_status.brightness || color_temperature != light_status.color_temperature)
    {
        static int prev_channel1 = 0, prev_channel2 = 0;
        if (brightness == 0)
            brightness = 0;
        else if (minimum_brightness > 1)
        {
            brightness = light_map_min_max_brightness(brightness);
        }
        uint16_t color = color_temperature;
#if defined(CVCCT)
        if (cct_color_reversed == 1)
        {
            color = 1000 - color_temperature; // Reverse the color temperature if needed
        }
#endif
        int channel1 = color * brightness / 1000;
        int channel2 = ((1000 - color) * brightness / 1000);
        int diff1 = (channel1 - prev_channel1) / 10;
        int diff2 = (channel2 - prev_channel2) / 10;
        diff1 = (diff1 < 0) ? -diff1 : diff1;
        diff2 = (diff2 < 0) ? -diff2 : diff2;
        diff1 = trans_time * diff1 / 10;
        diff2 = trans_time * diff2 / 10;
        ESP_LOGI(TAG, "diff1 = %d, diff2 = %d", diff1, diff2);

        uint16_t duty_ch1 = round(channel1 * DUTY * operating_max_percent / 100.0);
        uint16_t duty_ch2 = round(channel2 * DUTY * operating_max_percent / 100.0);
        ledc_set_fade_time_and_start(ledc_channel[0].speed_mode, ledc_channel[0].channel,
                                     duty_ch1, diff1 * 1000, LEDC_FADE_NO_WAIT);
#if defined(DIMMER)
        ledc_set_fade_time_and_start(ledc_channel[1].speed_mode, ledc_channel[1].channel,
                                     duty_ch1, diff1 * 1000, LEDC_FADE_NO_WAIT);
#elif defined(CVCCT)
        ledc_set_fade_time_and_start(ledc_channel[1].speed_mode, ledc_channel[1].channel,
                                     duty_ch2, diff2 * 1000, LEDC_FADE_NO_WAIT);
#endif
        light_status.color_temperature = color_temperature;
        light_status.brightness = brightness;
        prev_channel1 = channel1;
        prev_channel2 = channel2;
    }
#endif
    if (is_saved && reeva_is_wifi_on() == false)
    {
        // save color_temperature in NVS
        light_info_store();
    }
}
#endif
#if defined(RGB)
/**
 * @brief Set RGB PWM
 *
 * Parameter name = int r , range (0,255)
 * Parameter name = int g , range (0,255)
 * Parameter name = int b , range (0,255)
 *
 * @return void
 */
void lytiva_set_rgb(uint8_t r, uint8_t g, uint8_t b, bool is_saved)
{
    ESP_LOGI(TAG, "r %d g %d b %d", r, g, b);
    light_status.channel1 = r;
    light_status.channel2 = g;
    light_status.channel3 = b;
    light_driver_set_rgb(r, g, b);
    if (is_saved && reeva_is_wifi_on() == false)
        light_info_store();
}

void lytiva_set_rgb_fadetime()
{
    light_driver_config(fade_time * 1000, 10);
}
#endif
/**
 * @brief Receive PWM data from queue and set PWM
 */
static void reeva_smart_light_event_task(void *pvParameters)
{
    light_status_t pwm_data = {0};

    for (;;)
    {
        if (led_rx_queue != NULL)
        {
            if (xQueueReceive(led_rx_queue, &pwm_data, portMAX_DELAY) == pdPASS)
            {
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
                ESP_LOGI(TAG, "PWM DATA: brightness %d color_temperature %d", pwm_data.brightness, pwm_data.color_temperature);
                ESP_LOGI(TAG, "PWM DATA: FADE TIME %d ",fade_time);
                lytiva_set_cct(pwm_data.color_temperature, pwm_data.brightness, fade_time, false, true);
#elif defined(RGB)
                ESP_LOGI(TAG, "PWM DATA: channel1 %d channel2 %d channel3 %d", pwm_data.channel1, pwm_data.channel2, pwm_data.channel3);
                lytiva_set_rgb(pwm_data.channel1, pwm_data.channel2, pwm_data.channel3, true);
#endif
            }
        }
    }

    vTaskDelete(NULL);
}
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
/**
 * @brief Write PWM data in queue
 *
 * Parameter name = int color_temperature and int brightness
 * Parameter range (0,1000) in both
 *
 * @return void
 */
esp_err_t reeva_led_write(uint16_t color_temperature, uint16_t brightness, uint8_t trans_time)
{
    if (reeva_ble_check_emergency_mode() == true && brightness < 1000)
    {
        return ESP_OK;
    }
    light_status_t write_data = {0, 0, 0};
    write_data.brightness = brightness;
    write_data.color_temperature = color_temperature;
    write_data.trans_time = trans_time;

    if (led_rx_queue != NULL)
    {
        if (xQueueOverwrite(led_rx_queue, &write_data) != pdPASS)
        {
            ESP_LOGI(TAG, "Send Queue Failed ....");
            return ESP_FAIL;
        }
    }
    else
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}
#elif defined(RGB)
/**
 * @brief Write PWM data in queue
 *
 * Parameter name = uint16_t channel1, uint16_t channel2, uint16_t channel3
 * Parameter range (0,1000) in All channel if Product is HCL 3 channel
 * Parameter range (0,255) in All channel if Product is RGB
 *
 * @return void
 */
esp_err_t reeva_led_write(uint16_t channel1, uint16_t channel2, uint16_t channel3)
{
    light_status_t write_data = {0, 0, 0};
    write_data.channel1 = channel1;
    write_data.channel2 = channel2;
    write_data.channel3 = channel3;

    if (led_rx_queue != NULL)
    {
        if (xQueueOverwrite(led_rx_queue, &write_data) != pdPASS)
        {
            ESP_LOGI(TAG, "Send Queue Failed ....");
            return ESP_FAIL;
        }
    }
    else
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}
#endif
/**
 * @brief LED PWM Initialization
 */
esp_err_t led_app_start(uint8_t count)
{
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    uint16_t power_on_dim_level = 1000, power_on_color = 1000;
#elif defined(RGB)
    uint16_t power_on_r = 0, power_on_g = 0, power_on_b = 255;
#endif
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    light_status.color_temperature = 1000;
#if defined(CONFIG_CCT100_WROOM3_2306)
    light_status.brightness = 990;
#else
    light_status.brightness = 1000;
#endif
#elif defined(RGB)
    light_status.channel1 = 0;
    light_status.channel2 = 0;
    light_status.channel3 = 255;
#endif
    esp_err_t err = ble_mesh_nvs_open(&LYT_NVS_HANDLE);
    if (err)
    {
        return err;
    }
    light_info_restore();

    if (reeva_is_wifi_on() && (count == 5 || count == 20))
    {
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
        power_on_dim_level = 100;
#elif defined(RGB)
        power_on_r = 0;
        power_on_g = 0;
        power_on_b = 25;
#endif
    }
#if defined(RGB)
    else if (default_r == 0 && default_g == 0 && default_b == 0)
    {
        power_on_r = light_status.channel1;
        power_on_g = light_status.channel2;
        power_on_b = light_status.channel3;
    }
    else
    {
        power_on_r = default_r;
        power_on_g = default_g;
        power_on_b = default_b;
        if (count == 10 && power_on_r == 0 && power_on_g == 0 && power_on_b == 0)
        {
            power_on_r = 0;
            power_on_g = 0;
            power_on_b = 255;
        }
    }
#endif
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    else if (default_on_level <= 100)
    {
        power_on_dim_level = default_on_level * 10;
    }
    else if (default_on_level == 0xff)
    {
        power_on_dim_level = light_status.brightness;
    }
    if (count == 10 && power_on_dim_level == 0)
    {
        power_on_dim_level = 1000;
    }
#endif
#if defined(CCT) || defined(CVCCT)
    if (default_color <= 100)
    {
        power_on_color = default_color * 10;
    }
    else if (default_color == 0xff)
    {
        power_on_color = light_status.color_temperature;
    }
#endif

#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
#if defined(CONFIG_0_10V_DRIVER) || defined(CONFIG_STREET_LIGHT_SLC)
    gpio_config_t io_conf;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    gpio_set_level(RELAY, 0);
#endif
    // led timer configuration
    ledc_timer_config_t ledc_timer = {
        .duty_resolution = DUTY_RESOLUTION, // resolution of PWM duty
        .freq_hz = PWM_FREQ,                // frequency of PWM signal
        .speed_mode = LEDC_LS_MODE,         // timer mode
        .timer_num = LEDC_LS_TIMER,         // timer index
        .clk_cfg = LEDC_AUTO_CLK,           // Auto select the source clock
    };
    // Set ledc timer configuration
    ledc_timer_config(&ledc_timer);
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    // ledc channel configuration
    ledc_channel[0].channel = LEDC_LS_CH0_CHANNEL;
    // turn on to last temperature saved
#if defined(CCT) || defined(COB_DIMMER)
    ledc_channel[0].duty = light_status.color_temperature * DUTY;
#if defined(CCT)
    if (cct_color_reversed == 1)
    {
        ledc_channel[0].duty = (1000 - light_status.color_temperature) * DUTY; // Reverse the color temperature if needed
    }
#endif
#elif defined(CVCCT) || defined(DIMMER)
    ledc_channel[0].duty = 0;

#endif
    ledc_channel[0].gpio_num = LEDC_LS_CH0_GPIO;
    ledc_channel[0].speed_mode = LEDC_LS_MODE;
    ledc_channel[0].hpoint = 0;
    ledc_channel[0].timer_sel = LEDC_LS_TIMER;

    ledc_channel[1].channel = LEDC_LS_CH1_CHANNEL;
    // default on in basic mode for CCT
#if (defined(CCT) || defined(DIMMER) || defined(COB_DIMMER))
    ledc_channel[1].duty = 0;
#elif defined(CVCCT)
    ledc_channel[1].duty = 0;
#endif
    ledc_channel[1].gpio_num = LEDC_LS_CH1_GPIO;
    ledc_channel[1].speed_mode = LEDC_LS_MODE;
    ledc_channel[1].hpoint = 0;
    ledc_channel[1].timer_sel = LEDC_LS_TIMER;

    // Set LED Controller with previously prepared configuration
    ledc_channel_config(&ledc_channel[0]);
    ledc_channel_config(&ledc_channel[1]);
#endif
    // Initialize fade service.
    ledc_fade_func_install(0);
#endif
    if (count == 8)
    {
        smooth_start = 0;
    }
#if defined(DIMMER) || defined(COB_DIMMER) || defined(CCT) || defined(CVCCT)
    // set cct according to last color_temperature saved in NVS
    lytiva_set_cct(power_on_color, power_on_dim_level, smooth_start, true, true);
#elif defined(RGB)
    light_driver_config_t config = {
        .gpio_red = RGB_CH1,
        .gpio_green = RGB_CH2,
        .gpio_blue = RGB_CH3,
        .fade_period_ms = smooth_start * 1000,
        .blink_period_ms = 10,
    };
    if (light_driver_init(&config) == ESP_OK)
    {
        ESP_LOGI(TAG, "Light driver initialized successfully");
    }
    // light_driver_config(0, 10);
    lytiva_set_rgb(power_on_r, power_on_g, power_on_b, true);
    light_driver_config(fade_time * 1000, 10);
#endif

    // led queue to receive data from ble
    led_rx_queue = xQueueCreate(1, sizeof(light_status_t));
    if (led_rx_queue == NULL)
    {
        return ESP_FAIL;
    }

    // task to receive data from queue and operate led
    xTaskCreate(reeva_smart_light_event_task, "light_event_task", 4096, NULL, 5, NULL);
    return ESP_OK;
}
