#include"hlw_uart.h"

/*
 * File        : hlw8032_uart_meter.c
 * Description : UART based driver to read energy data from HLW8032 Energy IC
 * Platform    : ESP32-C3 (ESP-IDF)
 */


#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_log.h"

static const char *TAG = "meter_UART";


/* -------------------------Configuration of uart Parameter-------------------------------------*/

#define UART_PORT               UART_NUM_1
#define RX_BUF_SIZE             2048
#define TX_BUF_SIZE             0
#define HLW_FRAME_SIZE          24
#define UART_RX_GPIO            GPIO_NUM_10

/* External divider / shunt coefficients — adjust for your hardware */
#define VOLTAGE_COEFF           1.88f
#define CURRENT_COEFF           0.5f
#define POWER_COEFF             (VOLTAGE_COEFF * CURRENT_COEFF)

//--------create queue for parsing data----------------------//
typedef struct 
{
   uint8_t data[HLW_FRAME_SIZE]; 
}hlw_8032_frame;

static QueueHandle_t hlw_frame_queue; 

/*----------------- Globals variable ----------------------------------------------- */

static QueueHandle_t  uart_queue;  // pointer pointing to queue 
light_energy_meter_t slc_meter;

/* pf_offset      : total pulses saved before last reboot          */
/* overflow_count : bit7 toggles counted this session only         */
/* prev_bit7      : last bit7 value  (0xFF = no frame seen yet)    */
/* last_pf_reg    : last PF REG value (used in NVS save)           */
uint32_t pf_offset      = 0;
uint32_t overflow_count = 0;
uint8_t  prev_bit7      = 0xFF;
uint16_t last_pf_reg    = 0;


static void uart_init(void)
{
    // UART configuration according to HLAW8032 Datasheet
    uart_config_t cfg =
    {
        .baud_rate = 4800,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_EVEN,   // according to datasheet
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, // no rts & cts support hlw8032
    };

    if (uart_driver_install(UART_PORT, RX_BUF_SIZE, TX_BUF_SIZE,32, &uart_queue, 0) != ESP_OK)
    {
        ESP_LOGE(TAG, "UART install failed");
        return;
    }

    uart_param_config(UART_PORT, &cfg);
    uart_set_pin(UART_PORT, UART_PIN_NO_CHANGE, UART_RX_GPIO,UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

}


/* ----------------------- Read 3 bytes as 24-bit big-endian ---------------------------- */

static inline uint32_t hlw_read_u24(const uint8_t *b)
{
    return ((uint32_t)b[0] << 16) | ((uint32_t)b[1] <<  8) | ((uint32_t)b[2]);
}


/* ── Checksum: sum bytes[2..22], lower 8 bits must = byte[23] ───── */

static bool hlw8032_checksum_ok(const uint8_t *frame)
{
    uint32_t sum = 0;
    for (int i = 2; i <= 22; i++)
        sum += frame[i];
    return ((uint8_t)sum == frame[23]);
}

/* ------------------------------ Parse one HLW8032 frame ---------------------------- */

static void hlw8032_parse_frame(const uint8_t *buf, light_energy_meter_t *out)
{
    /* Discard frame if checksum fails (UART noise protection) */
    if (!hlw8032_checksum_ok(buf))
    {
        ESP_LOGW(TAG, "Checksum error — frame discarded");
        return;
    }

    /* Skip frame if any measurement register is zero (no load) */
    uint32_t voltage_reg = hlw_read_u24(&buf[5]);
    uint32_t current_reg = hlw_read_u24(&buf[11]);
    uint32_t power_reg   = hlw_read_u24(&buf[17]);

     // check for denominator 
    if (voltage_reg == 0 || current_reg == 0 || power_reg == 0)
    {
        ESP_LOGW(TAG, "Zero register — no load, frame skipped");
        return;
    }

    /* Calculate voltage, current, power with calibration */
    float v = (float)hlw_read_u24(&buf[2])  / (float)voltage_reg * VOLTAGE_COEFF;
    float i = (float)hlw_read_u24(&buf[8])  / (float)current_reg * CURRENT_COEFF;
    float p = (float)hlw_read_u24(&buf[14]) / (float)power_reg   * POWER_COEFF;

    out->voltage        = (uint16_t)(v * 10.0f);
    out->current        = (uint16_t)(i * 100.0f);
    out->active_power   = (uint16_t)(p * 10.0f);
    out->apparent_power = (uint16_t)(v * i * 10.0f);

    float pf = 0;
    if( (v*i) > 0)
        pf = p / (v*i);

    /* Get bit7 (overflow flag) and DATA UPDATE REG from frame */
    uint8_t  current_bit7 = (buf[20] >> 7) & 0x01;
    uint16_t pf_reg       = ((uint16_t)buf[21] << 8) | (uint16_t)buf[22];

    /* First frame after boot — store state as baseline, skip energy */
    if (prev_bit7 == 0xFF)
    {
        prev_bit7   = current_bit7;
        last_pf_reg = pf_reg;
        ESP_LOGI(TAG, "[INIT] bit7=%u  pf_reg=%u  pf_offset=%lu",current_bit7, pf_reg, (unsigned long)pf_offset);
        
        return;
    }

    /* bit7 changed means PF REG completed one full 65536-pulse cycle */
    if (current_bit7 != prev_bit7)
    {
        overflow_count++;
        ESP_LOGI(TAG, "[OVERFLOW] count=%lu", (unsigned long)overflow_count);
    }

    prev_bit7   = current_bit7;
    last_pf_reg = pf_reg;

    /*
     * Total pulse count:
     *
     *   pf_offset      = all pulses before last reboot  (from NVS)
     *   overflow_count = full 65536-pulse cycles this session
     *   pf_reg         = current partial cycle count
     *
     * After reboot IC resets pf_reg to 0.
     * pf_offset carries the history so energy continues seamlessly.
     *
     *   pf_cnt = pf_offset + (overflow_count x 65536) + pf_reg
     */
    uint32_t pf_cnt = pf_offset + (overflow_count * 65536) + (uint32_t)pf_reg;

    /* Pulse per kWh — datasheet formula using live power parameter REG */
    uint32_t power_param_reg = hlw_read_u24(&buf[14]);

    float pulse_per_kwh = (1.0f / (float)power_param_reg) * (1.0f / (VOLTAGE_COEFF * CURRENT_COEFF)) * 1e9f * 3600.0f;

    /* Divide using double to avoid float precision loss at high counts */
    // out->active_energy_kWh = (float)((double)pf_cnt / (double)pulse_per_kwh);  // when keep data type as float
    float energy  = (float)pf_cnt / pulse_per_kwh;
    out->active_energy_Wh = (uint32_t)(energy * 1000.0);    // calculate energy in watt-hour
    if (out->active_power > 0)
    {
        out->apparent_energy_VAh = (uint32_t)(((uint64_t)out->active_energy_Wh * out->apparent_power) / out->active_power);
    }
    else
    {
        out->apparent_energy_VAh = 0;
    }


    ESP_LOGI(TAG, "-------------------------------------------");
    ESP_LOGI(TAG, "Voltage      : %.2f V",   v);
    ESP_LOGI(TAG, "Current      : %.3f A",   i);
    ESP_LOGI(TAG, "Active Power : %.2f W",   p);
    ESP_LOGI(TAG, "Apparent Power  : %.2f VA",  v * i);
    ESP_LOGI(TAG, "PF REG       : %u",       pf_reg);
    ESP_LOGI(TAG, "pf_cnt       : %lu",      (unsigned long)pf_cnt);
    ESP_LOGI(TAG, "Energy       : %f kWh", energy);
    ESP_LOGI(TAG, "active_energy_wh: %lu wh", out->active_energy_Wh);
    ESP_LOGI(TAG, "apparent_energy_vah: %lu VAh", out->apparent_energy_VAh);
    ESP_LOGI(TAG, "power factor : %f", pf );
    ESP_LOGI(TAG, "-------------------------------------------");
}

/*----------------------- frame parsing task-------------------------------------*/
static void hlw_process_task(void *arg)
{
    hlw_8032_frame rx_frame;

    while (1)
    {
        if (xQueueReceive(hlw_frame_queue,&rx_frame,portMAX_DELAY))
        {
            hlw8032_parse_frame(rx_frame.data,&slc_meter);
        }
    }
}

//* ---------------------------- UART receive task ----------------------------------*/

static void uart_event_task(void *arg)
{
    uart_event_t event;
    static uint8_t rx_buf[RX_BUF_SIZE];
    uint8_t frame[HLW_FRAME_SIZE];
    int frame_len = 0;
    bool in_sync   = false;
    hlw_8032_frame tx_frame;
    
    while (1)
    {
        if (!xQueueReceive(uart_queue, &event, portMAX_DELAY))
            continue;

        if (event.type == UART_DATA)
        {
            int len = uart_read_bytes(UART_PORT, rx_buf,event.size, pdMS_TO_TICKS(100));
            for (int idx = 0; idx < len; idx++)
            {
                uint8_t b = rx_buf[idx];
                /* Look for 0x55 0x5A frame header */
                if (!in_sync)
                {
                    if (frame_len == 0 && b == 0x55)
                        frame[frame_len++] = b;
                    else if (frame_len == 1)
                        {
                            if (b == 0x5A) 
                            { 
                                frame[frame_len++] = b; 
                                in_sync = true;
                            }
                            else             
                                frame_len = 0;
                        }
                    continue;
                }

                /* Collect remaining bytes until full frame */
                frame[frame_len++] = b;

                if (frame_len == HLW_FRAME_SIZE)
                {
                    //hlw8032_parse_frame(frame, &slc_meter);
                    memcpy(tx_frame.data, frame, HLW_FRAME_SIZE);
                    if (xQueueSend(hlw_frame_queue, &tx_frame, 0) != pdPASS)
                    {
                        ESP_LOGW(TAG, "Frame queue full");
                    }
                    frame_len = 0;
                    in_sync   = false;
                }
            }
        }
        else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL)
        {
            ESP_LOGW(TAG, "UART overflow — flushing");
            uart_flush_input(UART_PORT);
            xQueueReset(uart_queue);
            frame_len = 0;
            in_sync   = false;
        }
    }
}


/* ============================================================================
 *                                APPLICATION ENTRY
 * ============================================================================*/

/**
 * @brief Main firmware entry point
 *
 * Initializes UART and launches the UART event task responsible
 * for HLW8032 frame processing.
 */
// void app_main(void)
// {
//     uart_init();

//     xTaskCreate(uart_event_task,"uart_event_task",4096,NULL,5,NULL);

//     ESP_LOGI(TAG, "UART Ready...");
// }

void hlw_uart_init(void)
{
    uart_init();
    // ------------ create queue for parsing data ----------------------------
    hlw_frame_queue = xQueueCreate(10, sizeof(hlw_8032_frame));

    /* Start frame receive task */
    xTaskCreate(uart_event_task, "uart_event_task", 4096, NULL, 5, NULL);
    xTaskCreate(hlw_process_task,"hlw_process_task",4096,NULL,5,NULL);

    ESP_LOGI(TAG, "HLW8032 meter started");
}
