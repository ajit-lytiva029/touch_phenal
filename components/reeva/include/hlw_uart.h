#ifndef HLW_UART_H
#define HLW_UART_H

#include <stdint.h>

typedef struct
{
    uint16_t voltage;
    uint16_t current;
    uint16_t active_power;
    uint16_t apparent_power;
    uint32_t active_energy_Wh;
    uint32_t apparent_energy_VAh;
    uint32_t usage_minutes;
} light_energy_meter_t;

void hlw_uart_init(void);

#endif