#ifndef DS18B20_H
#define DS18B20_H

#include "main.h"
#include <stdint.h>

typedef struct {
    GPIO_TypeDef *PORT_DS18B20;
    uint16_t Pin_DS18B20;
} DS18B20_GPIO;

typedef struct {
    int16_t RawTemperature;
    float Temperature_C;
    uint8_t Scratchpad[9];
} DS18B20_Data;

typedef enum {
    DS18B20_OK = 0,
    DS18B20_BUSY,
    DS18B20_ERROR_ARGUMENT,
    DS18B20_ERROR_TIMER,
    DS18B20_ERROR_NO_DEVICE,
    DS18B20_ERROR_BUS,
    DS18B20_ERROR_CRC,
    DS18B20_ERROR_DEVICE,
    DS18B20_ERROR_POWER,
    DS18B20_ERROR_DATA,
    DS18B20_ERROR_STATE,
    DS18B20_ERROR_TIMEOUT
} DS18B20_Status;

typedef struct {
    DS18B20_GPIO DS18B20_Signal;

    DS18B20_Data Data;

    /* Bo dem rieng cho tung cam bien */
    DS18B20_Data Pending;

    TIM_HandleTypeDef *htim;
    uint8_t ROM[8];

    uint32_t ConversionStart;
    uint8_t Initialized;
    uint8_t Converting;

} DS18B20_Handle;

/*
 * Mot cam bien tren bus, cap nguon 3 day.
 * Timer rieng: 1 MHz, count up, ARR = 65535.
 * Chi goi trong main/task, khong goi trong ISR.
 */
DS18B20_Status DS18B20_Init(
    DS18B20_Handle *h,
    DS18B20_GPIO signal,
    TIM_HandleTypeDef *htim
);

DS18B20_Status DS18B20_StartConversion(DS18B20_Handle *h);

DS18B20_Status DS18B20_ReadTemperature(DS18B20_Handle *h);

DS18B20_Status DS18B20_Step(
    DS18B20_Handle *h,
    uint8_t *step
);

#endif
