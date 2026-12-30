#ifndef SEN0291_H
#define SEN0291_H

#include "main.h"
#include <stdint.h>

#define SEN0291_ADDRESS_40             0x40U
#define SEN0291_ADDRESS_41             0x41U
#define SEN0291_ADDRESS_44             0x44U
#define SEN0291_ADDRESS_45             0x45U

#define SEN0291_I2C_TIMEOUT_MS         100U
#define SEN0291_CONVERSION_TIMEOUT_MS  20U

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t Address;                 /* Dia chi 7 bit, chua dich trai */
} SEN0291_I2C;

typedef struct {
    uint16_t RawBus;                 /* Da bo 3 bit trang thai */
    int16_t RawShunt;
    int16_t RawCurrent;

    float BusVoltage_V;              /* Dien ap IN- so voi GND */
    float ShuntVoltage_mV;           /* Dien ap IN+ tru IN- */
    float SupplyVoltage_V;           /* Dien ap IN+ so voi GND */
    float Current_mA;                /* Duong: IN+ -> IN- */
    float Power_mW;                  /* P = BusVoltage_V * Current_mA */
} SEN0291_Data;

typedef enum {
    SEN0291_OK = 0,
    SEN0291_ERROR_ARGUMENT,
    SEN0291_ERROR_I2C,
    SEN0291_ERROR_CONFIG,
    SEN0291_ERROR_NOT_INITIALIZED,
    SEN0291_ERROR_TIMEOUT,
    SEN0291_ERROR_OVERFLOW
} SEN0291_Status;

typedef struct {
    SEN0291_I2C SEN0291_Signal;
    SEN0291_Data Data;

    HAL_StatusTypeDef LastHALStatus;
    uint8_t Initialized;
} SEN0291_Handle;

SEN0291_Status SEN0291_Init(
    SEN0291_Handle *hSEN0291,
    SEN0291_I2C SEN0291_Signal
);

/*
 * Blocking: kich hoat mot phep do, cho xong, roi cap nhat Data.
 * Chi dung trong main/task, khong goi trong ISR.
 * Khi loi, Data giu nguyen mau cu.
 */
SEN0291_Status SEN0291_ReadData(SEN0291_Handle *hSEN0291);

#endif
