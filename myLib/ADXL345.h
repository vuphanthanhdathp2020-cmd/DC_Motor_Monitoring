#ifndef ADXL345_H
#define ADXL345_H

/* main.h includes the HAL header selected by STM32CubeMX (F1, H7, ...). */
#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADXL345_ADDRESS_LOW   0x53U  /* SDO -> GND; 7-bit address */
#define ADXL345_ADDRESS_HIGH  0x1DU  /* SDO -> 3.3 V; 7-bit address */
#define ADXL345_DEVICE_ID     0xE5U

#ifndef ADXL345_TIMEOUT_MS
#define ADXL345_TIMEOUT_MS    100U
#endif

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t Address;                /* Do NOT shift this address here. */
} ADXL345_I2C;

typedef enum {
    ADXL345_RANGE_2G = 0,
    ADXL345_RANGE_4G,
    ADXL345_RANGE_8G,
    ADXL345_RANGE_16G
} ADXL345_Range;

typedef enum {
    ADXL345_RATE_12_5HZ = 0x07,
    ADXL345_RATE_25HZ   = 0x08,
    ADXL345_RATE_50HZ   = 0x09,
    ADXL345_RATE_100HZ  = 0x0A,
    ADXL345_RATE_200HZ  = 0x0B,
    ADXL345_RATE_400HZ  = 0x0C,
    ADXL345_RATE_800HZ  = 0x0D
} ADXL345_Rate;

typedef struct {
    int16_t RawX;
    int16_t RawY;
    int16_t RawZ;
    float X_g;
    float Y_g;
    float Z_g;
} ADXL345_Data;

typedef enum {
    ADXL345_OK = 0,
    ADXL345_ERROR_ARGUMENT,
    ADXL345_ERROR_I2C,
    ADXL345_ERROR_DEVICE_ID,
    ADXL345_NO_NEW_DATA,
    ADXL345_ERROR_NOT_INITIALIZED
} ADXL345_Status;

typedef struct {
    ADXL345_I2C ADXL345_Signal;
    ADXL345_Data Data;
    ADXL345_Range Range;
    ADXL345_Rate Rate;
    uint8_t DeviceID;
    uint8_t Initialized;
    HAL_StatusTypeDef LastHALStatus;
} ADXL345_Handle;

/* Call after MX_I2Cx_Init(). Blocking API; do not call from an ISR.
 * Init selects full resolution, normal power, FIFO bypass, polling mode.
 * It resets hardware offsets to zero. First data may not be ready yet.
 * 100 kHz I2C: use ODR <= 200 Hz; 400 kHz I2C: use ODR <= 800 Hz.
 */
ADXL345_Status ADXL345_Init(ADXL345_Handle *hADXL345,
                           ADXL345_I2C ADXL345_Signal,
                           ADXL345_Range range,
                           ADXL345_Rate rate);

/* Read chip ID; does not require measurement mode. Output unchanged on error. */
ADXL345_Status ADXL345_ReadID(ADXL345_Handle *hADXL345, uint8_t *id);

/* Checks DATA_READY, then reads all six data bytes in one transaction.
 * Data is updated ONLY on ADXL345_OK. NO_NEW_DATA is not an I2C error.
 * Full-resolution scale: nominal 0.0039 g/LSB, including gravity.
 */
ADXL345_Status ADXL345_ReadData(ADXL345_Handle *hADXL345);

#ifdef __cplusplus
}
#endif

#endif /* ADXL345_H */
