#include "ADXL345.h"
#include <stddef.h>

#define ADXL345_REG_DEVID       0x00U
#define ADXL345_REG_OFSX        0x1EU
#define ADXL345_REG_OFSY        0x1FU
#define ADXL345_REG_OFSZ        0x20U
#define ADXL345_REG_BW_RATE     0x2CU
#define ADXL345_REG_POWER_CTL   0x2DU
#define ADXL345_REG_INT_ENABLE  0x2EU
#define ADXL345_REG_INT_SOURCE  0x30U
#define ADXL345_REG_DATA_FORMAT 0x31U
#define ADXL345_REG_DATAX0      0x32U
#define ADXL345_REG_FIFO_CTL    0x38U

#define ADXL345_FULL_RES        0x08U
#define ADXL345_MEASURE         0x08U
#define ADXL345_DATA_READY      0x80U
#define ADXL345_G_PER_LSB       0.0039f

static uint8_t ADXL345_ValidBus(const ADXL345_Handle *hADXL345)
{
    return (uint8_t)(hADXL345 != NULL &&
                    hADXL345->ADXL345_Signal.hi2c != NULL &&
                    (hADXL345->ADXL345_Signal.Address == ADXL345_ADDRESS_LOW ||
                     hADXL345->ADXL345_Signal.Address == ADXL345_ADDRESS_HIGH));
}

static ADXL345_Status ADXL345_ReadRegisters(ADXL345_Handle *hADXL345,
                                           uint8_t reg, uint8_t *data,
                                           uint16_t length)
{
    /* STM32 HAL expects the 7-bit address shifted left by one bit. */
    hADXL345->LastHALStatus = HAL_I2C_Mem_Read(
        hADXL345->ADXL345_Signal.hi2c,
        (uint16_t)(hADXL345->ADXL345_Signal.Address << 1),
        reg, I2C_MEMADD_SIZE_8BIT, data, length, ADXL345_TIMEOUT_MS);

    return (hADXL345->LastHALStatus == HAL_OK)
           ? ADXL345_OK : ADXL345_ERROR_I2C;
}

static ADXL345_Status ADXL345_WriteRegister(ADXL345_Handle *hADXL345,
                                           uint8_t reg, uint8_t value)
{
    hADXL345->LastHALStatus = HAL_I2C_Mem_Write(
        hADXL345->ADXL345_Signal.hi2c,
        (uint16_t)(hADXL345->ADXL345_Signal.Address << 1),
        reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, ADXL345_TIMEOUT_MS);

    return (hADXL345->LastHALStatus == HAL_OK)
           ? ADXL345_OK : ADXL345_ERROR_I2C;
}

static int16_t ADXL345_DecodeAxis(uint8_t low, uint8_t high)
{
    uint16_t word = (uint16_t)((uint16_t)low | ((uint16_t)high << 8));
    /* Explicit two's-complement decoding, including negative acceleration. */
    int32_t value = (word & 0x8000U) != 0U
                    ? (int32_t)word - 65536L : (int32_t)word;
    return (int16_t)value;
}

ADXL345_Status ADXL345_ReadID(ADXL345_Handle *hADXL345, uint8_t *id)
{
    uint8_t value;
    ADXL345_Status status;

    if (!ADXL345_ValidBus(hADXL345) || id == NULL) {
        return ADXL345_ERROR_ARGUMENT;
    }

    status = ADXL345_ReadRegisters(hADXL345, ADXL345_REG_DEVID, &value, 1U);
    if (status == ADXL345_OK) {
        *id = value;
        hADXL345->DeviceID = value;
    }
    return status;
}

ADXL345_Status ADXL345_Init(ADXL345_Handle *hADXL345,
                           ADXL345_I2C ADXL345_Signal,
                           ADXL345_Range range,
                           ADXL345_Rate rate)
{
    uint8_t discarded[6];
    ADXL345_Status status;
    const uint8_t settings[][2] = {
        {ADXL345_REG_POWER_CTL,   0x00U}, /* Standby before configuration. */
        {ADXL345_REG_INT_ENABLE,  0x00U}, /* Polling: no INT1/INT2 output. */
        {ADXL345_REG_FIFO_CTL,    0x00U}, /* FIFO bypass. */
        {ADXL345_REG_OFSX,        0x00U},
        {ADXL345_REG_OFSY,        0x00U},
        {ADXL345_REG_OFSZ,        0x00U},
        {ADXL345_REG_DATA_FORMAT, (uint8_t)(ADXL345_FULL_RES | (uint8_t)range)},
        {ADXL345_REG_BW_RATE,     (uint8_t)rate}
    };

    if (hADXL345 == NULL) {
        return ADXL345_ERROR_ARGUMENT;
    }

    *hADXL345 = (ADXL345_Handle){0};
    hADXL345->ADXL345_Signal = ADXL345_Signal;
    hADXL345->LastHALStatus = HAL_OK;

    if (!ADXL345_ValidBus(hADXL345) ||
        (unsigned int)range > (unsigned int)ADXL345_RANGE_16G ||
        (unsigned int)rate < (unsigned int)ADXL345_RATE_12_5HZ ||
        (unsigned int)rate > (unsigned int)ADXL345_RATE_800HZ) {
        return ADXL345_ERROR_ARGUMENT;
    }

    hADXL345->Range = range;
    hADXL345->Rate = rate;
    HAL_Delay(5U);

    status = ADXL345_ReadID(hADXL345, &hADXL345->DeviceID);
    if (status != ADXL345_OK) {
        return status;
    }
    if (hADXL345->DeviceID != ADXL345_DEVICE_ID) {
        return ADXL345_ERROR_DEVICE_ID;
    }

    for (size_t i = 0U; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        status = ADXL345_WriteRegister(hADXL345, settings[i][0], settings[i][1]);
        if (status != ADXL345_OK) {
            return status;
        }
    }

    /* Discard any old output left by an earlier MCU run. */
    status = ADXL345_ReadRegisters(hADXL345, ADXL345_REG_DATAX0, discarded, 6U);
    if (status != ADXL345_OK) {
        return status;
    }

    status = ADXL345_WriteRegister(hADXL345, ADXL345_REG_POWER_CTL,
                                   ADXL345_MEASURE);
    if (status == ADXL345_OK) {
        hADXL345->Initialized = 1U;
    }
    return status;
}

ADXL345_Status ADXL345_ReadData(ADXL345_Handle *hADXL345)
{
    uint8_t source;
    uint8_t bytes[6];
    ADXL345_Data sample;
    ADXL345_Status status;

    if (!ADXL345_ValidBus(hADXL345)) {
        return ADXL345_ERROR_ARGUMENT;
    }
    if (hADXL345->Initialized == 0U) {
        return ADXL345_ERROR_NOT_INITIALIZED;
    }

    status = ADXL345_ReadRegisters(hADXL345, ADXL345_REG_INT_SOURCE, &source, 1U);
    if (status != ADXL345_OK) {
        return status;
    }
    if ((source & ADXL345_DATA_READY) == 0U) {
        return ADXL345_NO_NEW_DATA;
    }

    /* Use one burst instead of separate transactions for each axis. */
    status = ADXL345_ReadRegisters(hADXL345, ADXL345_REG_DATAX0, bytes, 6U);
    if (status != ADXL345_OK) {
        return status;
    }

    sample.RawX = ADXL345_DecodeAxis(bytes[0], bytes[1]);
    sample.RawY = ADXL345_DecodeAxis(bytes[2], bytes[3]);
    sample.RawZ = ADXL345_DecodeAxis(bytes[4], bytes[5]);
    sample.X_g = (float)sample.RawX * ADXL345_G_PER_LSB;
    sample.Y_g = (float)sample.RawY * ADXL345_G_PER_LSB;
    sample.Z_g = (float)sample.RawZ * ADXL345_G_PER_LSB;

    hADXL345->Data = sample;
    return ADXL345_OK;
}
