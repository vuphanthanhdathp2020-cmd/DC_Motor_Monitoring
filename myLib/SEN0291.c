#include "SEN0291.h"
#include <stddef.h>

#define SEN0291_REG_CONFIG       0x00U
#define SEN0291_REG_SHUNT        0x01U
#define SEN0291_REG_BUS          0x02U
#define SEN0291_REG_CURRENT      0x04U
#define SEN0291_REG_CALIBRATION  0x05U

/*
 * BRNG = 32 V
 * PGA = +/-320 mV
 * BADC/SADC = 12 bit
 *
 * Day la dai ADC.
 * Gioi han module van la 26 V / +/-8 A.
 */
#define SEN0291_CONFIG_IDLE      0x3998U  /* MODE = 000 */
#define SEN0291_CONFIG_TRIGGER   0x399BU  /* MODE = 011 */

#define SEN0291_CALIBRATION      4096U   /* Rshunt = 0.01 ohm */
#define SEN0291_CNVR             0x0002U
#define SEN0291_OVF              0x0001U


static uint8_t SEN0291_ValidBus(const SEN0291_Handle *h)
{
    if (h == NULL || h->SEN0291_Signal.hi2c == NULL) {
        return 0U;
    }

    uint8_t address = h->SEN0291_Signal.Address;

    return (uint8_t)(
        address == 0x40U ||
        address == 0x41U ||
        address == 0x44U ||
        address == 0x45U
    );
}


static SEN0291_Status SEN0291_Write16(
    SEN0291_Handle *h,
    uint8_t reg,
    uint16_t value
)
{
    uint8_t bytes[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)value
    };

    h->LastHALStatus = HAL_I2C_Mem_Write(
        h->SEN0291_Signal.hi2c,
        (uint16_t)(h->SEN0291_Signal.Address << 1),
        reg,
        I2C_MEMADD_SIZE_8BIT,
        bytes,
        2U,
        SEN0291_I2C_TIMEOUT_MS
    );

    return h->LastHALStatus == HAL_OK
           ? SEN0291_OK
           : SEN0291_ERROR_I2C;
}


static SEN0291_Status SEN0291_Read16(
    SEN0291_Handle *h,
    uint8_t reg,
    uint16_t *value
)
{
    uint8_t bytes[2];

    h->LastHALStatus = HAL_I2C_Mem_Read(
        h->SEN0291_Signal.hi2c,
        (uint16_t)(h->SEN0291_Signal.Address << 1),
        reg,
        I2C_MEMADD_SIZE_8BIT,
        bytes,
        2U,
        SEN0291_I2C_TIMEOUT_MS
    );

    if (h->LastHALStatus != HAL_OK) {
        return SEN0291_ERROR_I2C;
    }

    /* INA219 truyen byte cao truoc, byte thap sau. */
    *value = (uint16_t)(
        ((uint16_t)bytes[0] << 8) | bytes[1]
    );

    return SEN0291_OK;
}


static int16_t SEN0291_ToSigned(uint16_t value)
{
    int32_t result = (value & 0x8000U) != 0U
                     ? (int32_t)value - 65536L
                     : (int32_t)value;

    return (int16_t)result;
}


SEN0291_Status SEN0291_Init(
    SEN0291_Handle *hSEN0291,
    SEN0291_I2C SEN0291_Signal
)
{
    uint16_t config;
    uint16_t calibration;
    SEN0291_Status status;

    if (hSEN0291 == NULL) {
        return SEN0291_ERROR_ARGUMENT;
    }

    *hSEN0291 = (SEN0291_Handle){0};

    hSEN0291->SEN0291_Signal = SEN0291_Signal;
    hSEN0291->LastHALStatus = HAL_OK;

    if (!SEN0291_ValidBus(hSEN0291)) {
        return SEN0291_ERROR_ARGUMENT;
    }

    HAL_Delay(2U);

    /* Cau hinh ADC va dua ve power-down. */
    status = SEN0291_Write16(
        hSEN0291,
        SEN0291_REG_CONFIG,
        SEN0291_CONFIG_IDLE
    );
    if (status != SEN0291_OK) return status;

    /* Cai dat he so dong dien: 1 mA/LSB. */
    status = SEN0291_Write16(
        hSEN0291,
        SEN0291_REG_CALIBRATION,
        SEN0291_CALIBRATION
    );
    if (status != SEN0291_OK) return status;

    /* Doc lai de kiem tra cau hinh. */
    status = SEN0291_Read16(
        hSEN0291,
        SEN0291_REG_CONFIG,
        &config
    );
    if (status != SEN0291_OK) return status;

    status = SEN0291_Read16(
        hSEN0291,
        SEN0291_REG_CALIBRATION,
        &calibration
    );
    if (status != SEN0291_OK) return status;

    if (config != SEN0291_CONFIG_IDLE ||
        calibration != SEN0291_CALIBRATION) {
        return SEN0291_ERROR_CONFIG;
    }

    hSEN0291->Initialized = 1U;

    return SEN0291_OK;
}


SEN0291_Status SEN0291_ReadData(SEN0291_Handle *hSEN0291)
{
    uint16_t bus;
    uint16_t shunt;
    uint16_t current;
    uint16_t calibration;

    uint32_t start;
    SEN0291_Data sample;
    SEN0291_Status status;

    if (!SEN0291_ValidBus(hSEN0291)) {
        return SEN0291_ERROR_ARGUMENT;
    }

    if (hSEN0291->Initialized == 0U) {
        return SEN0291_ERROR_NOT_INITIALIZED;
    }

    /* Viet MODE = 011 de bat dau mot phep do moi. */
    status = SEN0291_Write16(
        hSEN0291,
        SEN0291_REG_CONFIG,
        SEN0291_CONFIG_TRIGGER
    );
    if (status != SEN0291_OK) return status;

    start = HAL_GetTick();

    /* Cho ca phep do shunt va bus hoan tat. */
    while (1) {
        status = SEN0291_Read16(
            hSEN0291,
            SEN0291_REG_BUS,
            &bus
        );
        if (status != SEN0291_OK) return status;

        if ((bus & SEN0291_CNVR) != 0U) {
            break;
        }

        if ((uint32_t)(HAL_GetTick() - start)
            >= SEN0291_CONVERSION_TIMEOUT_MS) {
            return SEN0291_ERROR_TIMEOUT;
        }

        HAL_Delay(1U);
    }

    /* OVF = tran phep tinh dong dien/cong suat. */
    if ((bus & SEN0291_OVF) != 0U) {
        return SEN0291_ERROR_OVERFLOW;
    }

    status = SEN0291_Read16(
        hSEN0291,
        SEN0291_REG_SHUNT,
        &shunt
    );
    if (status != SEN0291_OK) return status;

    status = SEN0291_Read16(
        hSEN0291,
        SEN0291_REG_CURRENT,
        &current
    );
    if (status != SEN0291_OK) return status;

    /*
     * Phat hien mat calibration,
     * vi du cam bien vua bi reset/mat nguon.
     */
    status = SEN0291_Read16(
        hSEN0291,
        SEN0291_REG_CALIBRATION,
        &calibration
    );
    if (status != SEN0291_OK) return status;

    if (calibration != SEN0291_CALIBRATION) {
        hSEN0291->Initialized = 0U;
        return SEN0291_ERROR_CONFIG;
    }

    /* Giai ma gia tri tho. */
    sample.RawBus = (uint16_t)(bus >> 3);
    sample.RawShunt = SEN0291_ToSigned(shunt);
    sample.RawCurrent = SEN0291_ToSigned(current);

    /* Chuyen doi don vi. */
    sample.BusVoltage_V =
        (float)sample.RawBus * 0.004f;

    sample.ShuntVoltage_mV =
        (float)sample.RawShunt * 0.01f;

    sample.SupplyVoltage_V =
        sample.BusVoltage_V +
        sample.ShuntVoltage_mV / 1000.0f;

    /* Calibration = 4096 voi shunt 0.01 ohm: 1 mA/LSB. */
    sample.Current_mA =
        (float)sample.RawCurrent;

    /* Cong suat phan mem, giu dau cua dong dien. */
    sample.Power_mW =
        sample.BusVoltage_V * sample.Current_mA;

    /* Chi cap nhat Data khi tat ca cac buoc thanh cong. */
    hSEN0291->Data = sample;

    return SEN0291_OK;
}
