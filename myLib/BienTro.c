/* STM32H755 CM7 | B10K | PA3/ADC1_INP15. */
#if defined(CORE_CM4)
typedef int BienTro_OnlyOnCM7;
#else
#include "BienTro.h"
#include <string.h>

#define BT_CHU_KY_MS       20U
#define BT_QUA_HAN_MS     100U
#define BT_ADC_MAX       4095U
#define BT_VUNG_CHET       16U

HAL_StatusTypeDef BienTro_Init(BienTro_Handle *h, ADC_HandleTypeDef *adc,
                              uint16_t rpm_max)
{
    if (h == NULL) return HAL_ERROR;
    memset(h, 0, sizeof(*h));
    h->status = HAL_ERROR;
    if (adc == NULL || rpm_max == 0U ||
        adc->Init.Resolution != ADC_RESOLUTION_12B)
        return HAL_ERROR;
    h->status = HAL_ADCEx_Calibration_Start(adc, ADC_CALIB_OFFSET,
                                           ADC_SINGLE_ENDED);
    if (h->status == HAL_OK) {
        h->adc = adc;
        h->rpm_max = rpm_max;
        h->last_try_ms = HAL_GetTick() - BT_CHU_KY_MS;
    }
    return h->status;
}

uint8_t BienTro_HopLe(const BienTro_Handle *h)
{
    return (h != NULL && h->valid &&
            (uint32_t)(HAL_GetTick() - h->last_ok_ms) < BT_QUA_HAN_MS)
            ? 1U : 0U;
}

uint16_t BienTro_RPM(const BienTro_Handle *h)
{
    return BienTro_HopLe(h) ? h->rpm : 0U;
}

void BienTro_Task(BienTro_Handle *h)
{
    uint32_t now, sample, x;
    HAL_StatusTypeDef rc, stop;
    if (h == NULL || h->adc == NULL) return;
    now = HAL_GetTick();
    if ((uint32_t)(now - h->last_try_ms) < BT_CHU_KY_MS) return;
    h->last_try_ms = now;
    sample = 0U;
    rc = HAL_ADC_Start(h->adc);
    if (rc == HAL_OK) {
        rc = HAL_ADC_PollForConversion(h->adc, 1U);
        if (rc == HAL_OK)
            sample = HAL_ADC_GetValue(h->adc);
        stop = HAL_ADC_Stop(h->adc);
        if (rc == HAL_OK) rc = stop;
    }
    if (sample > BT_ADC_MAX) rc = HAL_ERROR;
    h->status = rc;
    if (rc != HAL_OK) {
        h->valid = 0U;
        h->rpm = 0U;
        return;
    }
    h->raw = (uint16_t)sample;
    /* IIR 1/4, Q8. Khong keo theo mau cu sau tam dung hoac loi.
     * Van ve gan 0: tra 0 ngay khi doc mau, khong doi bo loc. */
    if (!BienTro_HopLe(h) || sample <= BT_VUNG_CHET)
        h->filter_q8 = sample << 8;
    else
        h->filter_q8 = (3U * h->filter_q8 + (sample << 8) + 2U) / 4U;
    x = (h->filter_q8 + 128U) >> 8;
    h->filtered = (uint16_t)x;
    if (x <= BT_VUNG_CHET)
        h->rpm = 0U;
    else if (x >= BT_ADC_MAX - BT_VUNG_CHET)
        h->rpm = h->rpm_max;
    else
        h->rpm = (uint16_t)((x * h->rpm_max + BT_ADC_MAX / 2U) / BT_ADC_MAX);
    h->last_ok_ms = HAL_GetTick();
    h->valid = 1U;
}
#endif
