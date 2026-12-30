#ifndef BIENTRO_H
#define BIENTRO_H
#include "stm32h7xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ADC1, INP15, 12 bit, mot kenh, software start, single-ended.
 * Doc trong main, khong dung chung ADC voi DMA hay mot task khac.
 * Thu vien chi tinh toc do yeu cau; khong ghi vao PWM hay PI. */
typedef struct {
    ADC_HandleTypeDef *adc;
    uint16_t rpm_max;
    uint16_t raw;           /* Mau gan nhat; khi loi xem status/valid. */
    uint16_t filtered;      /* 0..4095 */
    uint16_t rpm;           /* Gia tri da tinh, dung BienTro_RPM de kiem tra do moi. */
    uint8_t valid;          /* Lan doc gan nhat thanh cong. */
    HAL_StatusTypeDef status;
    uint32_t last_try_ms;
    uint32_t last_ok_ms;
    uint32_t filter_q8;
} BienTro_Handle;

/* Init hieu chuan mot lan sau MX_ADC1_Init(). Goi Task de co mau dau.
 * Neu Init loi, kiem tra cau hinh va goi Init lai truoc khi dung. */
HAL_StatusTypeDef BienTro_Init(BienTro_Handle *h, ADC_HandleTypeDef *adc,
                              uint16_t rpm_max);
void BienTro_Task(BienTro_Handle *h);              /* Toi da 1 lan / 20 ms. */
uint8_t BienTro_HopLe(const BienTro_Handle *h);  /* Co mau tot, tuoi < 100 ms. */
uint16_t BienTro_RPM(const BienTro_Handle *h);   /* 0 khi loi, cu hoac o muc 0. */

#ifdef __cplusplus
}
#endif
#endif
