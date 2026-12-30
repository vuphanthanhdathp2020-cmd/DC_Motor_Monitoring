#ifndef DOAN2_DIENAP_H
#define DOAN2_DIENAP_H

/* NUCLEO-H755ZI-Q, CM7. Mot SEN0291 tren I2C1, che do lien tuc.
 * Keil Watch: dien_ap.vm_V, dien_ap.nguon_V, dien_ap.valid, ...
 * Khong goi SEN0291_ReadData() trong khi bo do nay dang chay.
 */
#include "SEN0291.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float vm_V;           /* IN- so voi GND, noi den VM cua DRV8871 */
    float shunt_mV;       /* IN+ tru IN-, co dau */
    float nguon_V;        /* Uoc tinh IN+ so voi GND, hai lan doc gan nhau */
    uint32_t count;       /* So cap mau da cong bo */
    uint32_t dt_ms;       /* Khoang cach hai lan cong bo gan nhat */
    uint32_t last_ms;     /* HAL tick cua lan cong bo gan nhat */
    uint32_t rejected;    /* Cap mau chua san sang, ngoai dai hoac qua cach xa */
    uint32_t deferred;    /* HAL ban, lenh doc chua duoc nhan */
    uint8_t valid;        /* Chi dung gia tri khi valid=1 va fault=0 */
    uint8_t ovf;          /* OVF phep tinh dong/cong suat, khong phai qua ap */
    uint8_t fault;        /* 0=OK, 1=khoi dong doc loi, 2=loi IRQ, 3=timeout */
} DienAp_Data;

extern volatile DienAp_Data dien_ap;

/* Goi tu Man_Current moi 10 ms, truoc doan xu ly dong. allow_start
 * chi cho phep mo giao dich moi, khong chan xu ly mot giao dich cu.
 * Ham tra ve ma fault (khac 0 thi khoa E11 theo co che cua main.c). */
uint8_t DienAp_Task(const SEN0291_Handle *sen, uint32_t now,
                    uint32_t current_tx_ms, uint8_t allow_start);

/* 1 neu dang giu I2C1. Khong cap I2C1 cho tac vu do dong hoac do rung. */
uint8_t DienAp_Busy(void);

/* Goi o dau hai callback HAL co san. Tra 1 neu da nhan dung callback. */
uint8_t DienAp_RxCplt(I2C_HandleTypeDef *hi2c);
uint8_t DienAp_Error(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif
#endif
