#ifndef DOAN2_BAOVE_H
#define DOAN2_BAOVE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Buoc 2.1 - Chi quan sat MANUAL tren CM7.
 * Khong doc I2C, khong ghi PWM, khong sua pi_fault hay cac nut.
 * Hai ham duoc goi tu cung vong lap main, khong goi tu ngat.
 */

/* Anh chup cac bien da co trong main.c, moi chu ky PI. */
typedef struct {
    uint8_t running;
    uint8_t encoder_ok;
    uint8_t current_ok;
    uint8_t temp_ok;
    uint8_t voltage_ok;
    float set_rpm;
    float rpm;             /* RPM tho tu encoder */
    float pwm_pct;
    float tm_C;            /* Vo dong co */
    float ta_C;            /* Moi truong */
    float nguon_V;         /* Uoc tinh dien ap tai IN+ */
} BaoVe_Input;

/* Quan sat bang Keil Watch. Chi doc gia tri khi co tuong ung hop le. */
typedef struct {
    BaoVe_Input in;
    uint32_t ticks;        /* So lan cap nhat trong APP_MANUAL */
    uint32_t i_count;      /* So lan nhan mau, ke ca khi da STOP */
    uint32_t i_dt_ms;      /* Khoang cach hai yeu cau doc da thanh cong */
    uint32_t i_run_count;  /* Mau dung duoc cua lan chay hien tai/gan nhat */
    int32_t i_mA;          /* Mau dong dau vao DRV8871, giu dau */
    int32_t i_max_mA;      /* Max dai so, chi doc neu i_run_count > 0 */
    uint8_t i_ok;          /* Co mau con moi, duoc phep su dung */
    uint8_t i_new;         /* 1 trong dung mot ky cap nhat co mau hop le moi */
    uint8_t data_ok;       /* Du du lieu, KHONG phai lenh cho phep chay */
} BaoVe_State;

extern volatile BaoVe_State bao_ve;

/* Goi 1 lan khi Man_Current() nhan sen_run_state == 2U.
 * tx_ms la man_tx_ms cua giao dich vua hoan tat. */
void BaoVe_NhanDong(uint32_t tx_ms, int32_t current_mA);

/* Goi sau SpeedWarning_Update(now) trong APP_MANUAL, ke ca khi STOP.
 * in tro den mot cau truc day du, chi duoc doc trong lan goi nay. */
void BaoVe_Update(uint32_t now, const BaoVe_Input *in);

#ifdef __cplusplus
}
#endif
#endif
