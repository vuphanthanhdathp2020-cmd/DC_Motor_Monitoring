#ifndef CANHBAO_H
#define CANHBAO_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RGB anode chung qua 3 NPN: bit 0 R, bit 1 G, bit 2 B. */
typedef enum {
    CB_TAT = 0, CB_DO = 1, CB_XANH_LA = 2, CB_VANG = 3,
    CB_XANH_DUONG = 4, CB_TIM = 5, CB_XANH_NGOC = 6, CB_TRANG = 7
} CB_Mau;

#define CB_NUT_START  0x01U
#define CB_NUT_STOP   0x02U
#define CB_NUT_RESET  0x04U

/* Dung trong cung mot vong lap, khong goi tu ISR.
 * Sau MX_GPIO_Init(): tat den, tat coi, bat pull-up cho 3 nut.
 * Nut da giu khi khoi dong khong tu phat su kien nhan moi. */
void CanhBao_Init(void);
void CanhBao_Task(void);           /* Goi moi vong lap. */
void CanhBao_DatMau(CB_Mau mau);
void CanhBao_Bip(uint32_t ms);     /* 0: tat. Goi lai se tinh gio tu dau. */
void CanhBao_Tat(void);            /* Tat den va coi. */
uint8_t CanhBao_NutDangGiu(void);  /* Mat na sau chong doi; 0 = da nha. */
uint8_t CanhBao_LayNhan(void);     /* Doc va xoa cac bit nhan moi dang cho. */

#ifdef __cplusplus
}
#endif
#endif
