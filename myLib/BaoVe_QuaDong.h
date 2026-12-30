#ifndef DOAN2_BAOVE_QUADONG_H
#define DOAN2_BAOVE_QUADONG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Buoc 2.2A: chi thu bang du lieu gia lap.
 * Day la KET QUA KIEM THU. Gia tri 1 nghia la phep thu DAT.
 * Vi du trip_ok = 1 KHONG co nghia dong co dang bi ngat.
 */
typedef struct {
    uint8_t normal_ok;     /* Dong nho va dong am gan 0 */
    uint8_t pulse_ok;      /* Mot mau cao roi tro lai binh thuong */
    uint8_t repeat_ok;     /* Nhieu ky PI dung chung mot mau */
    uint8_t warn_ok;       /* Canh bao khi du 3 mau */
    uint8_t clear_ok;      /* Giu canh bao trong vung tre, ha sau 3 mau */
    uint8_t gap_ok;        /* Mau loi hoac qua thua ngat chuoi xac nhan */
    uint8_t trip_ok;       /* Yeu cau dung sau 2 mau cao, loi duoc chot */
    uint8_t reset_ok;      /* Tu choi RESET som, chi xoa khi du dieu kien */
    uint8_t all_ok;        /* Ca 8 phep thu dat */
} BVQD_TestResult;

extern volatile BVQD_TestResult bvqd_test;

/* Goi dung mot lan truoc khi dat pi_last_tick trong main cua CM7.
 * Chay cac moc thoi gian gia lap, khong doi thoi gian thuc.
 * Khong ghi bao_ve, pi_fault, PWM, LED, coi, nut hoac ngoai vi.
 */
void BVQD_TuKiemTra(void);

/* Buoc 2.2B - theo doi dong cap cho DRV8871.
 * Cac moc 80/100/200 mA chi de thu. Nhanh do that khong cat PWM.
 * Buoc 2.2C kiem tra mau thuc khi nguoi dung nhan RESET loi thu.
 */
typedef struct {
    uint8_t running;       /* Ban sao trang thai chay tay */
    uint8_t sample_ok;     /* Mau dong hop le, nhan cach day <= 150 ms */
    int32_t i_mA;          /* Mau gan nhat, co dau. Chi doc khi sample_ok */
    uint32_t dt_ms;        /* Khoang thoi gian giua cac yeu cau doc */
    uint32_t last_count;   /* i_count cua mau moi nhat da nhan, ca khi STOP */
    uint32_t run_samples;  /* Chi dem khi chay. So voi bao_ve.i_run_count */
    uint32_t peak_abs_mA;  /* Max |i_mA| trong lan chay, khong phai dinh xung */
    uint8_t warning;       /* Canh bao thu hien tai. Xem cung sample_ok */
    uint8_t warn_seen;     /* Da tung du 3 mau canh bao trong luot nay */
    uint8_t trip_seen;     /* Da tung du 2 mau muc ngat thu. KHONG cat PWM */
    uint32_t count_errors; /* So ky PI lech bo dem sau khi cap nhat, tu luc boot */
} BVQD_Live;

extern volatile BVQD_Live bvqd_live;

/* Goi 1 lan moi ky PI trong APP_MANUAL, ke ca khi STOP, ngay sau
 * BaoVe_Update(now, &in). Chi goi tu main. Khong goi trong ngat.
 * STOP giu lai thong ke, START moi bat dau thong ke lai tu dau.
 */
void BVQD_GiamSat(uint32_t now);

/* Buoc 2.2C - chi cho thu nghiem tren ban. Khong phai bao ve qua dong that.
 * Dat BVQD_CHO_THU = 0 va build lai de loai bo kha nang kich thu tu Watch.
 * Khi bang 1, van phai dat bvqd_lenh = 1 luc dung VA nhan START vat ly.
 * Khong tu khoi dong. Chi de nghi dung bang Man_Coast trong main.c.
 */
#ifndef BVQD_CHO_THU
#define BVQD_CHO_THU 1U
#endif
#define BVQD_E13 13U

typedef struct {
    uint8_t active;        /* Dang chay kich ban gia lap */
    uint8_t warning;       /* Bao vang va coi qua GiaoDien_Task */
    uint8_t warn_seen;     /* Giu de xem sau khi dung */
    uint8_t trip_seen;     /* Giu de xem sau khi RESET */
    uint8_t locked;        /* E13 dang khoa, chi xem */
    uint8_t low_count;     /* 0..3 mau dong thuc thap khi dung sau E13 */
    int32_t sim_mA;        /* Mau THU gan nhat, khong phai so do */
    uint32_t warn_ms;      /* Moc bao tinh tu START */
    uint32_t trip_ms;      /* Moc yeu cau coast tinh tu START */
} BVQD_Thu;

extern volatile BVQD_Thu bvqd_thu;
extern volatile uint8_t bvqd_lenh; /* Chi ghi 1 khi motor dung. 0 de huy truoc START. */

/* Goi ngay sau Man_Tick, truoc tinh PI, chi trong APP_MANUAL.
 * Tra 1 de yeu cau Man_Coast(BVQD_E13). Khong tu ghi PWM. */
uint8_t BVQD_ThuTruocPI(uint32_t now, uint8_t running, uint8_t fault);

/* Chi goi khi nhan RESET rieng le cho E13 sau khi main da kiem tra
 * bien tro ve 0, truc dung, cam bien va driver. Khong phat lenh START. */
uint8_t BVQD_ResetThu(uint32_t now);

#ifdef __cplusplus
}
#endif
#endif
