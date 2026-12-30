/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "tmv3_auto.h"
#include "ADXL345.h"
#include "SEN0291.h"
#include "DRV8871.h"
#include "GA25_370.h"
#include "DS18B20.h"
#include <stdio.h>
#include <math.h>

#include "CanhBao.h"
#include "BienTro.h"
#include "LCD2004.h"
#include "DienAp.h"
#include "BaoVe.h"
#include "BaoVe_QuaDong.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
#define DUAL_CORE_BOOT_SYNC_SEQUENCE

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* AUTO 30 s: 5 doan x 6 s. Chi dung cho CM7. */
#define AUTO_RUN_MS           30000U
#define AUTO_TEMP_COUNT       (AUTO_RUN_MS / 1000U)
#define MOTOR_OPEN_LOOP_TEST  0
#define SPEED_WARN_ON_RPM       20.0f
#define SPEED_WARN_OFF_RPM      10.0f
#define SPEED_WARN_GRACE_MS     1000U
#define SPEED_WARN_CONFIRM_MS   500U
/* 1: thu canh bao bang sai lech gia; 0: giam sat binh thuong */
#define SPEED_WARN_TEST         0
/* Bo loc trung binh hien thi LCD */

#define LCD_AVG_CAPACITY    20U
#define LCD_RPM_N           20U
#define LCD_CURRENT_N        5U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c4;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* Giao dien dieu khien */

static BienTro_Handle pot;
static LCD2004_Handle lcd;

volatile uint8_t panel_buttons = 0U;
volatile uint8_t panel_adc_ok = 0U;
volatile uint16_t panel_adc = 0U;
volatile uint16_t rpm_goi_y = 0U;

volatile HAL_StatusTypeDef lcd_status = HAL_ERROR;
/* Cam bien nhiet do DS18B20 */

static DS18B20_Handle hDS18B20 = {0};
/* Cam bien nhiet do moi truong */

static DS18B20_Handle hDS_Ambient = {0};

volatile DS18B20_Status ds_ambient_init_status =
    DS18B20_ERROR_STATE;
volatile DS18B20_Status ds_init_status =
    DS18B20_ERROR_STATE;

volatile DS18B20_Status ds_start_status =
    DS18B20_ERROR_STATE;

volatile DS18B20_Status ds_read_status =
    DS18B20_ERROR_STATE;

volatile float temperature_C = 0.0f;
/* Nhiet do moi truong */

volatile float ambient_C = 0.0f;

/* Chenh lech nhiet do */

volatile float delta_T_C = 0.0f;

/* Trang thai doc cam bien moi truong */

volatile DS18B20_Status ds_ambient_read_status =
    DS18B20_ERROR_STATE;

volatile uint8_t ds_valid = 0U;
/* Theo doi nhiet do dinh ky */

volatile uint32_t ds_count = 0U;
volatile uint32_t ds_dt_ms = 0U;
volatile uint32_t ds_error_count = 0U;
volatile uint32_t ds_last_ms = 0U;
volatile uint32_t ds_step_max_us = 0U;

static uint32_t ds_epoch = 0U;

static uint8_t ds_step[2] = {0U, 0U};

/* Luu mau nhiet do trong luot chay motor */

typedef struct
{
    uint32_t ms;

    int16_t raw[2];

    uint8_t status[2];

} TempRow;

static TempRow ds_log[AUTO_TEMP_COUNT];

volatile uint8_t ds_log_count = 0U;

#define VIB_BASELINE_ONLY  0   /* 1: do rung nen; 0: chay PI nhu cu */

static volatile uint8_t  vib_request = 0U;
static volatile uint32_t vib_count   = 0U;
static ADXL345_Handle hADXL = {0};

volatile ADXL345_Status adxl_status = ADXL345_ERROR_NOT_INITIALIZED;
volatile ADXL345_Status adxl_read_status = ADXL345_ERROR_NOT_INITIALIZED;
/* Chup mot mau dong khi motor dang chay */
static uint8_t sen_current_rx[2];

volatile uint8_t sen_continuous_ok = 0U;
volatile uint8_t sen_run_state = 0U;
/* 0: chua doc; 1: dang doc; 2: co mau moi; 3: loi */

volatile int32_t  sen_run_current_mA = 0;
volatile float    sen_run_rpm = 0.0f;
volatile uint32_t sen_run_time_ms = 0U;

static SEN0291_Handle hSEN = {0};
volatile uint8_t sen_addr = 0U;  /* 0: chua tim thay */
volatile SEN0291_Status sen_status = SEN0291_ERROR_NOT_INITIALIZED;
volatile SEN0291_Status sen_read_status = SEN0291_ERROR_NOT_INITIALIZED;
DRV8871_Handle hDRV8871 = {0};
GA25_370_Handle hGA25 = {0};

volatile DRV8871_Status drv_status;
volatile GA25_370_Status encoder_status;

/* Cac bien theo doi trong Keil Watch */
volatile uint8_t test_ready   = 0;
volatile uint8_t test_request = 0;
volatile uint8_t test_running = 0;
volatile uint8_t test_done    = 0;

volatile float duty_percent = 0.0f;
volatile float rpm = 0.0f;
volatile int32_t delta_count = 0;
volatile uint32_t encoder_count = 0;
/* Cau truc bo loc trung binh truot */

typedef struct
{
    float samples[LCD_AVG_CAPACITY];

    float sum;

    uint8_t index;

    uint8_t count;

} LCD_AvgState;


/* Bo loc toc do cho LCD */

static LCD_AvgState rpm_avg = {0};


/* Gia tri toc do sau khi loc */

volatile float rpm_lcd = 0.0f;
/* Bo loc dong dien cho LCD */

static LCD_AvgState current_avg = {0};

/* Dong dien sau khi loc */

volatile float current_lcd_mA = 0.0f;
static uint32_t test_start_tick = 0;

/* Toc do dat: RPM */
volatile float speed_setpoint = 30.0f;

/* He so khoi dau de thu, chua phai thong so da tinh chinh */
volatile float pi_kp = 0.0866f;
volatile float pi_ki = 1.733f;

/* Cac bien quan sat */
volatile float speed_error = 0.0f;
volatile float pi_integral = 0.0f;

/*
 * pi_fault:
 * 0: Khong loi
 * 1: RPM nguoc dau mong doi
 * 2: Loi doc encoder
 * 3: Loi goi ham dieu khien driver
 * 4: Toc do dat ngoai pham vi thu
 */
volatile uint8_t pi_fault = 0U;
volatile uint8_t reset_dbg = 0U;
volatile uint8_t reset_pd5 = 1U;
volatile uint32_t reset_count = 0U;
/* R4 - RESET chung cua bang dieu khien (PD5, nhan = 0).
 * Xanh duong = da yeu cau coast va dang cho. Chi manual_ready moi
 * bao san sang START. Xanh la = MANUAL dang chay.
 * reset_src: 1 CanhBao, 2 PD5, 3 Watch (chi cho E13 gia lap).
 * reset_raw_count dem canh xuong thuc, ke ca doi phim.
 * reset_count dem so lan nhan da xu ly, moi lan giu chi dem mot.
 * reset_lock luu ma su co phan cung chan START, khong xoa bang nut. */
volatile uint8_t reset_ver = 0U;
volatile uint32_t reset_raw_count = 0U;
volatile uint8_t reset_demo = 0U;
volatile uint8_t reset_src = 0U;
volatile uint8_t reset_last_fault = 0U;
volatile uint8_t reset_wait = 0U;
volatile uint8_t reset_lock = 0U;
static uint8_t reset_held;
static uint32_t reset_last_down;
static uint8_t reset_auto_ready;
static uint8_t auto_drain;
static uint32_t auto_drain_ms;
static uint8_t auto_end_queued;
static uint8_t reset_end_pending;
static uint8_t reset_end_code;
static uint8_t reset_end_warn;
static uint32_t pi_last_tick = 0U;

/* Theo doi khoang thoi gian giua cac lan dieu khien */
volatile uint32_t control_dt_ms = 0U;
volatile uint32_t control_dt_max_ms = 0U;


volatile HAL_StatusTypeDef uart_status = HAL_OK;
volatile uint32_t uart_tx_count = 0U;

/* Canh bao sai lech toc do */
volatile uint8_t speed_warn = 0U;
volatile uint8_t speed_warn_seen = 0U;
volatile uint8_t speed_warn_ready = 0U;
volatile uint32_t speed_warn_hold_ms = 0U;
#if MOTOR_OPEN_LOOP_TEST || SPEED_WARN_TEST || VIB_BASELINE_ONLY
#error Set all three test switches to 0 before using MANUAL and AUTO.
#endif

/* Chon mot lan moi lan khoi dong. test_running chi danh cho AUTO/CSV. */
#define APP_IDLE    0U
#define APP_MANUAL  1U
#define APP_AUTO    2U
volatile uint8_t app_mode = APP_IDLE;
volatile uint8_t manual_running = 0U;
volatile uint8_t manual_ready = 0U;
volatile uint8_t manual_current_ok = 0U;
volatile uint32_t manual_dt_max_ms = 0U;

static uint32_t man_last_motion;
static uint32_t man_last_stop;
static uint32_t man_last_current;
static uint32_t man_tx_ms;
static uint8_t man_sensor_error;
static uint8_t man_start_armed;
static uint8_t man_inputs_clear;
static uint32_t man_clear_since;

/* pi_fault: 5 tre PI, 6 ghi AUTO, 7 ADC, 8 nhiet do, 9 mat xung,
 * 10 huy AUTO bang STOP, 11 dong I2C, 12 LCD, 13 thu qua dong 2.2C. */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include "sen_log_csv.h"
#include "vib_pi.h"
#include "vib_manual.h"

/* TinyML V3 - chi quan sat phien AUTO 30 s.
 * 0 cho, 1 dang phan tich, 2 da chot ket qua, 3 huy/khong hop le.
 * Nhan 0 Normal, 1 Load, 2 Imbalance, 3 Stall, 255 chua co nhan.
 * Watch chi doc. Khong dieu khien PWM, START, STOP hay xoa loi.
 */
#if AUTO_RUN_MS != 30000U || TM_H755_MODEL_VERSION != 3 || TM_H755_CLASSES != 4
#error "TinyML V3 requires the 30 s AUTO firmware and four classes"
#endif
volatile uint32_t ai_tu_kiem_tra = 0U;
volatile uint32_t ai_trang_thai = 0U;
volatile uint32_t ai_ma_loi = 0U;
volatile uint32_t ai_so_mau = 0U;
volatile uint32_t ai_so_cua_so = 0U;
volatile uint32_t ai_nhan_2s = TM_INVALID;
volatile uint32_t ai_nhan_cuoi = TM_INVALID;
volatile uint32_t ai_so_dong_y = 0U;
volatile uint32_t ai_can_xem = 0U;
volatile float ai_diem_pct = 0.0f;
volatile float ai_diem_2s_pct = 0.0f;
volatile uint8_t ai_ds_nhan[10] = {255,255,255,255,255,255,255,255,255,255};

static TMV3_Run ai_run;
static struct {
    uint32_t ms, vib_ms, i_ms;
    long ref10, rpm10, pwm10, ma;
    int x, y, z;
    uint8_t pending;
} ai_sample;

static void AI_Huy(uint32_t code)
{
    if (ai_trang_thai != 1U) return;
    ai_sample.pending = 0U;
    TMV3_Abort(&ai_run);
    ai_nhan_cuoi = TM_INVALID;
    ai_diem_pct = 0.0f;
    ai_so_dong_y = 0U;
    ai_can_xem = 1U;
    ai_ma_loi = code;
    ai_trang_thai = 3U;
}

static void AI_BatDau(void)
{
    unsigned j;
    TMV3_Begin(&ai_run);
    ai_sample.pending = 0U;
    ai_so_mau = 0U;
    ai_so_cua_so = 0U;
    ai_diem_2s_pct = 0.0f;
    ai_nhan_2s = TM_INVALID;
    ai_nhan_cuoi = TM_INVALID;
    ai_so_dong_y = 0U;
    ai_diem_pct = 0.0f;
    ai_can_xem = 0U;
    ai_ma_loi = 0U;
    for (j = 0U; j < 10U; ++j) ai_ds_nhan[j] = TM_INVALID;
    ai_trang_thai = 1U;
    if (ai_tu_kiem_tra != 1U) AI_Huy(1U);
}

/* Chup dung cac truong nguyen cua goi V sau khi Vib_Line tao goi.
 * Khong danh dau mau dong moi dua vao tri so mA. TMV3_Record so moc i_ms.
 * Ca producer va consumer deu chay trong vong lap chinh, khong o ngat. */
static void AI_NhanMau(void)
{
    if (ai_trang_thai != 1U) return;
    if (ai_sample.pending) { AI_Huy(3U); return; }
    ai_sample.ms = pi_last_tick - test_start_tick;
    ai_sample.vib_ms = vib_ms;
    ai_sample.i_ms = senlog_last.time_ms;
    ai_sample.ref10 = (long)(speed_setpoint * 10.0f);
    ai_sample.rpm10 = (long)(rpm * 10.0f);
    ai_sample.pwm10 = (long)(duty_percent * 10.0f);
    ai_sample.ma = senlog_last.current_mA;
    ai_sample.x = Vib_Axis(0U);
    ai_sample.y = Vib_Axis(2U);
    ai_sample.z = Vib_Axis(4U);
    ai_sample.pending = 1U;
}

static void AI_CapNhatCuaSo(void)
{
    unsigned idx, label;
    if (ai_run.count == ai_so_cua_so || !ai_run.count || ai_run.count > 10U)
        return;
    idx = ai_run.count - 1U;
    label = ai_run.cls[idx];
    if (label >= 4U) { AI_Huy(4U); return; }
    ai_ds_nhan[idx] = (uint8_t)label;
    ai_nhan_2s = label;
    ai_diem_2s_pct = ai_run.score[idx][label] * 100.0f;
    ai_so_cua_so = ai_run.count;
}

/* Chi xu ly mot mau khi con thoi gian truoc ky PI ke tiep.
 * Neu khong kip, bao loi AI rieng thay vi cho hoac ghi de mau. */
static void AI_XuLyMau(void)
{
    if (ai_trang_thai != 1U || !ai_sample.pending) return;
    if (test_running && (uint32_t)(HAL_GetTick() - pi_last_tick) >= 8U) return;
    ai_sample.pending = 0U;
    TMV3_Record(&ai_run, ai_sample.ms, ai_sample.ref10, ai_sample.rpm10,
                ai_sample.pwm10, ai_sample.vib_ms, ai_sample.x, ai_sample.y,
                ai_sample.z, ai_sample.i_ms, ai_sample.ma);
    ai_so_mau = ai_run.rows;
    if (ai_run.state != 1U) { AI_Huy(4U); return; }
    AI_CapNhatCuaSo();
}

/* Chi chot sau khi da goi Coast thanh cong. Khong cho AI tri hoan dung. */
static void AI_KetThuc(void)
{
    uint8_t label;
    if (ai_trang_thai != 1U || test_running) return;
    if (!test_done || pi_fault || vib_error || senlog_error) {
        AI_Huy(2U);
        return;
    }
    AI_XuLyMau();
    if (ai_trang_thai != 1U) return;
    if (ai_run.rows != vib_count) { AI_Huy(5U); return; }
    label = TMV3_Finish(&ai_run);
    if (label >= 4U || ai_run.count != 10U) { AI_Huy(5U); return; }
    AI_CapNhatCuaSo();
    if (ai_trang_thai != 1U) return;
    ai_nhan_cuoi = label;
    ai_diem_pct = ai_run.mean[label] * 100.0f;
    ai_so_dong_y = ai_run.valid;
    ai_can_xem = (ai_run.valid < 7U || ai_run.mean[label] < 0.60f ||
                  speed_warn_seen || label == TM_STALL) ? 1U : 0U;
    ai_trang_thai = 2U;
}

/* Toi da 20 ky tu. Giu dong 4 danh cho canh bao va RESET. */
static void AI_DongLCD(char *s, size_t capacity)
{
    static const char *const names[4] = {"NORMAL","LOAD","IMBALANCE","STALL"};
    const unsigned label = (unsigned)ai_nhan_cuoi;
    if (ai_trang_thai == 2U && label < 4U) {
        const unsigned p = (unsigned)(ai_diem_pct * 10.0f + 0.5f);
        (void)snprintf(s, capacity, "AI%s%s %u.%u%%",
                       ai_can_xem ? "! " : " ", names[label], p/10U, p%10U);
    } else {
        (void)snprintf(s, capacity, "AI CHUA DAT L%u", (unsigned)ai_ma_loi);
    }
}

/* TinyML V4 / MANUAL. Chi doc cac mau da co. Khong dieu khien motor.
 * Dung cung TM_Add / TM4_EndCore nhu AUTO, khong goi TMV3_Record vi MANUAL
 * khong co lich 5 bac. Moi cua so doc lap, khong trung nhau.
 * Watch: bien ai_m_* chi doc. ai_* cua AUTO duoc giu rieng. */
#ifndef TM_V4_RANGE_30_90
#error "Use CM7/Core/Inc/tinyml_h755.h from the 30..90 package"
#endif
#define AI_M_MS          2000U
#define AI_M_MIN_PCT       60.0f  /* Chi la quy uoc hien thi, chua hieu chuan. */

/* Chi loc phep chon moc AI trong dai 30..90 RPM.
 * SET cua PI, bien tro, PWM va dieu kien dung giu nguyen. */
#define AIM_NEAR_RPM       2U
#define AIM_NEAR_MS      250U

enum {
    AIM_STOP=0, AIM_OTHER=1, AIM_SETTLE=2, AIM_COLLECT=3,
    AIM_OK=4, AIM_REJECT=5, AIM_SELFTEST=6, AIM_UNSURE=7
};
volatile uint32_t ai_m_trang_thai = AIM_STOP;
volatile uint32_t ai_m_set = 0U;
volatile uint32_t ai_m_nhan = TM_INVALID;      /* 255 neu khong cong bo nhan */
volatile uint32_t ai_m_nhan_2s = TM_INVALID;   /* argmax tho truoc loc diem */
volatile float ai_m_diem_pct = 0.0f;
volatile uint32_t ai_m_so_cua_so = 0U;         /* da tinh diem, ke ca CHUA RO */
volatile uint32_t ai_m_bo_qua = 0U;            /* so cua so bi loai */
volatile uint32_t ai_m_nv = 0U, ai_m_ni = 0U;  /* cua so vua ket thuc */
volatile uint32_t ai_m_loi = 0U;
volatile uint32_t ai_m_tinh_us_max = 0U;  /* chi TM4_ManualEnd, TIM2 nhu DS18B20 */

/* Them ai_m_kiem vao Watch va mo dau '+'. Giu sau STOP de doc an toan.
 * Tu xoa khi nhan START hop le ke tiep. */
typedef struct {
    uint32_t set_min, set_max, dao_nhe;
    uint32_t ngat_set, ngat_bao, ngat_tre;
    uint32_t co_diem, chua_ro, bi_loai;
    uint32_t loi_cu, nv_loi, ni_loi;
} AI_M_Diag;
volatile AI_M_Diag ai_m_kiem;
volatile uint32_t ai_m_gan_dung = 0U;

static void AI_M_StartDiag(unsigned set)
{
    const AI_M_Diag blank = {0};
    static const TM4_Trial empty_trial = {0};
    v4_luot = empty_trial;
    ai_m_kiem = blank;
    ai_m_kiem.set_min = set;
    ai_m_kiem.set_max = set;
}

static struct {
    TM_Window win;
    uint32_t last_exact;
    unsigned off_samples;
    uint8_t near_set;
    uint32_t start, last_i_seq, vib_errors, last_tick;
    uint8_t collecting, active, bad;
} aim;
static uint32_t aim_i_seq;
static int32_t aim_i_ma;

/* Chi cap nhat khi Man_Current da chap nhan MOT giao dich Current.
 * Khong dung gia tri trung binh tren LCD hay so sanh hai tri so mA. */
static void AI_M_Current(int32_t ma)
{
    aim_i_ma = ma;
    ++aim_i_seq;
}

static void AI_M_ClearLabel(unsigned state)
{
    ai_m_gan_dung = 0U;
    ai_m_nhan = TM_INVALID;
    ai_m_nhan_2s = TM_INVALID;
    ai_m_diem_pct = 0.0f;
    ai_m_trang_thai = state;
}

/* Huy ngay khi STOP, RESET, loi, doi moc AI hoac co canh bao uu tien.
 * Trang thai cu khong the xuat hien lai khi nhan START ke tiep. */
static void AI_M_Reset(uint32_t now, unsigned ref, unsigned state)
{
    aim.active = (state == AIM_SETTLE);
    aim.collecting = aim.bad = 0U;
    aim.last_exact = now;
    aim.near_set = 0U;
    aim.off_samples = 0U;
    aim.start = now;
    aim.last_tick = now - 1U;
    aim.last_i_seq = aim_i_seq;
    aim.vib_errors = man_vib_errors;
    ai_m_set = ref;
    ai_m_so_cua_so = ai_m_bo_qua = 0U;
    ai_m_nv = ai_m_ni = ai_m_loi = 0U;
    ai_m_tinh_us_max = 0U;
    AI_M_ClearLabel(state);
}

/* Khong bao lai nhan cu neu da phat hien mot khoang du lieu bi loi. */
static void AI_M_Bad(uint8_t reason)
{
    if (!aim.bad) {
        aim.bad = reason;
        ai_m_loi = reason;
        AI_M_ClearLabel(AIM_REJECT);
    }
}

/* Sau PI va bao ve. Chi cho phep mot dao dong ngan so voi moc that.
 * Khoang cho tinh tu lan CUOI SET dung moc. Khong tu noi them thoi gian
 * neu bien tro luan phien, vi du 59 -> 61 -> 59, ma khong ve 60. */
static void AI_M_Tick(uint32_t now)
{
    const unsigned set = rpm_goi_y;
    unsigned ref = set;
    unsigned state = AIM_SETTLE;
    if (set < ai_m_kiem.set_min) ai_m_kiem.set_min = set;
    if (set > ai_m_kiem.set_max) ai_m_kiem.set_max = set;

    if (app_mode != APP_MANUAL || !manual_running || pi_fault ||
        reset_lock || reset_wait || reset_held || speed_warn || bvqd_thu.warning)
        state = AIM_STOP;
    else if (ai_tu_kiem_tra != 1U) state = AIM_SELFTEST;
    else if (speed_setpoint != (float)set) state = AIM_OTHER;
    else if (TM_SpeedIndex(set) < 0) {
        /* Nhay qua bien 1 RPM toi da 30 ms. Chi giu moc thoi gian,
         * bo mau ngoai dai va an nhan ngay. Khong du doan ngoai dai. */
        if (aim.active && !aim.bad &&
            ((ai_m_set == 30U && set == 29U) || (ai_m_set == 90U && set == 91U)) &&
            (uint32_t)(now - aim.last_exact) <= 30U) {
            if (!aim.near_set) ++ai_m_kiem.dao_nhe;
            aim.near_set = 1U;
            ref = ai_m_set;
            AI_M_ClearLabel(AIM_OTHER);
        } else state = AIM_OTHER;
    } else if (aim.active && set != ai_m_set &&
             set + AIM_NEAR_RPM >= ai_m_set && set <= ai_m_set + AIM_NEAR_RPM &&
             (uint32_t)(now - aim.last_exact) <= AIM_NEAR_MS) {
        if (!aim.near_set) ++ai_m_kiem.dao_nhe;
        aim.near_set = 1U;
        ref = ai_m_set;
    } else {
        aim.last_exact = now;
        aim.near_set = 0U;
    }

    if (state != AIM_SETTLE) {
        if (aim.active) {
            if (state == AIM_OTHER) ++ai_m_kiem.ngat_set;
            if (speed_warn || bvqd_thu.warning) ++ai_m_kiem.ngat_bao;
        }
        if (ai_m_trang_thai != state || aim.active)
            AI_M_Reset(now, 0U, state);
        return;
    }
    if (!aim.active || ai_m_set != ref) {
        if (aim.active) ++ai_m_kiem.ngat_set;
        AI_M_Reset(now, ref, AIM_SETTLE);
        return;
    }
    if (ai_m_trang_thai == AIM_OTHER && TM_SpeedIndex(set) >= 0)
        ai_m_trang_thai = aim.collecting ? AIM_COLLECT : AIM_SETTLE;
    if (!aim.collecting) return;
    if (!manual_current_ok || man_sensor_error || dien_ap.ovf ||
        (uint32_t)(now - man_last_current) > 200U) AI_M_Bad(1U);
    if (man_vib_errors != aim.vib_errors || man_vib_timeout ||
        (uint32_t)(now - mv_last_sample) > 50U) AI_M_Bad(2U);
    if (encoder_status != GA25_370_OK || control_dt_ms >= 20U) AI_M_Bad(3U);
    if ((uint32_t)(now - aim.start) >= AI_M_MS + 50U) AI_M_Bad(4U);
}

static void AI_M_Close(void)
{
    float p[4];
    uint8_t top = TM_INVALID;
    ai_m_nv = aim.win.n;
    ai_m_ni = aim.win.ni;
    if (!aim.bad && (aim.win.n < 180U || aim.win.n > 210U ||
                     aim.win.ni < 18U || aim.win.ni > 22U ||
                     aim.win.last_ms < AI_M_MS - 50U)) AI_M_Bad(5U);
    /* Khong cong bo neu qua nua so mau rung co SET lech moc. */
    if (!aim.bad && aim.off_samples * 2U > aim.win.n) AI_M_Bad(7U);
    if (!aim.bad) {
        const uint16_t t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
        uint16_t us;
        top = TM4_ManualEnd(&aim.win, p);
        us = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - t0);
        if (us > ai_m_tinh_us_max) ai_m_tinh_us_max = us;
        if (top >= 4U) AI_M_Bad(6U);
    }
    if (aim.bad) {
        ++ai_m_bo_qua;
        ++ai_m_kiem.bi_loai;
        ai_m_kiem.loi_cu = aim.bad;
        ai_m_kiem.nv_loi = aim.win.n;
        ai_m_kiem.ni_loi = aim.win.ni;
        return;
    }
    ai_m_loi = 0U;
    ai_m_gan_dung = (aim.off_samples != 0U) ? 1U : 0U;
    ai_m_nhan_2s = top;
    ai_m_diem_pct = 100.0f * p[top];
    if (ai_m_diem_pct < AI_M_MIN_PCT) {
        ai_m_nhan = TM_INVALID;
        ai_m_trang_thai = AIM_UNSURE;
        ++ai_m_kiem.chua_ro;
    } else {
        ai_m_nhan = top;
        ai_m_trang_thai = AIM_OK;
    }
    ++ai_m_so_cua_so;
    ++ai_m_kiem.co_diem;
}

/* Goi trong thoi gian trong giua hai lan PI. Khong tinh trong ngat.
 * Chot cua so truoc, sau do moi cho mau o bien trai vao cua so ke tiep.
 * Moi chu ky chi xu ly toi da mot mau XYZ. Neu thieu mau thi bo cua so,
 * khong cho doi, khong noi suy, khong phat lai mau gia toc hay dong cu. */
static void AI_M_Service(uint8_t have_xyz)
{
    uint32_t t, offset;
    unsigned fresh;
    if (!aim.active || !manual_running || pi_fault) return;
    if (TM_SpeedIndex(rpm_goi_y) < 0 || ai_m_trang_thai == AIM_OTHER) {
        aim.last_i_seq = aim_i_seq;
        return;
    }
    t = pi_last_tick;
    if (!have_xyz && aim.last_tick == t) return;
    if ((uint32_t)(HAL_GetTick() - t) >= 8U) return;
    aim.last_tick = t;
    offset = (uint32_t)(t - aim.start);
    if (offset >= AI_M_MS) {
        if (aim.collecting) AI_M_Close();
        else ai_m_trang_thai = AIM_COLLECT;
        aim.start += AI_M_MS;
        offset -= AI_M_MS;
        if (offset > 50U) {  /* khong chay bu nhieu cua so */
            ++ai_m_kiem.ngat_tre;
            /* Khong bat dau ngoai dai 30..90 RPM. */
            if (TM_SpeedIndex(rpm_goi_y) < 0)
                AI_M_Reset(t, 0U, AIM_OTHER);
            else AI_M_Reset(t, rpm_goi_y, AIM_SETTLE);
            return;
        }
        aim.collecting = 1U;
        aim.off_samples = 0U;
        aim.bad = 0U;
        aim.vib_errors = man_vib_errors;
        TM_Begin(&aim.win, ai_m_set);
    }
    if (!have_xyz || mv_cycle != t) return;

    fresh = (aim.last_i_seq != aim_i_seq);
    aim.last_i_seq = aim_i_seq;
    if (!aim.collecting || aim.bad) return;
    if (!manual_current_ok || man_sensor_error || dien_ap.ovf ||
        (uint32_t)(t - man_last_current) > 200U) { AI_M_Bad(1U); return; }
    if (man_vib_timeout || man_vib_errors != aim.vib_errors ||
        (!aim.win.n && offset > 50U)) { AI_M_Bad(2U); return; }
    if (encoder_status != GA25_370_OK || !isfinite(rpm) || !isfinite(duty_percent) ||
        duty_percent < 0.0f || duty_percent > 40.0f) {
        AI_M_Bad(3U);
        return;
    }
    /* Vib_Line (AUTO) cat ve 0.1 RPM va 0.1 diem phan tram truoc khi gui. */
    if (aim.near_set) ++aim.off_samples;
    TM_Add(&aim.win, offset, ai_m_set,
           (float)Vib_Axis(0U)*0.0039f, (float)Vib_Axis(2U)*0.0039f,
           (float)Vib_Axis(4U)*0.0039f, (float)(long)(rpm*10.0f)/10.0f,
           (float)(long)(duty_percent*10.0f)/10.0f, fresh, (float)aim_i_ma);
    if (aim.win.bad) AI_M_Bad(4U);
}

/* Man_Msg xu ly STOP, loi va canh bao truoc khi goi ham nay. */
static const char *AI_M_Line(void)
{
    static const char *const name[4] = {"NORMAL","LOAD","IMBALANCE","STALL"};
    static char line[21];
    const unsigned label = (unsigned)ai_m_nhan;
    const unsigned d = (unsigned)(ai_m_diem_pct * 10.0f + 0.5f);
    switch (ai_m_trang_thai) {
    case AIM_OTHER:    return "AI: SET 30-90 RPM";
    case AIM_SETTLE: {
        const uint32_t elapsed = HAL_GetTick() - aim.start;
        const unsigned deci = (elapsed < AI_M_MS) ?
            (unsigned)((AI_M_MS - elapsed + 99U) / 100U) : 0U;
        (void)snprintf(line, sizeof(line), "AI CHO ON DINH %u.%us",
                       deci/10U, deci%10U);
        return line;
    }
    case AIM_COLLECT:  return "AI DANG DO 2s";
    case AIM_REJECT:
        if (ai_m_loi == 7U) return "AI GIU SET ON DINH";
        (void)snprintf(line, sizeof(line), "AI KIEM TRA MAU L%u",
                       (unsigned)(ai_m_loi % 10U));
        return line;
    case AIM_SELFTEST: return "AI LOI TU KIEM TRA";
    case AIM_UNSURE:
        (void)snprintf(line, sizeof(line), "AI CHUA RO %u.%u%%", d/10U, d%10U);
        return line;
    case AIM_OK:
        if (label >= 4U) return "AI KIEM TRA MAU";
        (void)snprintf(line, sizeof(line), "AI%s%s %u.%u%%",
                       label == TM_STALL ? "! " : (ai_m_gan_dung ? "* " : " "),
                       name[label], d/10U, d%10U);
        return line;
    default: return "MANUAL";
    }
}

/* ========================================= */
/* BO LOC TRUNG BINH TRUOT CHO LCD           */
/* ========================================= */

/* Xoa trang thai bo loc */

static void LCD_AvgReset(LCD_AvgState *f)
{
    f->sum = 0.0f;

    f->index = 0U;

    f->count = 0U;
}


/* Them mau moi va tinh trung binh */

static float LCD_AvgPush(
    LCD_AvgState *f,
    uint8_t n,
    float sample)
{
    /* Kiem tra kich thuoc bo loc */

    if (n == 0U || n > LCD_AVG_CAPACITY)
    {
        return 0.0f;
    }

    /* Neu da du so mau thi loai mau cu nhat */

    if (f->count == n)
    {
        f->sum -= f->samples[f->index];
    }
    else
    {
        f->count++;
    }

    /* Ghi mau moi */

    f->samples[f->index] = sample;

    /* Cong mau moi vao tong */

    f->sum += sample;

    /* Tang vi tri ghi */

    f->index++;

    /* Quay ve dau bo dem */

    if (f->index >= n)
    {
        f->index = 0U;
    }

    /* Tra ve gia tri trung binh */

    return f->sum / (float)f->count;
}
/* Anh xa nut: START PD7, STOP PD6, RESET PD5 (nhan = muc 0).
 * Cac ham nay chi chay tu main. Khong goi trong ngat I2C. */
static void Man_Coast(uint8_t reason)
{
    drv_status = DRV8871_Coast(&hDRV8871);
    if (drv_status != DRV8871_OK) reason = 3U;
    if (!pi_fault && reason) pi_fault = reason;
    manual_running = 0U;
    AI_M_Reset(0U, 0U, AIM_STOP);
    manual_ready = 0U;
    man_start_armed = 0U;
    man_inputs_clear = 0U;
    test_request = 0U;
    duty_percent = 0.0f;
    pi_integral = 0.0f;
    speed_error = 0.0f;
    speed_setpoint = 0.0f;
}

/* STOP dat uu tien cao. Kiem tra ca tin hieu tho, khong doi 25 ms.
 * Nha STOP khong tao lenh chay moi. */
static uint8_t Man_StopDown(void)
{
    return ((panel_buttons & CB_NUT_STOP) != 0U ||
            HAL_GPIO_ReadPin(BTN_STOP_GPIO_Port, BTN_STOP_Pin) == GPIO_PIN_RESET)
           ? 1U : 0U;
}

/* MOT duong RESET cho moi trang thai. Khong doi toc do dat ve 0,
 * khong doi du mau, khong can biet ma loi moi duoc nhan RESET.
 * Chi ghi tu vong lap chinh, khong goi trong ngat. */
static void Man_ResetAll(uint8_t src)
{
    uint8_t old_fault = pi_fault;
    uint8_t was_auto = (uint8_t)(app_mode == APP_AUTO);
    uint8_t was_running = test_running;
    uint32_t now = HAL_GetTick();

    if (reset_held) return;
    reset_held = 1U;
    reset_last_down = now;
    reset_src = src;
    ++reset_count;
    reset_last_fault = old_fault;

    /* Dung truoc khi xu ly hien thi. Man_Coast xoa PWM, PI va lenh START. */
    test_running = 0U;
    Man_Coast(0U);
    AI_Huy(2U);
    man_last_stop = now;
    man_last_motion = now;
    reset_wait = 1U;
    bvqd_lenh = 0U;
    reset_demo = 0U;

    if (was_auto) {
        /* Khong bao thanh cong neu ngat giua luot. Giu khuon dang END
         * cua vib_pi.h, gui sau ban tin dang truyen. */
        if (!auto_end_queued) {
            reset_end_pending = 1U;
            reset_end_code = old_fault ? old_fault :
                ((was_running || !test_done) ? 10U : 0U);
            reset_end_warn = speed_warn_seen;
        }
        auto_drain = 1U;
        auto_drain_ms = now;
        app_mode = APP_MANUAL;
    }
    if (app_mode == APP_IDLE && test_ready) reset_auto_ready = 1U;
    test_done = 0U;
    test_ready = 0U;
    test_request = 0U;
    speed_warn = 0U;
    speed_warn_seen = 0U;
    speed_warn_ready = 0U;
    speed_warn_hold_ms = 0U;
    CanhBao_Bip(0U);

    /* Bao toan lien dong khoi dong lai, ke ca khi bam RESET nhieu lan.
     * Neu lenh dung that bai thi khong bao da dung. */
    if (drv_status != DRV8871_OK) {
        reset_lock = 3U;
        pi_fault = 3U;
        reset_dbg = 8U;
        return;
    }
    if (!reset_lock && (old_fault == 3U || old_fault == 11U ||
                        old_fault == 12U || old_fault > BVQD_E13))
        reset_lock = old_fault;
    if (!reset_lock && man_sensor_error) reset_lock = 11U;
    if (!reset_lock && lcd_status != HAL_OK) reset_lock = 12U;
    pi_fault = 0U;
    reset_dbg = 6U;
}

/* Xu ly muc PD5 tai moi vong quet va ngay truoc khi xuat PWM.
 * Chap nhan ngay lan dau, chi cho nhan tiep sau khi nha on dinh 50 ms.
 * Khong can giu phim den dung ky PI. */
static void Man_StopCheck(void)
{
    uint8_t low = (uint8_t)(HAL_GPIO_ReadPin(BTN_RESET_GPIO_Port,
                                              BTN_RESET_Pin) == GPIO_PIN_RESET);
    if (low && reset_pd5) ++reset_raw_count;
    reset_pd5 = low ? 0U : 1U;

    if (low || (panel_buttons & CB_NUT_RESET)) {
        if (!reset_held) Man_ResetAll(low ? 2U : 1U);
        reset_last_down = HAL_GetTick();
    } else if (reset_held &&
               (uint32_t)(HAL_GetTick() - reset_last_down) >= 50U) {
        reset_held = 0U;
    }
    if (reset_demo) {
        uint8_t cmd = reset_demo;
        reset_demo = 0U;
        if (cmd == 1U && app_mode == APP_MANUAL && pi_fault == BVQD_E13 &&
            !manual_running && !test_running)
            Man_ResetAll(3U);
    }
    if (!Man_StopDown() && !reset_held) return;

    man_last_stop = HAL_GetTick();
    man_start_armed = 0U;
    man_inputs_clear = 0U;
    manual_ready = 0U;
    test_request = 0U;
    if (manual_running) Man_Coast(0U);
    if (test_running) {
        test_running = 0U;
        test_done = 0U;
        test_ready = 0U;
        Man_Coast(10U);
        AI_Huy(2U);
    }
}

static uint8_t Man_TempOK(uint32_t now)
{
    return (ds_valid && (uint32_t)(now - ds_last_ms) < 1500U) ? 1U : 0U;
}

static uint8_t Man_HardwareOK(void)
{
    return (adxl_status == ADXL345_OK && sen_continuous_ok &&
            ds_init_status == DS18B20_OK &&
            ds_ambient_init_status == DS18B20_OK) ? 1U : 0U;
}

/* MANUAL dung lai callback I2C1 va thanh ghi Current cua SEN0291.
 * Khong dung SenLog_Update trong MANUAL: bo ghi AUTO dung o 29.9 s. */
static void Man_Current(uint32_t now)
{
	    /* Kiem tra dieu kien cho phep doc dien ap */

    uint8_t allow_voltage = (uint8_t)(
        sen_continuous_ok &&
        manual_current_ok &&
        !man_sensor_error &&
        sen_run_state == 0U &&
        vib_phase == 0U &&
        vib_error == 0U
    );

    /* Xu ly do dien ap dinh ky 500 ms */

    if (DienAp_Task(
            &hSEN,
            now,
            man_tx_ms,
            allow_voltage
        ) != 0U)
    {
        man_sensor_error = 1U;
        manual_current_ok = 0U;

        return;
    }

    /* Cho giao dich dien ap hoan thanh */

    if (DienAp_Busy()) return;
  if (man_sensor_error) return;

/* Da nhan duoc mau dong dien moi */

if (sen_run_state == 2U)
{
    /* Xoa bo loc neu du lieu truoc do khong hop le
       hoac khoang cach giua hai mau qua lon */

    if (!manual_current_ok ||
        (uint32_t)(now - man_last_current) > 200U)
    {
        LCD_AvgReset(&current_avg);
    }

    /* Loc trung binh dong dien */

    current_lcd_mA = LCD_AvgPush(
        &current_avg,
        LCD_CURRENT_N,
        (float)sen_run_current_mA
    );

    /* Cap nhat trang thai nhu cu */

    manual_current_ok = 1U;

    man_last_current = now;
/* Gui mau dong dien moi cho thu vien bao ve */

BaoVe_NhanDong(man_tx_ms, sen_run_current_mA);
    AI_M_Current(sen_run_current_mA);
    sen_run_state = 0U;
}
    if (sen_run_state == 3U ||
        (sen_run_state == 1U && (uint32_t)(now - man_tx_ms) >= 50U)) {
        man_sensor_error = 1U;
        manual_current_ok = 0U;
    }
    if (man_sensor_error) return;
    if (manual_current_ok && (uint32_t)(now - man_last_current) > 200U)
        manual_current_ok = 0U;
    if (sen_run_state || (uint32_t)(now - man_tx_ms) < 100U) return;

/* Cho ADXL345 doc xong truoc */
if (vib_phase != 0U) return;

man_tx_ms = now;
sen_run_state = 1U;
    if (HAL_I2C_Mem_Read_IT(&hi2c1, (uint16_t)(sen_addr << 1),
                            0x04U, I2C_MEMADD_SIZE_8BIT, sen_current_rx, 2U)
        != HAL_OK) {
        sen_run_state = 3U;
        man_sensor_error = 1U;
        manual_current_ok = 0U;
    }
}

/* Sau khi huy AUTO, cho callback I2C cua AUTO ket thuc truoc khi
 * cho MANUAL dung lai bus. Khong bo co giao dich dang chay. */
static void Man_EndAutoBus(uint32_t now)
{
    if (vib_phase == 2U || vib_phase == 4U || sen_run_state == 1U) {
        if ((uint32_t)(now - auto_drain_ms) >= 50U && !reset_lock)
            reset_lock = 11U;
        return;
    }
    if ((vib_error || sen_run_state == 3U || senlog_error) && !reset_lock)
        reset_lock = 11U;
    vib_phase = 0U;
    if (sen_run_state == 2U) sen_run_state = 0U;
    auto_drain = 0U;
}

static void Man_Tick(uint32_t now)
{
    uint8_t press = CanhBao_LayNhan();
    uint8_t stopped, healthy, start_allowed;

    /* Du phong neu su kien da den nhung nguoi dung vua nha phim. */
    if (press & CB_NUT_RESET) Man_ResetAll(1U);
    if (reset_wait || reset_held || reset_lock) test_request = 0U;
    if (app_mode == APP_AUTO) {
        test_request = 0U;
        return;
    }
    if (app_mode == APP_MANUAL) test_request = 0U;
    if (encoder_status != GA25_370_OK || delta_count != 0)
        man_last_motion = now;
    stopped = (uint8_t)((uint32_t)(now - man_last_motion) >= 300U);
    if (Man_StopDown()) {
        Man_StopCheck();
    } else if (panel_buttons == 0U &&
               HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) == GPIO_PIN_SET &&
               HAL_GPIO_ReadPin(BTN_RESET_GPIO_Port, BTN_RESET_Pin) == GPIO_PIN_SET) {
        if (!man_inputs_clear) {
            man_clear_since = now;
            man_inputs_clear = 1U;
        } else if ((uint32_t)(now - man_clear_since) >= 50U &&
                   (uint32_t)(now - man_last_stop) >= 50U) {
            man_start_armed = 1U;
        }
    } else {
        man_inputs_clear = 0U;
    }

    /* Khong xep hang AUTO neu nut bam, loi hay dang quay. */
    if (test_request != 0U) {
        if (test_request != 1U || !test_ready || pi_fault || panel_buttons ||
            press || !stopped || !man_inputs_clear || !man_start_armed ||
            !Man_TempOK(now)) {
            test_request = 0U;
            man_start_armed = 0U;
            man_inputs_clear = 0U;
        }
        manual_ready = 0U;
        return;
    }

    BienTro_Task(&pot);
    panel_adc = pot.raw;
    panel_adc_ok = BienTro_HopLe(&pot);
    rpm_goi_y = BienTro_RPM(&pot);
    if (app_mode == APP_MANUAL) {
        if (auto_drain) Man_EndAutoBus(now);
        if (!auto_drain) Man_Current(now);
        if (reset_wait) {
            if (!reset_lock && man_sensor_error) reset_lock = 11U;
            if (!reset_lock && lcd_status != HAL_OK) reset_lock = 12U;
        } else {
            if (!pi_fault && man_sensor_error) Man_Coast(11U);
            if (!pi_fault && lcd_status != HAL_OK) Man_Coast(12U);
        }
    }

    healthy = (uint8_t)(Man_HardwareOK() && Man_TempOK(now) &&
              panel_adc_ok && lcd_status == HAL_OK &&
              encoder_status == GA25_370_OK && !man_sensor_error);

    /* RESET da xu ly xong. Phan nay CHI quyet dinh khi nao duoc nhan
     * START moi. Van lay mau khi dung. Khong xep hang lenh dang giu. */
    if (reset_wait || reset_held || reset_lock) {
        man_start_armed = 0U;
        man_inputs_clear = 0U;
        manual_ready = 0U;
        test_request = 0U;
        if (reset_lock || pi_fault || auto_drain || !stopped || !healthy)
            return;
        if (app_mode == APP_MANUAL) {
            if (!manual_current_ok || sen_run_state == 3U ||
                dien_ap.ovf || !dien_ap.valid || dien_ap.fault) return;
            if (bvqd_thu.locked && !BVQD_ResetThu(now)) return;
        }
        if (reset_held || panel_buttons || press || Man_StopDown() ||
            HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) == GPIO_PIN_RESET ||
            HAL_GPIO_ReadPin(BTN_RESET_GPIO_Port, BTN_RESET_Pin) == GPIO_PIN_RESET)
            return;
        reset_wait = 0U;
        if (app_mode == APP_IDLE && reset_auto_ready) {
            speed_setpoint = 30.0f;
            test_ready = 1U;
        }
        reset_auto_ready = 0U;
        return;
    }

    if (manual_running) {
        manual_ready = 0U;
        if (control_dt_ms > manual_dt_max_ms) manual_dt_max_ms = control_dt_ms;
        if (pi_fault) Man_Coast(pi_fault);
        else if (encoder_status != GA25_370_OK) Man_Coast(2U);
        else if (!panel_adc_ok) Man_Coast(7U);
        else if (!Man_TempOK(now)) Man_Coast(8U);
        else if (rpm_goi_y == 0U) Man_Coast(0U);
        else if (rpm_goi_y > 100U) Man_Coast(4U);
        else if ((uint32_t)(now - man_last_motion) >= 1000U) Man_Coast(9U);
        else speed_setpoint = (float)rpm_goi_y;
        return;
    }

    start_allowed = (uint8_t)(healthy && stopped && !pi_fault &&
                    rpm_goi_y > 0U && rpm_goi_y <= 100U &&
                    man_start_armed && !Man_StopDown() &&
                    HAL_GPIO_ReadPin(BTN_RESET_GPIO_Port, BTN_RESET_Pin) == GPIO_PIN_SET);
    manual_ready = (uint8_t)(start_allowed && panel_buttons == 0U);



    if ((press & CB_NUT_START) != 0U) {
        man_start_armed = 0U;
        if (!start_allowed || press != CB_NUT_START ||
            panel_buttons != CB_NUT_START ||
            HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) != GPIO_PIN_RESET)
            return;

        app_mode = APP_MANUAL;
        test_ready = 0U;
        test_request = 0U;
        manual_ready = 0U;
        speed_setpoint = (float)rpm_goi_y;
        duty_percent = 0.0f;
        pi_integral = 0.0f;
        speed_error = 0.0f;
        man_last_motion = now;
        manual_dt_max_ms = 0U;
        AI_M_StartDiag(rpm_goi_y);
        manual_running = 1U;
    }
}

/* LCD 20x4, khong dung printf so thuc. */
static void Man_TempText(char *buf, size_t len, float c)
{
    int dec = (int)(c * 10.0f + ((c < 0.0f) ? -0.5f : 0.5f));
    int mag = (dec < 0) ? -dec : dec;
    snprintf(buf, len, "%s%d.%d", dec < 0 ? "-" : "", mag / 10, mag % 10);
}

static const char *Man_Msg(void)
{
	    if (pi_fault == BVQD_E13) return "E13 THU QUA DONG R4";
    if (!pi_fault && manual_running && bvqd_thu.warning)
        return "THU CANH BAO DONG";
    if (pi_fault) {
        switch (pi_fault) {
        case 1U:  return "E01 SAI CHIEU";
        case 2U:  return "E02 ENCODER";
        case 3U:  return "E03 DRIVER";
        case 4U:  return "E04 TOC DO DAT";
        case 5U:  return "E05 TRE PI";
        case 6U:  return "E06 LOG AUTO";
        case 7U:  return "E07 ADC";
        case 8U:  return "E08 NHIET DO";
        case 9U:  return "E09 MAT XUNG";
        case 10U: return "E10 HUY AUTO";
        case 11U: return "E11 SEN0291";
        case 12U: return "E12 LCD";
        default: return "LOI HE THONG";
        }
    }
    if (reset_lock) {
        static char lock_msg[21];
        snprintf(lock_msg, sizeof(lock_msg), "KHOA START E%02u", (unsigned)reset_lock);
        return lock_msg;
    }
    if (reset_held) return "RESET R4 - DANG CHO";
    if (test_done) return "AUTO XONG - RESET";
    if (Man_StopDown()) return "STOP";
    if (reset_wait) return "CHO MO KHOA START";
    if (speed_warn) return "CANH BAO TOC DO";
    if (manual_running) return AI_M_Line();
    if (!Man_HardwareOK()) return "KIEM TRA CAM BIEN";
    if (!Man_TempOK(HAL_GetTick())) return "CHO 2 DS18B20";
    if (!panel_adc_ok) return "KIEM TRA ADC";
    if (!rpm_goi_y) return "VAN NUM > 0";
    if (!manual_ready) return "CHO DUNG / NHA NUT";
    return "SAN SANG - START";
}

static void Man_Draw(void)
{
    char s[48], tm[16], ta[16], speed_text[16];

/* Chon toc do hien thi */

float shown_rpm =
    (app_mode == APP_AUTO) ? rpm : rpm_lcd;

unsigned pwm =
    (unsigned)(duty_percent + 0.5f);

unsigned ref =
    (app_mode == APP_AUTO) ? 0U : rpm_goi_y;


/* Kiem tra du lieu RPM */

if (app_mode != APP_AUTO && rpm_avg.count == 0U)
{
    snprintf(speed_text, sizeof(speed_text), "---");
}
else
{
    int speed = (int)(
        shown_rpm +
        (shown_rpm < 0.0f ? -0.5f : 0.5f)
    );

    snprintf(speed_text, sizeof(speed_text),
             "%d", speed);
}


/* Hien thi dong thu nhat LCD */

if (!panel_adc_ok && app_mode != APP_AUTO)
{
    snprintf(s, sizeof(s),
             "SET:--- RPM:%4s", speed_text);
}
else
{
    snprintf(s, sizeof(s),
             "SET:%3u RPM:%4s",
             ref, speed_text);
}

if (test_done && !test_running && !pi_fault && !reset_lock && app_mode == APP_AUTO)
    AI_DongLCD(s, sizeof(s));
LCD2004_SetLine(&lcd, 1U, s);

/* Hien thi dong dien sau khi loc */

if (manual_current_ok &&
    app_mode == APP_MANUAL &&
    current_avg.count > 0U)
{
    float mA = current_lcd_mA;

    /* Lam tron dong dien */

    long shown_mA = (long)(
        mA + (mA < 0.0f ? -0.5f : 0.5f)
    );

    snprintf(s, sizeof(s),
             "PWM:%2u%% I:%5ldmA",
             pwm,
             shown_mA);
}
else
{
    snprintf(s, sizeof(s),
             "PWM:%2u%% I:  ---mA", pwm);
}

LCD2004_SetLine(&lcd, 2U, s);

    /* Khi chay tay, dong 3 luan phien 4 s nhiet do va 2 s RMS.
     * Dong 4 luon danh cho AI hoac thong bao uu tien cua he thong. */
    if (manual_running && man_vib_valid && !pi_fault && !speed_warn &&
        !bvqd_thu.warning && Man_TempOK(HAL_GetTick()) &&
        (HAL_GetTick() % 6000U) >= 4000U) {
        unsigned long mg = (unsigned long)(man_vib_rms_g * 1000.0f + 0.5f);
        (void)snprintf(s, sizeof(s), "RMS RUNG: %lu.%03lu g", mg/1000UL, mg%1000UL);
        LCD2004_SetLine(&lcd, 3U, s);
    } else if (Man_TempOK(HAL_GetTick())) {
        Man_TempText(tm, sizeof(tm), temperature_C);
        Man_TempText(ta, sizeof(ta), ambient_C);
        snprintf(s, sizeof(s), "Tm:%s Ta:%s C", tm, ta);
        LCD2004_SetLine(&lcd, 3U, s);
    } else {
        LCD2004_SetLine(&lcd, 3U, "Tm:--- Ta:--- C");
    }
    LCD2004_SetLine(&lcd, 4U, Man_Msg());
}

static void GiaoDien_Task(void)
{
    static uint8_t bao_cu;
    static CB_Mau mau_cu = CB_TAT;
    static uint32_t ky_cu, noi_dung_ms;
    uint8_t bao;
    CB_Mau mau;
    uint32_t tick;

    CanhBao_Task();
    panel_buttons = CanhBao_NutDangGiu();
    Man_StopCheck();

        bao = pi_fault ? 2U :
          ((speed_warn || (manual_running && bvqd_thu.warning)) ? 1U : 0U);
    if (bao && bao != bao_cu) CanhBao_Bip(1000U);
    if (!bao && bao_cu) CanhBao_Bip(0U);
    bao_cu = bao;

   if (pi_fault == 9U)
{
    mau = ((HAL_GetTick() / 3000U) & 1U)
          ? CB_DO : CB_TAT;
}
else if (bao == 2U)
{
    mau = CB_DO;
}
    else if (bao == 1U) mau = CB_VANG;
    else if (test_running) mau = CB_XANH_NGOC;
    else if (manual_running) mau = CB_XANH_LA;
    else mau = CB_XANH_DUONG;
    if (mau != mau_cu) {
        CanhBao_DatMau(mau);
        mau_cu = mau;
    }

    /* Khong ghi LCD khi thu AUTO. Moi ky nghi/thu cong chi gui 1 goi,
     * danh khoang 4..7 ms cho hai cam bien nhiet do. */
    if (test_running || lcd_status != HAL_OK) return;
    tick = HAL_GetTick();
    if (ky_cu == pi_last_tick || (uint32_t)(tick - pi_last_tick) > 1U)
        return;
    ky_cu = pi_last_tick;
    if ((uint32_t)(tick - noi_dung_ms) >= 200U) {
        noi_dung_ms = tick;
        if (test_request) {
            LCD2004_Clear(&lcd);
            LCD2004_SetLine(&lcd, 1U, "AUTO - MATLAB");
            LCD2004_SetLine(&lcd, 2U, "30>60>90>60>30 RPM");
        } else {
            Man_Draw();
        }
    }
    lcd_status = LCD2004_Task(&lcd);
    if (lcd_status != HAL_OK && manual_running) Man_Coast(12U);
}
static void Temp_Service(void)
{
    /* Hai cam bien */

    static DS18B20_Handle *const h[2] =
    {
        &hDS18B20,
        &hDS_Ambient
    };

    static DS18B20_Status rc[2];

    static uint8_t published = 0U;

    static uint32_t last[2] =
    {
        UINT32_MAX,
        UINT32_MAX
    };

    uint32_t now = HAL_GetTick();

    uint32_t pos = now - pi_last_tick;

    uint32_t age = pi_last_tick - ds_epoch;

    /* Kiem tra khoi tao */

    if (ds_init_status != DS18B20_OK ||
        ds_ambient_init_status != DS18B20_OK)
    {
        return;
    }

    /* Du lieu qua cu */

    if (now - ds_last_ms >= 1500U)
    {
        ds_valid = 0U;
    }

    /* Uu tien PI, rung va dong dien */

    if (pos < 4U ||
        pos > 7U ||
        vib_phase ||
        sen_run_state == 1U)
    {
        return;
    }

    /* 4-5 ms: cam bien dong co
       6-7 ms: cam bien moi truong */

    unsigned i = (pos < 6U) ? 0U : 1U;

    if (last[i] == pi_last_tick)
    {
        return;
    }

    last[i] = pi_last_tick;

    /* Bat dau chu ky nhiet do moi */

    if (age >= 1000U)
    {
        ds_epoch += (age / 1000U) * 1000U;

        age = pi_last_tick - ds_epoch;

        published = 0U;

        ds_start_status = DS18B20_BUSY;

        for (unsigned k = 0; k < 2; k++)
        {
            ds_step[k] = 0U;

            h[k]->Converting = 0U;

            rc[k] = DS18B20_BUSY;
        }
    }

    /* Doc tung buoc khong chan */

    if (age < 950U)
    {
        if (rc[i] != DS18B20_BUSY)
        {
            return;
        }

        uint16_t t0 =
            (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

        rc[i] = DS18B20_Step(
            h[i],
            &ds_step[i]
        );

        uint16_t us = (uint16_t)(
            __HAL_TIM_GET_COUNTER(&htim2) - t0
        );

        if (i == 0U && ds_step[0] <= 3U)
        {
            ds_start_status =
                ds_step[0] == 3U
                ? DS18B20_OK
                : rc[0];
        }

        if (us > ds_step_max_us)
        {
            ds_step_max_us = us;
        }

        return;
    }

    /* Moi giay chi cong bo mot cap nhiet do */

    if (published)
    {
        return;
    }

    published = 1U;

    TempRow row = {0};

    for (unsigned k = 0; k < 2; k++)
    {
        if (rc[k] == DS18B20_BUSY)
        {
            rc[k] = DS18B20_ERROR_TIMEOUT;
        }

        row.status[k] = (uint8_t)rc[k];

        row.raw[k] =
            rc[k] == DS18B20_OK
            ? h[k]->Data.RawTemperature
            : INT16_MIN;
    }

    /* Cap nhat trang thai */

    ds_read_status = rc[0];

    ds_ambient_read_status = rc[1];

    ds_valid = (
        row.status[0] == 0U &&
        row.status[1] == 0U
    );

    /* Nhiet do dong co */

    temperature_C =
        row.status[0] ? NAN : row.raw[0] / 16.0f;

    /* Nhiet do moi truong */

    ambient_C =
        row.status[1] ? NAN : row.raw[1] / 16.0f;

    /* Do chenh lech nhiet do */

    delta_T_C = ds_valid
        ? temperature_C - ambient_C
        : NAN;

    /* Theo doi chu ky */

    if (ds_count || ds_error_count)
    {
        ds_dt_ms = now - ds_last_ms;
    }

    ds_last_ms = now;

    if (ds_valid)
    {
        ++ds_count;
    }
    else
    {
        ++ds_error_count;
    }

    /* Luu du lieu khi dong co dang chay */

    row.ms = now - test_start_tick;

    if (test_running &&
        !pi_fault &&
        row.ms < AUTO_RUN_MS &&
        ds_log_count < AUTO_TEMP_COUNT)
    {
        ds_log[ds_log_count++] = row;
    }
}

static int Temp_Line(char *buf, size_t cap)
{
    static uint8_t sending = 0U;
    static uint8_t i = 0U;

    /* Chi gui khi motor da dung va khong co loi */

    if (!test_done || test_running || pi_fault)
        return 0;

    /* Nhan ky tu T tu MATLAB */

    if (__HAL_UART_GET_FLAG(
            &huart3,
            UART_FLAG_RXNE) != RESET)
    {
        if ((uint8_t)huart3.Instance->RDR == 'T')
        {
            i = 0U;
            sending = 1U;
        }
    }

    if (!sending)
        return 0;

    /* Gui tung mau nhiet do */

    if (i < ds_log_count)
    {
        const TempRow *p = &ds_log[i++];

       return snprintf(
    buf,
    cap,
    "TD2,%lu,%d,%d,%u,%u\r\n",
    (unsigned long)p->ms,
    (int)p->raw[0],
    (int)p->raw[1],
    (unsigned)p->status[0],
    (unsigned)p->status[1]
);
    }

    /* Thong bao ket thuc */

    sending = 0U;

    return snprintf(
        buf,
        cap,
        "TE,%u,%lu,%lu,%lu\r\n",
        (unsigned)ds_log_count,
        (unsigned long)vib_count,
        (unsigned long)senlog_count,
        (unsigned long)control_dt_max_ms
    );
}


static void Motor_SendTelemetry(void)
{
   static char buffer[160];
    static uint16_t length = 0U;
    static uint16_t index = 0U;
    static uint8_t busy = 0U;
    static uint32_t last_send_tick = 0U;
    static uint32_t start_tick = 0U;

    uint32_t now = HAL_GetTick();
    int n;
		if (app_mode == APP_MANUAL && !busy && !reset_end_pending)
{
    return;
}
    /* Dang gui: moi lan goi chi gui toi da mot ky tu */
    if (busy != 0U)
    {
        if (index < length)
        {
            if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TXE) != RESET)
            {
                huart3.Instance->TDR = (uint8_t)buffer[index++];
            }
        }
        else if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) != RESET)
        {
            busy = 0U;
            uart_status = HAL_OK;
            uart_tx_count++;
        }

        /* Khong cho mot ban tin bi ket mai */
        if ((busy != 0U) &&
            ((uint32_t)(now - start_tick) >= 20U))
        {
            busy = 0U;
            uart_status = HAL_TIMEOUT;
        }

        return;
    }
    /* Khi RESET ngat AUTO: ket thuc MOT lan, khong phat END thanh cong
     * cho luot bi huy. Khong cat ngang dong UART dang gui. */
    if (reset_end_pending) {
        n = snprintf(buffer, sizeof(buffer),
            "END,%lu,%lu,%lu,%u,%u,%u,%lu,%u\r\n",
            (unsigned long)vib_count, (unsigned long)vib_skip,
            (unsigned long)senlog_count, (unsigned)reset_end_code,
            (unsigned)senlog_error, (unsigned)vib_error,
            (unsigned long)control_dt_max_ms, (unsigned)reset_end_warn);
        reset_end_pending = 0U;
        auto_end_queued = 1U;
    }
    else if (test_running || test_done || pi_fault)
{
    /* Kiem tra yeu cau gui nhiet do */

    n = Temp_Line(buffer, sizeof(buffer));

    /* Gui du lieu rung va dong nhu cu */

    if (n == 0)
    {
        n = Vib_Line(buffer, sizeof(buffer));
        if (test_running && !pi_fault && n > 1 && (size_t)n < sizeof(buffer)
            && buffer[0] == 'V' && buffer[1] == ',')
            AI_NhanMau();
        if (n > 0 && (test_done || pi_fault)) auto_end_queued = 1U;
    }

    if (n == 0)
    {
        return;
    }
}
    else
    {
    /* Tao mot dong du lieu moi moi 20 ms */
    if ((uint32_t)(now - last_send_tick) < 20U)
    {
        return;
    }

    last_send_tick = now;

    /* Kiem tra truoc khi doi so thuc thanh so nguyen */
    if (!(speed_setpoint >= 0.0f && speed_setpoint <= 100.0f) ||
        !(rpm >= -1000000.0f && rpm <= 1000000.0f) ||
        !(duty_percent >= 0.0f && duty_percent <= 40.0f))
    {
        uart_status = HAL_ERROR;
        return;
    }

    /* CSV: ms, setpoint x10, RPM x10, PWM x10, running, fault */
  /* CSV: 11 truong du lieu */
n = snprintf(
    buffer,
    sizeof(buffer),
    "%lu,%ld,%ld,%ld,%u,%u,%u,%u,%u,%lu,%u\r\n",
    (unsigned long)now,
    (long)(speed_setpoint * 10.0f),
    (long)(rpm * 10.0f),
    (long)(duty_percent * 10.0f),
    (unsigned int)test_running,
    (unsigned int)pi_fault,
    (unsigned int)speed_warn,
    (unsigned int)speed_warn_seen,
    (unsigned int)speed_warn_ready,
    (unsigned long)speed_warn_hold_ms,
    (unsigned int)SPEED_WARN_TEST
);

		n = SenLog_Append(buffer, sizeof(buffer), n);
		}
    if ((n > 0) && (n < (int)sizeof(buffer)))
    {
        length = (uint16_t)n;
        index = 0U;
        start_tick = now;
        busy = 1U;
        uart_status = HAL_BUSY;
    }
    else
    {
        uart_status = HAL_ERROR;
    }
}
static void SpeedWarning_Update(uint32_t now)
{
    static uint8_t was_running = 0U;
    static uint8_t pending = 0U;
    static uint32_t change_tick = 0U;
    static uint32_t pending_tick = 0U;
    static float last_setpoint = 0.0f;
    float abs_error;

    /* Motor da dung hoac dang co loi */
    if ((!test_running && !manual_running) || pi_fault)
    {
        was_running = 0U;
        pending = 0U;
        speed_warn = 0U;
        speed_warn_ready = 0U;
        speed_warn_hold_ms = 0U;
        return;
    }

    /* Bat dau luot moi hoac vua doi toc do dat */
    if ((was_running == 0U) ||
    ((speed_setpoint != last_setpoint) &&
     (test_running ||
      (speed_setpoint > last_setpoint + 3.0f) ||
      (speed_setpoint < last_setpoint - 3.0f))))
    {
        if (was_running == 0U)
        {
            speed_warn_seen = 0U;
        }

        was_running = 1U;
        last_setpoint = speed_setpoint;
        change_tick = now;

        pending = 0U;
        speed_warn = 0U;
        speed_warn_ready = 0U;
        speed_warn_hold_ms = 0U;
    }

    /* Cho het thoi gian qua do va can mau encoder hop le */
    if ((encoder_status != GA25_370_OK) ||
        ((uint32_t)(now - change_tick) < SPEED_WARN_GRACE_MS))
    {
        pending = 0U;
        speed_warn_ready = 0U;
        speed_warn_hold_ms = 0U;
        return;
    }

    speed_warn_ready = 1U;

/* Sai lech tuyet doi, don vi RPM */
abs_error = speed_setpoint - rpm;

#if SPEED_WARN_TEST
/* Chi tao sai lech gia cho phan canh bao, tu giay 7 den 8.5 */
if (((uint32_t)(now - test_start_tick) >= 7000U) &&
    ((uint32_t)(now - test_start_tick) < 8500U))
{
    abs_error = 30.0f;
}
#endif

if (abs_error < 0.0f)
{
    abs_error = -abs_error;
}

    if (speed_warn != 0U)
    {
        /* Dang canh bao: cho toc do phuc hoi */
        pending = 0U;
        speed_warn_hold_ms = 0U;

        if (abs_error <= SPEED_WARN_OFF_RPM)
        {
            speed_warn = 0U;
        }
    }
    else if (abs_error > SPEED_WARN_ON_RPM)
    {
        /* Bat dau dem khi vua vuot nguong */
        if (pending == 0U)
        {
            pending = 1U;
            pending_tick = now;
        }

        speed_warn_hold_ms = (uint32_t)(now - pending_tick);

        if (speed_warn_hold_ms >= SPEED_WARN_CONFIRM_MS)
        {
            speed_warn = 1U;
            speed_warn_seen = 1U;
        }
    }
    else
    {
        /* Sai lech khong con vuot nguong: dem lai tu dau */
        pending = 0U;
        speed_warn_hold_ms = 0U;
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Wait until CPU2 boots and enters in stop mode or timeout*/
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
  if ( timeout < 0 )
  {
  Error_Handler();
  }
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
__HAL_RCC_HSEM_CLK_ENABLE();
/*Take HSEM */
HAL_HSEM_FastTake(HSEM_ID_0);
/*Release HSEM in order to notify the CPU2(CM4)*/
HAL_HSEM_Release(HSEM_ID_0,0);
/* wait until CPU2 wakes up from stop mode */
timeout = 0xFFFF;
while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) && (timeout-- > 0));
if ( timeout < 0 )
{
Error_Handler();
}
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_I2C4_Init();
  /* USER CODE BEGIN 2 */
/* Test nho 4 nhan. Khong phat lai file mau, khong ghi PWM. */
ai_tu_kiem_tra = TM_SelfTest();
/* Khoi tao khoi canh bao */

CanhBao_Init();

/* Khoi tao bien tro */

(void)BienTro_Init(&pot, &hadc1, 100U);

/* Khoi tao LCD 2004 */

lcd_status = LCD2004_Init(&lcd, &hi2c4, 0x27U);

if (lcd_status == HAL_OK)
{
    LCD2004_SetLine(&lcd, 1U, "DC MOTOR - STM32H755");
LCD2004_SetLine(&lcd, 4U, "DANG KHOI TAO");

    lcd_status = LCD2004_Flush(&lcd);
}
/* Khoi tao DS18B20 */

{
    DS18B20_GPIO ds_gpio = {0};

    ds_gpio.PORT_DS18B20 = GPIOE;
    ds_gpio.Pin_DS18B20 = GPIO_PIN_14;

    ds_init_status = DS18B20_Init(
        &hDS18B20,
        ds_gpio,
        &htim2
    );
}
/* Khoi tao DS18B20 moi truong */

{
    DS18B20_GPIO ambient_gpio = {0};

    ambient_gpio.PORT_DS18B20 = GPIOE;

    ambient_gpio.Pin_DS18B20 = GPIO_PIN_13;

    ds_ambient_init_status = DS18B20_Init(
        &hDS_Ambient,
        ambient_gpio,
        &htim2
    );
}
{
    ADXL345_I2C bus = {0};

    bus.hi2c = &hi2c1;
    bus.Address = ADXL345_ADDRESS_LOW;  /* 0x53 khi SDO noi GND */

    adxl_status = ADXL345_Init(&hADXL, bus,
                               ADXL345_RANGE_2G,
                               ADXL345_RATE_100HZ);

    if (adxl_status == ADXL345_OK)
    {
        HAL_Delay(30U);  /* Chi cho mau dau tien luc khoi dong */
        adxl_read_status = ADXL345_ReadData(&hADXL);
    }
}
{
    static const uint8_t addr_list[] = {0x40U, 0x41U, 0x44U, 0x45U};
    SEN0291_I2C bus;
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1,
                                  (uint16_t)(addr_list[i] << 1),
                                  2U, 10U) == HAL_OK)
        {
            sen_addr = addr_list[i];
            bus.hi2c = &hi2c1;
            bus.Address = addr_list[i];  /* Thu vien tu dich trai */
            sen_status = SEN0291_Init(&hSEN, bus);
            break;
        }
    }
}
if (hSEN.Initialized == 1U)
{
    sen_read_status = SEN0291_ReadData(&hSEN);
}
if (sen_read_status == SEN0291_OK)
{
    /* Giu nguyen thang do, chuyen sang do shunt + bus lien tuc */
    uint8_t cfg[2] = {0x39U, 0x9FU};

    if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(sen_addr << 1),
                          0x00U, I2C_MEMADD_SIZE_8BIT,
                          cfg, 2U, 20U) == HAL_OK)
    {
        sen_continuous_ok = 1U;
    }
}
DRV8871_PWM motor_pwm = {
    &htim3,
    TIM_CHANNEL_1,   /* PC6 -> IN1 */
    TIM_CHANNEL_2    /* PC7 -> IN2 */
};

/* Khoi dong PWM o trang thai motor dung */
drv_status = DRV8871_Init(&hDRV8871, motor_pwm);

if (drv_status != DRV8871_OK)
{
    Error_Handler();
}

/*
 * Gia dinh encoder:
 * 11 chu ky/kenh/vong rotor, doc x4, hop so 21.3:1.
 * So dem/vong truc ra = 11 * 4 * 21.3 = 937.2.
 */
encoder_status = GA25_370_Init(
    &hGA25,
    &htim4,
    937.2f,
     -1
);

if (encoder_status != GA25_370_OK)
{
    (void)DRV8871_Coast(&hDRV8871);
    Error_Handler();
}
#if VIB_BASELINE_ONLY
{
    char line[64];

    for (;;)
    {
        /* Cho ban dat vib_request = 1 trong Keil Watch. */
        if (vib_request != 1U) {
            HAL_Delay(1U);
            continue;
        }

        vib_request = 0U;
        vib_count = 0U;

        HAL_UART_Transmit(&huart3, (uint8_t *)"VBEGIN\r\n", 8U, 50U);

        if (adxl_status != ADXL345_OK) {
            HAL_UART_Transmit(&huart3, (uint8_t *)"VERR,INIT\r\n", 11U, 50U);
            continue;
        }

        uint32_t start = HAL_GetTick();
        uint8_t failed = 0U;

        while ((uint32_t)(HAL_GetTick() - start) < 5000U)
        {
            adxl_read_status = ADXL345_ReadData(&hADXL);

            if (adxl_read_status == ADXL345_NO_NEW_DATA) {
                HAL_Delay(1U);
                continue;  /* Chua co mau moi: khong gui lai mau cu */
            }

            if (adxl_read_status != ADXL345_OK) {
                HAL_UART_Transmit(&huart3, (uint8_t *)"VERR,I2C\r\n", 10U, 50U);
                failed = 1U;
                break;
            }

            /* Thoi diem STM32 doc xong mau, tinh tu dau luot do. */
            uint32_t t_ms = (uint32_t)(HAL_GetTick() - start);

            int n = snprintf(line, sizeof(line), "V,%lu,%d,%d,%d\r\n",
                             (unsigned long)t_ms,
                             (int)hADXL.Data.RawX,
                             (int)hADXL.Data.RawY,
                             (int)hADXL.Data.RawZ);

            if (n <= 0 || n >= (int)sizeof(line) ||
                HAL_UART_Transmit(&huart3, (uint8_t *)line,
                                  (uint16_t)n, 50U) != HAL_OK) {
                HAL_UART_Transmit(&huart3, (uint8_t *)"VERR,UART\r\n", 11U, 50U);
                failed = 1U;
                break;
            }

            ++vib_count;
        }

        if (failed == 0U) {
            int n = snprintf(line, sizeof(line), "VEND,%lu\r\n",
                             (unsigned long)vib_count);
            HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)n, 50U);
        }
    }
}
#endif
/* Tu kiem tra thuat toan bao ve qua dong */
BVQD_TuKiemTra();
pi_last_tick = HAL_GetTick();

/* Cho phep do nhiet do ngay tu chu ky dau */

ds_epoch = pi_last_tick - 1000U;
man_last_motion = pi_last_tick;
man_last_stop = pi_last_tick;
test_ready = (
    adxl_status == ADXL345_OK &&
    sen_continuous_ok == 1U &&
    ds_init_status == DS18B20_OK &&
    ds_ambient_init_status == DS18B20_OK
);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
uint32_t now;
float dt;
float integral_candidate;
float output_candidate;
float output;

GiaoDien_Task();
now = HAL_GetTick();

/* Chua du 10 ms thi chua doc encoder va chua tinh PI */
if ((uint32_t)(now - pi_last_tick) < 10U)
{
    /* Neu dang doc dien ap thi chua khoi dong
       giao dich cam bien tiep theo */

    if (DienAp_Busy() && !man_sensor_error)
    {
        continue;
    }

    if (!auto_drain && app_mode == APP_MANUAL) {
        /* ManVib_Add tang bo dem ngay sau khi dung xong vib_buf.
         * Cung vong lap, truoc lan doc ke tiep, dung lai dung 6 byte nay. */
        const uint32_t before = man_vib_count;
        ManVib_Task(now);
        AI_M_Service((uint8_t)(man_vib_count != before && man_vib_count != 0U));
    }

    Motor_SendTelemetry();

    Temp_Service();
    if (ai_sample.pending && test_running && !pi_fault) AI_XuLyMau();

    continue;
}
/* Kiem tra phep do cua chu ky truoc */
if (test_running &&
    (vib_phase || vib_error || senlog_error))
{
    if (!vib_error && !senlog_error)
    {
        vib_error = 3U;
    }

    if (!pi_fault)
    {
        pi_fault = 6U;
    }
}
/* Ghi lai chu ky thuc te de kiem tra trong Watch */
control_dt_ms = (uint32_t)(now - pi_last_tick);

if (control_dt_ms > control_dt_max_ms)
{
    control_dt_max_ms = control_dt_ms;
}

/* Dang chay ma tre tu 20 ms: bao loi thoi gian.
 * Phan xu ly pi_fault cuoi vong lap se dung motor.
 */
if ((test_running || manual_running) && (control_dt_ms >= 20U))
{
    pi_fault = 5U;
}

pi_last_tick = now;

/* Chi doc encoder khi den luot dieu khien */
encoder_status = GA25_370_ReadEncoder(&hGA25);

if (encoder_status == GA25_370_OK)
{
    rpm = hGA25.Data.RPM;
    delta_count = hGA25.Data.DeltaCount;
    encoder_count = __HAL_TIM_GET_COUNTER(&htim4);
}
else if (encoder_status != GA25_370_NO_NEW_SAMPLE)
{
    if (!reset_wait) pi_fault = 2U;
}

/* Khong bao lai cung E13 thu da xac nhan khi dang dung. */
reset_ver = 4U;
Man_Tick(now);
if (app_mode == APP_MANUAL &&
    BVQD_ThuTruocPI(now, manual_running, pi_fault) &&
    !(reset_wait && !manual_running))
{
    reset_dbg = 0U;
    reset_src = 0U;
    reset_demo = 0U;
    Man_Coast(BVQD_E13);
}
/* AUTO chi duoc chon khi khoi dong moi, truoc START tay. */
if (app_mode == APP_IDLE && test_request == 1U &&
    !reset_wait && !reset_lock && !reset_held &&
    man_start_armed && man_inputs_clear && !Man_StopDown() &&
    (uint32_t)(now - ds_epoch) >= 1000U)
{
    test_request = 0U;

    if ((test_ready == 1U) &&
        (test_running == 0U) &&
        (pi_fault == 0U))
    {
        /* Lan thu nay chi cho phep 0 < toc do dat <= 100 RPM */
        if (!(speed_setpoint > 0.0f &&
              speed_setpoint <= 100.0f))
        {
            pi_fault = 4U;
        }
        else
        {
            pi_integral = 0.0f;
            speed_error = 0.0f;
            duty_percent = 0.0f;

            test_done = 0U;
            test_start_tick = now;
            control_dt_max_ms = 0U; /* Chi tinh do tre tu dau luot AUTO nay. */
            pi_last_tick = now;
            ds_log_count = 0U;
            test_ready = 0U;
            app_mode = APP_AUTO;
            manual_ready = 0U;
            test_running = 1U;
            AI_BatDau();
        }
    }
}
/* Dung chung PI, khong dung bo dem 30 s cua AUTO cho MANUAL. */
if ((test_running || manual_running) && !pi_fault)
{
    if (test_running && (uint32_t)(now - test_start_tick) >= AUTO_RUN_MS)
    {
        drv_status = DRV8871_Coast(&hDRV8871);
        duty_percent = 0.0f;
        pi_integral = 0.0f;
        test_running = 0U;
        if (drv_status == DRV8871_OK) test_done = 1U;
        else pi_fault = 3U;
    }
    else if (encoder_status == GA25_370_OK)
    {
        if (rpm < -10.0f) {
            pi_fault = 1U;
        } else {
            /* Lich AUTO 30/60/90/60/30. Man_Tick da dat setpoint neu dang chay tay. */
            if (test_running) {
                uint32_t elapsed = now - test_start_tick;
                if      (elapsed <  6000U) speed_setpoint = 30.0f;
                else if (elapsed < 12000U) speed_setpoint = 60.0f;
                else if (elapsed < 18000U) speed_setpoint = 90.0f;
                else if (elapsed < 24000U) speed_setpoint = 60.0f;
                else                       speed_setpoint = 30.0f;
            }
            dt = 0.01f;
            speed_error = speed_setpoint - rpm;
            output_candidate = pi_kp * speed_error + pi_integral;
            output = output_candidate;
            if (output > 40.0f) output = 40.0f;
            else if (output < 0.0f) output = 0.0f;

            /* PI Forward Euler, chong tich luy bao hoa nhu ban AUTO. */
            integral_candidate = pi_integral + pi_ki * speed_error * dt;
            if (!(((output_candidate > 40.0f) && (speed_error > 0.0f)) ||
                  ((output_candidate < 0.0f) && (speed_error < 0.0f))))
                pi_integral = integral_candidate;

            /* Doc lai STOP ngay truoc khi ghi PWM. */
            Man_StopCheck();
            if (manual_running || test_running) {
                duty_percent = output;
                drv_status = DRV8871_SetDuty(&hDRV8871, output);
                if (drv_status != DRV8871_OK) pi_fault = 3U;
            }
        }
    }
}

/* Dung va khoa luot thu neu phat hien loi */
if (pi_fault != 0U)
{
    if (manual_running) Man_Coast(pi_fault);
    (void)DRV8871_Coast(&hDRV8871);
    manual_ready = 0U;
    test_request = 0U;
    duty_percent = 0.0f;
    pi_integral = 0.0f;
    test_running = 0U;
    test_ready = 0U;
    test_done = 0U;
    AI_Huy(2U);
}
if (test_done && !test_running && ai_trang_thai == 1U) AI_KetThuc();
SpeedWarning_Update(now);
/* ========================================= */
/* GIAM SAT BAO VE DONG CO - BUOC 2.1        */
/* ========================================= */

if (app_mode == APP_MANUAL)
{
    BaoVe_Input in;

    /* Trang thai dong co */

    in.running = manual_running;

    /* Kiem tra encoder */

    in.encoder_ok =
        (uint8_t)(encoder_status == GA25_370_OK);

    /* Kiem tra dong dien */

    in.current_ok = (uint8_t)(
        manual_current_ok &&
        !man_sensor_error &&
        !dien_ap.ovf
    );

    /* Kiem tra nhiet do */

    in.temp_ok = Man_TempOK(now);

    /* Kiem tra dien ap */

    in.voltage_ok = (uint8_t)(
        dien_ap.valid &&
        !dien_ap.fault
    );

    /* Thong so dieu khien */

    in.set_rpm = speed_setpoint;

    in.rpm = rpm;

    in.pwm_pct = duty_percent;

    /* Nhiet do */

    in.tm_C = temperature_C;

    in.ta_C = ambient_C;

    /* Dien ap nguon */

    in.nguon_V = dien_ap.nguon_V;

    /* Cap nhat thu vien bao ve */

    BaoVe_Update(now, &in);
    BVQD_GiamSat(now);
    if (manual_running) AI_M_Tick(now);
}
/* ========================================= */
/* LOC TOC DO HIEN THI LCD                   */
/* ========================================= */

if (app_mode != APP_AUTO)
{
    if (encoder_status == GA25_370_OK)
    {
        rpm_lcd = LCD_AvgPush(
            &rpm_avg,
            LCD_RPM_N,
            rpm
        );
    }
    else
    {
        LCD_AvgReset(&rpm_avg);

        rpm_lcd = 0.0f;
    }
}
/* MANUAL su dung Man_Current, AUTO su dung bo ghi 299 mau. */
if (app_mode != APP_MANUAL) SenLog_Update(now);

/* Yeu cau doc gia toc moi 10 ms */
if (test_running)
{
    vib_phase = 1U;
}

Motor_SendTelemetry();

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_387CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00707CBB;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C4_Init(void)
{

  /* USER CODE BEGIN I2C4_Init 0 */

  /* USER CODE END I2C4_Init 0 */

  /* USER CODE BEGIN I2C4_Init 1 */

  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x00707CBB;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */

  /* USER CODE END I2C4_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3199;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, RGB_R_Pin|RGB_G_Pin|RGB_B_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, DS_AMBIENT_Pin|DS18B20_DQ_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : RGB_R_Pin RGB_G_Pin RGB_B_Pin */
  GPIO_InitStruct.Pin = RGB_R_Pin|RGB_G_Pin|RGB_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : DS_AMBIENT_Pin DS18B20_DQ_Pin */
  GPIO_InitStruct.Pin = DS_AMBIENT_Pin|DS18B20_DQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_RESET_Pin BTN_STOP_Pin BTN_START_Pin */
  GPIO_InitStruct.Pin = BTN_RESET_Pin|BTN_STOP_Pin|BTN_START_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : BUZZER_Pin */
  GPIO_InitStruct.Pin = BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BUZZER_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	    /* SEN0291 doc dien ap thanh cong */

    if (DienAp_RxCplt(hi2c)) return;
    if (hi2c == &hi2c1)
    {
        /* ADXL345 da doc xong INT_SOURCE */
        if (vib_phase == 2U)
        {
            vib_phase = 3U;
            return;
        }

        /* ADXL345 da doc xong 6 byte XYZ */
        if (vib_phase == 4U)
        {
            vib_ms = HAL_GetTick() - test_start_tick;
            vib_phase = 5U;
            return;
        }
    }

    /* SEN0291 da doc xong thanh ghi Current */
    if ((hi2c == &hi2c1) &&
        (sen_run_state == 1U))
    {
        uint16_t raw =
            ((uint16_t)sen_current_rx[0] << 8) |
             (uint16_t)sen_current_rx[1];

        sen_run_current_mA =
            (raw & 0x8000U)
            ? ((int32_t)raw - 65536L)
            : (int32_t)raw;

        sen_run_state = 2U;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
	    /* Loi giao tiep khi doc dien ap */

    if (DienAp_Error(hi2c)) return;
    /* Loi doc ADXL345 */
    if ((hi2c == &hi2c1) &&
        ((vib_phase == 2U) ||
         (vib_phase == 4U)))
    {
        vib_error = 2U;
        return;
    }

    /* Loi doc SEN0291 */
    if ((hi2c == &hi2c1) &&
        (sen_run_state == 1U))
    {
        sen_run_state = 3U;
    }
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
