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
#define MOTOR_OPEN_LOOP_TEST  0
#define SPEED_WARN_ON_RPM       20.0f
#define SPEED_WARN_OFF_RPM      10.0f
#define SPEED_WARN_GRACE_MS     1000U
#define SPEED_WARN_CONFIRM_MS   500U
/* 1: thu canh bao bang sai lech gia; 0: giam sat binh thuong */
#define SPEED_WARN_TEST         0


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

static TempRow ds_log[12];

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

static uint32_t test_start_tick = 0;

/* Toc do dat: RPM */
volatile float speed_setpoint = 60.0f;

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


static void GiaoDien_Task(void)
{
    static uint8_t bao_cu = 0U;
    static CB_Mau mau_cu = CB_TAT;
    static uint32_t ky_cu = 0U;
    static uint32_t noi_dung_ms = 0U;

    uint8_t nut, moi, bao;
    CB_Mau mau;
    uint32_t tick;
    char s[32];

    /* Doc nut nhan va quan ly coi */

    CanhBao_Task();

    nut = CanhBao_NutDangGiu();
    panel_buttons = nut;

    moi = CanhBao_LayNhan();

    /* Uu tien canh bao loi */

    bao = pi_fault ? 2U : (speed_warn ? 1U : 0U);

    if (bao != 0U && bao != bao_cu)
        CanhBao_Bip(1000U);

    bao_cu = bao;

    /* Dieu khien LED RGB */

    if (bao == 2U)
        mau = CB_DO;

    else if (bao == 1U)
        mau = CB_VANG;

    else if (test_running)
        mau = CB_XANH_NGOC;

    else if (nut & CB_NUT_STOP)
        mau = CB_DO;

    else if (nut & CB_NUT_RESET)
        mau = CB_XANH_DUONG;

    else if (nut & CB_NUT_START)
        mau = CB_XANH_LA;

    else
        mau = CB_TAT;

    if (mau != mau_cu)
    {
        CanhBao_DatMau(mau);
        mau_cu = mau;
    }

    /* Uu tien chuong trinh PI khi dang do */

    if (test_running || test_request)
    {
        panel_adc_ok = 0U;
        rpm_goi_y = 0U;
        return;
    }

    if (moi && !bao)
        CanhBao_Bip(1000U);

    /* Phan bo thoi gian xu ly */

    tick = HAL_GetTick();

    if (ky_cu == pi_last_tick ||
        (uint32_t)(tick - pi_last_tick) > 1U)
        return;

    ky_cu = pi_last_tick;

    /* Doc bien tro */

    BienTro_Task(&pot);

    panel_adc = pot.raw;

    panel_adc_ok = BienTro_HopLe(&pot);

    rpm_goi_y = BienTro_RPM(&pot);

    /* Hien thi LCD */

    if (lcd_status != HAL_OK)
        return;

    if ((uint32_t)(tick - noi_dung_ms) >= 100U)
    {
        noi_dung_ms = tick;

        if (panel_adc_ok)
        {
            snprintf(s, sizeof(s),
                     "ADC: %4u / 4095",
                     (unsigned)panel_adc);

            LCD2004_SetLine(&lcd, 2U, s);

            snprintf(s, sizeof(s),
                     "Bien tro: %3u RPM",
                     (unsigned)rpm_goi_y);

            LCD2004_SetLine(&lcd, 3U, s);
        }
        else
        {
            LCD2004_SetLine(&lcd, 2U,
                            "ADC: LOI / CHUA CO");

            LCD2004_SetLine(&lcd, 3U,
                            "Bien tro: --- RPM");
        }

        snprintf(s, sizeof(s),
                 "NUT: 0x%02X  LOI PI:%u",
                 (unsigned)nut,
                 (unsigned)pi_fault);

        LCD2004_SetLine(&lcd, 4U, s);
    }

    lcd_status = LCD2004_Task(&lcd);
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
        row.ms < 10000U &&
        ds_log_count < 10U)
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
    /* Khi motor chay: gui du lieu rung va dong */
    if (test_running || test_done || pi_fault)
{
    /* Kiem tra yeu cau gui nhiet do */

    n = Temp_Line(buffer, sizeof(buffer));

    /* Gui du lieu rung va dong nhu cu */

    if (n == 0)
    {
        n = Vib_Line(buffer, sizeof(buffer));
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
    if ((test_running == 0U) || (pi_fault != 0U))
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
        (speed_setpoint != last_setpoint))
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
/* Khoi tao khoi canh bao */

CanhBao_Init();

/* Khoi tao bien tro */

(void)BienTro_Init(&pot, &hadc1, 100U);

/* Khoi tao LCD 2004 */

lcd_status = LCD2004_Init(&lcd, &hi2c4, 0x27U);

if (lcd_status == HAL_OK)
{
    LCD2004_SetLine(&lcd, 1U,
                    "XEM TRUOC - B10K");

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

pi_last_tick = HAL_GetTick();

/* Cho phep do nhiet do ngay tu chu ky dau */

ds_epoch = pi_last_tick - 1000U;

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
    Motor_SendTelemetry();

    Temp_Service();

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
if ((test_running == 1U) && (control_dt_ms >= 20U))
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
    pi_fault = 2U;
}

/* Nhan yeu cau bat dau mot luot thu */
if (test_request == 1U &&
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
pi_last_tick = now;

/* Xoa bo dem nhiet do cua luot truoc */

ds_log_count = 0U;

test_ready = 0U;
test_running = 1U;
        }
    }
}
#if MOTOR_OPEN_LOOP_TEST

if (test_running == 1 && pi_fault == 0)
{
    uint32_t elapsed_ms;
    float command_pwm;

    elapsed_ms = (uint32_t)(now - test_start_tick);

    /*
     * 0�2 giay: motor dung, ghi du lieu nen.
     * 2�12 giay: PWM co dinh 30%.
     * Sau 12 giay: dung motor.
     */
    if (elapsed_ms >= 12000U)
    {
        drv_status = DRV8871_Coast(&hDRV8871);

        duty_percent = 0.0f;
        pi_integral = 0.0f;
        test_running = 0;

        if (drv_status == DRV8871_OK)
        {
            test_done = 1;
        }
        else
        {
            pi_fault = 3;
        }
    }
    else
    {
        command_pwm = (elapsed_ms < 2000U) ? 0.0f : 40.0f;

        if (encoder_status == GA25_370_OK && rpm < -10.0f)
        {
            pi_fault = 1;
        }
        else
        {
            duty_percent = command_pwm;

            if (command_pwm == 0.0f)
            {
                drv_status = DRV8871_Coast(&hDRV8871);
            }
            else
            {
                drv_status = DRV8871_SetDuty(
                    &hDRV8871, command_pwm);
            }

            if (drv_status != DRV8871_OK)
            {
                pi_fault = 3;
            }
        }
    }
}

#else
if ((test_running == 1U) && (pi_fault == 0U))
{
    /* Ket thuc luot thu sau 5 giay */
    if ((uint32_t)(now - test_start_tick) >= 10000U)
    {
        drv_status = DRV8871_Coast(&hDRV8871);

        duty_percent = 0.0f;
        pi_integral = 0.0f;
        test_running = 0U;

        if (drv_status == DRV8871_OK)
        {
            test_done = 1U;
        }
        else
        {
            pi_fault = 3U;
        }
    }
    else if (encoder_status == GA25_370_OK)
    {
        /* Chi cap PWM duong: RPM am dang ke la sai quy uoc dau */
        if (rpm < -10.0f)
        {
            pi_fault = 1U;
        }
        else
        {
            /* Buoc tich phan danh dinh: 10 ms */
dt = 0.01f;

            if (dt > 0.0f)
            {
                pi_last_tick = now;

/* Lich toc do dat, tinh tu luc bat dau luot thu */
if ((uint32_t)(now - test_start_tick) < 3000U)
{
    speed_setpoint = 60.0f;
}
else if ((uint32_t)(now - test_start_tick) < 6000U)
{
    speed_setpoint = 90.0f;
}
else
{
    speed_setpoint = 60.0f;
}

/* Sai so toc do */
speed_error = speed_setpoint - rpm;

/* Forward Euler:
 * Tinh dau ra hien tai bang gia tri tich phan cu.
 */
output_candidate = pi_kp * speed_error + pi_integral;

/* Gioi han PWM trong khoang 0 den 40% */
output = output_candidate;

if (output > 40.0f)
{
    output = 40.0f;
}
else if (output < 0.0f)
{
    output = 0.0f;
}

/* Gia tri tich phan du kien cho chu ky tiep theo */
integral_candidate =
    pi_integral + pi_ki * speed_error * dt;

/* Clamping:
 * Dung tich phan neu dau ra da vuot gioi han
 * va sai so tiep tuc day dau ra vuot xa hon.
 */
if (!(((output_candidate > 40.0f) &&
       (speed_error > 0.0f)) ||
      ((output_candidate < 0.0f) &&
       (speed_error < 0.0f))))
{
    pi_integral = integral_candidate;
}

/* PWM chu ky nay van dung dau ra da tinh o tren */
duty_percent = output;

                drv_status = DRV8871_SetDuty(
                    &hDRV8871, output
                );

                if (drv_status != DRV8871_OK)
                {
                    pi_fault = 3U;
                }
            }
        }
    }
}
#endif

/* Dung va khoa luot thu neu phat hien loi */
if (pi_fault != 0U)
{
    (void)DRV8871_Coast(&hDRV8871);

    duty_percent = 0.0f;
    pi_integral = 0.0f;
    test_running = 0U;
    test_ready = 0U;
    test_done = 0U;
}
SpeedWarning_Update(now);

/* Doc dong dien moi 100 ms */
SenLog_Update(now);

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
