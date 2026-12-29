#ifndef SEN_LOG_CSV_H
#define SEN_LOG_CSV_H

#include <stdint.h>
#include <stdio.h>

/*
 * Chi include file nay 1 lan trong main.c cua CM7,
 * ngay sau USER CODE BEGIN 0.
 *
 * Dung lai callback I2C va cac bien sen_run_...
 * cua bai thu 1 mau da chay thanh cong.
 */

typedef struct
{
    uint32_t slot;          /* So thu tu mau: 1 den 299 */
    uint32_t time_ms;       /* Thoi gian tu luc bat dau luot */
    long ref_x10;           /* Toc do dat nhan 10 */
    long rpm_x10;           /* Toc do do nhan 10 */
    long pwm_x10;           /* PWM phan tram nhan 10 */
    long current_mA;        /* Dong co dau, don vi mA */
} SenLog_Sample;

/* Mau dang doi I2C va mau da doc thanh cong */
static SenLog_Sample senlog_pending;
static SenLog_Sample senlog_last;

static uint32_t senlog_last_slot = 0U;
static uint32_t senlog_launch_tick = 0U;
static uint8_t senlog_active = 0U;

/* Hai bien nay co the them vao Keil Watch */
static volatile uint32_t senlog_count = 0U;
static volatile uint8_t senlog_error = 0U;

/*
 * senlog_error:
 * 0 = binh thuong
 * 1 = loi bat dau doc hoac callback bao loi I2C
 * 2 = sau 50 ms van chua nhan duoc callback
 * 3 = chua bat che do do lien tuc
 */
static void SenLog_Update(uint32_t now)
{
    uint32_t elapsed;
    uint32_t slot;

    if (senlog_error != 0U)
    {
        return;
    }

    /* Xu ly ket qua cua lenh doc truoc, neu co */
    if (senlog_active != 0U)
    {
        if (sen_run_state == 2U)
        {
            senlog_pending.current_mA = (long)sen_run_current_mA;
            senlog_last = senlog_pending;

            senlog_count++;
            senlog_active = 0U;
        }
        else if (sen_run_state == 3U)
        {
            senlog_error = 1U;
            return;
        }
        else
        {
            if ((uint32_t)(now - senlog_launch_tick) >= 50U)
            {
                senlog_error = 2U;
            }

            return;
        }
    }

    /* Chi bat dau mau moi khi motor dang chay, PI khong loi */
    if ((test_running == 0U) || (pi_fault != 0U))
    {
        return;
    }

    if (sen_continuous_ok == 0U)
    {
        senlog_error = 3U;
        return;
    }

    elapsed = (uint32_t)(now - test_start_tick);
    slot = elapsed / 100U;

    /* Lay mau tai 0.1, 0.2, ..., 29.9 giay */
    if ((slot == 0U) || (slot >= (AUTO_RUN_MS / 100U)) ||
        (slot <= senlog_last_slot))
    {
        return;
    }

    senlog_last_slot = slot;

    /* Giu lai trang thai PI tai thoi diem yeu cau doc dong */
    senlog_pending.slot = slot;
    senlog_pending.time_ms = elapsed;
    senlog_pending.ref_x10 = (long)(speed_setpoint * 10.0f);
    senlog_pending.rpm_x10 = (long)(rpm * 10.0f);
    senlog_pending.pwm_x10 = (long)(duty_percent * 10.0f);

    sen_run_time_ms = elapsed;
    sen_run_rpm = rpm;

    senlog_launch_tick = now;
    senlog_active = 1U;
    sen_run_state = 1U;

    /* Doc thanh ghi Current = 0x04 bang ngat I2C.
     * Callback cu se cap nhat sen_run_current_mA va sen_run_state.
     */
    if (HAL_I2C_Mem_Read_IT(&hi2c1,
                            (uint16_t)(sen_addr << 1),
                            0x04U,
                            I2C_MEMADD_SIZE_8BIT,
                            sen_current_rx,
                            2U) != HAL_OK)
    {
        sen_run_state = 3U;
        senlog_error = 1U;
    }
}

/*
 * Giu 11 truong UART cu, noi them 8 truong:
 * Slot, Sample_ms, Ref_x10, RPM_x10, PWM_x10,
 * Current_mA, SensorError, ControlDtMax_ms
 */
static int SenLog_Append(char *buffer, size_t capacity, int n)
{
    size_t pos;
    int m;

    if ((n < 2) || ((size_t)n >= capacity))
    {
        return -1;
    }

    if ((buffer[n - 2] != '\r') || (buffer[n - 1] != '\n'))
    {
        return -1;
    }

    /* Ghi de CR LF cu, them 8 truong, roi xuong dong lai */
    pos = (size_t)n - 2U;

    m = snprintf(buffer + pos, capacity - pos,
                 ",%lu,%lu,%ld,%ld,%ld,%ld,%u,%lu\r\n",
                 (unsigned long)senlog_last.slot,
                 (unsigned long)senlog_last.time_ms,
                 senlog_last.ref_x10,
                 senlog_last.rpm_x10,
                 senlog_last.pwm_x10,
                 senlog_last.current_mA,
                 (unsigned int)senlog_error,
                 (unsigned long)control_dt_max_ms);

    if ((m < 0) || ((size_t)m >= (capacity - pos)))
    {
        return -1;
    }

    return (int)pos + m;
}

#endif
