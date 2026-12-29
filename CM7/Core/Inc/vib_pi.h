#ifndef VIB_PI_H
#define VIB_PI_H

#include <stdint.h>
#include <stdio.h>

/*
 * Trang thai doc ADXL345
 * 0: khong co yeu cau
 * 1: cho doc INT_SOURCE
 * 2: dang doc INT_SOURCE
 * 3: da doc INT_SOURCE
 * 4: dang doc XYZ
 * 5: da nhan du XYZ
 */

static volatile uint8_t vib_phase = 0U;
static volatile uint8_t vib_error = 0U;

static volatile uint32_t vib_ms = 0U;
static volatile uint32_t vib_skip = 0U;

static uint8_t vib_src;
static uint8_t vib_buf[6];

/*
 * Giai ma gia toc 16 bit co dau.
 * ADXL345 truyen byte thap truoc.
 */
static int Vib_Axis(unsigned int k)
{
    int v;

    v = vib_buf[k] + 256 * (int)vib_buf[k + 1U];

    return v >= 32768 ? v - 65536 : v;
}

/*
 * Xu ly doc gia toc va tao ban tin UART.
 * Khong dung HAL_Delay.
 * Khong cho I2C bang vong lap blocking.
 */
static int Vib_Line(char *b, size_t cap)
{
    static uint8_t sent = 0U;

    uint8_t *dst;
    uint16_t reg;
    uint16_t len;

    /* Gui thong tin ket thuc luot thu */
    if (test_done || pi_fault)
    {
        if (sent)
        {
            return 0;
        }

        sent = 1U;

        return snprintf(
            b, cap,
            "END,%lu,%lu,%lu,%u,%u,%u,%lu,%u\r\n",
            (unsigned long)vib_count,
            (unsigned long)vib_skip,
            (unsigned long)senlog_count,
            (unsigned int)pi_fault,
            (unsigned int)senlog_error,
            (unsigned int)vib_error,
            (unsigned long)control_dt_max_ms,
            (unsigned int)speed_warn_seen
        );
    }

    /* Cho SEN0291 doc xong truoc */
    if ((!test_running) ||
        (sen_run_state == 1U) ||
        senlog_error ||
        vib_error)
    {
        return 0;
    }

    /* Da nhan du 6 byte gia toc */
    if (vib_phase == 5U)
    {
        vib_phase = 0U;
        vib_count++;

        return snprintf(
            b, cap,
            "V,%lu,%lu,%ld,%ld,%ld,%lu,%d,%d,%d,%lu,%ld\r\n",

            (unsigned long)vib_count,
            (unsigned long)(pi_last_tick - test_start_tick),

            (long)(speed_setpoint * 10.0f),
            (long)(rpm * 10.0f),
            (long)(duty_percent * 10.0f),

            (unsigned long)vib_ms,

            Vib_Axis(0U),
            Vib_Axis(2U),
            Vib_Axis(4U),

            (unsigned long)senlog_last.time_ms,
            senlog_last.current_mA
        );
    }

    /* Buoc 1: doc thanh ghi INT_SOURCE */
    if (vib_phase == 1U)
    {
        reg = 0x30U;
        dst = &vib_src;
        len = 1U;

        vib_phase = 2U;
    }

    /* Buoc 2: kiem tra DATA_READY */
    else if (vib_phase == 3U)
    {
        if ((vib_src & 0x80U) == 0U)
        {
            vib_skip++;
            vib_phase = 0U;

            return 0;
        }

        /* Doc lien tiep DATAX0 den DATAZ1 */
        reg = 0x32U;
        dst = vib_buf;
        len = 6U;

        vib_phase = 4U;
    }
    else
    {
        return 0;
    }

    /* Khoi dong doc I2C bang ngat */
    if (HAL_I2C_Mem_Read_IT(
            &hi2c1,
            (uint16_t)(hADXL.ADXL345_Signal.Address << 1),
            reg,
            I2C_MEMADD_SIZE_8BIT,
            dst,
            len
        ) != HAL_OK)
    {
        vib_error = 1U;
    }

    return 0;
}

#endif
