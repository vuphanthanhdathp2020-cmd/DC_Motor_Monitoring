#ifndef VIB_MANUAL_H
#define VIB_MANUAL_H

/* STM32H755 CM7: include ONCE in main.c, immediately after vib_pi.h.
 * Reuses vib_phase, vib_src, vib_buf, Vib_Axis() and both I2C1 callbacks.
 * AUTO owns them when app_mode == APP_AUTO. No UART output in MANUAL.
 *
 * In Man_Current(), immediately BEFORE man_tx_ms = now; add:
 *     if (vib_phase != 0U) return;
 * In the < 10U branch of the main loop, BEFORE Motor_SendTelemetry():
 *     ManVib_Task(now);
 */
#include <math.h>
#include <stdint.h>

#define MAN_VIB_N 100U

/* Watch: count, windows, skips and errors restart at each new START.
 * Only use rms_g when valid == 1. No alarm threshold is applied. */
static volatile uint32_t man_vib_count;
static volatile uint32_t man_vib_windows;
static volatile uint32_t man_vib_skip;
static volatile uint32_t man_vib_errors;
static volatile uint8_t  man_vib_timeout;
static volatile uint8_t  man_vib_valid;
static volatile float    man_vib_rms_g;

static uint32_t mv_last_sample, mv_window_start, mv_tx, mv_cycle;
static uint8_t mv_active, mv_n;
static float mv_mean[3], mv_m2;

static void ManVib_Clear(void)
{
    mv_n = 0U;
    man_vib_valid = 0U;
    man_vib_rms_g = 0.0f;
}

/* Online sum of squared deviations over the 3 axes in raw counts.
 * Same nominal 0.0039 g/LSB as ADXL345.c, full resolution.
 * Separate means remove the static offset (including gravity). */
static void ManVib_Add(uint32_t now)
{
    unsigned int i;
    float x, delta;

    if (!mv_n) {
        mv_window_start = now;
        mv_mean[0] = mv_mean[1] = mv_mean[2] = mv_m2 = 0.0f;
    }
    ++mv_n;
    for (i = 0U; i < 3U; ++i) {
        x = (float)Vib_Axis(2U * i);
        delta = x - mv_mean[i];
        mv_mean[i] += delta / (float)mv_n;
        mv_m2 += delta * (x - mv_mean[i]);
    }
    ++man_vib_count;
    mv_last_sample = now;
    if (mv_n == MAN_VIB_N) {
        man_vib_rms_g = (mv_m2 > 0.0f)
                      ? 0.0039f * sqrtf(mv_m2 / (float)MAN_VIB_N) : 0.0f;
        ++man_vib_windows;
        man_vib_valid = 1U;
        mv_n = 0U;
    }
}

/* Launch exactly one interrupt transaction. A HAL error on launch
 * means no new transfer was submitted; no callback is expected. */
static void ManVib_Read(uint32_t now, uint8_t phase, uint16_t reg,
                        uint8_t *dst, uint16_t len)
{
    mv_tx = now;
    vib_phase = phase;
    if (HAL_I2C_Mem_Read_IT(&hi2c1,
            (uint16_t)(hADXL.ADXL345_Signal.Address << 1),
            reg, I2C_MEMADD_SIZE_8BIT, dst, len) != HAL_OK) {
        vib_phase = 0U;
        ++man_vib_errors;
        ManVib_Clear();
    }
}

/* Fast loop, not the 10 ms PI block. SEN0291 gets first use of I2C1.
 * Do not release a pending transfer on STOP, RESET or timeout:
 * a late ADXL callback must never be interpreted as a current reading. */
static void ManVib_Task(uint32_t now)
{
    uint8_t phase;
    if (app_mode != APP_MANUAL) return;

    if (!manual_running || pi_fault) {
        if (mv_active) ManVib_Clear();
        mv_active = 0U;
    }
    if (vib_error != 0U) {          /* HAL_I2C_ErrorCallback has fired */
        vib_phase = 0U;
        vib_error = 0U;
        ++man_vib_errors;
        ManVib_Clear();
        return;
    }
    phase = vib_phase;
    if (phase == 2U || phase == 4U) {
        if (!man_vib_timeout && (uint32_t)(now - mv_tx) >= 50U) {
            /* I2C1 stuck: current monitoring is unavailable as well.
             * Use the existing latched E11 path, not a vibration alarm. */
            man_vib_timeout = 1U;
            ++man_vib_errors;
            ManVib_Clear();
            manual_current_ok = 0U;
            man_sensor_error = 1U;
        }
        return;
    }
    if (!manual_running || pi_fault || man_sensor_error) {
        vib_phase = 0U;             /* Discard completed data after STOP */
        return;
    }
    if (!mv_active) {
        mv_active = 1U;
        man_vib_count = man_vib_windows = 0U;
        man_vib_skip = man_vib_errors = 0U;
        ManVib_Clear();
        mv_cycle = pi_last_tick - 1U;
        mv_last_sample = now;
        vib_phase = 0U;
        phase = 0U;
    }

    /* Reject stale or excessively sparse windows. */
    if ((mv_n || man_vib_valid) &&
        ((uint32_t)(now - mv_last_sample) >= 100U ||
         (mv_n && (uint32_t)(now - mv_window_start) > 1250U)))
        ManVib_Clear();

    if (phase == 5U) {
        vib_phase = 0U;
        if (mv_cycle == pi_last_tick) ManVib_Add(now);
        else ++man_vib_skip;
        return;
    }
    if (phase == 3U) {
        if (!(vib_src & 0x80U) || mv_cycle != pi_last_tick ||
            (uint32_t)(now - pi_last_tick) > 3U) {
            ++man_vib_skip;
            vib_phase = 0U;
            return;
        }
        ManVib_Read(now, 4U, 0x32U, vib_buf, 6U);
        return;
    }
    if (phase != 0U || mv_cycle == pi_last_tick) return;
    if ((uint32_t)(now - pi_last_tick) > 2U) {
        mv_cycle = pi_last_tick;
        ++man_vib_skip;
        return;
    }
    if (sen_run_state == 1U || sen_run_state == 3U) return;
    mv_cycle = pi_last_tick;
    ManVib_Read(now, 2U, 0x30U, &vib_src, 1U);
}

#endif
