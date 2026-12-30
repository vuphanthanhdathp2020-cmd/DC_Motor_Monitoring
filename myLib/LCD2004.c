/* LCD2004.c | STM32H7 HAL | I2C 100 kHz | PCF8574 + HD44780 4-bit.
 * P0=RS, P1=RW (luon 0), P2=E, P3=den nen (1=bat), P4..P7=D4..D7.
 * Tham khao: Hitachi HD44780U, Fig. 24; TI PCF8574, Write Mode.
 */
#if defined(CORE_CM4)
typedef int LCD2004_OnlyOnCM7;
#else
#include "LCD2004.h"
#include <string.h>

#define LCD_RS          0x01U
#define LCD_EN          0x04U
#define LCD_BL          0x08U
#define LCD_TOTAL       (LCD2004_ROWS * LCD2004_COLS)
#define LCD_TIMEOUT_MS  6U

static const uint8_t line_base[LCD2004_ROWS] = {0x00U, 0x40U, 0x14U, 0x54U};

/* Sau loi truyen, LCD co the dang cho nua byte: yeu cau khoi tao lai. */
static HAL_StatusTypeDef tx(LCD2004_Handle *d, uint8_t *p, uint16_t len)
{
    HAL_StatusTypeDef st;
    st = HAL_I2C_Master_Transmit(d->bus, d->address, p, len, LCD_TIMEOUT_MS);
    if (st != HAL_OK) {
        d->ready = 0U;
    }
    return st;
}

/* Du lieu on dinh truoc suon len E. Mot nhip E cho moi nibble. */
static void pack4(uint8_t *out, uint8_t nibble, uint8_t ctrl)
{
    uint8_t v = (uint8_t)((nibble & 0xF0U) | ctrl);
    out[0] = v;
    out[1] = (uint8_t)(v | LCD_EN);
    out[2] = v;
}

static void pack8(uint8_t *out, uint8_t value, uint8_t ctrl)
{
    pack4(out, value, ctrl);
    pack4(out + 3, (uint8_t)(value << 4), ctrl);
}

HAL_StatusTypeDef LCD2004_Init(LCD2004_Handle *d,
                               I2C_HandleTypeDef *bus, uint8_t addr7)
{
    static const uint8_t sync4[] = {0x30U, 0x30U, 0x30U, 0x20U};
    static const uint8_t config[] = {0x28U, 0x08U, 0x01U, 0x06U, 0x0CU};
    HAL_StatusTypeDef st;
    uint8_t p[6];
    uint8_t i;

    if (d == NULL) {
        return HAL_ERROR;
    }
    d->ready = 0U;
    if (bus == NULL || addr7 < 0x08U || addr7 > 0x77U) {
        return HAL_ERROR;
    }
    d->bus = bus;
    d->address = (uint16_t)((uint16_t)addr7 << 1);
    d->light = LCD_BL;
    d->scan = 0U;
    HAL_Delay(50U);
    st = HAL_I2C_IsDeviceReady(bus, d->address, 2U, 10U);
    if (st != HAL_OK) {
        return st;
    }

    /* E=0, RW=0. Cho lenh dang do o LCD ket thuc khi chi reset MCU. */
    p[0] = d->light;
    st = tx(d, p, 1U);
    if (st != HAL_OK) {
        return st;
    }
    HAL_Delay(3U);
    for (i = 0U; i < sizeof(sync4); ++i) {
        pack4(p, sync4[i], d->light);
        st = tx(d, p, 3U);
        if (st != HAL_OK) {
            return st;
        }
        HAL_Delay((i == 0U) ? 5U : 1U);
    }
    /* Function set, display off, clear, entry mode, display on. */
    for (i = 0U; i < sizeof(config); ++i) {
        pack8(p, config[i], d->light);
        st = tx(d, p, 6U);
        if (st != HAL_OK) {
            return st;
        }
        HAL_Delay((config[i] == 0x01U) ? 3U : 1U);
    }
    memset(d->target, ' ', sizeof(d->target));
    memset(d->sent, ' ', sizeof(d->sent));
    d->ready = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef LCD2004_Clear(LCD2004_Handle *d)
{
    if (d == NULL || !d->ready) {
        return HAL_ERROR;
    }
    memset(d->target, ' ', sizeof(d->target));
    return HAL_OK;
}

HAL_StatusTypeDef LCD2004_PrintAt(LCD2004_Handle *d,
                                  uint8_t row, uint8_t col, const char *text)
{
    uint32_t pos;
    if (d == NULL || !d->ready || text == NULL ||
        row < 1U || row > LCD2004_ROWS || col < 1U || col > LCD2004_COLS) {
        return HAL_ERROR;
    }
    pos = (row - 1U) * LCD2004_COLS + (col - 1U);
    while (col <= LCD2004_COLS && *text != '\0') {
        d->target[pos++] = *text++;
        ++col;
    }
    return HAL_OK;
}

HAL_StatusTypeDef LCD2004_SetLine(LCD2004_Handle *d,
                                  uint8_t row, const char *text)
{
    if (d == NULL || !d->ready || text == NULL ||
        row < 1U || row > LCD2004_ROWS) {
        return HAL_ERROR;
    }
    memset(d->target + (row - 1U) * LCD2004_COLS, ' ', LCD2004_COLS);
    return LCD2004_PrintAt(d, row, 1U, text);
}

HAL_StatusTypeDef LCD2004_Backlight(LCD2004_Handle *d, uint8_t on)
{
    HAL_StatusTypeDef st;
    uint8_t value;
    if (d == NULL || !d->ready) {
        return HAL_ERROR;
    }
    value = (uint8_t)(on ? LCD_BL : 0U);
    st = tx(d, &value, 1U);
    if (st == HAL_OK) {
        d->light = value;
    }
    return st;
}

/* Gui dia chi DDRAM va toi da 2 ky tu lien tiep, khong vuot bien dong.
 * Moi byte LCD duoc ma hoa thanh 6 byte PCF8574. */
static HAL_StatusTypeDef step(LCD2004_Handle *d, uint8_t *count)
{
    uint8_t p[18];
    uint32_t pos, tries, col, n;
    HAL_StatusTypeDef st;
    *count = 0U;
    if (d == NULL || !d->ready) {
        return HAL_ERROR;
    }
    pos = d->scan;
    for (tries = 0U; tries < LCD_TOTAL; ++tries) {
        if (d->target[pos] != d->sent[pos]) {
            break;
        }
        pos = (pos + 1U) % LCD_TOTAL;
    }
    if (tries == LCD_TOTAL) {
        return HAL_OK;
    }
    col = pos % LCD2004_COLS;
    pack8(p, (uint8_t)(0x80U | (line_base[pos / LCD2004_COLS] + col)), d->light);
    n = 1U;
    if (col + 1U < LCD2004_COLS && d->target[pos+1U] != d->sent[pos+1U]) {
        n = 2U;
    }
    for (tries = 0U; tries < n; ++tries) {
        pack8(p + 6U * (tries + 1U), (uint8_t)d->target[pos + tries],
              (uint8_t)(d->light | LCD_RS));
    }
    st = tx(d, p, (uint16_t)(6U * (n + 1U)));
    if (st == HAL_OK) {
        memcpy(d->sent + pos, d->target + pos, n);
        d->scan = (uint8_t)((pos + n) % LCD_TOTAL);
        *count = (uint8_t)n;
    }
    return st;
}

HAL_StatusTypeDef LCD2004_Task(LCD2004_Handle *d)
{
    uint8_t count;
    return step(d, &count);
}

HAL_StatusTypeDef LCD2004_Flush(LCD2004_Handle *d)
{
    HAL_StatusTypeDef st;
    uint8_t count;
    do {
        st = step(d, &count);
    } while (st == HAL_OK && count != 0U);
    return st;
}
#endif
