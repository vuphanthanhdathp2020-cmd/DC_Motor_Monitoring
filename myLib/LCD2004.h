#ifndef LCD2004_H
#define LCD2004_H

/* LCD 20x4 HD44780 + PCF8574, STM32H7 HAL. Dung tren target CM7.
 * Moi LCD co mot handle, chi mot task truy cap handle va bus tai mot thoi diem.
 * Khong goi cac ham truyen I2C trong ISR. Dung ky tu ASCII khong dau.
 */
#include "stm32h7xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LCD2004_ROWS 4U
#define LCD2004_COLS 20U

typedef struct {
    I2C_HandleTypeDef *bus;
    uint16_t address;          /* Da dich trai de dung voi HAL. */
    uint8_t ready;
    uint8_t light;
    uint8_t scan;
    char target[LCD2004_ROWS * LCD2004_COLS];
    char sent[LCD2004_ROWS * LCD2004_COLS];
} LCD2004_Handle;

/* Sau MX_I2C4_Init(). Dia chi 7 bit, vi du 0x27 (KHONG dich trai).
 * Init co cho khoi dong. Neu truyen that bai, sua day roi Init lai.
 */
HAL_StatusTypeDef LCD2004_Init(LCD2004_Handle *lcd,
                               I2C_HandleTypeDef *bus, uint8_t addr7);

/* Chi sua bo dem. Dong 1..4, cot 1..20. Khong tu xuong dong.
 * SetLine: ghi het dong, thieu thi dem khoang trang, dai thi cat.
 * PrintAt: giu nguyen ky tu ben ngoai doan viet.
 */
HAL_StatusTypeDef LCD2004_SetLine(LCD2004_Handle *lcd,
                                  uint8_t row, const char *text);
HAL_StatusTypeDef LCD2004_PrintAt(LCD2004_Handle *lcd,
                                  uint8_t row, uint8_t col, const char *text);
HAL_StatusTypeDef LCD2004_Clear(LCD2004_Handle *lcd); /* Xoa bo dem. */

/* Task: moi lan toi da mot lan truyen HAL polling (1 hoac 2 ky tu).
 * Neu bo dem khong doi thi khong truyen. Goi lap lai o task hien thi.
 * Flush: gui het noi dung dang cho, co chan. Dung khi khoi dong/test.
 * Backlight: tac dong ngay, on = 0 tat, on khac 0 bat.
 */
HAL_StatusTypeDef LCD2004_Task(LCD2004_Handle *lcd);
HAL_StatusTypeDef LCD2004_Flush(LCD2004_Handle *lcd);
HAL_StatusTypeDef LCD2004_Backlight(LCD2004_Handle *lcd, uint8_t on);

#ifdef __cplusplus
}
#endif
#endif
