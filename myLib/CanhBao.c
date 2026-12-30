/* STM32H755 CM7. GPIO da duoc CubeMX dat ten trong main.h. */
#if defined(CORE_CM4)
typedef int CanhBao_OnlyOnCM7;
#else
#include "CanhBao.h"
#include "main.h"

#define CB_LOC_MS 25U

static uint32_t bip_bat_dau;
static uint32_t bip_do_dai;
static uint32_t lan_quet;
static uint32_t doi_luc[3];
static uint8_t nut_mau;
static uint8_t nut_giu;
static uint8_t nut_moi;

static uint8_t doc_nut(void)
{
    uint8_t n = 0U;
    if (HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) == GPIO_PIN_RESET)
        n |= CB_NUT_START;
    if (HAL_GPIO_ReadPin(BTN_STOP_GPIO_Port, BTN_STOP_Pin) == GPIO_PIN_RESET)
        n |= CB_NUT_STOP;
    if (HAL_GPIO_ReadPin(BTN_RESET_GPIO_Port, BTN_RESET_Pin) == GPIO_PIN_RESET)
        n |= CB_NUT_RESET;
    return n;
}

void CanhBao_DatMau(CB_Mau mau)
{
    uint32_t m = (uint32_t)mau;
    HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin,
                      (m & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin,
                      (m & 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin,
                      (m & 4U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void CanhBao_Bip(uint32_t ms)
{
    bip_bat_dau = HAL_GetTick();
    bip_do_dai = ms;
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                      (ms != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void CanhBao_Tat(void)
{
    CanhBao_Bip(0U);
    CanhBao_DatMau(CB_TAT);
}

void CanhBao_Init(void)
{
    GPIO_InitTypeDef input = {0};
    uint8_t i;
    CanhBao_Tat();
    /* PD7, PD6, PD5: nhan noi xuong GND. Giu pull-up sau Generate Code. */
    input.Mode = GPIO_MODE_INPUT;
    input.Pull = GPIO_PULLUP;
    input.Pin = BTN_START_Pin;
    HAL_GPIO_Init(BTN_START_GPIO_Port, &input);
    input.Pin = BTN_STOP_Pin;
    HAL_GPIO_Init(BTN_STOP_GPIO_Port, &input);
    input.Pin = BTN_RESET_Pin;
    HAL_GPIO_Init(BTN_RESET_GPIO_Port, &input);
    lan_quet = HAL_GetTick();
    nut_mau = doc_nut();
    nut_giu = nut_mau;
    nut_moi = 0U;
    for (i = 0U; i < 3U; ++i)
        doi_luc[i] = lan_quet;
}

void CanhBao_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t n, bit, i;
    if (now == lan_quet) return;
    lan_quet = now;
    if (bip_do_dai && (uint32_t)(now - bip_bat_dau) >= bip_do_dai)
        CanhBao_Bip(0U);
    n = doc_nut();
    /* Moc thoi gian rieng: doi mot nut khong lam cham hai nut con lai. */
    for (i = 0U; i < 3U; ++i) {
        bit = (uint8_t)(1U << i);
        if ((n ^ nut_mau) & bit) {
            doi_luc[i] = now;
        } else if (((n ^ nut_giu) & bit) &&
                   (uint32_t)(now - doi_luc[i]) >= CB_LOC_MS) {
            nut_giu ^= bit;
            nut_moi |= (uint8_t)(n & bit);
        }
    }
    nut_mau = n;
}

uint8_t CanhBao_NutDangGiu(void)
{
    return nut_giu;
}

uint8_t CanhBao_LayNhan(void)
{
    uint8_t n = nut_moi;
    nut_moi = 0U;
    return n;
}
#endif
