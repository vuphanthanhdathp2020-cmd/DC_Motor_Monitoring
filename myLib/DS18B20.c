#include "DS18B20.h"
#include <stddef.h>

#define DS18B20_READ_ROM       0x33U
#define DS18B20_SKIP_ROM       0xCCU
#define DS18B20_CONVERT_T      0x44U
#define DS18B20_READ_SCRATCH    0xBEU
#define DS18B20_WRITE_SCRATCH   0x4EU
#define DS18B20_READ_POWER     0xB4U

#define DS18B20_CONFIG_12BIT   0x7FU
#define DS18B20_WAIT_MS        750U
#define DS18B20_TIMEOUT_MS     800U


static void DS18B20_DelayUs(
    DS18B20_Handle *h,
    uint16_t us
)
{
    uint16_t start =
        (uint16_t)__HAL_TIM_GET_COUNTER(h->htim);

    while (
        (uint16_t)(
            (uint16_t)__HAL_TIM_GET_COUNTER(h->htim) - start
        ) < us
    ) {
    }
}


static void DS18B20_Drive(
    DS18B20_Handle *h,
    GPIO_PinState state
)
{
    /*
     * GPIO open-drain:
     * RESET = keo bus xuong thap.
     * SET   = nha bus cho dien tro keo len.
     */
    HAL_GPIO_WritePin(
        h->DS18B20_Signal.PORT_DS18B20,
        h->DS18B20_Signal.Pin_DS18B20,
        state
    );
}


static uint8_t DS18B20_Level(DS18B20_Handle *h)
{
    return HAL_GPIO_ReadPin(
        h->DS18B20_Signal.PORT_DS18B20,
        h->DS18B20_Signal.Pin_DS18B20
    ) == GPIO_PIN_SET;
}


static DS18B20_Status DS18B20_Reset(DS18B20_Handle *h)
{
    DS18B20_Drive(h, GPIO_PIN_SET);
    DS18B20_DelayUs(h, 5U);

    if (!DS18B20_Level(h)) {
        return DS18B20_ERROR_BUS;
    }

    uint32_t irq = __get_PRIMASK();
    __disable_irq();

    DS18B20_Drive(h, GPIO_PIN_RESET);
    DS18B20_DelayUs(h, 500U);

    DS18B20_Drive(h, GPIO_PIN_SET);
    DS18B20_DelayUs(h, 70U);

    uint8_t present = (uint8_t)!DS18B20_Level(h);

    __set_PRIMASK(irq);

    DS18B20_DelayUs(h, 410U);

    if (!DS18B20_Level(h)) {
        return DS18B20_ERROR_BUS;
    }

    return present
           ? DS18B20_OK
           : DS18B20_ERROR_NO_DEVICE;
}


static void DS18B20_WriteBit(
    DS18B20_Handle *h,
    uint8_t bit
)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();

    DS18B20_Drive(h, GPIO_PIN_RESET);
    DS18B20_DelayUs(h, bit ? 6U : 60U);

    DS18B20_Drive(h, GPIO_PIN_SET);
    DS18B20_DelayUs(h, bit ? 64U : 10U);

    __set_PRIMASK(irq);
}


static uint8_t DS18B20_ReadBit(DS18B20_Handle *h)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();

    DS18B20_Drive(h, GPIO_PIN_RESET);
    DS18B20_DelayUs(h, 3U);

    DS18B20_Drive(h, GPIO_PIN_SET);
    DS18B20_DelayUs(h, 9U);

    uint8_t bit = DS18B20_Level(h);

    DS18B20_DelayUs(h, 58U);

    __set_PRIMASK(irq);

    return bit;
}


static void DS18B20_WriteByte(
    DS18B20_Handle *h,
    uint8_t value
)
{
    /* 1-Wire truyen bit thap truoc. */
    for (uint8_t i = 0U; i < 8U; ++i)
    {
        DS18B20_WriteBit(h, (uint8_t)(value & 1U));
        value >>= 1;
    }
}


static uint8_t DS18B20_ReadByte(DS18B20_Handle *h)
{
    uint8_t value = 0U;

    for (uint8_t i = 0U; i < 8U; ++i)
    {
        value |= (uint8_t)(DS18B20_ReadBit(h) << i);
    }

    return value;
}


static uint8_t DS18B20_CRC8(
    const uint8_t *data,
    uint8_t length
)
{
    uint8_t crc = 0U;

    for (uint8_t i = 0U; i < length; ++i)
    {
        uint8_t value = data[i];

        for (uint8_t j = 0U; j < 8U; ++j)
        {
            uint8_t mix =
                (uint8_t)((crc ^ value) & 1U);

            crc >>= 1;

            if (mix != 0U) {
                crc ^= 0x8CU;
            }

            value >>= 1;
        }
    }

    return crc;
}


static DS18B20_Status DS18B20_Select(DS18B20_Handle *h)
{
    DS18B20_Status status = DS18B20_Reset(h);

    if (status == DS18B20_OK)
    {
        /* Chi dung khi co mot cam bien tren bus. */
        DS18B20_WriteByte(h, DS18B20_SKIP_ROM);
    }

    return status;
}


static DS18B20_Status DS18B20_Scratch(
    DS18B20_Handle *h,
    uint8_t data[9]
)
{
    DS18B20_Status status = DS18B20_Select(h);

    if (status != DS18B20_OK) {
        return status;
    }

    DS18B20_WriteByte(h, DS18B20_READ_SCRATCH);

    for (uint8_t i = 0U; i < 9U; ++i)
    {
        data[i] = DS18B20_ReadByte(h);
    }

    if (DS18B20_CRC8(data, 8U) != data[8]) {
        return DS18B20_ERROR_CRC;
    }

    /*
     * Kiem tra cac bit co dinh cua configuration.
     * Loai ca truong hop khung toan 0 co CRC bang 0.
     */
    if ((data[4] & 0x9FU) != 0x1FU) {
        return DS18B20_ERROR_DATA;
    }

    return DS18B20_OK;
}


static DS18B20_Status DS18B20_Check(DS18B20_Handle *h)
{
    if (h == NULL) {
        return DS18B20_ERROR_ARGUMENT;
    }

    if (!h->Initialized) {
        return DS18B20_ERROR_STATE;
    }

    if ((h->htim->Instance->CR1 & TIM_CR1_CEN) == 0U) {
        return DS18B20_ERROR_TIMER;
    }

    return DS18B20_OK;
}


DS18B20_Status DS18B20_Init(
    DS18B20_Handle *h,
    DS18B20_GPIO signal,
    TIM_HandleTypeDef *htim
)
{
    uint8_t scratch[9];
    DS18B20_Status status;

    if (h == NULL) {
        return DS18B20_ERROR_ARGUMENT;
    }

    *h = (DS18B20_Handle){0};

    if (
        signal.PORT_DS18B20 == NULL ||
        signal.Pin_DS18B20 == 0U ||
        (signal.Pin_DS18B20 &
         (signal.Pin_DS18B20 - 1U)) != 0U ||
        htim == NULL ||
        htim->Instance == NULL
    ) {
        return DS18B20_ERROR_ARGUMENT;
    }

    h->DS18B20_Signal = signal;
    h->htim = htim;

    if (
        htim->Init.CounterMode != TIM_COUNTERMODE_UP ||
        __HAL_TIM_GET_AUTORELOAD(htim) != 65535U
    ) {
        return DS18B20_ERROR_TIMER;
    }

    if (
        (htim->Instance->CR1 & TIM_CR1_CEN) == 0U &&
        HAL_TIM_Base_Start(htim) != HAL_OK
    ) {
        return DS18B20_ERROR_TIMER;
    }

    /* Kiem tra timer co tang; khong tu xac nhan tan so 1 MHz. */
    uint32_t counter = __HAL_TIM_GET_COUNTER(htim);

    HAL_Delay(2U);

    if (__HAL_TIM_GET_COUNTER(htim) == counter) {
        return DS18B20_ERROR_TIMER;
    }

    GPIO_InitTypeDef gpio = {0};

    DS18B20_Drive(h, GPIO_PIN_SET);

    gpio.Pin = signal.Pin_DS18B20;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_Init(signal.PORT_DS18B20, &gpio);

    /* Doc ROM va kiem tra dung ho DS18B20. */
    status = DS18B20_Reset(h);

    if (status != DS18B20_OK) {
        return status;
    }

    DS18B20_WriteByte(h, DS18B20_READ_ROM);

    for (uint8_t i = 0U; i < 8U; ++i)
    {
        h->ROM[i] = DS18B20_ReadByte(h);
    }

    if (DS18B20_CRC8(h->ROM, 7U) != h->ROM[7]) {
        return DS18B20_ERROR_CRC;
    }

    if (h->ROM[0] != 0x28U) {
        return DS18B20_ERROR_DEVICE;
    }

    /* Yeu cau cam bien duoc cap nguon ngoai. */
    status = DS18B20_Select(h);

    if (status != DS18B20_OK) {
        return status;
    }

    DS18B20_WriteByte(h, DS18B20_READ_POWER);

    if (DS18B20_ReadBit(h) == 0U) {
        return DS18B20_ERROR_POWER;
    }

    /* Doc TH/TL hien tai de giu nguyen hai nguong nay. */
    status = DS18B20_Scratch(h, scratch);

    if (status != DS18B20_OK) {
        return status;
    }

    status = DS18B20_Select(h);

    if (status != DS18B20_OK) {
        return status;
    }

    DS18B20_WriteByte(h, DS18B20_WRITE_SCRATCH);
    DS18B20_WriteByte(h, scratch[2]);
    DS18B20_WriteByte(h, scratch[3]);
    DS18B20_WriteByte(h, DS18B20_CONFIG_12BIT);

    /* Doc lai de xac nhan configuration 12 bit. */
    status = DS18B20_Scratch(h, scratch);

    if (status != DS18B20_OK) {
        return status;
    }

    if (scratch[4] != DS18B20_CONFIG_12BIT) {
        return DS18B20_ERROR_DATA;
    }

    h->Initialized = 1U;

    return DS18B20_OK;
}


DS18B20_Status DS18B20_StartConversion(DS18B20_Handle *h)
{
    DS18B20_Status status = DS18B20_Check(h);

    if (status != DS18B20_OK) {
        return status;
    }

    if (h->Converting) {
        return DS18B20_BUSY;
    }

    status = DS18B20_Select(h);

    if (status != DS18B20_OK) {
        return status;
    }

    DS18B20_WriteByte(h, DS18B20_CONVERT_T);

    h->ConversionStart = HAL_GetTick();
    h->Converting = 1U;

    return DS18B20_OK;
}


DS18B20_Status DS18B20_ReadTemperature(DS18B20_Handle *h)
{
    DS18B20_Status status = DS18B20_Check(h);
    DS18B20_Data sample;

    if (status != DS18B20_OK) {
        return status;
    }

    if (!h->Converting) {
        return DS18B20_ERROR_STATE;
    }

    uint32_t elapsed =
        HAL_GetTick() - h->ConversionStart;

    if (elapsed < DS18B20_WAIT_MS) {
        return DS18B20_BUSY;
    }

    /* Doc trang thai hoan tat conversion. */
    if (DS18B20_ReadBit(h) == 0U)
    {
        if (elapsed < DS18B20_TIMEOUT_MS) {
            return DS18B20_BUSY;
        }

        h->Converting = 0U;

        return DS18B20_ERROR_TIMEOUT;
    }

    h->Converting = 0U;

    status = DS18B20_Scratch(h, sample.Scratchpad);

    if (status != DS18B20_OK) {
        return status;
    }

    if (sample.Scratchpad[4] != DS18B20_CONFIG_12BIT) {
        return DS18B20_ERROR_DATA;
    }

    uint16_t word = (uint16_t)(
        ((uint16_t)sample.Scratchpad[1] << 8) |
        sample.Scratchpad[0]
    );

    /* Giai ma bu hai de doc duoc nhiet do am. */
    int32_t raw = (word & 0x8000U)
                  ? (int32_t)word - 65536L
                  : (int32_t)word;

    /* -55 * 16 = -880; 125 * 16 = 2000. */
    if (raw < -880 || raw > 2000) {
        return DS18B20_ERROR_DATA;
    }

    sample.RawTemperature = (int16_t)raw;
    sample.Temperature_C = (float)raw / 16.0f;

    /* Chi cap nhat khi du lieu hop le. */
    h->Data = sample;

    return DS18B20_OK;
}

DS18B20_Status DS18B20_Step(
    DS18B20_Handle *h,
    uint8_t *step
)
{
        uint32_t dt;
    int32_t raw;

    DS18B20_Status rc = DS18B20_Check(h);

    if (rc != DS18B20_OK)
        return rc;

    if (!step || *step > 15U)
        return DS18B20_ERROR_ARGUMENT;

    /* Bo dem rieng cua tung cam bien */

    uint8_t *b = h->Pending.Scratchpad;

    switch (*step)
    {
        /* Reset bus 1-Wire */
        case 0:
        case 4:

            rc = DS18B20_Reset(h);

            if (rc != DS18B20_OK)
                return rc;

            break;

        /* Chon cam bien */
        case 1:
        case 5:

            DS18B20_WriteByte(
                h,
                DS18B20_SKIP_ROM
            );

            break;

        /* Bat dau chuyen doi nhiet do */
        case 2:

            DS18B20_WriteByte(
                h,
                DS18B20_CONVERT_T
            );

            h->ConversionStart = HAL_GetTick();
            h->Converting = 1U;

            break;

        /* Cho cam bien chuyen doi */
        case 3:

            dt = HAL_GetTick() - h->ConversionStart;

            if (dt < 760U)
                return DS18B20_BUSY;

            if (!DS18B20_ReadBit(h))
            {
                return dt < 800U
                    ? DS18B20_BUSY
                    : DS18B20_ERROR_TIMEOUT;
            }

            h->Converting = 0U;

            break;

        /* Gui lenh doc du lieu */
        case 6:

            DS18B20_WriteByte(
                h,
                DS18B20_READ_SCRATCH
            );

            break;

        /* Doc tung byte */
        default:

            b[*step - 7U] = DS18B20_ReadByte(h);

            if (*step == 15U)
            {
                /* Kiem tra CRC */
                if (DS18B20_CRC8(b, 8U) != b[8])
                    return DS18B20_ERROR_CRC;

                raw = b[0] + 256L * b[1];

                if (raw >= 32768L)
                    raw -= 65536L;

                if (b[4] != DS18B20_CONFIG_12BIT ||
                    raw < -880 ||
                    raw > 2000)
                {
                    return DS18B20_ERROR_DATA;
                }

               h->Pending.RawTemperature = (int16_t)raw;

               h->Pending.Temperature_C = raw / 16.0f;

               h->Data = h->Pending;

                return DS18B20_OK;
            }

            break;
    }

    ++(*step);

    return DS18B20_BUSY;
}
