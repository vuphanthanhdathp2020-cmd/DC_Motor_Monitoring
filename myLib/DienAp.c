/* NUCLEO-H755ZI-Q / CM7 / ARMCC5. Khong tu thay doi cau hinh INA219.
 * Nguon quy doi: TI INA219 (SBOS448G), 8.6.3.1 va 8.6.3.2.
 * Moi lan goi chi khoi dong toi da mot giao dich I2C IT, khong cho doi.
 * Mot chuong trinh chinh so huu I2C1, dung cung co che voi vib_manual.h.
 */
#include "DienAp.h"
#include <stddef.h>

#define DA_BUS_REG       0x02U
#define DA_SHUNT_REG     0x01U
#define DA_PERIOD_MS     500U
#define DA_TIMEOUT_MS     50U
#define DA_STALE_MS     1000U
#define DA_PAIR_MAX_MS    30U

#define DA_IDLE           0U
#define DA_WAIT           1U
#define DA_DONE           2U
#define DA_ERROR          3U

volatile DienAp_Data dien_ap = {0};

static I2C_HandleTypeDef * volatile owner;
static volatile uint8_t state = DA_IDLE;
static uint8_t rx[2];
static uint8_t reg_active;
static uint8_t started;
static uint8_t need_shunt;
static uint16_t bus_code;
static uint32_t pair_ms;
static uint32_t tx_ms;

uint8_t DienAp_Busy(void)
{
    /* Neu het han ma chua co callback, tiep tuc giu quyen so huu.
     * man_sensor_error trong main cung khoa cac lenh doc I2C1 moi. */
    return (uint8_t)(state == DA_WAIT || state == DA_ERROR);
}

uint8_t DienAp_RxCplt(I2C_HandleTypeDef *hi2c)
{
    if (state != DA_WAIT || hi2c != owner) return 0U;
    state = DA_DONE;
    return 1U;
}

uint8_t DienAp_Error(I2C_HandleTypeDef *hi2c)
{
    if (state != DA_WAIT || hi2c != owner) return 0U;
    state = DA_ERROR;
    return 1U;
}

static uint8_t Fail(uint8_t code)
{
    /* Khong tu mo khoa, khong doi state thanh IDLE khi timeout.
     * Callback ve muon van thuoc bo do nay va khong duoc cong bo. */
    dien_ap.valid = 0U;
    dien_ap.fault = code;
    return code;
}

static void RejectPair(void)
{
    need_shunt = 0U;
    dien_ap.valid = 0U;
    ++dien_ap.rejected;
}

static void FinishRead(uint32_t now)
{
    uint16_t word;
    int32_t shunt;
    float vm, mv;

    word = (uint16_t)(((uint16_t)rx[0] << 8) | (uint16_t)rx[1]);
    state = DA_IDLE;

    if (reg_active == DA_BUS_REG) {
        /* BUS: bit 15..3 du lieu, bit 1 CNVR, bit 0 OVF.
         * DFRobot SEN0291: 0..26 V. So 0 V van la gia tri hop le. */
        dien_ap.ovf = (uint8_t)(word & 1U);
        bus_code = (uint16_t)(word >> 3);
        if ((word & 2U) == 0U || bus_code > 6500U) {
            RejectPair();
            return;
        }
        need_shunt = 1U;
        return;
    }

    /* So bu hai 16 bit, 10 uV/LSB. Hai thanh ghi duoc doc o
     * hai chu ky gan nhau, khong coi la hai phep do dong thoi. */
    if ((uint32_t)(now - pair_ms) > DA_PAIR_MAX_MS) {
        RejectPair();
        return;
    }
    shunt = (word & 0x8000U) ? ((int32_t)word - 65536L) : (int32_t)word;
    vm = (float)bus_code * 0.004f;
    mv = (float)shunt * 0.01f;

    dien_ap.vm_V = vm;
    dien_ap.shunt_mV = mv;
    dien_ap.nguon_V = vm + mv * 0.001f;
    if (dien_ap.count != 0U) dien_ap.dt_ms = now - dien_ap.last_ms;
    dien_ap.last_ms = now;
    ++dien_ap.count;
    dien_ap.valid = 1U;
    need_shunt = 0U;
}

uint8_t DienAp_Task(const SEN0291_Handle *sen, uint32_t now,
                    uint32_t current_tx_ms, uint8_t allow_start)
{
    uint8_t phase, reg;
    uint32_t offset;
    HAL_StatusTypeDef rc;
    I2C_HandleTypeDef *bus;

    if (dien_ap.fault != 0U) return dien_ap.fault;
    if (dien_ap.valid && (uint32_t)(now - dien_ap.last_ms) >= DA_STALE_MS)
        dien_ap.valid = 0U;

    phase = state;
    if (phase == DA_ERROR) return Fail(2U);
    if (phase == DA_WAIT || phase == DA_DONE) {
        if ((uint32_t)(now - tx_ms) >= DA_TIMEOUT_MS) return Fail(3U);
        if (phase == DA_WAIT) return 0U;
        FinishRead(now);
    }

    if (need_shunt && (uint32_t)(now - pair_ms) > DA_PAIR_MAX_MS - 10U)
        RejectPair();

    /* Chi chen sau giao dich dong, de trong nua sau cua moi chu ky
     * 100 ms. Neu tre, doi khe sau. Khong ghi vao man_tx_ms. */
    if (!allow_start || sen == NULL || !sen->Initialized) return 0U;
    offset = now - current_tx_ms;
    if (offset < 20U || offset >= 50U) return 0U;
    if (!need_shunt) {
        if (offset >= 40U) return 0U;
        if (started && (uint32_t)(now - pair_ms) < DA_PERIOD_MS) return 0U;
    }

    bus = sen->SEN0291_Signal.hi2c;
    if (bus == NULL) return Fail(1U);
    if (HAL_I2C_GetState(bus) != HAL_I2C_STATE_READY) {
        ++dien_ap.deferred;
        return 0U;
    }

    reg = need_shunt ? DA_SHUNT_REG : DA_BUS_REG;
    owner = bus;
    reg_active = reg;
    tx_ms = now;
    state = DA_WAIT;  /* Dat chu so huu truoc khi bat ngat. */
    rc = HAL_I2C_Mem_Read_IT(bus,
        (uint16_t)(sen->SEN0291_Signal.Address << 1), reg,
        I2C_MEMADD_SIZE_8BIT, rx, 2U);

    if (rc != HAL_OK) {
        if (rc != HAL_BUSY) return Fail(1U);
        state = DA_IDLE; /* HAL_BUSY: chua nhan lenh truyen */
        ++dien_ap.deferred;
        return 0U;
    }
    if (reg == DA_BUS_REG) {
        pair_ms = now;
        started = 1U;
    }
    return 0U;
}
