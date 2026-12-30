/* Buoc 2.1 - Nhan du lieu va kiem tra do moi. Chua dat nguong bao ve. */
#include "BaoVe.h"

/* Cung moc 200 ms voi Man_Current. Tinh tu khi phat yeu cau doc. */
#define BV_CURRENT_MAX_AGE_MS  200U

/* Khoi tao bang 0 khi reset board. STOP khong xoa so lieu lan vua chay. */
volatile BaoVe_State bao_ve = {0};

static uint32_t last_tx_ms;
static uint32_t start_ms;
static uint8_t have_sample;
static uint8_t pending;

void BaoVe_NhanDong(uint32_t tx_ms, int32_t current_mA)
{
    /* Phan biet hai lan doc cung tri so voi viec doc lai mot mau cu. */
    if (have_sample != 0U) {
        bao_ve.i_dt_ms = (uint32_t)(tx_ms - last_tx_ms);
    }
    last_tx_ms = tx_ms;
    have_sample = 1U;
    pending = 1U;
    bao_ve.i_mA = current_mA;
    ++bao_ve.i_count;
}

void BaoVe_Update(uint32_t now, const BaoVe_Input *in)
{
    uint32_t age;
    uint8_t valid;

    /* Phat hien canh START. Chi xoa thong ke rieng cua luot chay. */
    if (in->running && !bao_ve.in.running) {
        start_ms = now;
        bao_ve.i_run_count = 0U;
        bao_ve.i_max_mA = 0;
    }

    /* Tru so khong dau de xu ly tran HAL tick. Neu mau cu, loi hoac
     * thuoc luc truoc START thi phai doi mot lan nhan moi. */
    age = (uint32_t)(now - last_tx_ms);
    valid = (uint8_t)(in->current_ok && (pending || bao_ve.i_ok) &&
                      age <= BV_CURRENT_MAX_AGE_MS);
    /* Man_Current chay truoc khi Man_Tick xu ly START. Yeu cau ngay
     * tai tick START van thuoc trang thai cho, cung can loai bo. */
    if (in->running && bao_ve.i_run_count == 0U &&
        age >= (uint32_t)(now - start_ms)) {
        valid = 0U;
    }

    bao_ve.in = *in;
    bao_ve.i_ok = valid;
    bao_ve.i_new = (uint8_t)(pending && valid);
    pending = 0U;

    /* Chi dem mot lan cho moi giao dich moi, khong dem lap theo PI. */
    if (in->running && bao_ve.i_new) {
        if (bao_ve.i_run_count == 0U || bao_ve.i_mA > bao_ve.i_max_mA) {
            bao_ve.i_max_mA = bao_ve.i_mA;
        }
        ++bao_ve.i_run_count;
    }

    /* Moi kenh van co co rieng. Mat dien ap khong bo qua mau dong. */
    bao_ve.data_ok = (uint8_t)(valid && in->encoder_ok &&
                               in->temp_ok && in->voltage_ok);
    ++bao_ve.ticks;
}
