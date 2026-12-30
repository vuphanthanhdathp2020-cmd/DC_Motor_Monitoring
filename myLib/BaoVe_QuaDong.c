/* CM7 - 2.2A tu kiem tra, 2.2B giam sat va 2.2C thu E13.
 * Dung chung thuat toan nhung KHONG dung chung trang thai hay mau.
 * Khong ghi PWM, pi_fault, bao_ve, LED, coi, I2C hoac trang thai PI.
 * Khong dung cac nguong thu trong file nay de bao ve phan cung.
 */
#include "BaoVe_QuaDong.h"
#include "BaoVe.h"

typedef struct {
    int32_t clear_mA;
    int32_t warn_mA;
    int32_t trip_mA;
    uint32_t gap_ms;
} BVQD_Config;

typedef struct {
    uint32_t last_ms;
    uint32_t last_count;
    uint8_t seen;
    uint8_t running;
    uint8_t n_warn;
    uint8_t n_trip;
    uint8_t n_low;
    uint8_t warning;
    uint8_t trip;
} BVQD_State;

volatile BVQD_TestResult bvqd_test = {0};
volatile BVQD_Live bvqd_live = {0};
volatile BVQD_Thu bvqd_thu = {0};
volatile uint8_t bvqd_lenh = 0U;

static BVQD_State obs;  /* Mau thuc tu SEN0291 */
static BVQD_State demo; /* Mau gia lap. Khong ghi vao kenh do that. */
static uint32_t trip_tick;

/* Moc thu |I| de doi chieu: ha canh bao, bao, ngat, khoang cach mau.
 * Day khong phai cac gioi han da xac dinh cho GA25-370. */
static const BVQD_Config thu = {80, 100, 200, 150U};

static void XoaChuoi(BVQD_State *s)
{
    s->n_warn = 0U;
    s->n_trip = 0U;
    s->n_low = 0U;
}

/* Dem lien tiep, bao hoa de khong tran khi chay lau. */
static uint8_t Dem(uint8_t n, int dung, uint8_t gioi_han)
{
    if (!dung) return 0U;
    if (n < gioi_han) ++n;
    return n;
}

/* Trong bai thu nay danh gia do lon dong dien, giu nguyen dau mau goc.
 * Chi xet mau moi, khong dem lai theo chu ky PI, khong dung i_max_mA.
 * Cac kenh nhiet do va dien ap khong chan viec phat hien qua dong. */
/* Tra ve 1 neu vua nhan dung mot mau moi hop le. */
static uint8_t CapNhat(BVQD_State *s, const BVQD_Config *c,
                       const volatile BaoVe_State *m, uint32_t now)
{
    int32_t i;
    if (s->running != m->in.running) {
        XoaChuoi(s);
        s->running = m->in.running;
        if (!s->running) s->warning = 0U;
        /* STOP khong xoa s->trip. */
    }
    if (!m->i_ok || (s->seen && (uint32_t)(now - s->last_ms) > c->gap_ms)) {
        XoaChuoi(s);
    }
    if (!m->i_ok || !m->i_new) return 0U;
    if (s->seen && m->i_count == s->last_count) return 0U;
    if (s->seen && ((uint32_t)(m->i_count - s->last_count) != 1U ||
                    m->i_dt_ms > c->gap_ms)) {
        XoaChuoi(s);
    }
    s->seen = 1U;
    s->last_count = m->i_count;
    s->last_ms = now;
    i = m->i_mA;

    /* So sanh hai dau de khong can lay abs cua so am cuc tieu. */
    s->n_low = Dem(s->n_low, i >= -c->clear_mA && i <= c->clear_mA, 3U);
    if (!s->running || s->trip) return 1U;

    s->n_warn = Dem(s->n_warn, i >= c->warn_mA || i <= -c->warn_mA, 3U);
    s->n_trip = Dem(s->n_trip, i >= c->trip_mA || i <= -c->trip_mA, 2U);
    if (s->n_trip >= 2U) {
        s->trip = 1U;
        s->warning = 0U;
    } else if (s->n_warn >= 3U) {
        s->warning = 1U;
    } else if (s->n_low >= 3U) {
        s->warning = 0U;
    }
    return 1U;
}

/* Du lieu bao_ve chi duoc cap nhat tu main, ngay truoc ham nay.
 * Rieng viec theo doi dong khong phu thuoc nhiet do va dien ap. */
void BVQD_GiamSat(uint32_t now)
{
    const volatile BaoVe_State *m = &bao_ve;
    uint32_t magnitude;
    int32_t i;

    if (m->in.running && !obs.running) {
        /* Chi bat dau thong ke cua luot moi. Khong xoa loi cua he thong. */
        obs.trip = 0U;
        obs.warning = 0U;
        bvqd_live.run_samples = 0U;
        bvqd_live.peak_abs_mA = 0U;
        bvqd_live.warn_seen = 0U;
    }

    if (CapNhat(&obs, &thu, m, now)) {
        i = m->i_mA;
        bvqd_live.i_mA = i;
        bvqd_live.dt_ms = m->i_dt_ms;
        bvqd_live.last_count = obs.last_count;
        if (obs.running) {
            ++bvqd_live.run_samples;
            /* Phep tru khong dau dung duoc ca voi INT32_MIN. */
            magnitude = i < 0 ? 0U - (uint32_t)i : (uint32_t)i;
            if (magnitude > bvqd_live.peak_abs_mA)
                bvqd_live.peak_abs_mA = magnitude;
        }
    }
    bvqd_live.running = obs.running;
    bvqd_live.sample_ok = (uint8_t)(m->i_ok && obs.seen &&
        obs.last_count == m->i_count && (uint32_t)(now - obs.last_ms) <= thu.gap_ms &&
        (!obs.running || bvqd_live.run_samples != 0U));
    bvqd_live.warning = obs.warning;
    if (obs.warning) bvqd_live.warn_seen = 1U;
    bvqd_live.trip_seen = obs.trip;
    /* Ca hai bo dem da xong trong CUNG mot lan cap nhat. */
    if (bvqd_live.run_samples != m->i_run_count &&
        bvqd_live.count_errors != UINT32_MAX) ++bvqd_live.count_errors;

    /* Loai giao dich bat dau truoc lenh coast. Khong tinh mau dang cho
     * cua lan chay truoc vao ba mau dong thap can cho RESET. */
    if (demo.trip && !obs.running) {
        if ((uint32_t)(now - trip_tick) < 100U) obs.n_low = 0U;
        bvqd_thu.low_count = bvqd_live.sample_ok ? obs.n_low : 0U;
    } else {
        bvqd_thu.low_count = 0U;
    }
}

/* reset_edge la su kien nhan moi. stopped la xac nhan truc da dung.
 * Ham nay chi xoa chot gia lap. Khong bao gio phat lenh START. */
static uint8_t ThuReset(BVQD_State *s, const BVQD_Config *c,
                        const BaoVe_State *m, uint32_t now,
                        uint8_t reset_edge, uint8_t stopped)
{
    if (!s->trip || !reset_edge || !stopped || s->running ||
        m->in.running || !m->data_ok || !m->i_ok || s->n_low < 3U ||
        (uint32_t)(now - s->last_ms) > c->gap_ms) return 0U;
    s->trip = 0U;
    XoaChuoi(s);
    return 1U;
}

/* Tu kiem tra 2.2A, khong tac dong den phan cung. */
typedef struct {
    BVQD_State s;
    BaoVe_State m;
    uint32_t ms;
} BVQD_Sim;

static void Mau(BVQD_Sim *b, int32_t i)
{
    b->ms += 100U;
    ++b->m.i_count;
    b->m.i_mA = i;
    b->m.i_new = 1U;
    CapNhat(&b->s, &thu, &b->m, b->ms);
    b->m.i_new = 0U;
}

void BVQD_TuKiemTra(void)
{
    BVQD_Sim b = {0};
    BVQD_TestResult r = {0};
    uint32_t k;
    b.m.in.running = 1U;
    b.m.i_ok = 1U;
    b.m.data_ok = 1U;

    Mau(&b, 15);
    Mau(&b, -3);
    r.normal_ok = (uint8_t)(!b.s.warning && !b.s.trip && b.s.n_low == 2U);

    Mau(&b, 220);
    /* Chen 9 ky PI 10 ms khong co mau dong moi. */
    for (k = 1U; k < 10U; ++k) {
        CapNhat(&b.s, &thu, &b.m, b.ms + 10U * k);
    }
    r.repeat_ok = (uint8_t)(b.s.n_trip == 1U && !b.s.trip && !b.s.warning);
    Mau(&b, 15);
    r.pulse_ok = (uint8_t)(!b.s.trip && !b.s.warning && b.s.n_trip == 0U);

    Mau(&b, 100);
    Mau(&b, 120);
    r.warn_ok = (uint8_t)(!b.s.warning && !b.s.trip);
    Mau(&b, 100);
    r.warn_ok = (uint8_t)(r.warn_ok && b.s.warning && !b.s.trip);
    Mau(&b, 90);
    Mau(&b, 80);
    Mau(&b, 75);
    r.clear_ok = b.s.warning;
    Mau(&b, 80);
    r.clear_ok = (uint8_t)(r.clear_ok && !b.s.warning && !b.s.trip);

    Mau(&b, 210);
    b.ms += 100U;   /* Cach nhau 200 ms: bo qua mot mau. */
    Mau(&b, 210);
    r.gap_ok = (uint8_t)(!b.s.trip && b.s.n_trip == 1U);
    b.m.i_ok = 0U;
    CapNhat(&b.s, &thu, &b.m, b.ms + 10U);
    b.m.i_ok = 1U;
    Mau(&b, 200);
    r.gap_ok = (uint8_t)(r.gap_ok && !b.s.trip && b.s.n_trip == 1U);

    Mau(&b, 220);
    r.trip_ok = (uint8_t)(b.s.trip && !b.s.warning);
    b.m.in.running = 0U;   /* Chi dung dong co gia lap. */
    Mau(&b, 0);
    Mau(&b, -1);
    r.reset_ok = (uint8_t)(!ThuReset(&b.s, &thu, &b.m, b.ms, 1U, 1U));
    Mau(&b, 0);
    r.trip_ok = (uint8_t)(r.trip_ok && b.s.trip);
    r.reset_ok = (uint8_t)(r.reset_ok &&
        !ThuReset(&b.s, &thu, &b.m, b.ms, 0U, 1U) &&
        !ThuReset(&b.s, &thu, &b.m, b.ms, 1U, 0U) &&
        ThuReset(&b.s, &thu, &b.m, b.ms, 1U, 1U) &&
        !b.s.trip && !b.m.in.running);

    r.all_ok = (uint8_t)(r.normal_ok && r.pulse_ok && r.repeat_ok &&
        r.warn_ok && r.clear_ok && r.gap_ok && r.trip_ok && r.reset_ok);
    bvqd_test = r;
}

/* 2.2C: 1 lan duy nhat moi lenh. Trang thai mac dinh la tat.
 * Hen gio bang moc ms, khong cho, khong doc I2C.
 * 2 s dau khong phat mau, sau do 120 mA, tu 5 s la 220 mA.
 * Dua qua cung CapNhat nhu 2.2A va 2.2B, dung bo nho rieng. */
uint8_t BVQD_ThuTruocPI(uint32_t now, uint8_t running, uint8_t fault)
{
#if BVQD_CHO_THU
    static uint8_t was_running;
    static uint32_t start_ms;
    uint32_t elapsed;
    uint8_t rising = (uint8_t)(running && !was_running);
    was_running = running;

    if (fault || demo.trip || !running) {
        bvqd_thu.active = 0U;
        bvqd_thu.warning = 0U;
        if (fault || demo.trip) bvqd_lenh = 0U;
        /* Khong ghi de loi khac. Neu loi khac duoc xoa ma chua
         * RESET E13, tiep tuc giu khoa truoc khi PI co the ghi PWM. */
        return (uint8_t)(demo.trip && !fault);
    }
    if (rising) {
        BVQD_State empty = {0};
        BVQD_Thu init = {0};
        demo = empty;
        init.active = (uint8_t)(bvqd_lenh == 1U && bvqd_test.all_ok);
        bvqd_thu = init;
        start_ms = now;
    }
    /* Khong nhan lenh giua luc motor dang chay. */
    bvqd_lenh = 0U;
    if (!bvqd_thu.active) return 0U;
    elapsed = (uint32_t)(now - start_ms);
    if (elapsed < 2000U) return 0U;
    if (demo.seen && (uint32_t)(now - demo.last_ms) < 100U) return 0U;
    {
        BaoVe_State fake = {0};
        fake.in.running = 1U;
        fake.i_ok = 1U;
        fake.i_new = 1U;
        fake.i_count = demo.last_count + 1U;
        fake.i_dt_ms = demo.seen ? (uint32_t)(now - demo.last_ms) : 0U;
        fake.i_mA = (elapsed < 5000U) ? 120 : 220;
        bvqd_thu.sim_mA = fake.i_mA;
        (void)CapNhat(&demo, &thu, &fake, now);
    }
    bvqd_thu.warning = demo.warning;
    if (demo.warning && !bvqd_thu.warn_seen) {
        bvqd_thu.warn_seen = 1U;
        bvqd_thu.warn_ms = elapsed;
    }
    if (!demo.trip) return 0U;
    trip_tick = now;
    bvqd_thu.trip_ms = elapsed;
    bvqd_thu.trip_seen = 1U;
    bvqd_thu.locked = 1U;
    bvqd_thu.active = 0U;
    return 1U;
#else
    (void)now;
    (void)running;
    (void)fault;
    bvqd_lenh = 0U;
    return 0U;
#endif
}

/* Man_Reset chay truoc BaoVe_Update. Can 3 mau thap da xac nhan.
 * Neu Man_Current vua nhan them mot mau, mau nay cung phai thap va
 * dung han. Khong dung mau dang cho de bu cho chuoi chua du. */
uint8_t BVQD_ResetThu(uint32_t now)
{
    if (!demo.trip || obs.running || bao_ve.in.running ||
        !bao_ve.data_ok || !bao_ve.i_ok || !obs.seen ||
        obs.n_low < 3U || (uint32_t)(now - obs.last_ms) > thu.gap_ms ||
        bao_ve.i_mA < -thu.clear_mA || bao_ve.i_mA > thu.clear_mA ||
        (uint32_t)(bao_ve.i_count - obs.last_count) > 1U ||
        bao_ve.i_dt_ms > thu.gap_ms) return 0U;
    demo.trip = 0U;
    bvqd_thu.locked = 0U;
    bvqd_lenh = 0U;
    return 1U;
}
