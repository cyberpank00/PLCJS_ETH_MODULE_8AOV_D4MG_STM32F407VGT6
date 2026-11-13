/* Host tests for the 8AOV maths/diagnostics (aov_math.c) and the A/B record
 * journal (nvstore.c) on simulated Flash. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "aov_math.h"
#include "board_pins.h"
#include "nvstore.h"

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, t) do { g_checks++; const double _a = (a), _b = (b); if (!(fabs(_a - _b) <= (t))) { g_fail++; \
    printf("FAIL %s:%d: %s = %.7g, expected %.7g\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

/* ---- conversions ------------------------------------------------------------ */
static void test_formats(void)
{
    bool cl;
    CHECK(aom_s7_clamp(27648, &cl) == 27648 && !cl);
    CHECK(aom_s7_clamp(-5, &cl) == 0 && cl);
    CHECK(aom_s7_clamp(32512, &cl) == AOM_S7_MAX && cl);
    CHECK(aom_s7_clamp(32511, &cl) == 32511 && !cl);
    NEAR(aom_s7_to_v(27648), 10.0, 1e-5);
    NEAR(aom_s7_to_v(32511), 11.7589, 1e-3);
    CHECK(aom_mv_to_s7(10000, &cl) == 27648 && !cl);
    CHECK(aom_mv_to_s7(5000, &cl) == 13824 && !cl);
    CHECK(aom_mv_to_s7(12000, &cl) <= AOM_S7_MAX && cl);
    CHECK(aom_mv_to_s7(-1, &cl) == 0 && cl);
    CHECK(aom_s7_to_mv(27648) == 10000 && aom_s7_to_mv(0) == 0);
    CHECK(aom_s7_to_mv(aom_mv_to_s7(1234, &cl)) == 1234);
}

static void test_codes(void)
{
    const float k = aom_k_dac_nominal();
    NEAR(k * 1e6, 180.8, 0.1);
    NEAR(aom_k_adc_nominal() * 1e3, 19.92, 0.01);
    bool cl;
    const uint16_t c10 = aom_code(10.0f, k, 0.0f, &cl);
    CHECK(!cl);
    NEAR(c10 * k, 10.0, k);                       /* within 1 LSB */
    CHECK(aom_code(0.0f, k, 0.003f, &cl) == 0u && !cl);   /* zero offset: expected, no flag */
    CHECK(aom_code(0.001f, k, 0.003f, &cl) == 0u && cl);  /* below the channel's floor      */
    CHECK(aom_code(12.5f, k, 0.0f, &cl) == 65535u && cl);
    CHECK(aom_code(1.0f, 0.0f, 0.0f, &cl) == 0u);          /* k = 0 guarded                  */
    /* Full over-range setpoint stays inside the code range with nominal k. */
    CHECK(aom_code(aom_s7_to_v(AOM_S7_MAX), k, 0.0f, &cl) < 65535u && !cl);
    NEAR(aom_rb_volts(508.0f, aom_k_adc_nominal(), 0.0f), 508 * 0.019913, 0.01);
}

static void test_cal(void)
{
    const float kd = aom_k_dac_nominal() * 1.01f, bd = 0.004f;
    const float ka = aom_k_adc_nominal() * 0.97f, ba = -0.02f;
    aom_point_t p1 = { true, 2765, 2765 * kd + bd, 0 }, p2 = { true, 57000, 57000 * kd + bd, 0 };
    p1.adc = (p1.u - ba) / ka;
    p2.adc = (p2.u - ba) / ka;
    float k1, b1, k2, b2;
    CHECK(aom_cal_compute(&p1, &p2, &k1, &b1, &k2, &b2) == AOM_CAL_OK);
    NEAR(k1, kd, kd * 1e-4); NEAR(b1, bd, 1e-4); NEAR(k2, ka, ka * 1e-3); NEAR(b2, ba, 1e-3);

    aom_point_t q2 = p2; q2.u = 57000 * aom_k_dac_nominal() * 1.03f;   /* k_dac +3 % */
    CHECK(aom_cal_compute(&p1, &q2, &k1, &b1, &k2, &b2) == AOM_CAL_ERR_K_DAC);
    aom_point_t q1 = p1; q1.u += 0.06f; q2 = p2; q2.u += 0.06f;       /* b_dac 64 mV */
    q1.adc = p1.adc; q2.adc = p2.adc;
    CHECK(aom_cal_compute(&q1, &q2, &k1, &b1, &k2, &b2) == AOM_CAL_ERR_B_DAC);
    q1 = p1; q2 = p2; q1.adc = p1.adc * 0.9f; q2.adc = p2.adc * 0.9f;  /* k_adc +11 % */
    CHECK(aom_cal_compute(&q1, &q2, &k1, &b1, &k2, &b2) == AOM_CAL_ERR_K_ADC);
    q1 = p1; q1.set = false;
    CHECK(aom_cal_compute(&q1, &p2, &k1, &b1, &k2, &b2) == AOM_CAL_ERR_POINTS);
    q1 = p1; q1.code = p2.code;
    CHECK(aom_cal_compute(&q1, &p2, &k1, &b1, &k2, &b2) == AOM_CAL_ERR_POINTS);
}

/* ---- diagnostics -------------------------------------------------------------- */
static const aom_diag_cfg_t CFG = { 300u, 50u, 20u, 5u, 1u };

/* Run the step every 5 ms from t0 for ms milliseconds with a fixed readback.
 * Returns the last "apply" result. */
static bool run(aom_diag_t* d, const aom_diag_cfg_t* c, uint32_t* t, uint32_t ms, float u_set, float u_rb)
{
    bool apply = true;
    const uint32_t end = *t + ms;
    for (; (int32_t)(end - *t) > 0; *t += 5u) {
        const bool was = apply;
        apply = aom_diag_step(d, c, true, *t, u_set, u_rb, 0.3f, true);
        if (apply != was) { aom_diag_blank(d, *t, c->blank_ms); }
    }
    return apply;
}

static void test_diag(void)
{
    aom_diag_t d;
    uint32_t t = 0xFFFFF000u;                      /* also crosses the 32-bit wrap */
    aom_diag_reset(&d, t);
    aom_diag_blank(&d, t, CFG.blank_ms);

    /* Normal operation, then a short: flag after debounce, 0 V within 100 ms. */
    CHECK(run(&d, &CFG, &t, 200, 5.0f, 5.0f) && !d.ovl && !d.ext);
    bool apply = run(&d, &CFG, &t, 40, 5.0f, 0.1f);
    CHECK(apply && !d.ovl);                        /* 40 ms < 50 ms debounce */
    apply = run(&d, &CFG, &t, 60, 5.0f, 0.1f);
    CHECK(!apply && d.ovl && d.state == AOM_ST_TRIPPED);

    /* Held at 0 V until the retry period (5 s). */
    CHECK(!run(&d, &CFG, &t, 4800, 5.0f, 0.0f) && d.ovl);
    /* Probe with the short still there: back to 0 V after blank + debounce. */
    apply = run(&d, &CFG, &t, 300, 5.0f, 0.1f);
    CHECK(!apply && d.ovl && d.state == AOM_ST_TRIPPED);
    /* Short removed: next probe recovers, flag clears. */
    run(&d, &CFG, &t, 4800, 5.0f, 0.0f);
    apply = run(&d, &CFG, &t, 300, 5.0f, 5.0f);
    CHECK(apply && !d.ovl && d.state == AOM_ST_NORMAL);

    /* External voltage: flag only, output kept. */
    apply = run(&d, &CFG, &t, 100, 2.0f, 6.0f);
    CHECK(apply && d.ext && !d.ovl);
    apply = run(&d, &CFG, &t, 100, 2.0f, 2.0f);
    CHECK(apply && !d.ext);

    /* Setpoint below the threshold: a short to ground is not detectable. */
    CHECK(run(&d, &CFG, &t, 200, 0.2f, 0.0f) && !d.ovl);
    CHECK(run(&d, &CFG, &t, 200, 0.0f, 0.0f) && !d.ovl);

    /* Blanking suppresses evaluation after a setpoint step. */
    aom_diag_blank(&d, t, 20u);
    CHECK(aom_diag_blanked(&d, t) && !aom_diag_blanked(&d, t + 20u));
    CHECK(run(&d, &CFG, &t, 15, 10.0f, 0.0f) && !d.ovl);   /* slewing, blanked */
    CHECK(run(&d, &CFG, &t, 30, 10.0f, 10.0f) && !d.ovl);

    /* Action 0: flag only, setpoint kept. */
    aom_diag_cfg_t hold = CFG; hold.action = 0u;
    CHECK(run(&d, &hold, &t, 200, 5.0f, 0.1f) && d.ovl && d.state == AOM_ST_NORMAL);
    CHECK(run(&d, &hold, &t, 100, 5.0f, 5.0f) && !d.ovl);

    /* Inactive resets everything. */
    run(&d, &CFG, &t, 200, 5.0f, 0.1f);
    CHECK(aom_diag_step(&d, &CFG, false, t, 5.0f, 0.1f, 0.3f, true) && !d.ovl && d.state == AOM_ST_NORMAL);

    /* A due probe waits while another channel is probing (TZ 6.3). */
    aom_diag_reset(&d, t);
    run(&d, &CFG, &t, 200, 5.0f, 0.1f);                     /* tripped */
    CHECK(d.state == AOM_ST_TRIPPED);
    t += 6000u;                                             /* probe overdue */
    CHECK(!aom_diag_step(&d, &CFG, true, t, 5.0f, 0.0f, 0.3f, false) && d.state == AOM_ST_TRIPPED);
    CHECK(aom_diag_step(&d, &CFG, true, t, 5.0f, 0.0f, 0.3f, true) && d.state == AOM_ST_PROBE);

    /* No flicker on noise around the threshold shorter than the debounce. */
    aom_diag_reset(&d, t);
    for (int i = 0; i < 40; i++) {
        run(&d, &hold, &t, 20, 5.0f, (i & 1) ? 4.6f : 4.8f);   /* 4.6 V is 400 mV low */
        CHECK(!d.ovl);
    }

    CHECK(fabsf(aom_diag_threshold_v(300u, false) - 0.5f) < 1e-6f);
    CHECK(fabsf(aom_diag_threshold_v(300u, true) - 0.3f) < 1e-6f);
    CHECK(fabsf(aom_diag_threshold_v(800u, false) - 0.8f) < 1e-6f);
}

static void test_adc_rules(void)
{
    uint16_t raw[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    float exp0[8] = { 0 }, exp5[8] = { 0, 0, 254, 0, 0, 0, 0, 0 };
    CHECK(aom_adc_all_rail(raw));
    CHECK(!aom_adc_suspect(raw, exp0));            /* all outputs at 0 V: plausible */
    CHECK(aom_adc_suspect(raw, exp5));             /* 5 V expected on ch2 but 0 read */
    raw[2] = 254;
    CHECK(!aom_adc_all_rail(raw) && !aom_adc_suspect(raw, exp5));
    for (int i = 0; i < 8; i++) { raw[i] = 1023; }
    CHECK(aom_adc_all_rail(raw));
    CHECK(aom_sat_inc(0xFFFFu) == 0xFFFFu && aom_sat_inc(1u) == 2u);
}

/* ---- nvstore on simulated Flash ------------------------------------------------- */
#define SEC_SIZE 2048u
typedef struct {
    uint8_t mem[SEC_SIZE];
    int     budget;        /* programs left before a simulated power loss, -1 = no limit */
} fake_t;

static fake_t A, B;

static bool f_erase(void* ctx) { fake_t* f = ctx; if (f->budget == 0) { return false; } memset(f->mem, 0xFF, SEC_SIZE); return true; }
static bool f_prog(void* ctx, uint32_t off, uint32_t w)
{
    fake_t* f = ctx;
    if (f->budget == 0) { return false; }
    if (f->budget > 0) { f->budget--; }
    uint32_t cur; memcpy(&cur, &f->mem[off], 4);
    cur &= w;                                       /* Flash can only clear bits */
    memcpy(&f->mem[off], &cur, 4);
    return true;
}

static nvs_t make(void)
{
    nvs_t n = { { { A.mem, SEC_SIZE, f_erase, f_prog, &A }, { B.mem, SEC_SIZE, f_erase, f_prog, &B } } };
    return n;
}

typedef struct { uint32_t v[16]; } rec_t;   /* 64-byte payload */

static void test_nvstore(void)
{
    memset(A.mem, 0xFF, SEC_SIZE); memset(B.mem, 0xFF, SEC_SIZE);
    A.budget = B.budget = -1;
    nvs_t n = make();
    rec_t r = { { 0 } }, o;
    uint8_t copies;

    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_EMPTY);
    r.v[0] = 1;
    CHECK(nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 2);
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 1);
    CHECK(nvs_read(&n, 0x4301, &o, sizeof o) == NVS_EMPTY);
    r.v[0] = 77;
    CHECK(nvs_write(&n, 0x4301, &r, sizeof r, &copies) && copies == 2);

    /* Many writes: sectors fill and get compacted; both types survive. */
    for (uint32_t i = 2; i < 200; i++) {
        r.v[0] = i;
        CHECK(nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 2);
    }
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 199);
    CHECK(nvs_read(&n, 0x4301, &o, sizeof o) == NVS_FOUND && o.v[0] == 77);

    /* Power loss in the middle of a write (A torn, B not reached): old value. */
    r.v[0] = 500;
    A.budget = 5;
    B.budget = 0;
    CHECK(!nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 0);
    A.budget = B.budget = -1;
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 199);
    /* The torn record is skipped and the next write succeeds. */
    r.v[0] = 501;
    CHECK(nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 2);
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 501);

    /* Power loss after A committed, before B: the new value already reads. */
    r.v[0] = 502;
    B.budget = 0;
    CHECK(nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 1);
    B.budget = -1;
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 502);

    /* Corrupt sector A completely: B still serves both types. */
    memset(A.mem, 0x00, SEC_SIZE);
    CHECK(nvs_read(&n, 0x4301, &o, sizeof o) == NVS_FOUND && o.v[0] == 77);
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] >= 501);
    /* Writing repairs A (compaction of the garbage sector). */
    r.v[0] = 600;
    CHECK(nvs_write(&n, 0x5301, &r, sizeof r, &copies) && copies == 2);
    memset(B.mem, 0xFF, SEC_SIZE);
    CHECK(nvs_read(&n, 0x4301, &o, sizeof o) == NVS_FOUND && o.v[0] == 77);
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_FOUND && o.v[0] == 600);

    /* Both copies damaged: CORRUPT, not EMPTY. */
    memset(A.mem, 0x00, SEC_SIZE); memset(B.mem, 0x00, SEC_SIZE);
    CHECK(nvs_read(&n, 0x5301, &o, sizeof o) == NVS_CORRUPT);
    /* A flipped payload bit in the only copy: CORRUPT. */
    memset(A.mem, 0xFF, SEC_SIZE); memset(B.mem, 0xFF, SEC_SIZE);
    r.v[0] = 9;
    CHECK(nvs_write(&n, 0x4301, &r, sizeof r, &copies) && copies == 2);
    A.mem[20] ^= 0x01; B.mem[20] ^= 0x01;
    CHECK(nvs_read(&n, 0x4301, &o, sizeof o) == NVS_CORRUPT);
    /* Wrong length requested: treated as damage. */
    memset(A.mem, 0xFF, SEC_SIZE); memset(B.mem, 0xFF, SEC_SIZE);
    CHECK(nvs_write(&n, 0x4301, &r, sizeof r, &copies));
    uint32_t small[4];
    CHECK(nvs_read(&n, 0x4301, small, sizeof small) == NVS_CORRUPT);
    CHECK(!nvs_write(&n, 0x4301, &r, 6, NULL));            /* not a word multiple */
}

int main(void)
{
    test_formats();
    test_codes();
    test_cal();
    test_diag();
    test_adc_rules();
    test_nvstore();
    printf("%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
