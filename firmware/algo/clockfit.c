#include "clockfit.h"

#include "algo_ram.h"
#include "mathx.h"

#define I32_SPAN 2147483647u   /* int32 최댓값: 원점 차 한계 */
#define US_PER_S 1000000.0f    /* 단위 정의 */

static int ALGO_RAM(diff_i32)(uint64_t a, uint64_t b, int32_t *out) {
    uint64_t d = a >= b ? a - b : b - a;
    if (d > I32_SPAN) return 0;
    *out = a >= b ? (int32_t)d : -(int32_t)d;
    return 1;
}

/* (식 4-1) t_pico = a + (1 + β)·t_imu.  d = (t_pico − pico0) − (t_imu − imu0) = b + β·x,  x = t_imu − imu0 */
int ALGO_RAM(clk_fit)(const uint64_t *t_imu_us, const uint64_t *t_pico_us, int n, clk_model_t *m) {
    if (n < 2) return 0;
    const uint64_t imu0 = t_imu_us[0], pico0 = t_pico_us[0];
    float sx = 0.0f, sd = 0.0f;
    for (int i = 0; i < n; i++) {
        int32_t x, y;
        if (!diff_i32(t_imu_us[i], imu0, &x) || !diff_i32(t_pico_us[i], pico0, &y)) return 0;
        sx += (float)x;
        sd += (float)(y - x);
    }
    const float inv_n = 1.0f / (float)n;
    const float mx = sx * inv_n, md = sd * inv_n;
    float sxx = 0.0f, sxd = 0.0f;
    for (int i = 0; i < n; i++) {
        int32_t x, y;
        (void)diff_i32(t_imu_us[i], imu0, &x);
        (void)diff_i32(t_pico_us[i], pico0, &y);
        float cx = (float)x - mx;
        sxx += cx * cx;
        sxd += cx * ((float)(y - x) - md);
    }
    if (!(sxx > 0.0f)) return 0;
    const float beta = sxd / sxx;
    const float b = md - beta * mx;
    float ss = 0.0f, mxr = 0.0f;
    for (int i = 0; i < n; i++) {
        int32_t x, y;
        (void)diff_i32(t_imu_us[i], imu0, &x);
        (void)diff_i32(t_pico_us[i], pico0, &y);
        float r = (float)(y - x) - (b + beta * (float)x);
        float ar = r < 0.0f ? -r : r;
        ss += r * r;
        if (ar > mxr) mxr = ar;
    }
    m->imu0_us = imu0;
    m->pico0_us = pico0;
    m->b_us = b;
    m->beta = beta;
    m->rms_us = mx_sqrtf(ss * inv_n);
    m->max_us = mxr;
    m->n = (uint16_t)n;
    m->valid = 1;
    return 1;
}

int ALGO_RAM(clk_map)(const clk_model_t *m, uint64_t t_imu_us, uint64_t *t_pico_us) {
    if (!m->valid) return 0;
    int32_t x;
    if (!diff_i32(t_imu_us, m->imu0_us, &x)) return 0;
    float corr = m->b_us + m->beta * (float)x;
    int32_t ci = (int32_t)(corr >= 0.0f ? corr + 0.5f : corr - 0.5f);  /* 가장 가까운 정수(중간은 0에서 먼 쪽) */
    int64_t off = (int64_t)x + (int64_t)ci;
    *t_pico_us = off >= 0 ? m->pico0_us + (uint64_t)off : m->pico0_us - (uint64_t)(-off);
    return 1;
}

float ALGO_RAM(clk_rate_hz)(uint32_t samples, uint64_t t_first_pico_us, uint64_t t_last_pico_us) {
    int32_t span;
    if (samples < 2 || t_last_pico_us <= t_first_pico_us || !diff_i32(t_last_pico_us, t_first_pico_us, &span))
        return 0.0f;
    return (float)(samples - 1u) * US_PER_S / (float)span;
}
