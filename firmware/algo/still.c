#include "still.h"

#include "algo_ram.h"
#include "mathx.h"
#include "params.h"

/* 코어0 규칙(규칙 5): memset·memcpy(플래시)와 큰 구조체 대입(memcpy 호출로 바뀔 수 있다)을 쓰지 않는다.
 * 0 채우기·복사는 아래 반복문으로 한다(-fno-tree-loop-distribute-patterns가 다시 memset으로 바꾸지 못하게 한다). */

/* 2·STILL.WIN 동안의 FIFO 묶음(IMU.FIFO_WATERMARK_T마다 하나)이 고리에 다 들어가야 한다 */
_Static_assert(2.0f * P_STILL_WIN_SI / P_IMU_FIFO_WATERMARK_T_SI < (float)STILL_BLOCKS, "STILL_BLOCKS < 2·STILL.WIN / 묶음 길이");

static void zero_bytes(void *p, unsigned n) {
    volatile unsigned char *q = (volatile unsigned char *)p;
    for (unsigned i = 0; i < n; i++) q[i] = 0;
}

static void blk_copy(still_blk_t *d, const still_blk_t *s) {
    d->t_end = s->t_end;
    d->n = s->n;
    d->m2f = s->m2f;
    d->sww = s->sww;
    for (int i = 0; i < 3; i++) {
        d->mf[i] = s->mf[i];
        d->mw[i] = s->mw[i];
    }
}

void ALGO_RAM(still_init)(still_t *s) { zero_bytes(s, sizeof *s); }

void ALGO_RAM(still_sample)(still_t *s, const float f[3], const float w[3], const float bias[3], int valid) {
    if (!valid) return;
    still_blk_t *c = &s->cur;
    c->n++;
    float inv = 1.0f / (float)c->n;
    float d0 = f[0] - c->mf[0], d1 = f[1] - c->mf[1], d2 = f[2] - c->mf[2];   /* Welford */
    c->mf[0] += d0 * inv;
    c->mf[1] += d1 * inv;
    c->mf[2] += d2 * inv;
    c->m2f += d0 * (f[0] - c->mf[0]) + d1 * (f[1] - c->mf[1]) + d2 * (f[2] - c->mf[2]);
    float e0 = w[0] - bias[0], e1 = w[1] - bias[1], e2 = w[2] - bias[2];
    c->sww += e0 * e0 + e1 * e1 + e2 * e2;
    c->mw[0] += (w[0] - c->mw[0]) * inv;
    c->mw[1] += (w[1] - c->mw[1]) * inv;
    c->mw[2] += (w[2] - c->mw[2]) * inv;
}

void ALGO_RAM(still_block)(still_t *s, uint64_t t_end) {
    if (s->cur.n) {
        s->cur.t_end = t_end;
        uint16_t i = (uint16_t)((s->head + s->n) % STILL_BLOCKS);
        if (s->n == STILL_BLOCKS) {   /* 가득: 가장 오래된 묶음을 민다(창이 짧아질 뿐, W′ 조건이 막는다) */
            s->head = (uint16_t)((s->head + 1u) % STILL_BLOCKS);
            s->n--;
            i = (uint16_t)((s->head + s->n) % STILL_BLOCKS);
        }
        blk_copy(&s->b[i], &s->cur);
        s->n++;
    }
    zero_bytes(&s->cur, sizeof s->cur);
}

/* Chan 병합: n = na + nb, δ = mb − ma, mean = ma + δ·nb/n, M2 = M2a + M2b + ‖δ‖²·na·nb/n */
void ALGO_RAM(still_merge)(still_blk_t *acc, const still_blk_t *b) {
    if (!b->n) return;
    if (!acc->n) {
        blk_copy(acc, b);
        return;
    }
    float na = (float)acc->n, nb = (float)b->n, n = na + nb;
    float fb = nb / n;
    float d0 = b->mf[0] - acc->mf[0], d1 = b->mf[1] - acc->mf[1], d2 = b->mf[2] - acc->mf[2];
    acc->m2f += b->m2f + (d0 * d0 + d1 * d1 + d2 * d2) * na * fb;
    acc->mf[0] += d0 * fb;
    acc->mf[1] += d1 * fb;
    acc->mf[2] += d2 * fb;
    acc->mw[0] += (b->mw[0] - acc->mw[0]) * fb;
    acc->mw[1] += (b->mw[1] - acc->mw[1]) * fb;
    acc->mw[2] += (b->mw[2] - acc->mw[2]) * fb;
    acc->sww += b->sww;
    acc->n += b->n;
    if (b->t_end > acc->t_end) acc->t_end = b->t_end;
}

int ALGO_RAM(still_th_missing)(void) {
#ifdef P_STILL_TH_MISSING
    return 1;
#else
    return 0;
#endif
}

/* (식 4-4) 중심화 형태: Λ = (1/W′)[(M2 + W′(‖f̄‖ − g)²)/σ_f² + S_ww/σ_ω²] */
void ALGO_RAM(still_stat_of)(const still_blk_t *acc, uint32_t w_min, still_stat_t *out) {
    zero_bytes(out, sizeof *out);
    out->w = acc->n;
    if (!acc->n) return;
    float nf = mx_sqrtf(acc->mf[0] * acc->mf[0] + acc->mf[1] * acc->mf[1] + acc->mf[2] * acc->mf[2]);
    float dg = nf - G_STD;
    float wn = (float)acc->n;
    float sf2 = P_STILL_SIG_F_SI * P_STILL_SIG_F_SI, sw2 = P_STILL_SIG_W_SI * P_STILL_SIG_W_SI;
    out->lambda = ((acc->m2f + wn * dg * dg) / sf2 + acc->sww / sw2) / wn;
    for (int i = 0; i < 3; i++) {
        out->f_mean[i] = acc->mf[i];
        out->w_mean[i] = acc->mw[i];
    }
#ifdef P_STILL_TH_MISSING
    (void)w_min;
    out->still = 0;   /* 문턱이 없으면 정지를 선언하지 않는다(규칙 3, 명세 §4.4) */
#else
    out->still = acc->n >= w_min && out->lambda < P_STILL_TH;
#endif
}

void ALGO_RAM(still_window)(const still_t *s, uint64_t now, uint64_t win_us, still_blk_t *acc) {
    zero_bytes(acc, sizeof *acc);
    for (uint16_t k = 0; k < s->n; k++) {
        const still_blk_t *b = &s->b[(s->head + k) % STILL_BLOCKS];
        if (b->t_end + win_us > now) still_merge(acc, b);   /* (now − win, now]에 끝난 묶음 */
    }
}

void ALGO_RAM(still_eval)(const still_t *s, uint64_t now, uint64_t win_us, uint32_t w_min, still_stat_t *out) {
    still_blk_t acc;
    still_window(s, now, win_us, &acc);
    still_stat_of(&acc, w_min, out);
}

const still_blk_t *ALGO_RAM(still_last_block)(const still_t *s) {
    if (!s->n) return 0;
    return &s->b[(s->head + s->n - 1u) % STILL_BLOCKS];
}
