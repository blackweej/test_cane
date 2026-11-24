/* 호스트 구동기: core0/still_det.c still_det_batch의 흐름(정지 판정 → 진입 → REAPPLY_T마다 누적 창 → 깨지면 MOVING)을 옮긴 것이다.
 * still.c·stopinit.c·quat.c·mathx.c는 firmware/algo 원본을 그대로 컴파일한다. 중력 재정렬(식 4-6)과 구동 구간(ACT_SPAN)은 없다
 * (바이어스 후보에 들어가지 않는다). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "params.h"
#include "quat.h"
#include "still.h"
#include "variants.h"

#ifdef _WIN32
#define EX __declspec(dllexport)
#else
#define EX
#endif

typedef struct {
    uint64_t t;
    int32_t type;      /* 0 STILL 진입, 1 재적용, 2 MOVING */
    int32_t flags;     /* SI_* */
    float b[3];        /* 그 뒤의 b̂ [rad/s] */
    float bc[3];       /* 후보 */
    float T;           /* 후보의 유효 시간 [s] */
    float lambda;
} ev_t;

/* w[n][3] rad/s, f[n][3] m/s², t[n] µs. 묶음 = batch 표본(FIFO 판독 하나). reset[i] ≠ 0이면 표본 i 앞에서 정지 창을 비우고
 * MOVING으로 되돌린다(직전 시뮬 방식 재현용). 반환: 사건 수(cap을 넘으면 −1). *still_n = STILL인 묶음 수, *lam_n = 판정한 묶음 수 */
EX int bs_run(const float *w, const float *f, const uint64_t *t, const uint8_t *reset, int n, int batch, float dt, int variant,
              float gap_min, float t_agree, ev_t *ev, int cap, int *still_n, int *lam_n) {
    still_t *s = calloc(1, sizeof *s);
    still_blk_t acc, seg;
    vs_t v;
    float b[3] = {0.0f, 0.0f, 0.0f};
    int st_on = 0, ne = 0, in_batch = 0;
    uint64_t t_reapply = 0;
    *still_n = *lam_n = 0;
    if (!s) return -1;
    memset(&acc, 0, sizeof acc);
    memset(&seg, 0, sizeof seg);
    vs_init(&v, variant, gap_min, t_agree);
    still_init(s);
    for (int i = 0; i < n; i++) {
        if (reset && reset[i]) {
            if (st_on) vs_stop_end(&v, t[i]);
            st_on = 0;
            still_init(s);
            in_batch = 0;
        }
        still_sample(s, f + 3 * i, w + 3 * i, b, 1);
        if (++in_batch < batch) continue;
        in_batch = 0;
        uint64_t now = t[i];
        still_block(s, now);
        still_stat_t st, cum, sg;
        still_eval(s, now, 2ull * (uint64_t)P_STILL_WIN_US, (uint32_t)P_STILL_WIN_SAMPLES, &st);
        (*lam_n)++;
        int type = -1;
        const still_stat_t *u = 0;
        if (st_on) {
            if (!st.still) {
                st_on = 0;
                vs_stop_end(&v, now);
                if (ne == cap) { free(s); return -1; }
                memset(&ev[ne], 0, sizeof ev[ne]);
                ev[ne].t = now;
                ev[ne].type = 2;
                ev[ne].lambda = st.lambda;
                memcpy(ev[ne].b, b, sizeof b);
                ne++;
                continue;
            }
            (*still_n)++;
            const still_blk_t *lb = still_last_block(s);
            if (lb && lb->t_end == now) {
                still_merge(&acc, lb);
                still_merge(&seg, lb);
            }
            if (now >= t_reapply) {
                still_stat_of(&acc, 0u, &cum);
                still_stat_of(&seg, 0u, &sg);
                memset(&seg, 0, sizeof seg);
                u = &cum;
                type = 1;
                t_reapply += (uint64_t)P_STILL_REAPPLY_T_US;
            }
        } else if (st.w >= (uint32_t)P_STILL_WIN_SAMPLES && st.still) {
            (*still_n)++;
            memset(&acc, 0, sizeof acc);
            still_window(s, now, 2ull * (uint64_t)P_STILL_WIN_US, &acc);
            memset(&seg, 0, sizeof seg);
            sg = st;
            u = &st;
            type = 0;
            vs_stop_begin(&v, now);
            t_reapply = now + (uint64_t)P_STILL_REAPPLY_T_US;
            st_on = 1;
        }
        if (!u) continue;
        float T = (float)u->w * dt;
        int fl = vs_bias(&v, u->w_mean, T, sg.w_mean, (float)sg.w * dt, now);
        if (fl & (SI_ACCEPT | SI_FIRST | SI_AGREE)) memcpy(b, v.s.b, sizeof b);
        if (ne == cap) { free(s); return -1; }
        ev[ne].t = now;
        ev[ne].type = type;
        ev[ne].flags = fl;
        ev[ne].T = T;
        ev[ne].lambda = st.lambda;
        memcpy(ev[ne].b, b, sizeof b);
        memcpy(ev[ne].bc, u->w_mean, sizeof ev[ne].bc);
        ne++;
    }
    free(s);
    return ne;
}

/* 보행(좌우 스윕 ω_z = amp·cos(2π f t)) 동안 바이어스 오차 be로 적분한 자세와 참 자세의 차 q_err = q_est ⊗ q_true*.
 * 자세는 q_propagate(식 4-2) 원본. 요 성분은 호출자가 2·atan2(z, w)로 낸다 */
EX void bs_walk_err(const float be[3], float T, float dt, float amp, float freq, float qerr[4]) {
    quatf qt = QUATF_IDENTITY, qe = QUATF_IDENTITY;
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    int n = (int)(T / dt);
    for (int i = 0; i < n; i++) {
        float c = (float)cos(6.283185307179586 * (double)freq * (double)i * (double)dt);
        float wt[3] = {0.0f, 0.0f, amp * c};
        float we[3] = {-be[0], -be[1], amp * c - be[2]};   /* ω̃ − b̂, b̂ = 참 + be */
        qt = q_propagate(qt, wt, zero, dt);
        qe = q_propagate(qe, we, zero, dt);
    }
    quatf inv = {qt.w, -qt.x, -qt.y, -qt.z};
    quatf q = q_mul(qe, inv);
    qerr[0] = q.w;
    qerr[1] = q.x;
    qerr[2] = q.y;
    qerr[3] = q.z;
}
