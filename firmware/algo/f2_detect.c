#include "f2_detect.h"

#include <string.h>

#include "params.h"

_Static_assert(P_F2_VOTE_UP_N <= 8 && P_F2_VOTE_DOWN_N <= 8, "F2.VOTE n ≤ 8(비트 이력)");
_Static_assert(P_F2_VOTE_UP_K <= P_F2_VOTE_UP_N && P_F2_VOTE_DOWN_K <= P_F2_VOTE_DOWN_N, "F2.VOTE k ≤ n");

static void sort_f(float *a, int n) {
    for (int i = 1; i < n; i++) {
        float v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = v;
    }
}

static float median(float *a, int n) {
    sort_f(a, n);
    return (n % 2) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

static int is_down(uint8_t c) { return c == TC_DESC || c == TC_DROP; }

/* 인접(띠 번호가 1씩 이어지는) 유효 열 중 조건을 맞는 가장 긴 연속 구간 */
static int longest_run(const tc_frame_t *fr, int down, int *start) {
    int best = 0, cur = 0, cs = 0;
    for (int c = 0; c < fr->n_cols; c++) {
        const tc_col_t *col = &fr->col[c];
        int hit = col->valid && (down ? is_down(col->cls) : col->cls == TC_ASC);
        int adj = c > 0 && fr->col[c - 1].band + 1 == col->band;
        if (hit) {
            if (cur && adj) cur++;
            else {
                cur = 1;
                cs = c;
            }
            if (cur > best) {
                best = cur;
                *start = cs;
            }
        } else {
            cur = 0;
        }
    }
    return best;
}

void f2_decide(const tc_frame_t *fr, f2_dec_t *d) {
    memset(d, 0, sizeof *d);
    if (fr->shift) return;
    for (int down = 1; down >= 0; down--) {   /* 하강·낙차 먼저 */
        int s = 0;
        int run = longest_run(fr, down, &s);
        if (run < P_F2_MIN_COLS) continue;
        float xe[TC_COLS_MAX], dp[TC_COLS_MAX];
        int n_desc = 0;
        for (int i = 0; i < run; i++) {
            xe[i] = fr->col[s + i].x_e;
            dp[i] = fr->col[s + i].depth;
            if (fr->col[s + i].cls == TC_DESC) n_desc++;
        }
        d->x_e = median(xe, run);
        if (down) {
            d->depth = median(dp, run);
            d->kind = n_desc * 2 >= run ? F2K_DOWN : F2K_DROP;   /* [해석] 무리 안에서 많은 쪽(같으면 하강) */
        } else {
            d->kind = F2K_UP;
        }
        return;
    }
}

void f2_init(f2_t *f) {
    memset(f, 0, sizeof *f);
    f->avail = 1;   /* [해석] 시작은 가용(근거가 쌓이면 F2.AVAIL_OFF로 내린다) */
}

static int popcount8(uint8_t v) {
    int n = 0;
    for (; v; v &= (uint8_t)(v - 1u)) n++;
    return n;
}

/* 상태기계 하나. hit = 이 프레임 판정이 그 분류, frozen = LOCKED·SHIFT. 반환 1 = NOTE 진입 */
static int sm_step(f2_sm_t *m, uint64_t t, int hit, float xe, int frozen, int k, int n) {
    uint8_t mask = (uint8_t)((1u << n) - 1u);
    if (hit) m->t_seen = t;
    if (m->st == 2) {   /* NOTE → NONE: 그 분류가 F2.REARM_T 동안 없음 */
        if (!hit && t - m->t_seen >= (uint64_t)P_F2_REARM_T_US) {
            memset(m, 0, sizeof *m);
        }
        return 0;
    }
    if (frozen) return 0;   /* CAND를 얼린다(이력·프레임 수를 바꾸지 않음) */
    if (m->st == 0) {
        if (!hit) return 0;
        m->st = 1;
        m->hist = 0;
        m->n_cand = 0;
        m->have_xe = 0;
    }
    /* CAND */
    if (hit && m->have_xe && (xe - m->last_xe > P_F2_XE_CONT_SI || m->last_xe - xe > P_F2_XE_CONT_SI)) {
        m->hist = 0;   /* [해석] x_e가 끊기면 다른 가장자리: 이 프레임부터 다시 센다 */
        m->n_cand = 0;
    }
    m->hist = (uint8_t)(((m->hist << 1) | (uint8_t)(hit != 0)) & mask);
    if (hit) {
        m->last_xe = xe;
        m->have_xe = 1;
    }
    m->n_cand++;
    if (popcount8(m->hist) >= k) {
        m->st = 2;
        return 1;
    }
    if (m->n_cand >= n) {   /* n프레임 동안 조건 미달 → NONE */
        memset(m, 0, sizeof *m);
        if (hit) m->t_seen = t;
    }
    return 0;
}

void f2_frame(f2_t *f, uint64_t t, const tc_frame_t *fr, const f2_dec_t *d, int locked, f2_out_t *out) {
    memset(out, 0, sizeof *out);
    /* 8단계 가용성 */
    float ratio = fr->n_expect ? (float)fr->n_expect_valid / (float)fr->n_expect : 0.0f;   /* [해석] 예상 존 0이면 0 */
    if (f->avail) {
        if (ratio < P_F2_AVAIL_OFF_RATIO) {
            if (!f->t_bad) f->t_bad = t;
            if (t - f->t_bad >= (uint64_t)P_F2_AVAIL_OFF_HOLD_US) {
                f->avail = 0;
                f->t_unavail = t;
                f->t_good = 0;
            }
        } else {
            f->t_bad = 0;
        }
    } else {
        if (ratio >= P_F2_AVAIL_ON_RATIO) {
            if (!f->t_good) f->t_good = t;
            if (t - f->t_good >= (uint64_t)P_F2_AVAIL_ON_HOLD_US) {
                f->avail = 1;
                f->t_bad = 0;
                if (f->notified) out->unavail_off = 1;
                f->notified = 0;
            }
        } else {
            f->t_good = 0;
        }
    }
    if (!f->avail) {
        if (!f->notified && t - f->t_unavail > (uint64_t)P_F2_UNAVAIL_NOTIFY_US) {
            out->unavail_on = 1;
            f->notified = 1;
        }
        memset(&f->up, 0, sizeof f->up);     /* UNAVAILABLE 동안 두 상태기계 NONE */
        memset(&f->down, 0, sizeof f->down);
    } else {
        int frozen = locked || fr->shift;
        int down = d->kind == F2K_DOWN || d->kind == F2K_DROP;
        if (sm_step(&f->down, t, down, d->x_e, frozen, P_F2_VOTE_DOWN_K, P_F2_VOTE_DOWN_N)) {
            out->note = 1;
            out->note_kind = d->kind;
            out->x_e = d->x_e;
            out->depth = d->depth;
        }
        if (sm_step(&f->up, t, d->kind == F2K_UP, d->x_e, frozen, P_F2_VOTE_UP_K, P_F2_VOTE_UP_N) && !out->note) {
            out->note = 1;
            out->note_kind = F2K_UP;
            out->x_e = d->x_e;
        }
    }
    out->avail = f->avail;
    out->up_st = f->up.st;
    out->down_st = f->down.st;
}
