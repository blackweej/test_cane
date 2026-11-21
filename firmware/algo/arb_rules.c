#include "arb_rules.h"

#include <string.h>

#include "algo_assert.h"
#include "params.h"

#define US_PER_S 1000000.0f   /* 단위 정의 */
#define MM_PER_M 1000.0f

_Static_assert(P_VIB_F1_RHYTHM_ON_SI >= P_VIB_MIN_ON_SI, "VIB.F1_RHYTHM.on ≥ VIB.MIN.on");
_Static_assert(P_VIB_F1_RHYTHM_OFF_NEAR_SI >= P_VIB_MIN_OFF_SI, "VIB.F1_RHYTHM.off_near ≥ VIB.MIN.off");
_Static_assert(P_VIB_F1_RHYTHM_OFF_FAR_SI >= P_VIB_F1_RHYTHM_OFF_NEAR_SI, "멀수록 느리다(off_far ≥ off_near)");
_Static_assert(P_VIB_F1_RHYTHM_X_FAR_SI > P_VIB_F1_RHYTHM_X_NEAR_SI, "VIB.F1_RHYTHM x_far > x_near");

int arb_prio(int id) {
    switch (id) {
        case HP_F1_ALERT:
        case HP_F1_REMIND:
            return 1;
        case HP_FAULT:
        case HP_BOTH_INVALID:
            return 2;
        case HP_F2_DOWN:
            return 3;
        case HP_F2_UP:
            return 4;
        case HP_F2_RESULT:
        case HP_F2_LEVEL:
            return 5;
        case HP_F2_UNAVAIL_ON:
        case HP_F2_UNAVAIL_OFF:
            return 6;
        default:
            return 0;
    }
}

void arb_f1_rhythm(float x_m, uint32_t *on_us, uint32_t *off_us) {
    float a = (x_m - P_VIB_F1_RHYTHM_X_NEAR_SI) / (P_VIB_F1_RHYTHM_X_FAR_SI - P_VIB_F1_RHYTHM_X_NEAR_SI);
    if (a < 0.0f) a = 0.0f;
    if (a > 1.0f) a = 1.0f;
    float off = P_VIB_F1_RHYTHM_OFF_NEAR_SI + a * (P_VIB_F1_RHYTHM_OFF_FAR_SI - P_VIB_F1_RHYTHM_OFF_NEAR_SI);
    *on_us = (uint32_t)P_VIB_F1_RHYTHM_ON_US;
    *off_us = (uint32_t)(off * US_PER_S);
}

void arb_init(arb_t *a) { memset(a, 0, sizeof *a); }

void arb_set_f1(arb_t *a, int active, float x_m, int remind, int pulse) {
    a->f1_on = (uint8_t)(active != 0);
    a->f1_x = x_m;
    a->f1_remind = (uint8_t)(remind != 0);
    if (pulse) a->f1_pulse = 1;   /* 다음 arb_step에서 상기 펄스 */
}

/* 대기열에 넣는다. 가득하면 우선이 가장 낮은(나중에 온) 사건을 버린다 */
static void q_push(arb_t *a, arb_ev_t e) {
    if (a->nq == ARB_Q) {
        int worst = 0;
        for (int i = 1; i < a->nq; i++)
            if (arb_prio(a->q[i].id) >= arb_prio(a->q[worst].id)) worst = i;
        if (arb_prio(e.id) >= arb_prio(a->q[worst].id)) {
            a->dropped++;
            return;
        }
        for (int i = worst + 1; i < a->nq; i++) a->q[i - 1] = a->q[i];
        a->nq--;
        a->dropped++;
    }
    a->q[a->nq++] = e;
}

void arb_post_ev(arb_t *a, int id, int32_t param) {
    ALGO_ASSERT(arb_prio(id) >= 2);   /* F1은 arb_set_f1로만 */
    arb_ev_t e = {(uint8_t)id, param, 0};
    q_push(a, e);
}

/* 가장 높은 우선의 대기 사건(같은 우선이면 먼저 온 것) */
static int q_best(const arb_t *a) {
    int best = -1;
    for (int i = 0; i < a->nq; i++)
        if (best < 0 || arb_prio(a->q[i].id) < arb_prio(a->q[best].id)) best = i;
    return best;
}

static void q_remove(arb_t *a, int i) {
    for (int k = i + 1; k < a->nq; k++) a->q[k - 1] = a->q[k];
    a->nq--;
}

static uint64_t gap_us(int last, int next) {
    if (last == HP_NONE) return 0;
    if (last == HP_F2_RESULT && next == HP_F2_LEVEL) return (uint64_t)P_F4_F2_RESULT_GAP_US;
    if (arb_prio(last) == 1 && arb_prio(next) == 1) return 0;   /* F1 리듬의 반복은 같은 출처 */
    return (uint64_t)P_F4_GAP_US;
}

static void finish(arb_t *a, uint64_t t) {
    a->last_id = a->cur;
    a->t_last_end = t;
    a->cur = HP_NONE;
}

void arb_step(arb_t *a, uint64_t now, arb_valid_fn valid, void *ctx, arb_cmd_t *cmd) {
    memset(cmd, 0, sizeof *cmd);
    if (a->cur != HP_NONE && now >= a->t_end) finish(a, a->t_end);
    /* F1 후보 */
    int f1_id = HP_NONE;
    if (a->f1_on) {
        if (!a->f1_remind) f1_id = HP_F1_ALERT;
        else if (a->f1_pulse) f1_id = HP_F1_REMIND;
    }
    if (a->cur != HP_NONE) {
        int cp = arb_prio(a->cur);
        if (cp == 1) {
            /* F1 재생 중: 경보가 꺼졌거나 REMIND로 바뀌면 즉시 끊는다(상기 펄스는 끝까지) */
            if (!a->f1_on || (a->cur == HP_F1_ALERT && a->f1_remind)) {
                cmd->stop = 1;
                cmd->cut_id = a->cur;
                finish(a, now);
            } else {
                return;
            }
        } else if (f1_id != HP_NONE) {
            /* F1이 사건을 끊는다. 끊긴 사건은 한 번 다시(재표시 사건이 또 끊기면 버린다) */
            cmd->stop = 1;
            cmd->cut_id = a->cur;
            if (!a->cur_replay) {
                arb_ev_t e = {a->cur, a->cur_param, 1};
                q_push(a, e);
            }
            finish(a, now);
        } else {
            int b = q_best(a);
            if (b >= 0 && arb_prio(a->q[b].id) < cp) {   /* 더 높은 사건이 끊는다 */
                cmd->stop = 1;
                cmd->cut_id = a->cur;
                if (!a->cur_replay) {
                    arb_ev_t e = {a->cur, a->cur_param, 1};
                    q_push(a, e);
                }
                finish(a, now);
                /* 출처가 다른 패턴 사이 간격은 끊은 시각부터 센다: 이번 step에서는 시작하지 않는다 */
                return;
            }
            return;
        }
    }
    /* 쉬는 중: F1이 먼저(간격 없이), 그다음 대기 사건 */
    if (f1_id != HP_NONE) {
        cmd->play = 1;
        cmd->id = (uint8_t)f1_id;
        cmd->param = (int32_t)(a->f1_x * MM_PER_M);
        a->cur = (uint8_t)f1_id;
        a->cur_param = cmd->param;
        a->cur_replay = 0;
        a->t_end = now;
        if (f1_id == HP_F1_REMIND) a->f1_pulse = 0;
        return;
    }
    /* 연속 경보(ALERT) 중에는 사건을 내지 않는다. REMIND의 펄스 사이에는 낸다(오래 서 있어도 고장 알림이 묶이지 않게,
     * 규칙 10). 상기 펄스가 오면 위에서 사건을 끊는다 */
    if (a->f1_on && !a->f1_remind) return;
    for (;;) {
        int b = q_best(a);
        if (b < 0) return;
        arb_ev_t e = a->q[b];
        if (now < a->t_last_end + gap_us(a->last_id, e.id)) return;
        q_remove(a, b);
        if (e.replay && valid && !valid(e.id, e.param, ctx)) continue;   /* 더는 유효하지 않으면 버린다 */
        cmd->play = 1;
        cmd->id = e.id;
        cmd->param = e.param;
        cmd->replay = e.replay;
        a->cur = e.id;
        a->cur_param = e.param;
        a->cur_replay = e.replay;
        a->t_end = now;
        return;
    }
}

void arb_started(arb_t *a, uint64_t now, uint32_t len_us) {
    a->t_end = now + len_us;
    if (!len_us) finish(a, now);   /* 빈 패턴(부호표가 비어 있음): 바로 끝난 것으로 본다 */
}

/* ── 포인터 보류 (I17) ── */

void arb_ptr_init(arb_ptr_t *p) { memset(p, 0, sizeof *p); }

int arb_ptr_request(arb_ptr_t *p, float theta, int neutral, int defer) {
    if (defer) {
        p->have = 1;
        p->theta = theta;
        p->neutral = (uint8_t)(neutral != 0);
        p->deferred = 1;
        p->n_deferred++;
        return 0;
    }
    p->have = 0;
    p->deferred = 0;
    return 1;
}

int arb_ptr_poll(arb_ptr_t *p, int defer, float *theta, uint8_t *neutral) {
    if (defer) {
        p->deferred = p->deferred || p->have;
        return 0;
    }
    p->deferred = 0;
    if (!p->have) return 0;
    p->have = 0;   /* 마지막 명령을 한 번 */
    *theta = p->theta;
    *neutral = p->neutral;
    return 1;
}
