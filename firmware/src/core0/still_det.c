/* still_det · stop_init · sweep_tp (명세 §4.4–§4.6). 설명은 still_det.h.
 * 코어0 규칙(규칙 5): SDK·libm·memcpy 없음, 64비트 정수↔float 변환 없음(시간 차는 32비트로 묶는다). 모든 함수 RAM. */
#include "still_det.h"

#include "act_span.h"
#include "att_prop.h"
#include "clock_map.h"
#include "core_shared.h"
#include "fw_time.h"
#include "params.h"
#include "still.h"
#include "stopinit.h"
#include "sweep.h"

enum { ST_UNKNOWN = 0, ST_MOVING = 1, ST_STILL = 2 };

static still_t s_still;
static still_blk_t s_acc;     /* STILL 진입 뒤 누적 창(재적용) */
static si_t s_si;
static sw_t s_sw;
static as_tab_t s_span;   /* 구동 구간(ACT_SPAN, 끝은 ACT_END로 줄이기만, algo/act_span.c) */
static uint8_t s_state, s_imu_lost, s_have_sample;
static uint64_t s_t_reapply, s_last_sample;

static void __not_in_flash_func(push_msg)(const c0_msg_t *m) {
    if (!c0_msg_q_push(&g_c0_msg_q, m)) g_core0_stats.msg_q_full++;
}

static void __not_in_flash_func(msg_zero)(c0_msg_t *m) {
    volatile unsigned char *p = (volatile unsigned char *)m;
    for (unsigned i = 0; i < sizeof *m; i++) p[i] = 0;
    m->qc[0] = 1.0f;
}

void __not_in_flash_func(still_det_init)(void) {
    still_init(&s_still);
    si_init(&s_si);
    sw_reset(&s_sw);
    as_init(&s_span);
    s_state = ST_UNKNOWN;
}

void __not_in_flash_func(still_det_sample)(const float w[3], const int16_t acc_raw[3], uint64_t t) {
    float f[3];
    for (int i = 0; i < 3; i++) f[i] = (float)acc_raw[i] * P_IMU_SENS_XL_SI;   /* VERIFY: 보정 레코드 oᵢ·kᵢ(식 8-1)는 세션 4 */
    const float *b = att_prop_bias();
    still_sample(&s_still, f, w, b, !as_in(&s_span, t));   /* 구동 구간(ACT_SPAN + IMU.T_SETTLE) 표본은 V에서 뺀다 */
    float wmb[3] = {w[0] - b[0], w[1] - b[1], w[2] - b[2]};
    sw_out_t o;
    sw_sample(&s_sw, att_prop_q(), wmb, t, &o);
    yaw_slot_t *y = &g_yaw;   /* seqlock: 홀수 → 데이터 → 짝수 */
    y->lock++;
    fw_dmb();
    y->t = t;
    y->psi = o.psi;
    y->wz = o.wz;
    y->still = s_state == ST_STILL;
    y->fwd = o.fwd;
    y->switches = (uint8_t)(y->switches + o.switched);
    fw_dmb();
    y->lock++;
    if (o.turn) {
        c0_msg_t m;
        msg_zero(&m);
        m.type = C0_TURN;
        m.t = t;
        m.psi = o.psi;
        m.T_sw = o.T_sw;
        m.Psi = o.Psi;
        push_msg(&m);
        g_core0_stats.turns++;
    }
    s_last_sample = t;
    s_have_sample = 1;
}

/* 정지 초기화 한 번(식 4-5·4-6): 바이어스를 받으면 att_prop에 넘기고, 중력 재정렬이면 epoch를 올린다 */
static void __not_in_flash_func(apply_stop)(const still_stat_t *st, uint64_t now, uint8_t type) {
    float T = (float)st->w * clock_map_dt();
    int fl = si_bias(&s_si, st->w_mean, T, now);
    if (fl & (SI_ACCEPT | SI_FIRST | SI_AGREE)) {
        att_prop_set_bias(s_si.b);
        g_core0_stats.bias_accept++;
    } else {
        g_core0_stats.bias_reject++;
    }
    c0_msg_t m;
    msg_zero(&m);
    quatf qc = QUATF_IDENTITY;
    if (si_gravity(att_prop_q(), st->f_mean, &qc)) {
        m.epoch = att_prop_realign(qc);
        g_core0_stats.realign++;
    } else {
        m.epoch = att_prop_epoch();
        g_core0_stats.realign_flip++;
    }
    m.type = type;
    m.t = now;
    m.qc[0] = qc.w;
    m.qc[1] = qc.x;
    m.qc[2] = qc.y;
    m.qc[3] = qc.z;
    for (int i = 0; i < 3; i++) {
        m.bg[i] = s_si.b[i];
        m.f[i] = st->f_mean[i];
    }
    m.len_s = T;
    push_msg(&m);
}

void __not_in_flash_func(still_det_batch)(uint64_t now) {
    still_block(&s_still, s_last_sample);
    uint64_t win = 2ull * (uint64_t)P_STILL_WIN_US;
    still_stat_t st;
    still_eval(&s_still, now, win, (uint32_t)P_STILL_WIN_SAMPLES, &st);
    g_core0_stats.still_lambda = st.lambda;
    g_core0_stats.still_n = st.w;
    if (s_state == ST_STILL) {
        if (!st.still) {   /* 조건이 깨짐 → MOVING */
            c0_msg_t m;
            msg_zero(&m);
            m.type = C0_MOVING;
            m.t = now;
            push_msg(&m);
            si_stop_end(&s_si, now);
            s_state = ST_MOVING;
            return;
        }
        const still_blk_t *lb = still_last_block(&s_still);
        if (lb && lb->t_end == s_last_sample) still_merge(&s_acc, lb);   /* 누적 창 */
        if (now >= s_t_reapply) {   /* STILL.REAPPLY_T마다 누적 창으로 다시 → EPOCH */
            still_stat_t cum;
            still_stat_of(&s_acc, 0u, &cum);
            apply_stop(&cum, now, C0_EPOCH);
            s_t_reapply += (uint64_t)P_STILL_REAPPLY_T_US;
        }
        return;
    }
    if (st.w < (uint32_t)P_STILL_WIN_SAMPLES) return;   /* 창이 아직 차지 않음: 판단을 미룬다 */
    if (st.still) {   /* STILL 진입 */
        si_stop_begin(&s_si, now);
        apply_stop(&st, now, C0_STILL);
        still_window(&s_still, now, win, &s_acc);
        s_t_reapply = now + (uint64_t)P_STILL_REAPPLY_T_US;
        s_state = ST_STILL;
    } else if (s_state != ST_MOVING) {   /* 처음 판단이 움직임(또는 STILL.TH 없음) */
        c0_msg_t m;
        msg_zero(&m);
        m.type = C0_MOVING;
        m.t = now;
        push_msg(&m);
        s_state = ST_MOVING;
    }
}

void __not_in_flash_func(still_det_poll)(uint64_t now) {
    c1_cmd_t c;
    while (c1_cmd_q_pop(&g_c1_cmd_q, &c)) {
        if (c.type == C1_ACT_SPAN) {
            /* 끝난 구간은 정지 창(2·STILL.WIN)이 지난 뒤에 덮는다 */
            as_open(&s_span, c.id, c.t_on, c.t_off, now, 2ull * (uint64_t)P_STILL_WIN_US);
            g_core0_stats.act_spans++;
        } else if (c.type == C1_ACT_END) {   /* 같은 id의 구간을 실제 끝으로 줄인다(포인터). 늘리지 않는다 */
            if (as_end(&s_span, c.id, c.t_off) == AS_END_IGNORED) g_core0_stats.act_end_ignored++;
        }
        else if (c.type == C1_MODE && c.id) {   /* MDA_TP_RESET(STOP·IDLE·MEAS → WALK): 반환점 기록 초기화(§5.2) */
            sw_reset(&s_sw);
        }
        /* C1_MODE의 IDLE ODR 전환은 세션 4(전원) */
    }
    /* IMU 표본 끊김(FLT.IMU_GAP.gap): 코어1이 비상 경로(위 초음파)로 간다. 재초기화는 VERIFY(세션 4) */
    if (s_have_sample) {
        uint64_t d = now > s_last_sample ? now - s_last_sample : 0u;
        int lost = d > (uint64_t)P_FLT_IMU_GAP_GAP_US;
        if (lost != s_imu_lost) {
            c0_msg_t m;
            msg_zero(&m);
            m.type = C0_IMU_FAULT;
            m.t = now;
            m.code = (uint8_t)lost;
            push_msg(&m);
            s_imu_lost = (uint8_t)lost;
        }
    }
}
