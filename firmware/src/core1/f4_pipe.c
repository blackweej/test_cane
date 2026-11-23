/* f4_pipe (명세 §3.3, §6.1). 설명은 f4_pipe.h. I7: Pi·폰 헤더를 포함하지 않는다. */
#include "f4_pipe.h"

#include <string.h>

#include "align.h"
#include "dist_pipe.h"
#include "f2_pipe.h"
#include "fault_mgr.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "rec.h"

#define PEND_CAP 8               /* 자세를 기다리는 사건 칸 수(배열 크기): ALIGN_WAIT 15 ms 동안 많아야 3–4개 */
#define MM_PER_M 1000.0f         /* 단위 정의 */
#define EVT_SRC_EST_US 2         /* EVT 출처(§10.2) */
#define EVT_SRC_EST_TOF 3
#define EVT_SRC_F1 4
#define U16_MAX_F 65535.0f

typedef struct {
    uint8_t ch;          /* DP_US, DP_USU, DP_TOF */
    uint64_t t_src;      /* 원 레코드 t (초음파: 그 채널 트리거, ToF: INT) */
    uint64_t t_first;    /* 받은 루프 시각 */
    dp_us_in_t us;
    dp_tof_in_t tof;
} pend_t;

static dp_t s_dp;
static dp_out_t s_out;
static pend_t s_pend[PEND_CAP];
static uint8_t s_head, s_n;
static f4_pipe_stats_t s_st;
static f4_pipe_metrics_t s_met;
static uint64_t s_f1_t_on;
static float s_last_q[4];
static uint64_t s_last_q_t;
static uint8_t s_have_q;
static uint8_t s_f1_state;

/* ── 1단계: 표본 시각 ── */

static uint64_t us_t_s(uint64_t t_trig, uint64_t t_tx, uint64_t t_rx, int noecho) {
    if (noecho || t_tx == 0u) return t_trig;
    uint64_t mid = t_tx + (t_rx - t_tx) / 2u;   /* (t_tx + t_rx)/2, 넘침 없이 */
    uint64_t half = (uint64_t)P_US_FIXED_DELAY_US / 2u;
    return mid > half ? mid - half : 0u;
}

static pend_t *pend_new(uint8_t ch, uint64_t t_src, uint64_t now) {
    if (s_n >= PEND_CAP) {   /* 넘침: 이 사건은 자세 없이 버린다(재생도 같은 레코드로 버림) */
        s_st.pend_full++;
        uint8_t p[LOG_ALIGN_PAYLOAD_LEN];
        static const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        size_t n = log_align_payload(p, LOG_ALIGN_ID(ch, t_src), LOG_ALIGN_OVERFLOW, 0, zero, 0);
        rec_put(now, LK_ALIGN, p, n);
        return 0;
    }
    pend_t *e = &s_pend[(s_head + s_n) % PEND_CAP];
    s_n++;
    e->ch = ch;
    e->t_src = t_src;
    e->t_first = now;
    s_st.ev[ch]++;
    return e;
}

void f4_pipe_us_sample(uint8_t ch, uint64_t t_trig, const us_sample_t *s, uint64_t now) {
    pend_t *e = pend_new(ch, t_trig, now);
    if (!e) return;
    memset(&e->us, 0, sizeof e->us);
    e->us.noecho = (uint8_t)((s->status & US_ST_NOECHO) != 0u);
    e->us.no_response = (uint8_t)((s->status & US_ST_NO_RESPONSE) != 0u);
    e->us.ptr_active = (uint8_t)((s->status & US_ST_PTR_ACTIVE) != 0u);
    e->us.r = e->us.noecho ? 0.0f : (float)s->r_mm / MM_PER_M;
    e->us.t_s = us_t_s(t_trig, s->t_tx, s->t_rx, e->us.noecho);
    if (ch == DP_USU) {   /* metrics 0x0B: 무에코는 고장이 아니라 "앞이 비어 있음"(규칙 17), 비율만 센다 */
        s_met.usu_pings++;
        if (!e->us.noecho && !e->us.no_response) s_met.usu_echo++;
    }
}

void f4_pipe_tof_frame(const dist_tof_frame_t *fr, uint64_t now) {
    pend_t *e = pend_new(DP_TOF, fr->t_int, now);
    if (!e) return;
    dp_tof_in_t *t = &e->tof;
    uint64_t back = (uint64_t)P_TOF_INT_DELAY_US + (uint64_t)P_TOF_INT_T_US / 2u;   /* 적분 구간 가운데 */
    t->t_s = fr->t_int > back ? fr->t_int - back : 0u;
    t->have_pose = 0;
    t->ptr_active = (uint8_t)out_arb_ptr_active(t->t_s);   /* 서보 구동 구간이면 지면 추정에 넣지 않는다(FR-OUT-06) */
    for (int z = 0; z < TC_ZONES; z++) {
        t->dist_mm[z] = fr->dist_mm[z];
        t->sigma_mm[z] = fr->sigma_mm[z];
        t->status[z] = fr->status[z];
    }
}

/* ── 결과의 실행 ── */

static void log_evt(uint64_t now, uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, src, prev, next, arg);
    rec_put(now, LK_EVT, p, n);
}

static int32_t to_mm(float m) {
    float v = m * MM_PER_M;
    return v < 0.0f ? 0 : (v > U16_MAX_F ? (int32_t)U16_MAX_F : (int32_t)v);
}

/* F1 상태 → out_arb(I9: 구동은 out_arb 안에서만), 상태가 바뀌면 EVT 4(인자 = 채널 비트 << 16 | x_alarm mm) */
static f4_f1_ev_t s_f1_ev;

void f4_pipe_f1_ev(f4_f1_ev_t *out) { *out = s_f1_ev; }

static void f1_apply(const f1_out_t *o, uint64_t now) {
    if ((uint8_t)(o->active != 0) != s_f1_ev.active) {   /* BLE 사건 0x01·0x02(ble_svc가 읽는다) */
        s_f1_ev.active = (uint8_t)(o->active != 0);
        s_f1_ev.ch_bits = o->ch_bits;
        s_f1_ev.x_mm = (uint16_t)to_mm(o->x_alarm);
        s_f1_ev.seq++;
        if (s_f1_ev.active) {   /* metrics 0x04 */
            s_met.f1_on++;
            s_f1_t_on = now;
        } else {
            s_met.f1_done++;
            s_met.f1_on_us += now > s_f1_t_on ? now - s_f1_t_on : 0u;
        }
    }
    if (o->state != s_f1_state) {
        log_evt(now, EVT_SRC_F1, s_f1_state, o->state, ((int32_t)o->ch_bits << 16) | to_mm(o->x_alarm));
        s_f1_state = o->state;
    }
    arb_f1(o->active, o->x_alarm, o->remind, o->pulse);
    out_arb_step(now);
}

static void log_decisions(uint64_t now, uint32_t id, const dp_out_t *o) {
#if CANE_LOG_DECISION
    uint8_t p[LOG_DECISION_PAYLOAD_LEN];
    for (int i = 0; i < o->n; i++) {
        size_t n = log_decision_payload(p, id, (uint8_t)i, o->cls[i], o->pos[i]);
        rec_put(now, LK_DECISION, p, n);
    }
#else
    (void)now;
    (void)id;
    (void)o;
#endif
}

static void after_event(const pend_t *e, uint32_t id, const dp_out_t *o, uint64_t now) {
    log_decisions(now, id, o);
    if (o->est_changed) {
        const ge_chan_t *c = e->ch == DP_TOF ? &s_dp.tof : &s_dp.us;
        log_evt(now, e->ch == DP_TOF ? EVT_SRC_EST_TOF : EVT_SRC_EST_US, o->est_prev, o->est_mode, to_mm(gc_h(c)));
    }
    if (o->mount_on) fault_raise(FAULT_MOUNT, now);
    if (o->mount_off) fault_clear(FAULT_MOUNT, now);
    s_st.epoch_gap += o->epoch_gap;
    if (e->ch == DP_TOF) f2_pipe_frame(o, now);
    f1_out_t fo;
    dp_f1_update(&s_dp, now, mode_mgr_mode(), &fo);
    f1_apply(&fo, now);
}

/* ── 2단계: 자세 조회와 처리 ── */

void f4_pipe_poll(uint64_t now) {
    while (s_n) {
        pend_t *e = &s_pend[s_head];
        uint64_t t_s = e->ch == DP_TOF ? e->tof.t_s : e->us.t_s;
        dp_pose_t pose = {QUATF_IDENTITY, 0};
        uint8_t res;
        if (s_dp.imu_fail) {
            res = LOG_ALIGN_NOPOSE;
        } else {
            al_status_t st = al_pose_at(t_s, &pose.q, &pose.epoch);
            if (st == AL_OK) {
                res = LOG_ALIGN_OK;
            } else if (st == AL_NOT_READY && now - e->t_first < (uint64_t)P_TIME_ALIGN_WAIT_US) {
                return;   /* I4: 외삽하지 않고 기다린다 */
            } else {
                res = LOG_ALIGN_DROPPED;
            }
        }
        uint64_t w = now - e->t_first;
        uint16_t wait = (uint16_t)(w > 0xFFFFu ? 0xFFFFu : w);
        if (w > s_st.al_wait_max_us) s_st.al_wait_max_us = (uint32_t)(w > UINT32_MAX ? UINT32_MAX : w);
        if (w) s_st.al_waited++;
        if (res == LOG_ALIGN_OK) s_st.al_ok++;
        else if (res == LOG_ALIGN_DROPPED) s_st.al_drop++;
        else s_st.al_nopose++;
        int have = res == LOG_ALIGN_OK;
        float qv[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        if (have) {
            qv[0] = pose.q.w;
            qv[1] = pose.q.x;
            qv[2] = pose.q.y;
            qv[3] = pose.q.z;
            for (int i = 0; i < 4; i++) s_last_q[i] = qv[i];   /* F2 측정 m_B = R̂ᵀm (f3_coord) */
            s_last_q_t = t_s;
            s_have_q = 1;
        }
        uint32_t id = LOG_ALIGN_ID(e->ch, e->t_src);
        uint8_t p[LOG_ALIGN_PAYLOAD_LEN];
        size_t n = log_align_payload(p, id, res, wait, qv, have ? pose.epoch : 0u);
        rec_put(now, LK_ALIGN, p, n);   /* 재생 입력: 이 순서·이 자세로(§12.3) */
        /* 버린 사건은 무응답·무에코·고착 집계에만 넣는다. 판정에 쓰지 않았으므로 I6의 처리한 사건이 아니다(f1h_judged, §13 #55):
         * 계속 버려지면 FLT.DIST_EVENT_T 뒤 그 채널 무효 → FAULT 0x02·0x0C·0x03, 모두면 0x04 */
        int mode = mode_mgr_mode();
        if (e->ch == DP_TOF) {
            e->tof.have_pose = (uint8_t)have;
            e->tof.pose = pose;
            dp_tof(&s_dp, &e->tof, mode, &s_out);
        } else {
            e->us.have_pose = (uint8_t)have;
            e->us.pose = pose;
            if (e->ch == DP_US) dp_us_down(&s_dp, &e->us, mode, &s_out);
            else dp_us_up(&s_dp, &e->us, mode, &s_out);
        }
        after_event(e, id, &s_out, now);
        s_head = (uint8_t)((s_head + 1u) % PEND_CAP);
        s_n--;
    }
}

/* ── 코어0 사건 ── */

void f4_pipe_core_msg(const c0_msg_t *m, uint64_t now) {
    switch (m->type) {
        case C0_STILL:
            dp_epoch(&s_dp, m->epoch, m->qc);
            dp_still(&s_dp);
            break;
        case C0_EPOCH:
            dp_epoch(&s_dp, m->epoch, m->qc);
            break;
        case C0_TURN:
            dp_turn(&s_dp, m->t, m->psi, m->T_sw);
            break;
        case C0_IMU_FAULT:
            dp_imu_fault(&s_dp, m->code != 0u);
            if (m->code) fault_raise(FAULT_IMU, now);
            else fault_clear(FAULT_IMU, now);
            break;
        default:
            break;
    }
}

void f4_pipe_tp_reset(void) { dp_tp_reset(&s_dp); }

void f4_pipe_tick(uint64_t t_tick, uint64_t now) {
    int mode = mode_mgr_mode();
    f1_out_t fo;
    dp_f1_update(&s_dp, t_tick, mode, &fo);
    f1_apply(&fo, now);
    f1_health_ev_t ev;
    dp_health_tick(&s_dp, t_tick, mode, &ev);
    fault_mgr_health(&ev, t_tick);
    if (mode == MD_STOP || mode == MD_WALK) {   /* metrics 0x03·0x05 */
        s_met.ticks++;
        s_met.us_normal += s_dp.us.mode == GE_NORMAL;
        s_met.tof_normal += s_dp.tof.mode == GE_NORMAL;
        s_met.f2_unavail += !f2_pipe_available();
    }
}

void f4_pipe_get_metrics(f4_pipe_metrics_t *out) { *out = s_met; }

static void ground_of(const ge_chan_t *c, f4_ground_t *o) {
    o->mode = c->mode;
    gc_plane(c, o->m, &o->sig_th);
    o->rho = c->rho_last;
    o->h_ref = c->h_ref;
}

void f4_pipe_ground(f4_ground_t *us, f4_ground_t *tof) {
    ground_of(&s_dp.us, us);
    ground_of(&s_dp.tof, tof);
}

int f4_pipe_last_pose(float q[4], uint64_t *t_s) {
    if (!s_have_q) return 0;
    for (int i = 0; i < 4; i++) q[i] = s_last_q[i];
    if (t_s) *t_s = s_last_q_t;
    return 1;
}

void f4_pipe_init(uint64_t now) {
    dp_init(&s_dp, now);
    f2_pipe_init();
    s_head = 0;
    s_n = 0;
    s_f1_state = F1_CLEAR;
    memset(&s_f1_ev, 0, sizeof s_f1_ev);
    memset(&s_st, 0, sizeof s_st);
    memset(&s_met, 0, sizeof s_met);
    s_have_q = 0;
    s_f1_t_on = 0;
}

void f4_pipe_get_stats(f4_pipe_stats_t *out) { *out = s_st; }

int f4_pipe_theta_center(float *theta) { return dp_theta_center(&s_dp, theta); }

int f4_pipe_cold(void) { return dp_cold(&s_dp); }
