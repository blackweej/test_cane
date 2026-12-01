/* f3_coord (명세 §6.5·§6.6). 설명은 f3_coord.h. 코어1. */
#include "f3_coord.h"

#include <string.h>

#include "align.h"
#include "arb_rules.h"
#include "ble_codec.h"
#include "ble_svc.h"
#include "events.h"
#include "f2_pipe.h"
#include "f3_meas.h"
#include "f4_pipe.h"
#include "f5_compare.h"
#include "f5_ref.h"
#include "log_frame.h"
#include "mathx.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "pi_hw.h"
#include "pi_power.h"
#include "quat.h"
#include "rec.h"
#include "uart_frame.h"
#include "uart_link.h"

/* algo 값 = 계약 값 */
#define SAME(a, b) ((int)(a) == (int)(b))
_Static_assert(SAME(F3M_ST_PI_BOOT, F2ST_PI_BOOT) && SAME(F3M_ST_CAPTURE, F2ST_CAPTURE) && SAME(F3M_ST_COMPUTE, F2ST_COMPUTE),
               "F2_STATUS 단계(§9.4)");
_Static_assert(SAME(F3M_ST_FAIL_MOTION, F2ST_FAIL_MOTION) && SAME(F3M_ST_FAIL_NO_STAIR, F2ST_FAIL_NO_STAIR) &&
                   SAME(F3M_ST_FAIL_DEVICE, F2ST_FAIL_DEVICE) && SAME(F3M_ST_FAIL_AMBIGUOUS, F2ST_FAIL_AMBIGUOUS) &&
                   SAME(F3M_ST_FAIL_FEW_BACK, F2ST_FAIL_FEW_BACK) && SAME(F3M_ST_FAIL_FEW_FWD, F2ST_FAIL_FEW_FWD) &&
                   SAME(F3M_ST_FAIL_CAM, F2ST_FAIL_CAM) && SAME(F3M_ST_FAIL_OFF_AXIS, F2ST_FAIL_OFF_AXIS),
               "F2_STATUS 실패 사유(§9.4)");
_Static_assert(SAME(F3M_RS_OK, RESULT_STATUS_OK) && SAME(F3M_RS_OFF_AXIS, RESULT_STATUS_MAX) && SAME(F3C_STATES, RESULT_STATUS_MAX + 1),
               "RESULT 상태(§9.2)");
_Static_assert(SAME(F3M_EXPO_MAX, POSES_N_MAX), "POSES n 상한(§9.2)");
_Static_assert(SAME(F5_UNIF_OK, 0) && SAME(F5_UNIF_SEVERE, 1) && SAME(F5_UNIF_UNKNOWN, 2), "f3_result 균일성(§9.3)");
_Static_assert(SAME(F5_LEVEL_NONE, F3_LEVEL_NONE), "f3_result 비교 없음(§9.3)");

#define US_PER_MS 1000u
#define H_PER_LSB 1e-4f        /* RESULT h_k 0.1 mm (§9.2) → m */
#define SIG_PER_LSB 1e-5f      /* RESULT σ_h,k 0.01 mm → m */
#define PEND 4                 /* 자세를 기다리는 펄스 칸(배열 크기) */
#define SAT_U8 255u
#define UNIF_NOT_JUDGED 0xFFu
#define RS_NONE 0xFFu

typedef struct {
    uint64_t t, t_first;
} pend_t;

static f3m_t s_m;
static float s_g[3];
static uint8_t s_have_g;
static uint8_t s_req[CAPTURE_REQ_LEN], s_poses[POSES_MAX_LEN], s_res[RESULT_MAX_LEN];
static size_t s_req_len, s_poses_len, s_res_len;
static result_t s_result;
static uint8_t s_f3r[F3_RESULT_LEN];
static uint8_t s_have_f3r;
static pend_t s_pend[PEND];
static uint8_t s_np;
static uint8_t s_level_wait;
static int8_t s_level;
static uint64_t s_level_at;
static uint8_t s_unif;
static int8_t s_lv;
static f3_coord_stats_t s_st;

static void log_evt(uint64_t t, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, EVT_SRC_F3COORD, prev, next, arg);
    rec_put(t, LK_EVT, p, n);
}

static void f2_status(uint64_t now, uint8_t code) {
    log_evt(now, 0, 0, code);   /* 이전·새 0 = F2_STATUS(mode_mgr와 같은 모양) */
    uint8_t b[EVENT_MAX_LEN];
    ble_svc_event(b, event_encode_f2_status(b, (uint32_t)(now / US_PER_MS), code));
}

static void apply(const f3m_out_t *o, uint64_t now);

static void local_fail(uint64_t now) {   /* CAPTURE_REQ를 만들 수 없다(자세·평면 없음): 장치 오류처럼 끝낸다 */
    f3m_out_t o;
    f3m_link_fail(&s_m, now, &o);
    apply(&o, now);
}

static void conj_rotate(const float q[4], const float v[3], float out[3]) {   /* R̂ᵀ v = q* ⊗ v ⊗ q */
    quatf c = {q[0], -q[1], -q[2], -q[3]};
    q_rotate(c, v, out);
}

static int send_req(uint64_t now) {
    f4_ground_t gu, gt;
    f4_pipe_ground(&gu, &gt);
    f3m_chan_t cu = {gu.mode, {gu.m[0], gu.m[1], gu.m[2]}, gu.sig_th, gu.rho, gu.h_ref};
    f3m_chan_t ct = {gt.mode, {gt.m[0], gt.m[1], gt.m[2]}, gt.sig_th, gt.rho, gt.h_ref};
    float mw[3], q[4];
    uint8_t quality = 0;
    int src = f3m_pick_plane(&cu, &ct, mw, &quality);
    int hq = f4_pipe_last_pose(q, 0);
    if (src < 0 || !hq) return 0;
    capture_req_t r;
    r.req_id = s_m.req_id;
    if (s_have_g) {
        float g2 = s_g[0] * s_g[0] + s_g[1] * s_g[1] + s_g[2] * s_g[2];
        float k = 1.0f / mx_sqrtf(g2);   /* g_B = f̄/‖f̄‖ (§6.5 2) */
        for (int i = 0; i < 3; i++) r.g_body[i] = s_g[i] * k;
    } else {   /* [해석] STILL이 없으면 자세의 위쪽 e_z를 몸체로 */
        static const float ez[3] = {0.0f, 0.0f, 1.0f};
        conj_rotate(q, ez, r.g_body);
    }
    conj_rotate(q, mw, r.m_body);   /* m_B = R̂ᵀ m */
    r.m_src = (uint8_t)src;
    r.quality = quality;
    f2_note_t nt;
    int have = f2_pipe_last_note(&nt);
    r.stair_hint = f3m_stair_hint(have, have ? nt.kind : 0u, have ? nt.t : 0u, now);
    s_req_len = capture_req_encode(s_req, &r);
    s_poses_len = s_res_len = 0;
    if (!s_req_len) return 0;
    uart_link_send(UT_CAPTURE_REQ, s_req, s_req_len, now);
    pi_power_busy(now);
    return 1;
}

static void send_poses(const f3m_out_t *o, uint64_t now) {
    pose_t ps[POSES_N_MAX];
    for (int i = 0; i < o->n_poses; i++) {
        ps[i].t_rel_us = o->t_rel_us[i];
        for (int k = 0; k < 4; k++) ps[i].q_wxyz[k] = o->q_rel[i][k];
    }
    s_poses_len = poses_encode(s_poses, s_m.req_id, ps, o->n_poses);
    if (s_poses_len) uart_link_send(UT_POSES, s_poses, s_poses_len, now);
}

static void notify_f3(uint8_t status, int8_t dir, uint8_t unif, int8_t level, uint8_t n) {
    f3_result_t r = {s_m.req_id, status, dir, unif, level, n, pi_power_calib_id8()};
    if (f3_result_encode(s_f3r, &r)) {
        s_have_f3r = 1;
        ble_svc_f3_result(s_f3r, F3_RESULT_LEN);
    }
}

static void result_ok(uint64_t now) {
    f5_step_t st[P_F2_STEPS_MAX];
    int n = s_result.n > P_F2_STEPS_MAX ? P_F2_STEPS_MAX : s_result.n;
    for (int i = 0; i < n; i++) {
        st[i].h = (float)s_result.steps[i].h_0p1mm * H_PER_LSB;
        st[i].sigma = (float)s_result.steps[i].sigma_h_0p01mm * SIG_PER_LSB;
        st[i].flags = s_result.steps[i].flags;
    }
    f5_unif_t u;
    f5_uniformity(st, n, &u);
    /* §6.5 7: 등록 플래그면 등록 후보, 아니면 기준 비교. 균일성 판정·f3_result·결과 부호는 어느 쪽이든 낸다 [해석, §13 #59] */
    int8_t lv = F5_LEVEL_NONE;
    if (f5_ref_reg_armed(now)) {
        if (!f5_ref_register(st, n, &u, now)) f2_status(now, F2ST_FAIL_FEW_STEPS);   /* 0x86 단 수 부족, 플래그 유지 */
    } else {
        f5_ref_t ref;
        if (f5_ref_active(&ref)) lv = f5_compare(&u, &ref);
    }
    s_unif = u.state;
    s_lv = lv;
    notify_f3(RESULT_STATUS_OK, s_result.direction, u.state, lv, u.n);
    arb_post(HP_F2_RESULT, (int32_t)s_result.direction * 3 + (int32_t)u.state);   /* 방향 × 3 + 균일성(haptic_table) */
    if (lv != F5_LEVEL_NONE) {
        s_level_wait = 1;
        s_level = lv;
        s_level_at = now + (uint64_t)P_F4_F2_RESULT_GAP_US;
    }
}

static void count_result(uint8_t rs) {
    int dir = rs == RESULT_STATUS_OK ? s_result.direction : 0;
    int d = dir + 1;
    if (d < 0 || d >= F3C_DIRS || rs >= F3C_STATES) return;
    if (s_st.status_n[d][rs] < SAT_U8) s_st.status_n[d][rs]++;
    s_st.dir_seen |= (uint8_t)(1u << d);
}

static void meas_record(uint64_t now) {
    uint8_t p[LOG_PAYLOAD_MAX];
    size_t n = log_meas_payload(p, s_req, s_req_len, s_poses, s_poses_len, s_res, s_res_len, s_unif, s_lv);
    if (n) rec_put(now, LK_MEAS, p, n);
}

static void apply(const f3m_out_t *o, uint64_t now) {
    if (o->changed) log_evt(now, o->prev, o->next, s_m.req_id);
    if (o->status) f2_status(now, o->status);
    if (o->act & F3M_A_SEND_REQ) {
        if (!send_req(now)) {
            local_fail(now);
            return;
        }
    }
    if (o->act & F3M_A_SEND_POSES) send_poses(o, now);
    if (o->act & F3M_A_SEND_RETRY) {
        uint8_t b[RETRY_LEN] = {s_m.req_id};
        uart_link_send(UT_RETRY, b, sizeof b, now);
        s_poses_len = 0;
    }
    if (o->act & F3M_A_SEND_ABORT) {
        uint8_t b[ABORT_LEN] = {s_m.req_id, o->abort_reason};
        uart_link_send(UT_ABORT, b, sizeof b, now);
    }
    if (o->act & F3M_A_RESULT_OK) result_ok(now);
    if (o->act & F3M_A_PI_IDLE) pi_power_idle(now);
    if (o->act & (F3M_A_DONE | F3M_A_ABORTED)) {
        if (o->result_status != RS_NONE) {
            count_result(o->result_status);
            if (o->result_status != RESULT_STATUS_OK) notify_f3(o->result_status, 0, 0, F3_LEVEL_NONE, 0);
        }
        meas_record(now);
        pi_power_note(now);
        s_np = 0;
    }
    if (o->act & F3M_A_DONE) mode_mgr_event(MDE_MEAS_DONE, now);   /* 마지막에: 모드 전이가 끝난 측정을 보게 */
}

void f3_coord_init(void) {
    f3m_init(&s_m);
    s_have_g = 0;
    s_req_len = s_poses_len = s_res_len = 0;
    s_have_f3r = 0;
    s_np = 0;
    s_level_wait = 0;
    memset(&s_st, 0, sizeof s_st);
}

void f3_coord_start(uint64_t now) {
    s_unif = UNIF_NOT_JUDGED;
    s_lv = F5_LEVEL_NONE;
    s_req_len = s_poses_len = s_res_len = 0;
    s_level_wait = 0;
    int pi = pi_power_request(now);
    f3m_out_t o;
    f3m_start(&s_m, now, pi, &o);
    apply(&o, now);
}

void f3_coord_abort(uint64_t now) {
    f3m_out_t o;
    f3m_abort(&s_m, now, &o);
    apply(&o, now);
}

int f3_coord_accepted(void) { return f3m_accepted(&s_m); }

void f3_coord_still(const c0_msg_t *m) {
    for (int i = 0; i < 3; i++) s_g[i] = m->f[i];
    s_have_g = (m->f[0] * m->f[0] + m->f[1] * m->f[1] + m->f[2] * m->f[2]) > 0.0f;
}

void f3_coord_pi_ready(uint64_t now) {
    f3m_out_t o;
    f3m_pi_ready(&s_m, now, &o);
    apply(&o, now);
}

void f3_coord_pi_down(uint64_t now) {
    f3m_out_t o;
    f3m_pi_down(&s_m, now, &o);
    apply(&o, now);
}

void f3_coord_frame(uint8_t type, const uint8_t *p, size_t n, uint64_t now) {
    f3m_out_t o;
    if (type == UT_RESULT) {
        result_t r;
        if (result_decode(p, n, &r) != UF_OK) {   /* 형식 오류: 버린다(결과 시간 초과가 0x83으로 끝낸다) */
            s_st.n_stale++;
            return;
        }
        if (s_m.state == F3M_RESULT && r.req_id == s_m.req_id) {
            s_result = r;
            s_res_len = n < sizeof s_res ? n : sizeof s_res;
            memcpy(s_res, p, s_res_len);
        }
        f3m_result(&s_m, r.req_id, r.status, now, &o);
        apply(&o, now);
    } else if (type == UT_FAIL) {
        uint8_t req, why;
        if (req_id_decode(p, n, FAIL_LEN, &req, &why) != UF_OK) return;
        f3m_fail(&s_m, req, now, &o);
        apply(&o, now);
    }
    /* CAPTURE_DONE: 기록용(UART_IN 레코드에 원문) */
}

void f3_coord_link_fail(uint8_t type, uint64_t now) {
    s_st.n_link_fail++;
    if (type == UT_HALT) return;   /* HALT는 pi_power가 HALT_TIMEOUT으로 끝낸다 */
    f3m_out_t o;
    f3m_link_fail(&s_m, now, &o);
    apply(&o, now);
}

void f3_coord_pose_done(uint64_t t_pulse, uint8_t res, const float q[4], uint64_t now) {
    s_st.n_pulse++;
    if (res != LOG_ALIGN_OK) s_st.n_pose_drop++;
    f3m_out_t o;
    f3m_pulse(&s_m, t_pulse, res == LOG_ALIGN_OK, q, now, &o);
    apply(&o, now);
}

void f3_coord_poll(uint64_t now) {
    uint64_t t;
    while (pi_hw_pulse_pop(&t)) {
        if (s_np == PEND) {   /* 칸이 참: 가장 오래된 것을 버림 처리(자세 없음) */
            static const float z[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            uint64_t t0 = s_pend[0].t;
            memmove(s_pend, s_pend + 1, sizeof s_pend[0] * (PEND - 1));
            s_np--;
            uint8_t p[LOG_ALIGN_PAYLOAD_LEN];
            size_t n = log_align_payload(p, LOG_ALIGN_ID(LOG_ALIGN_CH_CAPTURE, t0), LOG_ALIGN_OVERFLOW, 0, z, 0);
            rec_put(now, LK_ALIGN, p, n);
            f3_coord_pose_done(t0, LOG_ALIGN_OVERFLOW, z, now);
        }
        s_pend[s_np].t = t;
        s_pend[s_np].t_first = now;
        s_np++;
    }
    while (s_np) {   /* 펄스가 올 때마다 그 즉시 자세(§6.5 3): 링 이력이 노출 간격보다 짧다 */
        pend_t *e = &s_pend[0];
        quatf qq = QUATF_IDENTITY;
        uint16_t ep = 0;
        al_status_t st = al_pose_at(e->t, &qq, &ep);
        uint8_t res;
        if (st == AL_OK) res = LOG_ALIGN_OK;
        else if (st == AL_NOT_READY && now - e->t_first < (uint64_t)P_TIME_ALIGN_WAIT_US) return;   /* I4: 외삽하지 않는다 */
        else res = LOG_ALIGN_DROPPED;
        float q[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        if (res == LOG_ALIGN_OK) {
            q[0] = qq.w;
            q[1] = qq.x;
            q[2] = qq.y;
            q[3] = qq.z;
        }
        uint8_t p[LOG_ALIGN_PAYLOAD_LEN];
        uint16_t wait = (uint16_t)(now - e->t_first > 0xFFFFu ? 0xFFFFu : now - e->t_first);
        size_t n = log_align_payload(p, LOG_ALIGN_ID(LOG_ALIGN_CH_CAPTURE, e->t), res, wait, q, res == LOG_ALIGN_OK ? ep : 0u);
        rec_put(now, LK_ALIGN, p, n);   /* 재생 입력 */
        uint64_t tp = e->t;
        memmove(s_pend, s_pend + 1, sizeof s_pend[0] * (PEND - 1));
        s_np--;
        f3_coord_pose_done(tp, res, q, now);
    }
}

void f3_coord_tick(uint64_t t_tick) {
    f3m_out_t o;
    f3m_tick(&s_m, t_tick, &o);
    apply(&o, t_tick);
    if (s_level_wait && t_tick >= s_level_at) {
        s_level_wait = 0;
        arb_post(HP_F2_LEVEL, s_level);
    }
}

size_t f3_coord_last_result(uint8_t out[F3_RESULT_LEN]) {
    if (!s_have_f3r) return 0;
    memcpy(out, s_f3r, F3_RESULT_LEN);
    return F3_RESULT_LEN;
}

void f3_coord_get_stats(f3_coord_stats_t *out) {
    s_st.state = s_m.state;
    s_st.n_start = s_m.n_start;
    s_st.n_ok = s_m.n_ok;
    s_st.n_fail = s_m.n_fail;
    s_st.n_retake = s_m.n_retake;
    s_st.n_timeout = s_m.n_timeout;
    s_st.n_pulse_extra = s_m.n_extra_pulse;
    *out = s_st;
}
