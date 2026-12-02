/* out_arb (명세 §6.7). 설명은 out_arb.h.
 * 구동 구간 등록(I9): 구동 직전에 [t_on, 예상 끝 + IMU.T_SETTLE]을 ACT_SPAN으로 코어0에 보내고 ACT 레코드를 쓴다.
 * 진동은 패턴 길이가 0이면(표에 없는 부호) 구간을 보내지 않는다. 끊거나 멈추면 ACT_END로 실제 끝(+ IMU.T_SETTLE)까지 줄인다.
 * id는 진동·서보를 통틀어 하나의 순번이다(algo/act_span.h). ACT 레코드의 t는 그 레코드를 낸 루프 시각이다
 * (닫는 레코드도: 실제 끝은 페이로드 t_off에 있다. 재생이 루프 순서대로 서보 구간을 다시 만든다, §12.3). */
#include "out_arb.h"

#include "core_shared.h"
#include "f2_pipe.h"
#include "fault_mgr.h"
#include "haptic_patterns.h"
#include "log_frame.h"
#include "mathx.h"
#include "mode_mgr.h"
#include "pi_power.h"
#include "params.h"
#include "ptr_drv.h"
#include "rec.h"

#define RAD_PER_DEG (MX_PI / 180.0f)

static arb_t s_arb;
static uint16_t s_act_id;
static uint8_t s_span_open;    /* 진동 구간 */
static uint16_t s_span_id;
static uint64_t s_span_on;

static arb_ptr_t s_ptr;        /* I17 보류(algo/arb_rules.c) */
static uint8_t s_preq, s_preq_neutral;   /* f1_nav 요청(다음 out_arb_step에서) */
static float s_preq_deg;
static float s_plast_deg;      /* 마지막으로 실행한 명령(밀림 뒤 다시) */
static uint8_t s_plast_neutral, s_plast_have;
static uint8_t s_pspan_open;   /* 서보 구간 */
static uint16_t s_pspan_id;
static uint64_t s_pspan_on;
static uint8_t s_pdefer;       /* 지난 바퀴의 보류 상태(EVT 14) */
static uint8_t s_pwait, s_pwait_neutral;   /* 서보 전원을 다시 켠 뒤 피드백을 기다리는 명령(ptr_drv_ready) */
static float s_pwait_deg;
static out_arb_ptr_stats_t s_pst;

void out_arb_init(void) {
    arb_init(&s_arb);
    arb_ptr_init(&s_ptr);
    s_act_id = 0;
    s_span_open = 0;
    s_span_on = 0;
    s_preq = 0;
    s_plast_have = 0;
    s_pspan_open = 0;
    s_pdefer = 0;
    s_pwait = 0;
    s_pst = (out_arb_ptr_stats_t){0};
}

int out_arb_ptr_init(uint64_t now) {
    int ok = ptr_drv_init(now);
    if (ptr_drv_state() == PM_FAULT) fault_raise(FAULT_POINTER, now);   /* 피드백 범위 밖(§6.4 부팅) */
    return ok;
}

void arb_post(int id, int32_t param) { arb_post_ev(&s_arb, id, param); }

void arb_f1(int active, float x_m, int remind, int pulse) { arb_set_f1(&s_arb, active, x_m, remind, pulse); }

void arb_pointer(float theta_cmd_deg, int neutral) {
    s_preq = 1;   /* 한 바퀴에 둘이 오면 마지막 것 */
    s_preq_deg = theta_cmd_deg;
    s_preq_neutral = (uint8_t)(neutral != 0);
    s_pst.ptr_req++;
}

uint32_t out_arb_dropped(void) { return s_arb.dropped; }

int out_arb_ptr_usable(void) { return ptr_drv_usable(); }

int out_arb_ptr_active(uint64_t t) { return ptr_drv_active_at(t); }

void out_arb_ptr_stats(out_arb_ptr_stats_t *out) {
    *out = s_pst;
    out->ptr_deferred = s_ptr.n_deferred;
    ptr_drv_stats_t d;
    ptr_drv_get_stats(&d);
    out->enc_err = d.enc_err;
    out->enc_ok = d.enc_ok;
    out->enc_why = d.why;
    out->enc_raw = d.raw;
    out->ptr_power = d.power;
    out->enc_boot_tries = d.boot_tries;
    out->ptr_state = (uint8_t)ptr_drv_state();
    out->enc_deg = ptr_drv_angle() / RAD_PER_DEG;
}

/* 재표시 직전 유효성(§6.7 표 "선점되면" 열) */
static int still_valid(int id, int32_t param, void *ctx) {
    (void)ctx;
    switch (id) {
        case HP_FAULT:
        case HP_BOTH_INVALID:
            return fault_active((uint8_t)param);
        case HP_F2_DOWN:
        case HP_F2_UP:
        case HP_F2_UNAVAIL_ON:
        case HP_F2_UNAVAIL_OFF:
            return f2_pipe_still_valid(id);
        default:
            return 1;
    }
}

static void log_vibw(uint64_t t, int id, int32_t param, int cut) {
    uint8_t p[LOG_VIBW_PAYLOAD_LEN];
    size_t n = log_vibw_payload(p, (uint8_t)id, param, (uint8_t)cut);
    rec_put(t, LK_VIBW, p, n);
}

static void log_evt(uint64_t now, uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, src, prev, next, arg);
    rec_put(now, LK_EVT, p, n);
}

/* ACT_SPAN 열기(코어0 + ACT 레코드). 반환: id */
static uint16_t span_open(uint8_t kind, uint64_t t_on, uint64_t t_off) {
    uint16_t id = ++s_act_id;
    c1_cmd_t c = {C1_ACT_SPAN, kind, id, t_on, t_off};
    c1_cmd_q_push(&g_c1_cmd_q, &c);
    uint8_t p[LOG_ACT_PAYLOAD_LEN];
    size_t n = log_act_payload(p, kind, id, t_on, t_off);
    rec_put(t_on, LK_ACT, p, n);
    return id;
}

/* ACT_END: 같은 id를 실제 끝으로 줄인다(코어0은 늘리지 않는다, algo/act_span.c) */
static void span_end(uint8_t kind, uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now) {
    c1_cmd_t c = {C1_ACT_END, kind, id, t_on, t_off};
    c1_cmd_q_push(&g_c1_cmd_q, &c);
    uint8_t p[LOG_ACT_PAYLOAD_LEN];
    size_t n = log_act_payload(p, kind, id, t_on, t_off);
    rec_put(now, LK_ACT, p, n);
}

static void vib_end(uint64_t now) {
    if (!s_span_open) return;
    span_end(LOG_ACT_VIB, s_span_id, s_span_on, now + (uint64_t)P_IMU_T_SETTLE_US, now);
    s_span_open = 0;
}

/* ── 포인터 ── */

/* I17 보류: 모드 MEAS 또는 pi_power BOOT·BUSY(설정으로 끌 수 없다, 규칙 16) */
static int ptr_defer(void) { return mode_mgr_mode() == MD_MEAS || pi_power_defer(); }

static void ptr_close(uint64_t now) {
    if (!s_pspan_open) return;
    uint64_t t_off = now + (uint64_t)P_IMU_T_SETTLE_US;
    ptr_drv_span_end(s_pspan_id, t_off);
    span_end(LOG_ACT_SERVO, s_pspan_id, s_pspan_on, t_off, now);
    s_pst.ptr_on_us += now - s_pspan_on;
    s_pspan_open = 0;
}

static void ptr_exec(float deg, uint8_t neutral, uint64_t now) {
    if (!ptr_drv_ready()) {   /* 서보 전원을 막 켰다(I17 보류가 풀림): 피드백이 설 때까지 이 명령을 든다(ptr_step이 낸다) */
        s_pwait = 1;
        s_pwait_deg = deg;
        s_pwait_neutral = neutral;
        return;
    }
    s_pwait = 0;
    s_plast_deg = deg;
    s_plast_neutral = neutral;
    s_plast_have = 1;
    float rad = deg * RAD_PER_DEG;
    ptr_close(now);   /* 구동 중이면 앞 구간을 지금 닫는다(서보는 지금 엔코더각에서 새로 시작, 전원은 그대로) */
    uint64_t end = ptr_drv_expect(rad, now);
    if (!end) {
        s_pst.ptr_refused++;
        return;
    }
    uint64_t t_off = end + (uint64_t)P_IMU_T_SETTLE_US;
    s_pspan_id = span_open(LOG_ACT_SERVO, now, t_off);   /* 구동 직전에 등록(I9) */
    ptr_drv_span_open(s_pspan_id, now, t_off, now);
    s_pspan_open = 1;
    s_pspan_on = now;
    if (ptr_drv_move(rad, now)) {
        s_pst.ptr_exec++;
    } else {
        ptr_close(now);
        s_pst.ptr_refused++;
    }
}

void out_arb_tick(uint64_t t_tick, uint64_t now) {
    int defer = ptr_defer();
    if (defer != s_pdefer) {
        log_evt(t_tick, EVT_SRC_PTR_DEFER, s_pdefer, (uint8_t)defer, (int32_t)s_ptr.n_deferred);
        s_pdefer = (uint8_t)defer;
    }
    if (defer && ptr_drv_active()) {   /* I17: 보류가 시작되면 바로 멈추고 서보 전원을 끊는다(늦어도 한 틱) */
        ptr_drv_stop(now);
        ptr_close(now);
    }
    ptr_drv_power(!defer, now);   /* I17: 쉬는 동안에도 켜 둔 서보 전원(피드백, 안 (나))을 보류 동안 끊는다 */
    float th;
    uint8_t nt;
    if (s_preq) {
        s_preq = 0;
        if (arb_ptr_request(&s_ptr, s_preq_deg, s_preq_neutral, defer)) ptr_exec(s_preq_deg, s_preq_neutral, now);
    } else if (arb_ptr_poll(&s_ptr, defer, &th, &nt)) {   /* 보류가 풀리면 마지막 명령 한 번 */
        ptr_exec(th, nt, now);
    }
}

static void ptr_step(uint64_t now) {
    int defer = s_pdefer;
    if (defer && ptr_drv_active()) {   /* 틱 사이에 밀림 재전송 등으로 구동이 시작되지 않게 */
        ptr_drv_stop(now);
        ptr_close(now);
    }
    ptr_drv_power(!defer, now);
    ptr_ev_t ev;
    ptr_drv_poll(now, &ev);
    if (s_pwait && !defer && ptr_drv_ready()) ptr_exec(s_pwait_deg, s_pwait_neutral, now);   /* 피드백이 섰다 */
    if (ev.done || ev.stalled || (ev.enc_fault && ev.was_active)) ptr_close(now);
    if (ev.stalled) s_pst.ptr_stall++;
    if (ev.enc_fault) s_pst.ptr_enc_fault++;
    if (ev.stalled || ev.enc_fault) fault_raise(FAULT_POINTER, now);   /* 그 세션 동안 요청을 받지 않는다 */
    if (ev.enc_recover) fault_clear(FAULT_POINTER, now);   /* 영점 없음에서만(ptr_drv): 구동하지 않으니 고정하지 않는다 */
    if (ev.resend && s_plast_have) {   /* 밀림이 가라앉았다: 같은 목표로 다시(보류 중이면 보관) */
        s_pst.ptr_resend++;
        if (arb_ptr_request(&s_ptr, s_plast_deg, s_plast_neutral, defer)) ptr_exec(s_plast_deg, s_plast_neutral, now);
    }
}

void out_arb_step(uint64_t now) {
    arb_cmd_t c;
    arb_step(&s_arb, now, still_valid, 0, &c);
    if (c.stop) {
        hp_stop();   /* 잔진동은 IMU.T_SETTLE이 처리 */
        log_vibw(now, c.cut_id, 0, 1);
        vib_end(now);
    }
    if (c.play) {
        uint32_t len = hp_length(c.id, c.param);
        if (len) {   /* 구동 직전에 등록(I9) */
            s_span_on = now;
            s_span_id = span_open(LOG_ACT_VIB, now, now + len + (uint64_t)P_IMU_T_SETTLE_US);
            s_span_open = 1;
        } else {
            s_span_open = 0;
        }
        hp_play(c.id, c.param);
        log_vibw(now, c.id, c.param, 0);
        arb_started(&s_arb, now, len);
    }
    ptr_step(now);
}
