/* host/replay 대역: 펌웨어에서 하드웨어에 닿는 함수만 바꾼다. 판정 코드는 펌웨어 소스 그대로다(replay.h). */
#include <string.h>

#include "act_span.h"
#include "align.h"
#include "ble_svc.h"
#include "log_frame.h"
#include "params.h"
#include "ptr_drv.h"
#include "rec.h"
#include "replay.h"
#include "vib_gpio.h"

static FILE *s_out;
static al_status_t s_st = AL_DROPPED;
static quatf s_q = {1.0f, 0.0f, 0.0f, 0.0f};
static uint16_t s_ep;
static stub_pose_fn s_fn;
static void *s_ctx;

void stub_set_pose_fn(stub_pose_fn fn, void *ctx) {
    s_fn = fn;
    s_ctx = ctx;
}

void stub_set_out(FILE *f) { s_out = f; }

void stub_set_pose(int status, const float q[4], uint16_t epoch) {
    s_st = (al_status_t)status;
    s_q = (quatf){q[0], q[1], q[2], q[3]};
    s_ep = epoch;
}

/* ── rec.h: 레코드를 프레임으로 출력 파일에 ── */
void rec_init(void) {}

int rec_put(uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len) {
    if (!s_out) return 0;
    uint8_t f[LOG_FRAME_MAX];
    size_t n = log_frame_encode(f, t_us, kind, payload, len);
    return n && fwrite(f, 1, n, s_out) == n;
}

int rec_put_imu(uint64_t t_us, const uint8_t *payload, size_t len) { return rec_put(t_us, LK_IMU, payload, len); }
void rec_pump(void) {}
int rec_host_connected(void) { return 1; }
int rec_take_connect_event(void) { return 0; }
void rec_get_stats(rec_stats_t *out) { memset(out, 0, sizeof *out); }

/* ── align.h: 기록된 결과·자세 ── */
al_status_t al_pose_at(uint64_t t_s, quatf *q, uint16_t *epoch) {
    if (s_fn) {
        float v[4];
        int st = s_fn(t_s, v, epoch, s_ctx);
        *q = (quatf){v[0], v[1], v[2], v[3]};
        return (al_status_t)st;
    }
    *q = s_q;
    *epoch = s_ep;
    return s_st;
}

/* ── vib_gpio.h: 구동 없음(구간·VIBW 레코드는 out_arb가 그대로 낸다) ── */
int vib_gpio_init(void) { return 1; }
void vib_gpio_play(const uint32_t *seg, int n) {
    (void)seg;
    (void)n;
}
void vib_gpio_stop(void) {}

/* ── ble_svc.h: 송신 없음(사건은 EVT 레코드로 비교한다) ── */
void ble_svc_event(const uint8_t *ev, size_t len) {
    (void)ev;
    (void)len;
}

/* ── ptr_drv.h: 로그의 PTR·ACT(서보) 레코드로 만든 상태(§12.3 "액추에이터 구간은 ACT") ──
 * 하드웨어 결과(엔코더로 정한 도착·걸림·고장)는 실기 로그의 PTR 상태로, 서보 구동 구간(ptr_active)은 ACT(서보)로 받는다.
 * 재생의 out_arb가 내는 서보 ACT는 이 표에 넣지 않는다(실기 구간이 기준). */
static as_tab_t s_pspan;
static uint8_t s_pst = PM_IDLE, s_pactive, s_pend_stall, s_pend_fault, s_pend_recover, s_pdev;

void stub_ptr_reset(void) {
    as_init(&s_pspan);
    s_pst = PM_IDLE;
    s_pactive = s_pend_stall = s_pend_fault = s_pend_recover = s_pdev = 0;
}

/* 자기 시험의 실기 흉내: 구간을 실제 ptr_drv처럼 out_arb의 호출로 적는다(재생은 로그의 ACT로) */
void stub_ptr_device(int on) { s_pdev = (uint8_t)(on != 0); }

void stub_ptr_state(uint8_t st) {
    if (st == PM_STALLED && s_pst != PM_STALLED) s_pend_stall = 1;
    if (st == PM_FAULT && s_pst != PM_FAULT) s_pend_fault = 1;
    if (st == PTR_ST_NO_ZERO && s_pst == PM_FAULT) s_pend_recover = 1;   /* 영점 없음에서 엔코더가 다시 읽힘(ptr_drv) */
    s_pst = st;
}

void stub_ptr_span(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now) {
    if (as_end(&s_pspan, id, t_off) == AS_END_NONE)   /* 처음 보는 id = 여는 레코드, 그다음 = 닫는 레코드 */
        as_open(&s_pspan, id, t_on, t_off, now, 2ull * (uint64_t)P_STILL_WIN_US);
}

int ptr_drv_init(uint64_t now) {
    (void)now;
    s_pend_stall = s_pend_fault = s_pend_recover = 0;   /* 부팅 때의 고장은 out_arb_ptr_init이 상태로 직접 본다 */
    return ptr_drv_usable();
}

int ptr_drv_usable(void) { return s_pst != PTR_ST_NO_ZERO && s_pst != PM_STALLED && s_pst != PM_FAULT; }
int ptr_drv_active(void) { return s_pactive; }
float ptr_drv_target(void) { return 0.0f; }
float ptr_drv_angle(void) { return 0.0f; }
int ptr_drv_state(void) { return s_pst; }

uint64_t ptr_drv_expect(float theta_rad, uint64_t now) {
    (void)theta_rad;
    return ptr_drv_usable() ? now + (uint64_t)P_PTR_HOLD_PULSE_US : 0;   /* 재생의 서보 ACT는 비교하지 않는다 */
}

int ptr_drv_move(float theta_rad, uint64_t now) {
    (void)theta_rad;
    (void)now;
    if (!ptr_drv_usable()) return 0;
    s_pactive = 1;
    return 1;
}

int ptr_drv_stop(uint64_t now) {
    (void)now;
    int was = s_pactive;
    s_pactive = 0;
    return was;
}

/* 서보 전원(I17)·피드백 대기: 재생의 서보 ACT는 비교하지 않으므로 대기 없이 바로 낸다(실기는 PTR.FB_SETTLE 뒤) */
void ptr_drv_power(int allow, uint64_t now) {
    (void)now;
    if (!allow) s_pactive = 0;
}

int ptr_drv_ready(void) { return 1; }

void ptr_drv_poll(uint64_t now, ptr_ev_t *ev) {
    (void)now;
    memset(ev, 0, sizeof *ev);
    if (s_pend_stall) {
        s_pend_stall = 0;
        ev->stalled = 1;
        s_pactive = 0;
    }
    if (s_pend_fault) {
        s_pend_fault = 0;
        ev->enc_fault = 1;
        ev->was_active = s_pactive;
        s_pactive = 0;
    }
    if (s_pend_recover) {
        s_pend_recover = 0;
        ev->enc_recover = 1;
    }
}

void ptr_drv_span_open(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now) {
    if (s_pdev) as_open(&s_pspan, id, t_on, t_off, now, 2ull * (uint64_t)P_STILL_WIN_US);
}

void ptr_drv_span_end(uint16_t id, uint64_t t_off) {
    if (s_pdev) (void)as_end(&s_pspan, id, t_off);
}

int ptr_drv_active_at(uint64_t t) { return as_in(&s_pspan, t); }

void ptr_drv_get_stats(ptr_drv_stats_t *out) { memset(out, 0, sizeof *out); }

/* ── Pi 하드웨어 대역(pi_hw.h) ── */
#include "pi_hw.h"

static uint8_t s_ufeed[LOG_PAYLOAD_MAX];
static size_t s_ufeed_n, s_ufeed_i;
static int s_alive;
static uint32_t s_utx;
static uint8_t s_utx_type, s_utx_seq;
static uint64_t s_pq[8];
static int s_pq_n;

void stub_pi_reset(void) {
    s_ufeed_n = s_ufeed_i = 0;
    s_alive = 0;
    s_utx = 0;
    s_pq_n = 0;
}
void stub_pulse_push(uint64_t t) {
    if (s_pq_n < 8) s_pq[s_pq_n++] = t;
}
uint32_t stub_uart_last_tx(uint8_t *type, uint8_t *seq) {
    *type = s_utx_type;
    *seq = s_utx_seq;
    return s_utx;
}
void stub_uart_feed(const uint8_t *b, size_t n) {
    if (n > sizeof s_ufeed) n = sizeof s_ufeed;
    memcpy(s_ufeed, b, n);
    s_ufeed_n = n;
    s_ufeed_i = 0;
}
void stub_pi_alive(int level) { s_alive = level != 0; }
uint32_t stub_uart_tx_count(void) { return s_utx; }

void pi_hw_init(void) {}
void pi_hw_en(int on) { (void)on; }
int pi_hw_alive(void) { return s_alive; }
int pi_hw_pulse_pop(uint64_t *t) {   /* 재생은 ALIGN 채널 3 레코드로 펄스를 넣는다(자기 시험의 실기 흉내만 stub_pulse_push) */
    if (!s_pq_n) return 0;
    *t = s_pq[0];
    for (int i = 1; i < s_pq_n; i++) s_pq[i - 1] = s_pq[i];
    s_pq_n--;
    return 1;
}
size_t pi_hw_uart_read(uint8_t *buf, size_t cap) {
    size_t n = s_ufeed_n - s_ufeed_i;
    if (n > cap) n = cap;
    memcpy(buf, s_ufeed + s_ufeed_i, n);
    s_ufeed_i += n;
    return n;
}
void pi_hw_uart_write(const uint8_t *buf, size_t n) {
    if (n >= 4) {
        s_utx_type = buf[2];
        s_utx_seq = buf[3];
    }
    s_utx++;
}
uint32_t pi_hw_pulse_dropped(void) { return 0; }

void ble_svc_f3_result(const uint8_t *v, size_t len) {
    (void)v;
    (void)len;
}
void ble_svc_reg_candidate(const uint8_t *v, size_t len) {   /* 후보는 EVT 출처 17로 비교한다 */
    (void)v;
    (void)len;
}
void ble_svc_sync_ack(const uint8_t *v, size_t len) {
    (void)v;
    (void)len;
}
