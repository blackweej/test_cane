/* f2_pipe (명세 §6.2). 설명은 f2_pipe.h. I7: Pi·폰 헤더를 포함하지 않는다. */
#include "f2_pipe.h"

#include "log_frame.h"
#include "out_arb.h"
#include "rec.h"

#define EVT_SRC_F2_UP 5      /* EVT 출처(§10.2) */
#define EVT_SRC_F2_DOWN 6
#define EVT_SRC_F2_AVAIL 7
#define MM_PER_M 1000.0f     /* 단위 정의 */

static uint8_t s_up_st, s_down_st, s_avail = 1, s_have;
static f2_note_t s_note;
static uint32_t s_unav_seq;
static uint8_t s_unav;
static uint32_t s_unav_alerts;   /* metrics 0x05 알림 수 */

void f2_pipe_init(void) {
    s_up_st = s_down_st = 0;
    s_avail = 1;   /* f2_init과 같이 가용에서 시작 */
    s_have = 0;
    s_note = (f2_note_t){0};
    s_unav_seq = 0;
    s_unav = 0;
    s_unav_alerts = 0;
}

static void log_evt(uint64_t now, uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, src, prev, next, arg);
    rec_put(now, LK_EVT, p, n);
}

void f2_pipe_frame(const dp_out_t *o, uint64_t now) {
    if (!o->f2_run) return;   /* 전제(모드 ≠ IDLE, ToF 추정기 ≠ COLD)를 못 맞춘 프레임 */
    const f2_out_t *f = &o->f2;
    int32_t xe_mm = (int32_t)(f->x_e * MM_PER_M);
    if (f->up_st != s_up_st) log_evt(now, EVT_SRC_F2_UP, s_up_st, f->up_st, f->note && f->note_kind == F2K_UP ? xe_mm : 0);
    if (f->down_st != s_down_st)
        log_evt(now, EVT_SRC_F2_DOWN, s_down_st, f->down_st, f->note && f->note_kind != F2K_UP ? xe_mm : 0);
    s_up_st = f->up_st;
    s_down_st = f->down_st;
    if (f->avail != s_avail) log_evt(now, EVT_SRC_F2_AVAIL, s_avail, f->avail, 0);
    s_avail = f->avail;
    if (f->note) {   /* 7단계: NOTE 진입 때 한 번 */
        s_note.kind = f->note_kind;
        s_note.x_e = f->x_e;
        s_note.depth = f->depth;
        s_note.t = now;
        s_note.seq++;
        s_have = 1;
        arb_post(f->note_kind == F2K_UP ? HP_F2_UP : HP_F2_DOWN, f->note_kind);
    }
    if (f->unavail_on) {
        arb_post(HP_F2_UNAVAIL_ON, 0);
        s_unav_alerts++;
    }
    if (f->unavail_off) arb_post(HP_F2_UNAVAIL_OFF, 0);
    if (f->unavail_on || f->unavail_off) {
        s_unav = (uint8_t)(f->unavail_on != 0);
        s_unav_seq++;
    }
}

void f2_pipe_unavail_ev(uint32_t *seq, uint8_t *unavail) {
    *seq = s_unav_seq;
    *unavail = s_unav;
}

int f2_pipe_available(void) { return s_avail != 0u; }

uint32_t f2_pipe_unavail_alerts(void) { return s_unav_alerts; }

int f2_pipe_still_valid(int hp_id) {
    switch (hp_id) {
        case HP_F2_DOWN:
            return s_down_st == 2u;   /* 아직 NOTE */
        case HP_F2_UP:
            return s_up_st == 2u;
        case HP_F2_UNAVAIL_ON:
            return !s_avail;
        case HP_F2_UNAVAIL_OFF:
            return s_avail;
        default:
            return 1;
    }
}

int f2_pipe_last_note(f2_note_t *out) {
    if (!s_have) return 0;
    *out = s_note;
    return 1;
}
