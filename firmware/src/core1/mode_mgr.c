/* mode_mgr (명세 §5.2, I5). 모드 쓰기는 이 파일 안의 static mode_write 하나뿐이다.
 * 진입 동작 중 아직 없는 것:
 *   IDLE: 저율 감시(idle_mon)·센서 전원 절약은 세션 4. 그때까지 STOP → IDLE 전이를 막는다(md_tick idle_enabled = 0).
 *         IDLE로 가면 초음파·ToF가 꺼지는데 깨우는 경로가 없으면 F1이 멈추기 때문이다(안전 쪽).
 *   MEAS: 진입하면 f3_coord_start(세션 3), 수용 전 MOVING이면 f3_coord_abort. 끝은 f3_coord가 MDE_MEAS_DONE으로 알린다.
 *   MODE(0x40)·HINT(0x41)·F2_STATUS(0x13)는 EVT 레코드와 함께 BLE 사건으로도 보낸다(ble_svc, 연결이 없으면 버린다). */
#include "mode_mgr.h"

#include "ble_svc.h"
#include "core_shared.h"
#include "f4_pipe.h"
#include "events.h"   /* F2ST_* (§9.4, 앱 계약) */
#include "f3_coord.h"
#include "pi_power.h"
#include "log_frame.h"
#include "rec.h"

#define EVT_SRC_MODE 1       /* EVT 출처(§10.2). 10 f3_coord는 f3_coord.h */
#define MD_IDLE_ENABLED 0    /* [임시: 세션 4] */

static md_state_t s_md;

static void log_evt(uint64_t now, uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, src, prev, next, arg);
    rec_put(now, LK_EVT, p, n);
}

#define US_PER_MS 1000u   /* 사건 Pico 시각 ms */

static void f2_status(uint64_t now, int code) {
    log_evt(now, EVT_SRC_F3COORD, 0, 0, code);
    uint8_t b[EVENT_MAX_LEN];
    ble_svc_event(b, event_encode_f2_status(b, (uint32_t)(now / US_PER_MS), (uint8_t)code));
}

static void mode_write(const md_out_t *o, uint64_t now) {   /* I5: 유일한 쓰기 */
    uint8_t prev = s_md.mode;
    md_apply(&s_md, o, now);
    if (!o->changed) return;
    log_evt(now, EVT_SRC_MODE, prev, s_md.mode, 0);
    uint8_t b[EVENT_MAX_LEN], m = s_md.mode;
    ble_svc_event(b, event_encode(b, EVT_MODE, (uint32_t)(now / US_PER_MS), &m, 1));
    uint16_t tp_reset = (o->actions & MDA_TP_RESET) ? 1u : 0u;
    c1_cmd_t c = {C1_MODE, s_md.mode, tp_reset, now, now};
    c1_cmd_q_push(&g_c1_cmd_q, &c);   /* 코어0: id = 1이면 반환점 기록 초기화(MDA_TP_RESET) */
    if (tp_reset) f4_pipe_tp_reset();  /* 코어1의 θ_center 반환점 기록도 */
}

static void act(const md_out_t *o, uint64_t now) {
    uint32_t a = o->actions;
#if CANE_CONTRACT_HINT
    if (a & MDA_HINT_STILL) {   /* BOOT → STOP: 잠시 멈춰 주세요(폰이 이때 없으면 ble_svc가 연결 때 다시, COLD일 때) */
        uint8_t b[EVENT_MAX_LEN], h = 1;
        ble_svc_event(b, event_encode(b, EVT_HINT, (uint32_t)(now / US_PER_MS), &h, 1));
    }
#endif
    if (a & MDA_ARM_STATUS) f2_status(now, F2ST_ARM);
    if (a & MDA_FAIL_ARM_TIMEOUT) f2_status(now, F2ST_FAIL_ARM_TIMEOUT);
    if (a & MDA_FAIL_MOVED) f2_status(now, F2ST_FAIL_WALKED);
    if (a & MDA_FAIL_BATTERY) f2_status(now, F2ST_FAIL_BATTERY);
    if (a & MDA_MEAS_ABORT) f3_coord_abort(now);   /* 수용 전 MOVING: Pi에 ABORT, Pi는 켜 둔다 */
    if (a & MDA_PI_TLAST) pi_power_note(now);
    if (a & MDA_MEAS_START) f3_coord_start(now);   /* 마지막에: 바로 끝나면(Pi 비가용) 안에서 MDE_MEAS_DONE */
}

void mode_mgr_init(uint64_t now) {
    s_md.mode = MD_BOOT;
    s_md.t_entered = now;
    s_md.arm_until = 0;
}

void mode_mgr_event(int ev, uint64_t now) {
    md_out_t o;
    md_event(&s_md, ev, now, 1 /* 배터리 단계: 세션 4 */, f3_coord_accepted(), &o);
    mode_write(&o, now);
    act(&o, now);
}

void mode_mgr_tick(uint64_t now) {
    md_out_t o;
    md_tick(&s_md, now, MD_IDLE_ENABLED, &o);
    mode_write(&o, now);
    act(&o, now);
}

int mode_mgr_mode(void) { return s_md.mode; }
