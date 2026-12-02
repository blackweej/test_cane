/* fault_mgr (명세 §6.8). 설명은 fault_mgr.h */
#include "fault_mgr.h"

#include "ble_svc.h"
#include "log_frame.h"
#include "out_arb.h"
#include "params.h"   /* P_PTR_ENC_ZERO_MISSING·P_PTR_FB_GAIN_MISSING. 빠지면 #if defined가 말없이 거짓이 된다 */
#include "rec.h"
#include "still.h"

#define FLT_CODES 16   /* 코드 0x00–0x0F(배열 크기) */
#define FLT_US_PER_MS 1000u   /* 사건 Pico 시각 ms */

static uint8_t s_active[FLT_CODES];

static void log_evt(uint64_t now, uint8_t code, uint8_t on) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, EVT_SRC_FAULT, (uint8_t)!on, on, code);
    rec_put(now, LK_EVT, p, n);
}

void fault_raise(uint8_t code, uint64_t now) {
    if (code >= FLT_CODES || s_active[code]) return;
    s_active[code] = 1;
    log_evt(now, code, 1);
    /* 명세 §6.8 표: 포인터 걸림의 알림은 FAULT(PTR) → 폰 음성(방향 안내 대신). HP_FAULT("감지 일부 상실")를 울리면 감지가 줄었다고
     * 잘못 알린다 */
    if (code != FAULT_POINTER) arb_post(code == FAULT_ALL_DIST ? HP_BOTH_INVALID : HP_FAULT, code);
    uint8_t b[EVENT_MAX_LEN];
    ble_svc_event(b, event_encode_fault(b, (uint32_t)(now / FLT_US_PER_MS), code));
}

void fault_clear(uint8_t code, uint64_t now) {
    if (code >= FLT_CODES || !s_active[code]) return;
    s_active[code] = 0;
    log_evt(now, code, 0);
}

int fault_active(uint8_t code) { return code < FLT_CODES && s_active[code]; }

void fault_mgr_init(uint64_t now) {
    for (int i = 0; i < FLT_CODES; i++) s_active[i] = 0;
    if (still_th_missing()) fault_raise(FAULT_PARAM_MISSING, now);   /* STILL.TH null: 정지 판정 없이 COLD 유지(규칙 3) */
#if defined(P_PTR_ENC_ZERO_MISSING) || defined(P_PTR_FB_GAIN_MISSING)
    fault_raise(FAULT_PARAM_MISSING, now);   /* PTR.ENC_ZERO·PTR.FB_GAIN null: 포인터를 구동하지 않는다(ptr_drv NO_ZERO, 규칙 3) */
#endif
}

void fault_mgr_health(const f1_health_ev_t *ev, uint64_t now) {
    if (ev->us_on) fault_raise(FAULT_US_LOW, now);
    if (ev->us_off) fault_clear(FAULT_US_LOW, now);
    if (ev->usu_on) fault_raise(FAULT_US_UP, now);
    if (ev->usu_off) fault_clear(FAULT_US_UP, now);
    if (ev->tof_on) fault_raise(FAULT_TOF, now);
    if (ev->tof_off) fault_clear(FAULT_TOF, now);
    if (ev->all_on) fault_raise(FAULT_ALL_DIST, now);
    if (ev->all_off) fault_clear(FAULT_ALL_DIST, now);
}
