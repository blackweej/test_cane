/* Pi 전원 상태기계 (명세 §6.5 pi_power 표, 로직 §6.2). 순수 C11(규칙 13), now를 인자로. 코어1 pi_power.c가 부른다.
 *
 *   OFF   기동 요청                      → BOOT   EN on (out_arb는 BOOT 동안 포인터 보류, I17)
 *   BOOT  살아있음 high + UART READY      → READY  READY의 버전·calib_id·파라미터 판 보관, t_last ← now
 *   BOOT  상한(F2.MEAS_TIMEOUT.ready_factor × PI.T_BOOT) 초과 → FAULT  EN off, 실패 수 + 1
 *   FAULT PI.FAULT_RETRY 경과 + 첫 실패   → BOOT   EN on
 *   FAULT 두 번째 실패                   → FAULT(세션 고정): F2 측정 비가용, FAULT(PI)
 *   READY CAPTURE_REQ(pp_busy)          → BUSY
 *   BUSY  RESULT·FAIL·타임아웃(pp_idle)  → READY  t_last ← now
 *   READY halt 규칙                      → HALT   UART HALT
 *   HALT  살아있음 low                    → OFF    EN off
 *   HALT  PI.HALT_TIMEOUT 초과            → OFF    강제 EN off(로그)
 * halt 규칙: t_last = max(마지막 측정, 마지막 F2 예고). WALK이고 now − t_last > PI.T_BE, STOP·IDLE이고 > PI.IDLE_HALT.
 *   ARM·MEAS·BOOT에서는 halt하지 않는다. BOOT·BUSY 중의 halt는 READY까지 미뤄진다(상태가 READY일 때만 본다).
 * [해석] 표에 없는 것
 *   - HALT 중 기동 요청은 보관했다가 OFF가 되면 BOOT로 간다. FAULT(재시도 대기) 중 요청은 재시도가 처리한다.
 *   - READY·BUSY에서 살아있음이 low로 떨어지면(Pi가 스스로 꺼짐·멈춤) 실패로 보고 FAULT(EN off, 실패 수 + 1).
 *   - BOOT에서 살아있음보다 READY가 먼저 오면 READY를 기억하고 살아있음 high에서 READY로 간다.
 *   - 투기적 기동(F2 예고로 미리 켜기)은 조건이 명세에 없어 하지 않는다 [미결]: 기동은 측정 요청으로만.
 * 출력은 pp_out_t: EN 핀, HALT 송신, 상태 전이(EVT 9), FAULT(PI) 올림. */
#ifndef CANE_ALGO_PI_PWR_H
#define CANE_ALGO_PI_PWR_H

#include <stdint.h>

typedef enum { PP_OFF = 0, PP_BOOT = 1, PP_READY = 2, PP_BUSY = 3, PP_HALT = 4, PP_FAULT = 5 } pp_state_t;

typedef struct {
    uint8_t state;
    uint64_t t_state;      /* 지금 상태에 들어온 시각 */
    uint64_t t_last;       /* 마지막 측정·F2 예고(halt 규칙) */
    uint8_t alive;         /* GP14 마지막 값 */
    uint8_t ready_seen;    /* BOOT 중 READY를 받았다 */
    uint8_t want;          /* 보관한 기동 요청 */
    uint8_t fails;         /* 이번 세션의 기동 실패 수 */
    uint8_t locked;        /* FAULT 세션 고정 */
    uint16_t sw_version, params_version;
    uint32_t calib_id;
    uint32_t boots, ready_n, halts, forced_off, faults;
} pp_t;

typedef struct {
    uint8_t changed, prev, next;
    uint8_t en;            /* 이 사건 뒤 EN 핀(GP13) */
    uint8_t send_halt;     /* UART HALT를 보낸다 */
    uint8_t forced;        /* HALT 시간 초과로 강제 차단했다 */
    uint8_t raise_fault;   /* FAULT(PI)를 올린다(세션 고정, 한 번) */
} pp_out_t;

void pp_init(pp_t *p, uint64_t now);
/* 측정 기동 요청. 반환 1 = 이미 READY·BUSY, 0 = 기동 중이거나 보관(기다림), −1 = 세션 고정 FAULT(비가용) */
int pp_request(pp_t *p, uint64_t now, pp_out_t *o);
void pp_alive(pp_t *p, int level, uint64_t now, pp_out_t *o);
void pp_ready(pp_t *p, uint16_t sw, uint32_t calib_id, uint16_t params_version, uint64_t now, pp_out_t *o);
/* READY → BUSY (CAPTURE_REQ를 보냄). READY가 아니면 0 */
int pp_busy(pp_t *p, uint64_t now, pp_out_t *o);
/* BUSY → READY (측정 끝: RESULT·FAIL·타임아웃·중단) */
void pp_idle(pp_t *p, uint64_t now, pp_out_t *o);
/* F2 예고: t_last ← max(t_last, now) */
void pp_note(pp_t *p, uint64_t now);
/* 20 ms 틱: 시간 조건(BOOT 상한, FAULT 재시도, halt 규칙, HALT 상한). mode = md_mode_t */
void pp_tick(pp_t *p, uint64_t now, int mode, pp_out_t *o);
/* 포인터 보류(I17)에 넣는 상태: BOOT·BUSY */
int pp_defer(const pp_t *p);
int pp_en(const pp_t *p);

#endif
