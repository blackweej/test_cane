/* 시스템 모드 전이 규칙 (명세 §5.2 표). 순수 C11(규칙 13), now를 인자로.
 * 모드를 쓰는 것은 mode_mgr.c 하나다(I5): 이 모듈은 다음 모드와 진입 동작을 정해 돌려줄 뿐 상태를 들지 않는다.
 * 재생은 같은 사건 열(CORE·BTN·EVT 레코드)로 같은 전이를 다시 만든다. 사건 0x40 값과 같은 번호를 쓴다(§9.4). */
#ifndef CANE_ALGO_MODE_RULES_H
#define CANE_ALGO_MODE_RULES_H

#include <stdint.h>

typedef enum { MD_BOOT = 0, MD_STOP = 1, MD_WALK = 2, MD_IDLE = 3, MD_ARM = 4, MD_MEAS = 5 } md_mode_t;

typedef enum {
    MDE_INIT_DONE = 1,   /* 초기화 끝(센서, 플래시 캐시 적재) */
    MDE_MOVING,          /* 코어0 MOVING */
    MDE_STILL,           /* 코어0 STILL */
    MDE_BTN_SHORT,       /* 버튼 짧게(< 1 s) */
    MDE_IDLE_WAKE,       /* idle_mon 깨움 */
    MDE_MEAS_DONE,       /* f3_coord 끝(결과·실패) */
    MDE_BAT_SHUTDOWN     /* 배터리 < shutdown */
} md_event_t;

/* 진입 동작 비트(mode_mgr가 실행) */
enum {
    MDA_HINT_STILL = 1u << 0,      /* BOOT → STOP: 폰에 HINT(잠시 멈춰 주세요) */
    MDA_TP_RESET = 1u << 1,        /* STOP → WALK: sweep_tp 반환점 기록 초기화 */
    MDA_ENTER_IDLE = 1u << 2,      /* 두 초음파 LDO 차단, ToF 단발 감시, IMU ODR_IDLE, 포인터 펄스 끔, 킵얼라이브 */
    MDA_LEAVE_IDLE = 1u << 3,      /* 초음파·ToF 연속 재개, IMU 원래 ODR */
    MDA_MEAS_START = 1u << 4,      /* f3_coord 시작, out_arb 포인터 보류(I17) */
    MDA_MEAS_ABORT = 1u << 5,      /* f3_coord 중단(Pi는 켜 둠) */
    MDA_PI_TLAST = 1u << 6,        /* pi_power t_last 갱신 */
    MDA_ARM_STATUS = 1u << 7,      /* F2_STATUS 0x01 (멈춰 주세요) */
    MDA_FAIL_ARM_TIMEOUT = 1u << 8,/* F2_STATUS 0x85 */
    MDA_FAIL_MOVED = 1u << 9,      /* F2_STATUS 0x81 */
    MDA_FAIL_BATTERY = 1u << 10,   /* F2_STATUS 0x84 (배터리 단계가 meas_off 이하) */
    MDA_SHUTDOWN = 1u << 11        /* 종료 절차(§6.8) */
};

typedef struct {
    uint8_t mode;          /* md_mode_t */
    uint64_t t_entered;    /* 지금 모드에 들어온 시각 */
    uint64_t arm_until;    /* ARM 마감 = 진입 + F2.MEAS_ARM_T */
} md_state_t;

typedef struct {
    uint8_t next;          /* 다음 모드(바뀌지 않으면 지금 모드) */
    uint8_t changed;
    uint32_t actions;      /* MDA_* */
} md_out_t;

/* 사건 하나. meas_ok_battery = 배터리 단계가 meas_off보다 위, capture_accepted = f3_coord가 촬영을 수용했다 */
void md_event(const md_state_t *s, int ev, uint64_t now, int meas_ok_battery, int capture_accepted, md_out_t *o);
/* 시간 조건(20 ms 틱): STOP이 SYS.STOP_TO_IDLE 이어지면 IDLE(idle_enabled일 때만), ARM 마감이 지나면 WALK.
 * idle_enabled = 0: IDLE의 깨움 경로(idle_mon)와 전원 절약이 생기기 전에는 IDLE로 가지 않는다(F1을 멈추지 않는 안전 쪽) */
void md_tick(const md_state_t *s, uint64_t now, int idle_enabled, md_out_t *o);
/* mode_mgr.c가 전이를 적용할 때 쓰는 도우미(시각 기록). mode 쓰기는 mode_mgr.c 안 static 함수만 부른다 */
void md_apply(md_state_t *s, const md_out_t *o, uint64_t now);

#endif
