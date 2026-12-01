/* ptr_drv — 포인터 서보 MG996R + 출력축 자기 엔코더(AS5600급) (명세 §6.4 "포인터 구동부", 식 6-11). 코어1.
 * 판정(경사·도착·보정·걸림·밀림)은 algo/ptr_map.c. 이 파일은 하드웨어와 PTR 레코드만 맡는다:
 *   서보 PWM(PTR.PINS.pwm GP12, PTR.PULSE.freq), 서보 전원(PWR.PINS.servo_en GP8, 하이사이드 스위치),
 *   엔코더(PTR.PINS.enc_bus I²C0 단독, PTR.ENC_I2C_ADDR, PTR.ENC_I2C_HZ).
 * I9: out_arb.c만 부른다(tools/check_owners.py "ptr_drv_*"). 엔코더 판독도 out_arb 문맥(코어1 메인 루프)에서만 한다(§6.4):
 *   구동 중(MOVING·HOLD)에는 PTR.ENC_POLL마다 각만, 쉬는 동안은 SYS.TICK마다 STATUS와 각.
 *
 * 규칙 3: PTR.ENC_ZERO가 null(prov 없음)이면 정면 기준각을 모르므로 구동하지 않는다(NO_ZERO). 엔코더는 계속 읽어 원값각을
 *   PTR 레코드에 남긴다(조립 뒤 정면 지그 T2-0.2, 벤치에서는 손으로 정면에 맞춘 원값각을 레지스트리에 넣는다).
 *   FAULT(PARAM_MISSING)는 fault_mgr_init이 낸다.
 * 엔코더 이상(자석 없음 MD = 0, 또는 PTR.STALL.window 동안 판독 실패): 펄스·전원을 끊고 FAULT로 남는다(세션 동안).
 * 구동 구간(서보): 구간 표(algo/act_span)를 여기에 둔다. out_arb가 ACT_SPAN·ACT_END를 코어0에 보낼 때 같이 적고,
 *   거리 표본의 ptr_active(FR-OUT-06)는 이 표로 정한다. 재생(host/replay)은 이 파일 대신 대역이 로그의 ACT(서보)·PTR
 *   레코드로 같은 표와 상태를 만든다(§12.3 "액추에이터 구간은 ACT").
 * PTR 레코드(§10.2): 구동 중 SYS.TICK마다(50 Hz), 상태가 바뀔 때마다, 쉬는 동안 엔코더가 PTR.STALL.min_progress 넘게
 *   움직이면(SYS.TICK 간격 이하). 상태 바이트 = PTR_ST_* (0–5는 pm_state_t). */
#ifndef CANE_DRV_PTR_DRV_H
#define CANE_DRV_PTR_DRV_H

#include <stdint.h>

#include "ptr_map.h"

/* PTR 레코드 상태(0–5 = pm_state_t) */
enum { PTR_ST_NO_ZERO = 6 };   /* 영점 없음: 구동 안 함, 엔코더각은 원값각 0–360° */

typedef struct {
    uint8_t done;       /* 구동이 끝났다(도착, 보정 소진): ACT_END */
    uint8_t stalled;    /* 걸림(펄스·전원은 이미 끊었다): ACT_END + FAULT 0x0B */
    uint8_t enc_fault;  /* 엔코더 이상(펄스·전원은 이미 끊었다): 구동 중이었으면 ACT_END + FAULT 0x0B */
    uint8_t was_active; /* enc_fault 때 구동 중이었다 */
    uint8_t enc_recover; /* 영점이 없는 동안 잃었던 엔코더가 다시 읽힌다: FAULT 0x0B를 푼다(2026-12-01 사용자 결정) */
    uint8_t resend;     /* 밀림이 가라앉았다: 같은 목표로 다시 구동한다(새 ACT_SPAN) */
    uint8_t map_bad;    /* 보정을 다 써도 도착하지 못했다(PTR.MAP 틀림, 로그) */
} ptr_ev_t;

typedef struct {
    uint32_t moves, arrive, corr, map_bad, stall, slip, abort_n, enc_err, enc_fault;
    uint8_t status;     /* 마지막 STATUS 바이트 */
    uint8_t enc_ok;     /* 마지막 판독이 성공했다(자석 감지 포함) */
    uint8_t why;        /* 마지막 실패 사유 PTR_WHY_* (진단 전용, 판정에 쓰지 않는다) */
    uint8_t bus_clear;  /* 부팅 때 SDA가 낮아 버스를 풀었다(SCL 펄스 수, 0 = 필요 없었다) */
    uint8_t boot_tries; /* 부팅 판독 시도 수 */
} ptr_drv_stats_t;

/* 엔코더 판독 실패 사유(진단): 주소 무응답(배선·전원·주소), 시간 초과(버스 붙잡힘·풀업), 읽기 실패, 자석 없음(STATUS MD = 0) */
enum { PTR_WHY_NONE = 0, PTR_WHY_NAK = 1, PTR_WHY_TIMEOUT = 2, PTR_WHY_READ = 3, PTR_WHY_NO_MAGNET = 4 };

/* 서보 전원 끔, 펄스 없음, I²C0, 엔코더 STATUS·각 읽기. 반환 1 = 구동할 수 있다 */
int ptr_drv_init(uint64_t now);
/* 지금 구동을 시작하면 펄스를 끊을 늦은 상한(pm_expect_end, 지금 엔코더각 기준). 구동할 수 없으면 0 */
uint64_t ptr_drv_expect(float theta_rad, uint64_t now);
/* 구동 시작(ptr_drv_expect로 구간을 먼저 등록한 뒤, I9). 첫 펄스는 지금 엔코더각(§6.4). 반환 1 = 시작 */
int ptr_drv_move(float theta_rad, uint64_t now);
/* 즉시 멈춤(I17 보류 시작, 새 명령으로 바꿀 때): 펄스·전원 끊음. 구동 중이었으면 1 */
int ptr_drv_stop(uint64_t now);
/* 루프마다: 판독할 때가 되면 엔코더를 읽고 ptr_map을 돌려 펄스·전원을 하드웨어에 옮긴다 */
void ptr_drv_poll(uint64_t now, ptr_ev_t *ev);
int ptr_drv_usable(void);      /* 구동할 수 있다(영점 있음, 엔코더 정상, 걸림 없음) */
int ptr_drv_active(void);      /* 구동 중(MOVING·HOLD) */
float ptr_drv_target(void);    /* 마지막 목표 [rad] (밀림 뒤 다시 보낼 때) */
float ptr_drv_angle(void);     /* θ_enc [rad] (영점 없으면 원값각) */
int ptr_drv_state(void);       /* PTR_ST_* */
/* 서보 구동 구간 표(out_arb가 ACT_SPAN·ACT_END와 함께 적는다) */
void ptr_drv_span_open(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now);
void ptr_drv_span_end(uint16_t id, uint64_t t_off);
int ptr_drv_active_at(uint64_t t);   /* t가 서보 구동 구간 안(ptr_active) */
void ptr_drv_get_stats(ptr_drv_stats_t *out);

#endif
