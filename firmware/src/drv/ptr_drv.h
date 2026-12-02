/* ptr_drv — 포인터 서보 MG996R + 서보 퍼텐쇼미터 피드백(GP28 ADC) (명세 §6.4 "포인터 구동부", 식 6-11). 코어1.
 * 피드백은 2026-12-02 사용자 결정으로 AS5600급 자기 엔코더에서 바꿨다(registry v23). 함수·통계 이름은 'enc'를 유지한다.
 * 판정(경사·도착·보정·걸림·밀림)은 algo/ptr_map.c. 이 파일은 하드웨어와 PTR 레코드만 맡는다:
 *   서보 PWM(PTR.PINS.pwm GP12, PTR.PULSE.freq), 서보 전원(PWR.PINS.servo_en GP8, 하이사이드 스위치),
 *   피드백(PTR.PINS.fb_adc GP28, PTR.FB_AVG_N번 평균, PTR.FB_VALID 밖이면 판독 실패).
 * I9: out_arb.c만 부른다(tools/check_owners.py "ptr_drv_*"). 피드백 판독도 out_arb 문맥(코어1 메인 루프)에서만 한다(§6.4):
 *   구동 중(MOVING·HOLD)에는 PTR.ENC_POLL마다, 쉬는 동안은 SYS.TICK마다.
 * 서보 전원(안 (나), 2026-12-02 사용자 결정): 퍼텐쇼미터가 서보 전원으로 돌아 쉬는 동안에도 켜 두고 펄스만 끊는다.
 *   끄는 때는 걸림·피드백 고장(세션 동안)과 I17 보류(ptr_drv_power(0), out_arb). 켠 뒤 PTR.FB_SETTLE 동안은 읽지 않고,
 *   그 뒤 판독이 한 번 성공해야 구동한다(ptr_drv_ready). 전원이 꺼진 동안 읽지 못하는 것은 고장이 아니다.
 *
 * 규칙 3: PTR.ENC_ZERO 또는 PTR.FB_GAIN이 null(prov 없음)이면 정면 기준을 모르므로 구동하지 않는다(NO_ZERO). 피드백은
 *   계속 읽어 ADC 원값을 PTR 레코드 enc 칸에 SYS.LOG_STATS_T마다 남긴다(조립 뒤 정면 지그 T2-0.2: 정면 원값 → PTR.ENC_ZERO,
 *   ±90° 원값 → PTR.FB_GAIN). FAULT(PARAM_MISSING)는 fault_mgr_init이 낸다.
 * 피드백 이상(PTR.STALL.window 동안 판독 실패): 펄스·전원을 끊고 FAULT로 남는다(세션 동안).
 * 구동 구간(서보): 구간 표(algo/act_span)를 여기에 둔다. out_arb가 ACT_SPAN·ACT_END를 코어0에 보낼 때 같이 적고,
 *   거리 표본의 ptr_active(FR-OUT-06)는 이 표로 정한다. 재생(host/replay)은 이 파일 대신 대역이 로그의 ACT(서보)·PTR
 *   레코드로 같은 표와 상태를 만든다(§12.3 "액추에이터 구간은 ACT").
 * PTR 레코드(§10.2): 구동 중 SYS.TICK마다(50 Hz), 상태·전원 허락이 바뀔 때마다, 쉬는 동안 피드백각이 PTR.STALL.min_progress
 *   넘게 움직이면(SYS.TICK 간격 이하), 영점이 없으면 SYS.LOG_STATS_T마다. 상태 바이트 = PTR_ST_* (0–5는 pm_state_t). */
#ifndef CANE_DRV_PTR_DRV_H
#define CANE_DRV_PTR_DRV_H

#include <stdint.h>

#include "ptr_map.h"

/* PTR 레코드 상태(0–5 = pm_state_t) */
enum { PTR_ST_NO_ZERO = 6 };   /* 영점·이득 없음: 구동 안 함, PTR 레코드 enc 칸은 피드백 ADC 원값(계수) */

typedef struct {
    uint8_t done;       /* 구동이 끝났다(도착, 보정 소진): ACT_END */
    uint8_t stalled;    /* 걸림(펄스·전원은 이미 끊었다): ACT_END + FAULT 0x0B */
    uint8_t enc_fault;  /* 피드백 이상(펄스·전원은 이미 끊었다): 구동 중이었으면 ACT_END + FAULT 0x0B */
    uint8_t was_active; /* enc_fault 때 구동 중이었다 */
    uint8_t enc_recover; /* 영점이 없는 동안 잃었던 피드백이 다시 읽힌다: FAULT 0x0B를 푼다(2026-12-01 사용자 결정) */
    uint8_t resend;     /* 밀림이 가라앉았다: 같은 목표로 다시 구동한다(새 ACT_SPAN) */
    uint8_t map_bad;    /* 보정을 다 써도 도착하지 못했다(PTR.MAP 틀림, 로그) */
} ptr_ev_t;

typedef struct {
    uint32_t moves, arrive, corr, map_bad, stall, slip, abort_n, enc_err, enc_fault;
    uint16_t raw;       /* 마지막 피드백 ADC 평균 원값(범위 밖이어도) */
    uint8_t enc_ok;     /* 마지막 판독이 성공했다(PTR.FB_VALID 안) */
    uint8_t why;        /* 마지막 실패 사유 PTR_WHY_* (진단 전용, 판정에 쓰지 않는다) */
    uint8_t power;      /* 지금 서보 전원(GP8) */
    uint8_t boot_tries; /* 부팅 판독 시도 수 */
} ptr_drv_stats_t;

/* 피드백 판독 실패 사유(진단): 원값 < PTR.FB_VALID.raw_min(선 끊김·풀다운·서보 전원 없음), > raw_max(포화·단락) */
enum { PTR_WHY_NONE = 0, PTR_WHY_LOW = 1, PTR_WHY_HIGH = 2 };

/* 펄스 없음, ADC, 서보 전원 켬(부팅 때는 I17 보류가 아니다), PTR.FB_SETTLE 뒤 피드백 읽기. 반환 1 = 구동할 수 있다 */
int ptr_drv_init(uint64_t now);
/* 지금 구동을 시작하면 펄스를 끊을 늦은 상한(pm_expect_end, 지금 엔코더각 기준). 구동할 수 없으면 0 */
uint64_t ptr_drv_expect(float theta_rad, uint64_t now);
/* 구동 시작(ptr_drv_expect로 구간을 먼저 등록한 뒤, I9). 첫 펄스는 지금 엔코더각(§6.4). 반환 1 = 시작 */
int ptr_drv_move(float theta_rad, uint64_t now);
/* 즉시 멈춤(I17 보류 시작): 펄스를 끊음. 서보 전원은 ptr_drv_power가 정한다. 구동 중이었으면 1 */
int ptr_drv_stop(uint64_t now);
/* I17(out_arb): allow = 0이면 서보 전원을 끊고(구동 중이면 멈춤) 피드백을 읽지 않는다. 1이면 다시 켠다(걸림·고장이 아니면) */
void ptr_drv_power(int allow, uint64_t now);
/* 구동을 시작할 수 있다: 전원이 켜져 있고 켠 뒤 피드백이 한 번 읽혔다. 구동할 수 없는 상태(영점 없음·걸림·고장)면 1
 * (기다리지 않고 out_arb가 거절로 센다). 0이면 out_arb가 명령을 들고 있다가 1이 되면 낸다 */
int ptr_drv_ready(void);
/* 루프마다: 판독할 때가 되면 피드백을 읽고 ptr_map을 돌려 펄스·전원을 하드웨어에 옮긴다 */
void ptr_drv_poll(uint64_t now, ptr_ev_t *ev);
int ptr_drv_usable(void);      /* 구동할 수 있다(영점·이득 있음, 피드백 정상, 걸림 없음) */
int ptr_drv_active(void);      /* 구동 중(MOVING·HOLD) */
float ptr_drv_target(void);    /* 마지막 목표 [rad] (밀림 뒤 다시 보낼 때) */
float ptr_drv_angle(void);     /* θ_enc [rad] (영점 없으면 0, 원값은 통계 raw) */
int ptr_drv_state(void);       /* PTR_ST_* */
/* 서보 구동 구간 표(out_arb가 ACT_SPAN·ACT_END와 함께 적는다) */
void ptr_drv_span_open(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now);
void ptr_drv_span_end(uint16_t id, uint64_t t_off);
int ptr_drv_active_at(uint64_t t);   /* t가 서보 구동 구간 안(ptr_active) */
void ptr_drv_get_stats(ptr_drv_stats_t *out);

#endif
