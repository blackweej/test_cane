/* 포인터 구동 판정 (명세 §6.4 "포인터 구동부 — MG996R 서보 + 피드백", 식 6-11). 순수 C11(규칙 13), now를 인자로.
 * 코어1 ptr_drv(out_arb만 부른다, I9)가 피드백 판독마다 부르고, 돌려준 펄스·서보 전원을 하드웨어에 옮긴다.
 * 피드백 = 서보 퍼텐쇼미터 와이퍼의 ADC 원값(2026-12-02 사용자 결정, registry v23). 이름은 '엔코더'를 유지한다.
 *
 *   (식 6-11) 펄스 = PTR.MAP.us_at_zero + PTR.MAP.us_per_deg · θ_cmd   (PTR.PULSE 범위로 자름)
 *             θ_enc = wrap180( PTR.ENC_DIR · PTR.FB_GAIN · (원값 − PTR.ENC_ZERO) )     (원값·영점은 ADC 계수)
 *             서보가 멈춘 뒤 e = θ_cmd − θ_enc, |e| > PTR.ARRIVE_TOL이면 펄스 += us_per_deg · e (최대 PTR.CORR_MAX회)
 *             도착 확인 뒤 PTR.HOLD_PULSE 동안 펄스를 유지하고 끊는다
 *
 * 한 번의 구동
 *   시작    서보 전원을 켜고, 첫 펄스는 지금 엔코더 각으로 낸 뒤(부팅 때 튀지 않게, §6.4) 명령각을 PTR.SLEW로 목표까지 올린다.
 *   걸림    [해석] 명령각이 움직이는 동안: 지난 PTR.STALL.window 동안 명령각은 min_progress 넘게 움직였는데 엔코더는 그보다
 *           덜 움직였으면 걸림. 그리고 언제든 t0 + |Δθ|/v × timeout_factor + timeout_add(v = min(PTR.SPEED, PTR.SLEW))까지
 *           도착하지 못하면 걸림. 걸리면 펄스와 서보 전원을 즉시 끊는다(최종 v3 §2.3, §14.5).
 *           명세 문장 "구동 중 window 동안 진행이 min_progress 미만"을 경사가 끝난 뒤에도 쓰면, 목표 몇 도 앞에서 멈춘
 *           정상 서보(PTR.MAP 오차)가 보정(식 6-11) 전에 걸림이 된다. 그래서 진행 규칙은 경사 동안만, 경사 뒤는 멈춤 → 도착 판정·
 *           보정, 그리고 전체 타임아웃으로 나눴다.
 *           보정 펄스는 명령각을 한 번에 바꾸므로 그 순간 서보는 아직 움직이지 않았다. 진행 규칙은 구동 시작처럼 보정 뒤에도
 *           한 창을 기다린 뒤에만 본다(창이 바뀐 펄스 앞의 표본에서 시작해, 서보가 반응할 시간을 준다).
 *   멈춤    [해석] 경사가 끝나고(또는 보정 펄스를 바꾸고) window가 지난 뒤, 지난 window 동안 엔코더 변화 < min_progress.
 *   도착    멈춤에서 |e| ≤ PTR.ARRIVE_TOL. 보정을 PTR.CORR_MAX회 다 써도 밖이면 PTR.MAP이 틀린 것으로 표시하고 도착처럼 끝낸다.
 *   유지    PTR.HOLD_PULSE 뒤 펄스를 끊고 끝(ACT_END).
 *           서보 전원은 걸림·고장에서만 끈다(쉬는 동안 피드백을 읽어야 한다, 2026-12-02 사용자 결정 안 (나)).
 *           I17 보류의 전원 끊기는 ptr_drv(out_arb가 부른다)가 이 출력 위에 얹는다. 예상 끝(pm_start 반환) = 타임아웃 + HOLD_PULSE라
 *           실제 끝은 예상 끝을 넘지 않는다(ACT_END는 구간을 줄이기만 한다, algo/act_span.c).
 * 쉬는 동안(펄스 없음, 서보 전원 켬)
 *   밀림    [해석] 펄스를 끊은 순간의 엔코더 각(쉼 자리)에서 PTR.HOLD_SLIP 넘게 벗어나면 밀림. 명세는 θ_cmd를 기준으로 적었지만,
 *           보정을 다 쓰고 끝난 경우 쉼 자리가 θ_cmd에서 HOLD_SLIP보다 멀 수 있어 그러면 끝없이 다시 보낸다.
 *           엔코더가 PTR.SLIP_SETTLE 동안 min_progress 안에서 멈출 때까지(손가락을 뗄 때까지) 기다린 뒤 목표로 다시 보낸다.
 *           그동안 쉼 자리로 돌아오면 그냥 쉰다. */
#ifndef CANE_ALGO_PTR_MAP_H
#define CANE_ALGO_PTR_MAP_H

#include <stdint.h>

typedef enum { PM_IDLE = 0, PM_MOVING = 1, PM_HOLD = 2, PM_STALLED = 3, PM_SLIP_WAIT = 4, PM_FAULT = 5 } pm_state_t;

typedef struct {
    float us_per_deg;   /* PTR.MAP.us_per_deg (부호가 서보 방향을 담는다) */
    float us_at_zero;   /* PTR.MAP.us_at_zero */
} pm_map_t;

#define PM_HIST 32   /* 걸림·멈춤 창 이력 칸(배열 크기). PTR.STALL.window/(PM_HIST/2) 간격으로 넣어 창의 두 배를 덮는다 */

typedef struct {
    uint64_t t;
    float cmd, enc;   /* [rad] */
} pm_sample_t;

typedef struct {
    pm_map_t map;
    uint8_t state;
    float target;          /* 목표 θ_cmd [rad] */
    float start;           /* 경사 시작 각 [rad] */
    float cmd;             /* 지금 명령각 [rad] */
    float corr_us;         /* 누적 보정 [µs] */
    uint8_t n_corr;
    uint64_t t0, t_ramp_end, t_settle_from, t_limit, t_hold_end;
    uint64_t t_prog_from;  /* 진행 규칙을 이 시각 + 창부터 본다(구동 시작, 보정 펄스) */
    float rest;            /* 쉼 자리(펄스를 끊은 순간의 엔코더 각) */
    uint8_t have_rest;
    float slip_ref;
    uint64_t t_slip_ref;
    pm_sample_t h[PM_HIST];
    uint8_t h_n, h_w;
    uint32_t n_moves, n_arrive, n_corr_total, n_map_bad, n_stall, n_slip, n_abort;
} pm_t;

typedef struct {
    uint8_t pulse_on;      /* 펄스를 낸다(0이면 끊는다) */
    uint16_t pulse_us;     /* 낼 펄스 폭 [µs] */
    uint8_t power;         /* 서보 전원(GP8): 걸림·고장이 아니면 1(쉬는 동안도, 피드백 판독) */
    uint8_t done;          /* 이번 판독에서 구동이 끝났다: ACT_END(now) */
    uint8_t stalled;       /* 이번 판독에서 걸림: 펄스·전원 즉시 끊음, ACT_END(now), FAULT 0x0B */
    uint8_t resend;        /* 밀림이 가라앉았다: 호출자가 pm_start(target)로 다시 보낸다 */
    uint8_t map_bad;       /* 보정을 다 써도 도착하지 못했다(PTR.MAP 틀림, 로그) */
    uint8_t corrected;     /* 이번 판독에서 보정 펄스를 냈다 */
} pm_out_t;

void pm_init(pm_t *p, const pm_map_t *map);
/* 구동 시작(목표 target [rad], 지금 엔코더 각 enc). 반환: 예상 끝(펄스를 끊을 늦은 상한) = t0 + 타임아웃 + PTR.HOLD_PULSE.
 * 걸림·고장 상태면 시작하지 않고 0. 구동 중에 부르면 지금 엔코더 각에서 새로 시작한다(호출자가 앞 구간을 닫는다) */
uint64_t pm_start(pm_t *p, uint64_t now, float target, float enc);
/* pm_start가 돌려줄 예상 끝(상태를 바꾸지 않는다). 구동 구간을 구동 전에 등록할 때(I9) 쓴다 */
uint64_t pm_expect_end(uint64_t now, float target, float enc);
/* 판독 하나. 구동 중(MOVING·HOLD)이면 PTR.ENC_POLL마다, 아니면 20 ms 틱마다 */
void pm_step(pm_t *p, uint64_t now, float enc, pm_out_t *o);
/* 즉시 멈춤(I17 보류 시작): 펄스를 끊고 쉼(전원은 호출자가 끊는다). 구동 중이었으면 1(호출자가 ACT_END) */
int pm_abort(pm_t *p, float enc);
/* 엔코더 고장(자석 없음, 판독 실패): 펄스·전원 끊고 PM_FAULT. 구동 중이었으면 1 */
int pm_fault(pm_t *p);
int pm_active(const pm_t *p);   /* MOVING 또는 HOLD */

/* (식 6-11) 펄스 [µs] = us_at_zero + us_per_deg·θ[°] + corr_us, PTR.PULSE 범위로 자른다 */
uint16_t pm_pulse_us(const pm_map_t *m, float theta_rad, float corr_us);
/* θ_enc [rad] = wrap180(PTR.ENC_DIR · gain · (raw − zero)). raw·zero = 피드백 ADC 원값(PTR.ENC_BITS 비트, PTR.ENC_ZERO),
 * gain = PTR.FB_GAIN [rad/계수]. 영점·이득이 null이면(규칙 3) 호출자가 부르지 않고 원값만 남긴다 */
float pm_enc_angle(uint16_t raw, float zero_counts, float gain_rad);

#endif
