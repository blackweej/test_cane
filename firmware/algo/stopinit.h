/* 정지 초기화 (명세 §4.5): ① 바이어스 게이트(식 4-3·4-5)와 연속 일치 규칙(정지당 한 표), ② 중력 재정렬(식 4-6).
 * 코어0(stop_init)이 STILL 진입 때와 정지가 이어지는 동안 STILL.REAPPLY_T마다 부른다. 순수 C11(규칙 13), ALGO_RAM(규칙 5).
 * 코어0은 64비트 정수↔float 변환(libgcc, 플래시)을 쓰지 않으므로 경과 시간은 µs를 32비트로 묶어서(71분 상한) 바꾼다. */
#ifndef CANE_ALGO_STOPINIT_H
#define CANE_ALGO_STOPINIT_H

#include <stdint.h>

#include "quat.h"

#define SI_AGREE_MAX 8   /* 연속 일치 규칙이 보관하는 거부 후보 수(배열 크기). STILL.BIAS_AGREE ≤ 이것 */

typedef struct {
    float b[3];          /* b̂_stop [rad/s] (식 4-3: 다음 정지까지 그대로 쓴다) */
    float L;             /* 기존 추정의 가중치 = 누적 정지 길이 [s], STILL.BIAS_WMAX에서 자름 */
    uint64_t t_accept;   /* 마지막으로 바이어스를 받은 시각 */
    uint8_t have;        /* 첫 정지를 지났다 */
    float rej[SI_AGREE_MAX][3];
    uint8_t n_rej;       /* 표 수(거부된 정지마다 하나, 마지막 칸이 가장 새 정지) */
    uint8_t open;        /* 지금 정지의 표가 rej의 마지막 칸에 있다(재적용은 그 칸을 덮어쓴다) */
    uint8_t had_stop;    /* 끝난 정지가 있다 */
    uint64_t t_stop_end; /* 앞 정지가 끝난 시각 */
} si_t;

enum {
    SI_ACCEPT = 1,   /* 게이트 통과: 정지 길이 가중 평균 */
    SI_FIRST = 2,    /* 첫 정지: 게이트 없이 받음 */
    SI_AGREE = 4,    /* 서로 다른 STILL.BIAS_AGREE번 연속 정지의 표가 일치: 마지막 후보로 바꿈 */
    SI_REJECT = 8,   /* 거부(정지 중 느린 회전 의심). 로그 */
    SI_B0_BIG = 16   /* 첫 정지 바이어스가 IMU.GYRO_B0_MAX 밖(IMU 고장 의심, 로그만) */
};

void si_init(si_t *s);
/* 정지 하나에 표 하나(명세 §4.5 연속 일치 규칙). STILL 진입 때(si_bias 앞) / 정지가 깨질 때 부른다.
 * 앞 정지가 끝난 뒤 STILL.BIAS_VOTE_GAP 안에 다시 시작한 정지는 같은 정지다(회전 중 STILL이 깜빡여도 표는 하나) */
void si_stop_begin(si_t *s, uint64_t now);
void si_stop_end(si_t *s, uint64_t now);
/* (식 4-5) 축마다 |b_c − b_p| ≤ k·σ_b̂ + abs + D·Δt,  σ_b̂ = N_g/√T_still,  Δt = now − t_accept.
 * b_c = 정지 구간 ω̃ 평균 [rad/s], T_still = 유효 정지 길이 [s]. 반환: SI_* 비트 */
int si_bias(si_t *s, const float bc[3], float T_still, uint64_t now);
/* (식 4-6) v = q ⊗ (f̄/‖f̄‖) ⊗ q*,  q_C = normalize(1 + v_z, v_y, −v_x, 0).
 * v_z ≤ STILL.FLIP_VZ(뒤집힘)이면 0을 돌려주고 qc를 건드리지 않는다. 호출자가 q ← q_C ⊗ q, epoch++ */
int si_gravity(quatf q, const float f_mean[3], quatf *qc);

#endif
