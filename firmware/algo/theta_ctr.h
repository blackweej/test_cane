/* 진행 방위 θ_center (명세 §6.4 표, 로직 §5.2). 순수 C11(규칙 13), now를 인자로. 코어1.
 * F2 감지(tof_cols 세계 열 묶기, §6.2 0단계)와 F3(f1_nav, 세션 2)가 같은 값을 읽는다. f2_pipe는 f1_nav를 포함할 수 없으므로(I7)
 * 이 상태는 거리 사건 처리(dist_pipe)가 들고, f1_nav는 읽기만 한다.
 *
 *   WALK, 반환점 있음                 마지막 두 반환점 ψ의 원형 평균
 *   WALK, F3.NO_TP_T 동안 반환점 없음  ψ의 1차 저역통과, τ = F3.LPF_TAU.walk_no_tp
 *   STOP(그 밖의 IDLE 아닌 모드)       ψ의 저역통과, τ = F3.LPF_TAU.stop
 *   IDLE                              마지막 값 유지
 * 원형 평균과 저역통과는 단위벡터(sin, cos) 공간에서 한다.
 *
 * [제안] ψ 관측은 ToF 사건마다 그 표본의 자세 q에서 계산한다(식 4-7의 축 규칙, thc_heading). 요 상태 슬롯을 읽지 않는 이유:
 * 재생이 ALIGN 레코드의 자세만으로 같은 θ_center를 다시 만들게 하려고(§12.3). 관측 간격은 ToF 주기(약 67 ms)다.
 * [해석] 저역통과 계수 α = 1 − exp(−Δt/τ). "반환점 있음"은 반환점이 둘 이상이고 마지막 것이 F3.NO_TP_T 안일 때.
 * 원형 평균으로 정한 동안에는 저역통과 상태를 그 값으로 맞춰, 저역통과로 넘어갈 때 θ가 튀지 않게 한다. */
#ifndef CANE_ALGO_THETA_CTR_H
#define CANE_ALGO_THETA_CTR_H

#include <stdint.h>

#include "quat.h"

typedef struct {
    float tp_s[2], tp_c[2];   /* 마지막 두 반환점 ψ의 단위벡터 ([0]이 최근) */
    uint8_t n_tp;
    uint64_t t_tp;            /* 마지막 반환점 시각 */
    float s, c;               /* 저역통과 상태 */
    uint8_t have;             /* θ가 정해졌다 */
    uint64_t t_last;
    float theta;              /* [rad], [0, 2π) */
} thc_t;

void thc_init(thc_t *h);
/* STOP → WALK 등(MDA_TP_RESET): 반환점 기록만 지운다 */
void thc_reset_tp(thc_t *h);
/* TURN 사건(코어0 반환점) */
void thc_turn(thc_t *h, uint64_t t, float psi);
/* ψ 관측 하나. walk = 모드 WALK, idle = 모드 IDLE */
void thc_update(thc_t *h, uint64_t t, float psi, int walk, int idle);
/* (식 4-7) 지팡이 축 방위 ψ = heading(q ⊗ e_shaft ⊗ q*), 축이 거의 연직이면 손잡이 전방 축. [0, 2π) */
float thc_heading(quatf q);

#endif
