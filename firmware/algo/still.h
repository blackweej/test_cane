/* 정지 통계 (명세 §4.4, 식 4-4). 코어0(still_det)이 FIFO 한 묶음마다 부른다. 순수 C11(규칙 13), ALGO_RAM(규칙 5).
 *
 *   (식 4-4)  Λ = (1/W′) Σ_{k∈V} [ ‖f_k − g·â‖²/σ_f² + ‖ω̃_k − b̂_g‖²/σ_ω² ],   â = Σf_k/‖Σf_k‖
 *
 * V = 최근 2·STILL.WIN 안에서 구동 구간(ACT_SPAN + IMU.T_SETTLE)에 들지 않은 표본, W′ = |V|.
 * STILL 조건: W′ ≥ STILL.WIN·ODR 이고 Λ < STILL.TH. STILL.TH가 레지스트리에서 null이면 STILL을 선언하지 않는다(규칙 3).
 *
 * 계산 방식 [구현]: 명세의 합 형태 S_ff − 2g‖S_f‖ + W′g²는 float32에서 상쇄 오차가 결과의 10 % 안팎이라(코어0은 double을
 * 쓰지 않는다: 플래시 함수) 같은 값을 중심화 형태로 낸다.
 *   Σ‖f − gâ‖² = M2 + W′(‖f̄‖ − g)²,   M2 = Σ‖f − f̄‖²,  f̄ = S_f/W′   (교차항은 Σ(f − f̄) = 0이라 사라진다)
 * 묶음 안은 Welford, 묶음끼리는 Chan의 병합식으로 M2를 쌓는다. g = G_STD(단위 정의 상수). */
#ifndef CANE_ALGO_STILL_H
#define CANE_ALGO_STILL_H

#include <stdint.h>

#define STILL_BLOCKS 128   /* 묶음 고리(배열 크기). 2·STILL.WIN 동안의 묶음 수보다 커야 한다(still.c 정적 단언) */

typedef struct {
    uint64_t t_end;   /* 묶음의 마지막 표본 시각(Pico) */
    uint32_t n;       /* 유효 표본 수 */
    float mf[3];      /* 유효 표본 f 평균 [m/s²] */
    float m2f;        /* Σ‖f − mf‖² */
    float sww;        /* Σ‖ω̃ − b̂_g‖² [(rad/s)²] */
    float mw[3];      /* ω̃ 평균 [rad/s] (바이어스 후보 b_c) */
} still_blk_t;

typedef struct {
    still_blk_t b[STILL_BLOCKS];
    uint16_t head, n;
    still_blk_t cur;  /* 쌓는 중인 묶음 */
} still_t;

typedef struct {
    uint32_t w;          /* W′ */
    float lambda;        /* Λ (W′ = 0이면 0) */
    float f_mean[3];     /* f̄ (몸체) */
    float w_mean[3];     /* ω̃ 평균 = 바이어스 후보 */
    uint8_t still;       /* STILL 조건 */
} still_stat_t;

void still_init(still_t *s);
/* 표본 하나. f [m/s²], w = ω̃ [rad/s], bias = b̂_g. valid = 구동 구간 밖 */
void still_sample(still_t *s, const float f[3], const float w[3], const float bias[3], int valid);
/* 묶음 닫기(FIFO 판독 하나의 끝). 유효 표본이 없으면 버린다 */
void still_block(still_t *s, uint64_t t_end);
/* 묶음 하나를 누적치에 병합한다(Chan). 창 합과 stop_init의 누적 창이 같이 쓴다 */
void still_merge(still_blk_t *acc, const still_blk_t *b);
/* 누적치 하나로 Λ와 STILL 조건(w_min = STILL.WIN × 지금 ODR) */
void still_stat_of(const still_blk_t *acc, uint32_t w_min, still_stat_t *out);
/* (now − win_us, now]에 끝난 묶음의 합으로 Λ와 STILL 조건 */
void still_eval(const still_t *s, uint64_t now, uint64_t win_us, uint32_t w_min, still_stat_t *out);
/* 같은 창의 누적치(stop_init이 정지 진입 때 누적 창의 출발점으로 쓴다) */
void still_window(const still_t *s, uint64_t now, uint64_t win_us, still_blk_t *acc);
/* 가장 최근에 닫힌 묶음(없으면 0) */
const still_blk_t *still_last_block(const still_t *s);
/* STILL.TH가 레지스트리에서 null인가(부팅 때 FAULT(PARAM_MISSING) 한 번) */
int still_th_missing(void);

#endif
