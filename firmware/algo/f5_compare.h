/* F2 균일성 3상태와 기준 비교 (명세 §6.6, 식 6-7·6-8). 순수 C11(규칙 13). 코어1(f3_coord가 RESULT OK마다 부른다).
 * Pi는 단마다 h_k·σ_h,k·플래그까지만 내고, 판정은 여기서 한다(최종 v3 §5.2.4). 문턱은 레지스트리 F2.UNIF_*·F2.CMP_TAU.
 *
 * 쓸 수 있는 단: 플래그가 없거나 FIRST_FROM_IMU만 선 단(§6.6 표). EDGE_MIX·GAP2·FAR는 균일성·비교에서 뺀다.
 * 중앙값: n이 짝수면 가운데 두 값의 평균, σ_med = √((σ_a² + σ_b²)/4) [제안, §6.6]. 같은 h면 입력 순서로 정렬한다(결정적). */
#ifndef CANE_ALGO_F5_COMPARE_H
#define CANE_ALGO_F5_COMPARE_H

#include <stdint.h>

#include "params.h"

/* RESULT 단별 플래그(§9.2) */
enum { F5_FLAG_EDGE_MIX = 1u << 0, F5_FLAG_GAP2 = 1u << 1, F5_FLAG_FAR = 1u << 2, F5_FLAG_FIRST_FROM_IMU = 1u << 3 };
/* 균일성(f3_result 바이트 3) */
enum { F5_UNIF_OK = 0, F5_UNIF_SEVERE = 1, F5_UNIF_UNKNOWN = 2 };
#define F5_LEVEL_NONE (-128)   /* 비교 없음(f3_result 0x80) */

typedef struct {
    float h;       /* 단높이 h_k [m] */
    float sigma;   /* σ_h,k [m] */
    uint8_t flags; /* F5_FLAG_* */
} f5_step_t;

typedef struct {
    uint8_t state;     /* F5_UNIF_* */
    uint8_t n;         /* 쓸 수 있는 단 수 */
    uint8_t worst;     /* 문턱을 가장 크게 넘은(또는 가장 가까운) 단의 입력 번호(n ≥ 2일 때) */
    uint8_t has_med;   /* n ≥ 1 */
    float med, sig_med;   /* 쓸 수 있는 단의 중앙값과 그 σ [m] */
    float dev, thr;       /* worst 단의 편차와 문턱 [m] (n = 2면 |h_1 − h_2|와 그 문턱) */
} f5_unif_t;

typedef struct {
    float riser;       /* riser_ref [m] */
    float sd;          /* sd_ref [m] */
    uint32_t samples;  /* samples_ref (≥ 1) */
} f5_ref_t;

/* 등록 후보(§6.6 "등록", §9.3 reg_candidate). 경고 비트: bit0 sd > F2.REG_SD_WARN, bit1 FIRST_FROM_IMU 단 포함, bit2 균일성 심함 */
enum { F5_WARN_SD = 1u << 0, F5_WARN_FIRST_FROM_IMU = 1u << 1, F5_WARN_SEVERE = 1u << 2 };
typedef struct {
    float med;                  /* 쓸 수 있는 단의 중앙값 [m] (f5_uniformity와 같은 값) */
    float sd;                   /* 그 단들의 표본 표준편차 [m] (분모 n − 1) */
    uint8_t n;                  /* 쓸 수 있는 단 수 */
    float h[P_F2_STEPS_MAX];    /* 쓸 수 있는 단의 h, 입력 순서 [m] */
    uint8_t warn;               /* F5_WARN_* */
} f5_cand_t;

int f5_usable(uint8_t flags);
/* (식 6-8) 균일성 3상태. n_steps ≤ P_F2_STEPS_MAX */
void f5_uniformity(const f5_step_t *steps, int n_steps, f5_unif_t *out);
/* (식 6-7) 기준 비교 단계 −2…+2. 중앙값이 없거나(u->has_med = 0) 기준이 없으면(ref = 0) F5_LEVEL_NONE */
int8_t f5_compare(const f5_unif_t *u, const f5_ref_t *ref);
/* 등록 후보. u는 같은 steps로 낸 f5_uniformity 결과. 반환 1 = 후보를 보낸다(n ≥ F2.REG_MIN_STEPS),
 * 0 = 단 수 부족(F2_STATUS 0x86, 등록 플래그 유지). 어느 쪽이든 out->n을 채운다 */
int f5_reg_candidate(const f5_step_t *steps, int n_steps, const f5_unif_t *u, f5_cand_t *out);

#endif
