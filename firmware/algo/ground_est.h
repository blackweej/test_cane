/* 지면 추정 (명세 §5.4 식 5-4–5-9, §5.5 추정기 모드). 아래 초음파·ToF 채널마다 하나. 순수 C11(규칙 13), 코어1.
 *
 * 거리 사건 하나의 순서(§3.3): gc_begin → 표본마다 gc_judge → (tof_cols, f4_pipe, f2_pipe) → 표본마다 gc_add → gc_end.
 * I3: judge가 add보다 먼저, 같은 m으로. gc_add는 gc_judge가 준 토큰만 받고, 세대(begin마다 증가)나 추정기가 다르면 단언 실패.
 * 누적 Φ, ξ와 해 m은 double(명세 §3.4 3번). 판정은 float(classify.c).
 * 기준 구현: host/ref/ground_est.py(GroundEst, prior, RhoWindow). 모드 상태기계는 기준 구현에 없다(합성 시나리오로 시험). */
#ifndef CANE_ALGO_GROUND_EST_H
#define CANE_ALGO_GROUND_EST_H

#include <stdint.h>

#include "classify.h"
#include "quat.h"

typedef enum { GE_CH_US = 0, GE_CH_TOF = 1 } ge_chan_id_t;
typedef enum { GE_COLD = 0, GE_NORMAL = 1, GE_PRIOR = 2, GE_LOCKED = 3 } ge_mode_t;

/* 추정기 하나 (식 5-4–5-7, 5-9) */
typedef struct {
    double Phi[3][3];   /* 정보 행렬(대칭) */
    double xi[3];
    double m[3];        /* m = −n/h */
    uint32_t gen;       /* begin마다 증가(I3) */
    uint32_t solve_fail;
} ge_est_t;

/* gc_judge가 만들고 gc_add만 읽는 토큰(I3). 안을 읽거나 만들지 않는다 */
typedef struct {
    uint32_t opaque_[12];
} ge_tok_t;

#define GE_RHO_RING 64   /* ρ 창의 사건 수 상한(배열 크기). 사건율 × GND.RHO_WIN보다 커야 한다(ge_chan_init에서 단언) */
#define GE_HREF_BINS_MAX 256

typedef struct {
    uint64_t t_us;
    uint16_t n_ground, n_valid;
} ge_rho_ent_t;

typedef struct {
    ge_rho_ent_t e[GE_RHO_RING];
    uint16_t head, n;
    uint16_t acc_ground, acc_valid;   /* 지금 사건에서 센 수 */
} ge_rho_t;

/* 채널 하나: 본 추정기, LOCKED 후보, 모드, ρ, h_ref */
typedef struct {
    ge_est_t est, cand;
    ge_rho_t rho, rho_cand;
    uint8_t chan, mode, warm;
    uint64_t t_low_us;      /* ρ < GND.RHO_LOCK가 시작된 사건 시각(0 = 아님) */
    uint64_t t_reacq_us;    /* 후보가 재포착 조건을 만족하기 시작한 사건 시각(0 = 아님) */
    float lam;              /* 사건당 망각 GND.LAMBDA_US | GND.LAMBDA_TOF */
    float sig_th, sig_h;    /* 마지막 품질(식 5-9). LOCKED면 후보의 값 */
    float rho_last;         /* 마지막 ρ, 정의되지 않으면 −1 */
    float h_ref;
    uint32_t href_hist[GE_HREF_BINS_MAX];
    uint32_t href_n;
    uint16_t href_bins;
    uint8_t mode_changed;   /* 마지막 gc_end에서 모드가 바뀌었으면 1 (EVT 로그용) */
    uint8_t mode_prev;
} ge_chan_t;

/* ── 추정기 하나 ── */
/* m = −e_z/h0, Φ = Π(m0), ξ = Π·m_π (관측 없이 사전만 있는 상태, host/ref와 같은 [제안]) */
void ge_init(ge_est_t *g, float h0);
/* (식 5-4) Φ ← λΦ + (1−λ)Π,  ξ ← λξ + (1−λ)Π m_π,  m_π = −e_z/h_prior.  gen++ */
void ge_begin(ge_est_t *g, double h_prior, double lam);
/* (식 5-6) m = Φ⁻¹ξ (Cholesky). 실패하면 m 유지, solve_fail++, 0 */
int ge_solve(ge_est_t *g);
/* (식 5-7) C = R(q_C): m ← Cm, Φ ← CΦCᵀ, ξ ← Cξ */
void ge_rotate(ge_est_t *g, quatf qc);
/* (식 5-9) σ_θ = ĥ·sqrt(λ_max(P⊥Φ⁻¹P⊥)),  σ_h = ĥ²·sqrt(m̂ᵀΦ⁻¹m̂),  P⊥ = I − m̂m̂ᵀ. 실패하면 0 */
int ge_quality(const ge_est_t *g, float *sig_th, float *sig_h);
/* judge에 쓰는 float 평면 */
void ge_plane(const ge_est_t *g, float m[3]);

/* ── 채널 ── */
void gc_init(ge_chan_t *c, uint8_t chan, float h0);
/* 사건 시작. NORMAL·PRIOR·COLD는 본 추정기(h_prior = ĥ), LOCKED는 후보(h_prior = h_ref) */
void gc_begin(ge_chan_t *c);
/* 표본 판정. out = F1·F2가 읽는 판정(LOCKED면 m_lock = −e_z/h_ref로), tok = add용(LOCKED면 후보로 판정).
 * 이 사건의 ρ 계수(식 5-9)도 여기서 센다 */
void gc_judge(ge_chan_t *c, const cl_sample_t *s, cl_out_t *out, ge_tok_t *tok);
/* (식 5-5) Φ ← Φ + w p pᵀ, ξ ← ξ + w p. 지면 토큰만(그 밖은 무시). ptr_active 표본은 호출자가 거른다(FR-OUT-06) */
void gc_add(ge_chan_t *c, const ge_tok_t *tok);
/* 사건 끝: solve, 품질, ρ(이 사건의 표본으로 창 갱신), 모드 전이(§5.5), h_ref. t_us = 사건 표본 시각 */
void gc_end(ge_chan_t *c, uint64_t t_us);
/* 새 epoch(I10): 본·후보 추정기를 모두 돌린다 */
void gc_rotate(ge_chan_t *c, quatf qc);
/* 첫 STILL 뒤: COLD를 벗어나도 된다(§5.5 "COLD = 부팅 ~ 첫 STILL") */
void gc_warm(ge_chan_t *c);
/* 위 초음파가 쓸 평면(§5.4, v2 §3.3): ToF가 NORMAL·PRIOR면 그 m·σ_θ, 아니면 사전 평면 −e_z/h_ref와 σ_θπ */
void gc_plane_for_upper(const ge_chan_t *tof, float m[3], float *sig_th);
/* 판정에 쓰는 평면과 σ_θ(F1 식 6-2). LOCKED면 m_lock, COLD면 본 추정기 */
void gc_plane(const ge_chan_t *c, float m[3], float *sig_th);
float gc_h(const ge_chan_t *c);

/* 채널 불일치(§5.5): 두 채널이 모두 NORMAL이고 |h_US − h_ToF| > GND.DH_CH가 GND.DH_CH_T 이어지면 1(그 순간 한 번).
 * since_us는 호출자가 들고 있는 상태(처음 0). */
int gc_mount_check(const ge_chan_t *us, const ge_chan_t *tof, uint64_t t_us, uint64_t *since_us, uint8_t *latched);

#endif
