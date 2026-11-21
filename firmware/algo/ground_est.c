#include "ground_est.h"

#include <string.h>

#include "algo_assert.h"
#include "mathx.h"
#include "params.h"

/* ── double 3×3 ── */

static double dsq(double x) { return x * x; }

/* (식 5-8) Π = (ĥ²/σ_θπ²)(I − m̂m̂ᵀ) + (ĥ⁴/σ_hπ²) m̂m̂ᵀ,  m̂ = m/‖m‖, ĥ = 1/‖m‖ */
static void prior_matrix(const double m[3], double Pi[3][3]) {
    double nm = __builtin_sqrt(dsq(m[0]) + dsq(m[1]) + dsq(m[2]));   /* VERIFY: RP2350 double sqrt 정확 반올림 */
    ALGO_ASSERT(nm > 0.0);
    double mh[3] = {m[0] / nm, m[1] / nm, m[2] / nm};
    double hh = 1.0 / nm;
    double a = dsq(hh) / dsq((double)P_GND_PRIOR_SIGMA_THETA_SI);
    double b = dsq(hh) * dsq(hh) / dsq((double)P_GND_PRIOR_SIGMA_H_SI);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            double mm = mh[i] * mh[j];
            Pi[i][j] = a * ((i == j ? 1.0 : 0.0) - mm) + b * mm;
        }
}

/* 대칭 양정치 3×3 Cholesky L Lᵀ = A. 실패하면 0 */
static int chol3(const double A[3][3], double L[3][3]) {
    memset(L, 0, sizeof(double) * 9);
    for (int j = 0; j < 3; j++) {
        double s = A[j][j];
        for (int k = 0; k < j; k++) s -= L[j][k] * L[j][k];
        if (!(s > 0.0)) return 0;
        L[j][j] = __builtin_sqrt(s);
        for (int i = j + 1; i < 3; i++) {
            double t = A[i][j];
            for (int k = 0; k < j; k++) t -= L[i][k] * L[j][k];
            L[i][j] = t / L[j][j];
        }
    }
    return 1;
}

static void chol_solve(const double L[3][3], const double b[3], double x[3]) {
    double y[3];
    for (int i = 0; i < 3; i++) {
        double s = b[i];
        for (int k = 0; k < i; k++) s -= L[i][k] * y[k];
        y[i] = s / L[i][i];
    }
    for (int i = 2; i >= 0; i--) {
        double s = y[i];
        for (int k = i + 1; k < 3; k++) s -= L[k][i] * x[k];
        x[i] = s / L[i][i];
    }
}

static int finite3(const double v[3]) {
    for (int i = 0; i < 3; i++)
        if (!__builtin_isfinite(v[i])) return 0;   /* NaN·무한 (컴파일러 내장, libm 아님) */
    return 1;
}

/* ── 추정기 하나 ── */

void ge_init(ge_est_t *g, float h0) {
    memset(g, 0, sizeof *g);
    ALGO_ASSERT(h0 > 0.0f);
    g->m[2] = -1.0 / (double)h0;
    double Pi[3][3];
    prior_matrix(g->m, Pi);
    memcpy(g->Phi, Pi, sizeof Pi);
    for (int i = 0; i < 3; i++) g->xi[i] = Pi[i][2] * g->m[2];   /* ξ = Π m_π, m_π = m0 */
}

/* (식 5-4) */
void ge_begin(ge_est_t *g, double h_prior, double lam) {
    ALGO_ASSERT(h_prior > 0.0);
    double Pi[3][3];
    prior_matrix(g->m, Pi);
    double mpz = -1.0 / h_prior;   /* m_π = −e_z/h_prior */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) g->Phi[i][j] = lam * g->Phi[i][j] + (1.0 - lam) * Pi[i][j];
        g->xi[i] = lam * g->xi[i] + (1.0 - lam) * (Pi[i][2] * mpz);
    }
    g->gen++;
}

/* (식 5-6) */
int ge_solve(ge_est_t *g) {
    double L[3][3], m[3];
    if (!chol3(g->Phi, L)) {
        g->solve_fail++;
        return 0;
    }
    chol_solve(L, g->xi, m);
    if (!finite3(m) || !(dsq(m[0]) + dsq(m[1]) + dsq(m[2]) > 0.0)) {
        g->solve_fail++;
        return 0;
    }
    memcpy(g->m, m, sizeof m);
    return 1;
}

static void quat_R(quatf q, double R[3][3]) {
    double w = q.w, x = q.x, y = q.y, z = q.z;
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

/* (식 5-7) */
void ge_rotate(ge_est_t *g, quatf qc) {
    double C[3][3], T[3][3], m[3], xi[3];
    quat_R(qc, C);
    for (int i = 0; i < 3; i++) {
        m[i] = C[i][0] * g->m[0] + C[i][1] * g->m[1] + C[i][2] * g->m[2];
        xi[i] = C[i][0] * g->xi[0] + C[i][1] * g->xi[1] + C[i][2] * g->xi[2];
        for (int j = 0; j < 3; j++) T[i][j] = C[i][0] * g->Phi[0][j] + C[i][1] * g->Phi[1][j] + C[i][2] * g->Phi[2][j];
    }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) g->Phi[i][j] = T[i][0] * C[j][0] + T[i][1] * C[j][1] + T[i][2] * C[j][2];
    memcpy(g->m, m, sizeof m);
    memcpy(g->xi, xi, sizeof xi);
}

/* (식 5-9). λ_max(P⊥Φ⁻¹P⊥)는 m̂에 수직인 평면의 정규 직교 바탕 e1, e2로 줄인 2×2 행렬의 큰 고윳값과 같다
 * (m̂ 방향 고윳값은 0). 삼각함수 없이 닫힌 식으로 낸다. */
int ge_quality(const ge_est_t *g, float *sig_th, float *sig_h) {
    double L[3][3];
    if (!chol3(g->Phi, L)) return 0;
    double cov[3][3];
    for (int j = 0; j < 3; j++) {
        double e[3] = {0.0, 0.0, 0.0}, col[3];
        e[j] = 1.0;
        chol_solve(L, e, col);
        for (int i = 0; i < 3; i++) cov[i][j] = col[i];
    }
    double nm = __builtin_sqrt(dsq(g->m[0]) + dsq(g->m[1]) + dsq(g->m[2]));
    double mh[3] = {g->m[0] / nm, g->m[1] / nm, g->m[2] / nm};
    double hh = 1.0 / nm;
    /* 바탕: m̂ 성분이 가장 작은 축과 m̂의 외적 */
    int k = 0;
    for (int i = 1; i < 3; i++)
        if ((mh[i] < 0 ? -mh[i] : mh[i]) < (mh[k] < 0 ? -mh[k] : mh[k])) k = i;
    double a[3] = {0.0, 0.0, 0.0};
    a[k] = 1.0;
    double e1[3] = {mh[1] * a[2] - mh[2] * a[1], mh[2] * a[0] - mh[0] * a[2], mh[0] * a[1] - mh[1] * a[0]};
    double n1 = __builtin_sqrt(dsq(e1[0]) + dsq(e1[1]) + dsq(e1[2]));
    for (int i = 0; i < 3; i++) e1[i] /= n1;
    double e2[3] = {mh[1] * e1[2] - mh[2] * e1[1], mh[2] * e1[0] - mh[0] * e1[2], mh[0] * e1[1] - mh[1] * e1[0]};
    double c1[3], c2[3], cm[3];
    for (int i = 0; i < 3; i++) {
        c1[i] = cov[i][0] * e1[0] + cov[i][1] * e1[1] + cov[i][2] * e1[2];
        c2[i] = cov[i][0] * e2[0] + cov[i][1] * e2[1] + cov[i][2] * e2[2];
        cm[i] = cov[i][0] * mh[0] + cov[i][1] * mh[1] + cov[i][2] * mh[2];
    }
    double s11 = e1[0] * c1[0] + e1[1] * c1[1] + e1[2] * c1[2];
    double s12 = e1[0] * c2[0] + e1[1] * c2[1] + e1[2] * c2[2];
    double s22 = e2[0] * c2[0] + e2[1] * c2[1] + e2[2] * c2[2];
    double half = 0.5 * (s11 + s22), dif = 0.5 * (s11 - s22);
    double lmax = half + __builtin_sqrt(dif * dif + s12 * s12);
    double mcm = mh[0] * cm[0] + mh[1] * cm[1] + mh[2] * cm[2];
    *sig_th = (float)(hh * __builtin_sqrt(lmax > 0.0 ? lmax : 0.0));
    *sig_h = (float)(hh * hh * __builtin_sqrt(mcm > 0.0 ? mcm : 0.0));
    return 1;
}

void ge_plane(const ge_est_t *g, float m[3]) {
    m[0] = (float)g->m[0];
    m[1] = (float)g->m[1];
    m[2] = (float)g->m[2];
}

/* ── 토큰(I3) ── */

typedef struct {
    uint32_t gen;
    const ge_est_t *owner;
    float w;
    float p[3];
    uint8_t ground;
} tok_priv_t;
_Static_assert(sizeof(tok_priv_t) <= sizeof(ge_tok_t), "ge_tok_t가 작다");

static void tok_make(ge_tok_t *t, const ge_est_t *g, const cl_out_t *o) {
    tok_priv_t p;
    memset(&p, 0, sizeof p);
    p.gen = g->gen;
    p.owner = g;
    p.ground = o->cls == CL_GROUND;
    p.w = o->w;
    memcpy(p.p, o->p, sizeof p.p);
    memset(t, 0, sizeof *t);
    memcpy(t, &p, sizeof p);
}

/* ── ρ 창 (식 5-9) ── */

static void rho_reset(ge_rho_t *r) { memset(r, 0, sizeof *r); }

static void rho_count(ge_rho_t *r, const cl_out_t *o) {
    if (o->cls == CL_INVALID || !(o->mu > 0.0f)) return;   /* 분모 = m·u > 0 인 유효 표본 */
    r->acc_valid++;
    if (o->cls == CL_GROUND) r->acc_ground++;
}

/* 이 사건의 표본을 창에 넣고 (t − GND.RHO_WIN, t]의 ρ를 낸다. 분모가 0이면 −1 */
static float rho_close(ge_rho_t *r, uint64_t t_us) {
    uint16_t i = (uint16_t)((r->head + r->n) % GE_RHO_RING);
    if (r->n == GE_RHO_RING) {   /* 가득: 가장 오래된 것을 민다 */
        r->head = (uint16_t)((r->head + 1) % GE_RHO_RING);
        r->n--;
        i = (uint16_t)((r->head + r->n) % GE_RHO_RING);
    }
    r->e[i].t_us = t_us;
    r->e[i].n_ground = r->acc_ground;
    r->e[i].n_valid = r->acc_valid;
    r->n++;
    r->acc_ground = r->acc_valid = 0;
    while (r->n && r->e[r->head].t_us + (uint64_t)P_GND_RHO_WIN_US <= t_us) {
        r->head = (uint16_t)((r->head + 1) % GE_RHO_RING);
        r->n--;
    }
    uint32_t ng = 0, nv = 0;
    for (uint16_t k = 0; k < r->n; k++) {
        const ge_rho_ent_t *e = &r->e[(r->head + k) % GE_RHO_RING];
        ng += e->n_ground;
        nv += e->n_valid;
    }
    return nv ? (float)ng / (float)nv : -1.0f;
}

/* ── h_ref (§5.4): NORMAL 동안의 h를 GND.HREF_BIN 폭 히스토그램(GND.HREF_RANGE)에 쌓아 중앙값 ── */

static void href_push(ge_chan_t *c, float h) {
    float lo = P_GND_HREF_RANGE_LO_SI;
    if (!(h >= lo) || !(h < P_GND_HREF_RANGE_HI_SI)) return;
    int b = (int)((h - lo) / P_GND_HREF_BIN_SI);
    if (b < 0 || b >= c->href_bins) return;
    c->href_hist[b]++;
    c->href_n++;
    uint32_t half = (c->href_n + 1u) / 2u, acc = 0;   /* 아래쪽 중앙값의 칸 가운데 */
    for (int k = 0; k < c->href_bins; k++) {
        acc += c->href_hist[k];
        if (acc >= half) {
            c->h_ref = lo + ((float)k + 0.5f) * P_GND_HREF_BIN_SI;
            return;
        }
    }
}

/* ── 채널 ── */

_Static_assert(P_GND_HREF_RANGE_HI_SI > P_GND_HREF_RANGE_LO_SI, "GND.HREF_RANGE");
_Static_assert((P_GND_HREF_RANGE_HI_SI - P_GND_HREF_RANGE_LO_SI) / P_GND_HREF_BIN_SI <= (float)GE_HREF_BINS_MAX,
               "GE_HREF_BINS_MAX가 GND.HREF_RANGE / GND.HREF_BIN보다 작다");
/* ρ 창 안에 들어오는 사건 수가 고리보다 작아야 한다(초음파 바퀴, ToF 프레임) */
_Static_assert(P_GND_RHO_WIN_SI / P_US_FRAME_SI < (float)GE_RHO_RING, "GE_RHO_RING < GND.RHO_WIN / US.FRAME");
_Static_assert(P_GND_RHO_WIN_SI * P_TOF_RATE_SI < (float)GE_RHO_RING, "GE_RHO_RING < GND.RHO_WIN × TOF.RATE");

void gc_init(ge_chan_t *c, uint8_t chan, float h0) {
    memset(c, 0, sizeof *c);
    ALGO_ASSERT(chan == GE_CH_US || chan == GE_CH_TOF);
    c->chan = chan;
    c->mode = GE_COLD;
    c->mode_prev = GE_COLD;
    c->lam = chan == GE_CH_US ? P_GND_LAMBDA_US : P_GND_LAMBDA_TOF;
    c->h_ref = h0 > 0.0f ? h0 : P_GND_PRIOR_H_INIT_SI;
    c->href_bins = (uint16_t)((P_GND_HREF_RANGE_HI_SI - P_GND_HREF_RANGE_LO_SI) / P_GND_HREF_BIN_SI + 0.5f);
    ALGO_ASSERT(c->href_bins >= 1 && c->href_bins <= GE_HREF_BINS_MAX);
    ge_init(&c->est, c->h_ref);
    ge_init(&c->cand, c->h_ref);
    rho_reset(&c->rho);
    rho_reset(&c->rho_cand);
    c->rho_last = -1.0f;
    c->sig_th = P_GND_PRIOR_SIGMA_THETA_SI;
    c->sig_h = P_GND_PRIOR_SIGMA_H_SI;
}

static double est_h(const ge_est_t *g) {
    return 1.0 / __builtin_sqrt(dsq(g->m[0]) + dsq(g->m[1]) + dsq(g->m[2]));
}

void gc_begin(ge_chan_t *c) {
    if (c->mode == GE_LOCKED) ge_begin(&c->cand, (double)c->h_ref, (double)c->lam);
    else ge_begin(&c->est, est_h(&c->est), (double)c->lam);
}

static void m_lock(const ge_chan_t *c, float m[3]) {
    m[0] = 0.0f;
    m[1] = 0.0f;
    m[2] = -1.0f / c->h_ref;   /* m_lock = −e_z/h_ref (§5.5, 설계 §4.6) */
}

void gc_plane(const ge_chan_t *c, float m[3], float *sig_th) {
    if (c->mode == GE_LOCKED) {
        m_lock(c, m);
        *sig_th = P_GND_PRIOR_SIGMA_THETA_SI;   /* [해석] 사전 평면의 각 불확실성 = σ_θπ */
    } else {
        ge_plane(&c->est, m);
        *sig_th = c->sig_th;
    }
}

void gc_plane_for_upper(const ge_chan_t *tof, float m[3], float *sig_th) {
    if (tof->mode == GE_NORMAL || tof->mode == GE_PRIOR) {
        ge_plane(&tof->est, m);
        *sig_th = tof->sig_th;
    } else {
        m_lock(tof, m);
        *sig_th = P_GND_PRIOR_SIGMA_THETA_SI;
    }
}

float gc_h(const ge_chan_t *c) {
    return c->mode == GE_LOCKED ? c->h_ref : (float)est_h(&c->est);
}

void gc_judge(ge_chan_t *c, const cl_sample_t *s, cl_out_t *out, ge_tok_t *tok) {
    float m[3], sig;
    gc_plane(c, m, &sig);
    cl_judge(m, s, out);
    if (c->mode == GE_LOCKED) {   /* 후보는 자기 m으로 판정해 자기에게 더한다(I3) */
        cl_out_t oc;
        float mc[3];
        ge_plane(&c->cand, mc);
        cl_judge(mc, s, &oc);
        tok_make(tok, &c->cand, &oc);
        rho_count(&c->rho_cand, &oc);
    } else {
        tok_make(tok, &c->est, out);
        rho_count(&c->rho, out);
    }
}

void gc_add(ge_chan_t *c, const ge_tok_t *tok) {
    tok_priv_t p;
    memcpy(&p, tok, sizeof p);
    ge_est_t *g = c->mode == GE_LOCKED ? &c->cand : &c->est;
    ALGO_ASSERT(p.owner == g);       /* I3: 다른 추정기의 토큰 */
    ALGO_ASSERT(p.gen == g->gen);    /* I3: 다른 세대의 judge 토큰 */
    if (!p.ground) return;
    double w = p.w, pp[3] = {p.p[0], p.p[1], p.p[2]};
    for (int i = 0; i < 3; i++) {   /* (식 5-5) */
        for (int j = 0; j < 3; j++) g->Phi[i][j] += w * pp[i] * pp[j];
        g->xi[i] += w * pp[i];
    }
}

static float tilt_of(const ge_est_t *g) {
    float m[3];
    ge_plane(g, m);
    float n[3] = {-m[0], -m[1], -m[2]};      /* n ∝ −m */
    float ez[3] = {0.0f, 0.0f, 1.0f};
    return mx_vec_angle(n, ez);              /* ∠(n, e_z), acos 금지(§3.4) */
}

void gc_end(ge_chan_t *c, uint64_t t_us) {
    uint8_t before = c->mode;
    float st = c->sig_th, sh = c->sig_h;
    if (c->mode == GE_LOCKED) {
        ge_solve(&c->cand);
        if (ge_quality(&c->cand, &st, &sh)) {
            c->sig_th = st;
            c->sig_h = sh;
        }
        float rc = rho_close(&c->rho_cand, t_us);
        c->rho_last = rc;
        float hc = (float)est_h(&c->cand);
        float dh = hc - c->h_ref;
        int ok = tilt_of(&c->cand) <= P_GND_REACQ_TILT_SI && dh <= P_GND_DH_REACQ_SI && dh >= -P_GND_DH_REACQ_SI &&
                 rc >= P_GND_RHO_LOCK;
        if (!ok) {
            c->t_reacq_us = 0;
        } else {
            if (!c->t_reacq_us) c->t_reacq_us = t_us;
            if (t_us - c->t_reacq_us >= (uint64_t)P_GND_LOCK_T_US) {   /* 후보를 본 추정기로 채택 */
                c->est = c->cand;
                c->rho = c->rho_cand;
                c->t_low_us = 0;
                c->t_reacq_us = 0;
                c->mode = c->sig_th <= P_GND_SIG_TH_PRIOR_SI ? GE_NORMAL : GE_PRIOR;
            }
        }
    } else {
        ge_solve(&c->est);
        if (ge_quality(&c->est, &st, &sh)) {
            c->sig_th = st;
            c->sig_h = sh;
        }
        float r = rho_close(&c->rho, t_us);
        c->rho_last = r;
        int low = !(r >= P_GND_RHO_LOCK);   /* 정의되지 않음(유효 표본 0)도 지면을 못 본 것 */
        if (!low) c->t_low_us = 0;
        else if (!c->t_low_us) c->t_low_us = t_us;
        if (!c->warm) {
            c->mode = GE_COLD;
        } else if (low && t_us - c->t_low_us >= (uint64_t)P_GND_LOCK_T_US) {
            c->mode = GE_LOCKED;                 /* 후보를 사전에서 다시 시작 */
            ge_init(&c->cand, c->h_ref);
            rho_reset(&c->rho_cand);
            c->t_reacq_us = 0;
        } else {
            c->mode = (!low && c->sig_th <= P_GND_SIG_TH_PRIOR_SI) ? GE_NORMAL : GE_PRIOR;
        }
        if (c->mode == GE_NORMAL) href_push(c, (float)est_h(&c->est));
    }
    c->mode_changed = c->mode != before;
    c->mode_prev = before;
}

void gc_rotate(ge_chan_t *c, quatf qc) {
    ge_rotate(&c->est, qc);
    ge_rotate(&c->cand, qc);
}

void gc_warm(ge_chan_t *c) { c->warm = 1; }

int gc_mount_check(const ge_chan_t *us, const ge_chan_t *tof, uint64_t t_us, uint64_t *since_us, uint8_t *latched) {
    float dh = gc_h(us) - gc_h(tof);
    int bad = us->mode == GE_NORMAL && tof->mode == GE_NORMAL && (dh > P_GND_DH_CH_SI || dh < -P_GND_DH_CH_SI);
    if (!bad) {
        *since_us = 0;
        *latched = 0;
        return 0;
    }
    if (!*since_us) *since_us = t_us;
    if (!*latched && t_us - *since_us >= (uint64_t)P_GND_DH_CH_T_US) {
        *latched = 1;
        return 1;
    }
    return 0;
}
