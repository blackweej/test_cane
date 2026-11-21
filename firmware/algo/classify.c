#include "classify.h"

#include "algo_assert.h"
#include "mathx.h"
#include "params.h"

static float dot3(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

float cl_height(const float m[3]) {
    float nm = mx_sqrtf(dot3(m, m));
    ALGO_ASSERT(nm > 0.0f);
    return 1.0f / nm;
}

/* (식 5-1a) u* = g (∠(c, g) ≤ β),  cos β·c + sin β·ŵ (그 밖),  ŵ = unit(g − (g·c)c),  g = m/‖m‖ */
void cl_ustar(const float m[3], const float c[3], float beta, float out[3]) {
    float h = cl_height(m);
    float g[3] = {m[0] * h, m[1] * h, m[2] * h};
    if (mx_vec_angle(c, g) <= beta) {
        out[0] = g[0];
        out[1] = g[1];
        out[2] = g[2];
        return;
    }
    float gc = dot3(g, c);
    float w[3] = {g[0] - gc * c[0], g[1] - gc * c[1], g[2] - gc * c[2]};
    float nw = mx_sqrtf(dot3(w, w));
    if (!(nw > 0.0f)) {   /* c가 연직 위: 가까운 쪽이 정해지지 않는다 */
        out[0] = c[0];
        out[1] = c[1];
        out[2] = c[2];
        return;
    }
    float cb = mx_cosf(beta), sb = mx_sinf(beta) / nw;
    out[0] = cb * c[0] + sb * w[0];
    out[1] = cb * c[1] + sb * w[1];
    out[2] = cb * c[2] + sb * w[2];
}

/* (식 5-3) x = (p − (n·p)n)의 수평(x, y) 성분 길이. host/ref horiz_x와 같은 해석 */
static float horiz_x(const float n[3], const float p[3]) {
    float np = dot3(n, p);
    float vx = p[0] - np * n[0], vy = p[1] - np * n[1];
    return mx_sqrtf(vx * vx + vy * vy);
}

void cl_judge(const float m[3], const cl_sample_t *s, cl_out_t *o) {
    float h = cl_height(m);
    float n[3] = {-m[0] * h, -m[1] * h, -m[2] * h};   /* (식 5-2) n = −m·h */
    const float *c = s->u;
    float ug[3];
    if (s->beta > 0.0f) {
        cl_ustar(m, c, s->beta, ug);
    } else {
        ug[0] = c[0];
        ug[1] = c[1];
        ug[2] = c[2];
    }
    float mu = dot3(m, ug);
    o->mu = mu;
    o->sin_eps = dot3(n, c);
    o->has_rhat = mu > 0.0f;
    o->rhat = o->has_rhat ? (1.0f - dot3(m, s->t)) / mu : 0.0f;   /* (식 5-1) */
    o->d = 0.0f;
    o->w = 0.0f;
    if (!s->valid) {
        o->cls = CL_INVALID;
        o->r = 0.0f;
        o->z = o->x = o->z_g = 0.0f;
        o->p[0] = o->p[1] = o->p[2] = 0.0f;
        return;
    }
    float r = s->r;
    o->r = r;
    float p[3] = {s->t[0] + r * ug[0], s->t[1] + r * ug[1], s->t[2] + r * ug[2]};     /* 지면 에코점 */
    float pc[3] = {s->t[0] + r * c[0], s->t[1] + r * c[1], s->t[2] + r * c[2]};      /* F1 높이용 점 */
    o->p[0] = p[0];
    o->p[1] = p[1];
    o->p[2] = p[2];
    o->z = h * (1.0f - dot3(m, pc));     /* (식 5-3) z = h·(1 − m·p) */
    o->x = horiz_x(n, pc);
    o->z_g = h * (1.0f - dot3(m, p));
    if (!o->has_rhat) {                  /* 2행: 위를 보는 광선의 반사는 물체 */
        o->cls = CL_NEAR;
        return;
    }
    float d = o->rhat - r;
    o->d = d;
    float sin_a = h * mu;                       /* (식 5-2) sin α = h·(m·u) */
    if (d > P_GND_M_SI) {
        o->cls = CL_NEAR;
    } else if (d < -P_GND_Z_D_SI / sin_a) {      /* FAR를 GROUND보다 먼저(§5.7 [제안]) */
        o->cls = CL_FAR;
    } else if (d <= P_GND_G_R_SI && d >= -P_GND_G_R_SI) {
        o->cls = CL_GROUND;
        float sm = s->sigma_r * mu;
        ALGO_ASSERT(sm > 0.0f);
        o->w = 1.0f / (sm * sm);                 /* (식 5-5) w = 1/(σ_r·m·u)², judge 때의 m(I3) */
    } else {
        o->cls = CL_DEAD;
    }
}
