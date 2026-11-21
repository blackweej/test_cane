#include "tof_cols.h"

#include <limits.h>
#include <string.h>

#include "algo_assert.h"
#include "mathx.h"
#include "params.h"

#define NO_BAND INT_MIN   /* 띠가 없는 존(지면을 볼 수 없고 리턴도 없음) */

void tc_zone_dir(int zone, float d[3]) {
    ALGO_ASSERT(zone >= 0 && zone < TC_ZONES);
    int row = zone / TC_GRID, col = zone % TC_GRID;
    float az = (((float)col + 0.5f) / TC_GRID - 0.5f) * P_TOF_FOV_H_SI;
    float el = (((float)row + 0.5f) / TC_GRID - 0.5f) * P_TOF_FOV_V_SI;
    float v[3] = {mx_sinf(az) / mx_cosf(az), 1.0f, mx_sinf(el) / mx_cosf(el)};   /* (tan az, 1, tan el) */
    float n = mx_sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    d[0] = v[0] / n;
    d[1] = v[1] / n;
    d[2] = v[2] / n;
}

static int floor_i(float v) {   /* floorf 없이(정수 변환은 0쪽으로 자른다) */
    int i = (int)v;
    return v < (float)i ? i - 1 : i;
}

static void sort_f(float *a, int n) {   /* 삽입 정렬(n ≤ 64) */
    for (int i = 1; i < n; i++) {
        float v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = v;
    }
}

static float median_sorted(const float *a, int n) {
    return (n % 2) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

/* 열 안의 항목: 효과 분류(무리턴 낙차는 FAR), x, z, 측정값 여부 */
typedef struct {
    float x, z;
    uint8_t cls;      /* cl_cls_t (무리턴 낙차는 CL_FAR) */
    uint8_t measured; /* 0 = 무리턴 낙차(z 없음) */
} ent_t;

static void sort_ent(ent_t *e, int n) {
    for (int i = 1; i < n; i++) {
        ent_t v = e[i];
        int j = i - 1;
        while (j >= 0 && e[j].x > v.x) {
            e[j + 1] = e[j];
            j--;
        }
        e[j + 1] = v;
    }
}

/* 4단계 열 분류 [임시: 구조v3 대조]. e는 x 순(무효·DEAD·지면 예상 밖 무리턴은 이미 뺐다) */
static void classify_col(const ent_t *e, int n, tc_col_t *c) {
    c->cls = TC_FLAT;
    c->x_e = 0.0f;
    c->depth = 0.0f;
    int g = 0;
    while (g < n && e[g].cls == CL_GROUND) g++;   /* 앞쪽 GROUND 구간 */
    int has_near = 0;
    for (int i = 0; i < n; i++)
        if (e[i].cls == CL_NEAR) has_near = 1;
    if (g == 0 || g == n) {   /* GROUND 구간이 없거나 GROUND뿐 */
        if (has_near) {
            c->cls = TC_OBJ;
            for (int i = 0; i < n; i++)
                if (e[i].cls != CL_GROUND) {
                    c->x_e = e[i].x;
                    break;
                }
        }
        return;
    }
    c->x_e = e[g].x;   /* 처음 GROUND가 아닌 존 */
    float zf[TC_ZONES];
    int nf = 0, n_far = 0;
    for (int i = g; i < n; i++)
        if (e[i].cls == CL_FAR) {
            n_far++;
            if (e[i].measured) zf[nf++] = e[i].z;
        }
    if (n_far) {
        if (nf) {
            sort_f(zf, nf);
            c->depth = -median_sorted(zf, nf);
            int layers = 1;   /* z가 F2.G_Z 넘게 벌어지면 다른 층 */
            for (int i = 1; i < nf; i++)
                if (zf[i] - zf[i - 1] > P_F2_G_Z_SI) layers++;
            if (layers >= 2) {
                c->cls = TC_DESC;
                return;
            }
        } else {
            c->depth = P_GND_Z_D_SI;   /* [해석] 무리턴뿐: 깊이는 낙차 문턱 이상이라는 것만 안다 */
        }
        c->cls = TC_DROP;
        return;
    }
    int first_near = -1;
    for (int i = g; i < n; i++)
        if (e[i].cls == CL_NEAR) {
            first_near = i;
            break;
        }
    if (first_near >= 0) {
        float z0 = e[first_near].z;
        int asc = z0 > 0.0f && z0 <= P_F2_Z_C_SI;
        float zp = z0;
        for (int i = first_near + 1; asc && i < n; i++) {   /* 이후 z가 x와 함께 줄지 않음 */
            if (e[i].z < zp) asc = 0;
            zp = e[i].z;
        }
        c->cls = asc ? TC_ASC : TC_OBJ;
    }
}

void tc_frame(const float m[3], const cl_sample_t s[TC_ZONES], const cl_out_t o[TC_ZONES], float theta, int noreturn_ok,
              tc_frame_t *out) {
    memset(out, 0, sizeof *out);
    for (int k = 0; k < TC_ZONES; k++) out->zone_col[k] = TC_NONE;
    float h = cl_height(m);
    float n[3] = {-m[0] * h, -m[1] * h, -m[2] * h};
    float th = mx_wrap_pi(theta);   /* 방위는 [0, 2π)로 온다(mx_sinf 범위는 [−π, π]) */
    float lx = mx_cosf(th), ly = -mx_sinf(th);   /* θ 오른쪽 수평 단위 (cos θ, −sin θ) */
    int band[TC_ZONES], expect[TC_ZONES];
    float xs[TC_ZONES], zv[TC_ZONES];
    int nz = 0;
    for (int k = 0; k < TC_ZONES; k++) {
        const cl_out_t *q = &o[k];
        expect[k] = q->has_rhat && q->rhat <= P_TOF_RANGE_MAX_SI;
        float p[3];
        if (q->cls != CL_INVALID) {
            p[0] = s[k].t[0] + q->r * s[k].u[0];
            p[1] = s[k].t[1] + q->r * s[k].u[1];
            p[2] = s[k].t[2] + q->r * s[k].u[2];
        } else if (expect[k]) {   /* 리턴 없는 지면 예상 존: 지면 예상 점(그 밖의 무리턴 존은 열에 넣지 않는다) */
            p[0] = s[k].t[0] + q->rhat * s[k].u[0];
            p[1] = s[k].t[1] + q->rhat * s[k].u[1];
            p[2] = s[k].t[2] + q->rhat * s[k].u[2];
        } else {
            band[k] = NO_BAND;
            xs[k] = 0.0f;
            continue;
        }
        float np = n[0] * p[0] + n[1] * p[1] + n[2] * p[2];   /* x: 지면 평면 투영의 수평 길이(classify와 같다) */
        float vx = p[0] - np * n[0], vy = p[1] - np * n[1];
        xs[k] = q->cls != CL_INVALID ? q->x : mx_sqrtf(vx * vx + vy * vy);
        band[k] = floor_i((p[0] * lx + p[1] * ly) / P_F2_COL_BIN_SI);
        if (expect[k]) {
            out->n_expect++;
            if (q->cls != CL_INVALID) {
                out->n_expect_valid++;
                zv[nz++] = q->z;
            }
        }
    }
    /* 1단계: 기준 이동 */
    if (nz) {
        float zs[TC_ZONES];
        for (int i = 0; i < nz; i++) zs[i] = zv[i];
        sort_f(zs, nz);
        float zbar = median_sorted(zs, nz);
        int close = 0;
        for (int i = 0; i < nz; i++)
            if (zv[i] - zbar <= P_F2_G_Z_SI && zv[i] - zbar >= -P_F2_G_Z_SI) close++;
        if ((float)close >= P_F2_SHIFT_FRAC * (float)nz && (zbar > P_F2_G_Z_SI || zbar < -P_F2_G_Z_SI)) out->shift = 1;
    }
    /* 0단계: 띠 목록(오름차순) */
    for (int k = 0; k < TC_ZONES; k++) {
        if (band[k] == NO_BAND) continue;
        int found = -1;
        for (int c = 0; c < out->n_cols; c++)
            if (out->col[c].band == band[k]) found = c;
        if (found < 0) {
            if (out->n_cols == TC_COLS_MAX) continue;
            int c = out->n_cols++;
            while (c > 0 && out->col[c - 1].band > band[k]) {
                out->col[c] = out->col[c - 1];
                c--;
            }
            memset(&out->col[c], 0, sizeof out->col[c]);
            out->col[c].band = (int16_t)band[k];
        }
    }
    for (int k = 0; k < TC_ZONES; k++)
        for (int c = 0; c < out->n_cols; c++)
            if (band[k] != NO_BAND && out->col[c].band == band[k]) out->zone_col[k] = (uint8_t)c;
    if (out->shift) return;   /* SHIFT 프레임은 열 분류를 하지 않는다 */
    /* 2–4단계: 열마다 */
    for (int c = 0; c < out->n_cols; c++) {
        ent_t e[TC_ZONES];
        int ne = 0, n_exp = 0, n_exp_valid = 0;
        for (int k = 0; k < TC_ZONES; k++) {
            if (out->zone_col[k] != c) continue;
            if (expect[k]) {
                n_exp++;
                if (o[k].cls != CL_INVALID) n_exp_valid++;
            }
            if (o[k].cls == CL_GROUND || o[k].cls == CL_FAR || o[k].cls == CL_NEAR) {
                e[ne].x = xs[k];
                e[ne].z = o[k].z;
                e[ne].cls = o[k].cls;
                e[ne].measured = 1;
                ne++;
            } else if (o[k].cls == CL_INVALID && expect[k]) {   /* 무리턴 후보(3단계에서 판단) */
                e[ne].x = xs[k];
                e[ne].z = 0.0f;
                e[ne].cls = CL_INVALID;
                e[ne].measured = 0;
                ne++;
            }
        }
        tc_col_t *col = &out->col[c];
        col->valid = n_exp > 0 && (float)n_exp_valid >= P_F2_COL_VALID_MIN * (float)n_exp;
        if (!col->valid) continue;
        sort_ent(e, ne);
        /* 3단계: 가까운 GROUND 뒤의 리턴 없음 → FAR(무리턴 낙차). 꺼져 있으면 무리턴 항목을 뺀다 */
        int seen_ground = 0, w = 0;
        for (int i = 0; i < ne; i++) {
            if (e[i].cls == CL_GROUND) seen_ground = 1;
            if (e[i].cls == CL_INVALID) {
                if (!(noreturn_ok && seen_ground)) continue;
                e[i].cls = CL_FAR;
            }
            e[w++] = e[i];
        }
        classify_col(e, w, col);
    }
    for (int k = 0; k < TC_ZONES; k++)
        if (out->zone_col[k] != TC_NONE && out->col[out->zone_col[k]].cls == TC_ASC) out->zone_asc[k] = 1;
}
