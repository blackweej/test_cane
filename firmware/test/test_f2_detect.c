/* F2 감지 시험 (명세 §6.2, tof_cols 0–4단계, f2_pipe 5–8단계). 정답을 아는 계단 장면으로 본다.
 * 지팡이 몸체 = 세계(q = 1), ToF 장착 자세는 레지스트리(MNT.TOF_POSE), IMU 높이 0.93 m 평지 기준. */
#include <math.h>
#include <stdio.h>

#include "f2_detect.h"
#include "params.h"
#include "quat.h"
#include "tof_cols.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define H 0.93f
typedef enum { SC_FLAT, SC_DOWN1, SC_DOWN2, SC_UP1, SC_SHIFT, SC_HOLE, SC_DARK } scene_t;

/* 장면 광선 추적: 리턴 거리(없으면 −1). TOF.RANGE_MAX 밖은 리턴 없음 */
static float cast(scene_t sc, const float u[3]) {
    float r = -1.0f;
    if (u[2] >= 0.0f) return -1.0f;
    float rg = (sc == SC_SHIFT ? H + 0.10f : H) / -u[2];   /* SHIFT: 바닥이 추정보다 10 cm 낮다 */
    float yg = rg * u[1];
    /* ToF(−20° 장착)의 가장 아래 행은 지면을 수평 약 1.1 m부터 본다. 모서리 앞에 지면 행이 둘 이상 들게 둔다 */
    const float Y0 = 1.8f, D = 0.17f;
    switch (sc) {
        case SC_FLAT:
        case SC_SHIFT:
        case SC_DARK:
            r = rg;
            break;
        case SC_DOWN1:
        case SC_HOLE:
            if (yg < Y0) r = rg;
            else if (sc == SC_HOLE) r = -1.0f;                         /* 깊은 낙차: 리턴 없음 */
            else r = (H + D) / -u[2];
            break;
        case SC_DOWN2: {   /* 내려가는 계단: 첫 모서리 Ys, 단너비 RUN, 단높이 RISE. ToF 두 행이 서로 다른 디딤판에 닿게 완만하게 */
            const float Ys = 1.3f, RUN = 0.4f, RISE = 0.12f;
            r = -1.0f;                                               /* 계단보다 얕은 광선은 디딤판을 지나친다(리턴 없음) */
            for (int i = 0; i < 8; i++) {                            /* 층 i(바닥 −H − i·RISE, y < Ys + i·RUN)에 처음 닿는 곳 */
                float ri = (H + (float)i * RISE) / -u[2];
                if (ri * u[1] < Ys + (float)i * RUN) {
                    r = ri;
                    break;
                }
            }
            break;
        }
        case SC_UP1: {
            const float Yu = 1.7f, Hu = 0.17f;
            if (yg < Yu) {
                r = rg;
            } else if (u[1] > 0.0f) {
                float z_at = Yu * u[2] / u[1];                       /* 챌판 위치에서 광선 높이(IMU 기준) */
                if (z_at < -H + Hu) r = Yu / u[1];                    /* 챌판 */
                else r = (H - Hu) / -u[2];                            /* 디딤판 */
            }
            break;
        }
    }
    if (r > P_TOF_RANGE_MAX_SI) r = -1.0f;
    return r;
}

static void frame(scene_t sc, float theta, int noreturn_ok, int dark_ratio_pct, tc_frame_t *fr) {
    static const float qv[4] = P_MNT_TOF_POSE_R_BODY_QUAT_WXYZ;
    quatf q = q_normalize((quatf){qv[0], qv[1], qv[2], qv[3]});
    float m[3] = {0.0f, 0.0f, -1.0f / H};
    cl_sample_t s[TC_ZONES];
    cl_out_t o[TC_ZONES];
    for (int k = 0; k < TC_ZONES; k++) {
        float d[3];
        tc_zone_dir(k, d);
        q_rotate(q, d, s[k].u);
        s[k].t[0] = s[k].t[1] = s[k].t[2] = 0.0f;
        float r = cast(sc, s[k].u);
        if (sc == SC_DARK && (k * 37) % 100 < dark_ratio_pct) r = -1.0f;   /* 직사광: 일부 존 무효 */
        s[k].r = r > 0.0f ? r : 0.0f;
        s[k].valid = r > 0.0f;
        s[k].sigma_r = 0.01f;
        s[k].beta = 0.0f;
        cl_judge(m, &s[k], &o[k]);
    }
    tc_frame(m, s, o, theta, noreturn_ok, fr);
}

static int count_cls(const tc_frame_t *fr, int cls) {
    int n = 0;
    for (int c = 0; c < fr->n_cols; c++)
        if (fr->col[c].valid && fr->col[c].cls == cls) n++;
    return n;
}

static int count_valid_non(const tc_frame_t *fr, int cls) {   /* FLAT도 cls도 아닌 분류의 유효 열 수 */
    int n = 0;
    for (int c = 0; c < fr->n_cols; c++)
        if (fr->col[c].valid && fr->col[c].cls != TC_FLAT && fr->col[c].cls != cls) n++;
    return n;
}

/* 기하 장면 → 열 분류(0–4단계). 프레임 판정(인접 열 수)은 test_decide에서 따로 본다:
 * 균일 격자 임시 모형에서는 먼 행(약 1.5 m 밖)의 존 간격이 F2.COL_BIN보다 넓어 띠가 하나씩 비므로(시험 3 T3-2.7에서 실측으로 볼 것)
 * 한 프레임의 인접 열 수는 장면 배치에 크게 달린다 */
static void test_columns(void) {
    tc_frame_t fr;
    frame(SC_FLAT, 0.0f, 1, 0, &fr);
    printf("평지: 열 %d, 유효 지면 예상 %d/%d\n", fr.n_cols, fr.n_expect_valid, fr.n_expect);
    CHECK(!fr.shift && fr.n_expect > 0 && fr.n_expect_valid == fr.n_expect);
    CHECK(count_cls(&fr, TC_FLAT) >= 3 && count_valid_non(&fr, TC_FLAT) == 0);

    frame(SC_DOWN1, 0.0f, 1, 0, &fr);
    int nd = count_cls(&fr, TC_DROP);
    printf("한 단 내려감(1.8 m): DROP 열 %d\n", nd);
    CHECK(nd >= 2 && count_valid_non(&fr, TC_DROP) == 0);
    for (int c = 0; c < fr.n_cols; c++)
        if (fr.col[c].valid && fr.col[c].cls == TC_DROP)   /* x_e = 처음 GROUND가 아닌 존: 모서리 너머 아래 바닥에 닿은 행 */
            CHECK(fabsf(fr.col[c].depth - 0.17f) < 0.01f && fr.col[c].x_e > 1.8f);

    frame(SC_DOWN2, 0.0f, 1, 0, &fr);
    printf("내려가는 계단: DESC 열 %d, DROP 열 %d\n", count_cls(&fr, TC_DESC), count_cls(&fr, TC_DROP));
    CHECK(count_cls(&fr, TC_DESC) >= 1);

    frame(SC_UP1, 0.0f, 1, 0, &fr);
    int n_asc_zone = 0;
    for (int k = 0; k < TC_ZONES; k++) n_asc_zone += fr.zone_asc[k];
    printf("한 단 올라감(1.7 m): ASC 열 %d, ASC 존 %d\n", count_cls(&fr, TC_ASC), n_asc_zone);
    CHECK(count_cls(&fr, TC_ASC) >= 3 && n_asc_zone > 0);

    frame(SC_SHIFT, 0.0f, 1, 0, &fr);
    CHECK(fr.shift && count_valid_non(&fr, TC_FLAT) == 0);

    frame(SC_HOLE, 0.0f, 1, 0, &fr);     /* 무리턴 낙차: 켜면 DROP, 깊이는 Z_D */
    printf("리턴 없는 낙차(1.8 m): DROP 열 %d\n", count_cls(&fr, TC_DROP));
    CHECK(count_cls(&fr, TC_DROP) >= 2);
    for (int c = 0; c < fr.n_cols; c++)
        if (fr.col[c].valid && fr.col[c].cls == TC_DROP) CHECK(fabsf(fr.col[c].depth - P_GND_Z_D_SI) < 1e-6f);
    frame(SC_HOLE, 0.0f, 0, 0, &fr);     /* F2 비가용: 무리턴 해석 끔 */
    CHECK(count_cls(&fr, TC_DROP) == 0);

    frame(SC_DOWN1, 0.3f, 1, 0, &fr);    /* 방위가 돌아도 같은 장면이면 DROP 열 */
    CHECK(count_cls(&fr, TC_DROP) >= 1);
}

/* 5단계 프레임 판정: 열을 직접 만든다 */
static void mkframe(tc_frame_t *fr, const uint8_t *cls, int n, int invalid_at) {
    for (unsigned b = 0; b < sizeof *fr; b++) ((unsigned char *)fr)[b] = 0;
    fr->n_cols = (uint8_t)n;
    fr->n_expect = fr->n_expect_valid = 10;
    for (int c = 0; c < n; c++) {
        fr->col[c].band = (int16_t)(c - n / 2);
        fr->col[c].valid = c != invalid_at;
        fr->col[c].cls = cls[c];
        fr->col[c].x_e = 1.5f + 0.1f * (float)c;
        fr->col[c].depth = 0.17f;
    }
}

static void test_decide(void) {
    tc_frame_t fr;
    f2_dec_t d;
    uint8_t a[] = {TC_FLAT, TC_DROP, TC_DROP, TC_DROP, TC_FLAT};
    mkframe(&fr, a, 5, -1);
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_DROP && fabsf(d.x_e - 1.7f) < 1e-6f && fabsf(d.depth - 0.17f) < 1e-6f);
    uint8_t b[] = {TC_DROP, TC_FLAT, TC_DROP, TC_DROP, TC_FLAT};       /* 인접 2 < F2.MIN_COLS */
    mkframe(&fr, b, 5, -1);
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_NONE);
    mkframe(&fr, a, 5, 2);                                              /* 가운데 열 무효 → 끊김 */
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_NONE);
    uint8_t c[] = {TC_DESC, TC_DESC, TC_DROP, TC_FLAT, TC_FLAT};      /* DESC·DROP은 한 무리, 많은 쪽 */
    mkframe(&fr, c, 5, -1);
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_DOWN);
    uint8_t e[] = {TC_ASC, TC_ASC, TC_ASC, TC_DROP, TC_DROP, TC_DROP, TC_FLAT};   /* 하강·낙차가 이긴다 */
    mkframe(&fr, e, 7, -1);
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_DROP);
    uint8_t g[] = {TC_ASC, TC_ASC, TC_ASC, TC_FLAT};
    mkframe(&fr, g, 4, -1);
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_UP);
    fr.shift = 1;
    f2_decide(&fr, &d);
    CHECK(d.kind == F2K_NONE);
}

static void test_time(void) {
    f2_t f;
    f2_out_t o;
    tc_frame_t fr;
    uint8_t cls[] = {TC_DROP, TC_DROP, TC_DROP};
    mkframe(&fr, cls, 3, -1);
    f2_dec_t d_drop = {F2K_DROP, 2.0f, 0.17f}, d_none = {F2K_NONE, 0.0f, 0.0f}, d_jump = {F2K_DROP, 2.5f, 0.17f};
    f2_init(&f);
    uint64_t t = 1000000, dt = 90000;
    f2_frame(&f, t, &fr, &d_drop, 0, &o);
    CHECK(!o.note && o.down_st == 1);                  /* CAND */
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    CHECK(o.note && o.note_kind == F2K_DROP && o.down_st == 2 && o.x_e == 2.0f);   /* k = 2 / n = 3 */
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    CHECK(!o.note);                                    /* 예고는 NOTE 진입 때 한 번 */
    for (int k = 0; k < (int)(P_F2_REARM_T_SI / 0.09f) + 2; k++) f2_frame(&f, t += dt, &fr, &d_none, 0, &o);
    CHECK(o.down_st == 0);                             /* F2.REARM_T 동안 없음 → NONE */
    /* x_e가 F2.XE_CONT 넘게 튀면 다시 센다 */
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    f2_frame(&f, t += dt, &fr, &d_jump, 0, &o);
    CHECK(!o.note && o.down_st == 1);
    f2_frame(&f, t += dt, &fr, &d_jump, 0, &o);
    CHECK(o.note);
    for (int k = 0; k < (int)(P_F2_REARM_T_SI / 0.09f) + 2; k++) f2_frame(&f, t += dt, &fr, &d_none, 0, &o);
    /* CAND에서 n프레임 동안 조건 미달 → NONE */
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    for (int k = 0; k < P_F2_VOTE_DOWN_N; k++) f2_frame(&f, t += dt, &fr, &d_none, 0, &o);
    CHECK(o.down_st == 0);
    /* LOCKED 동안 CAND를 얼린다 */
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    CHECK(o.down_st == 1);
    for (int k = 0; k < 10; k++) {
        f2_frame(&f, t += dt, &fr, &d_drop, 1, &o);
        CHECK(!o.note && o.down_st == 1);
    }
    f2_frame(&f, t += dt, &fr, &d_drop, 0, &o);
    CHECK(o.note);
    /* 가용성: 유효 비율이 F2.AVAIL_OFF.ratio 아래로 hold 넘게 → 비가용(상태기계 NONE), UNAVAIL_NOTIFY 넘게 → 알림, 복귀 알림 */
    tc_frame_t dark = fr;
    dark.n_expect_valid = 2;
    int on = 0, off = 0, unavail_k = -1;
    for (int k = 0; k < 200; k++) {
        f2_frame(&f, t += dt, &dark, &d_drop, 0, &o);
        on += o.unavail_on;
        if (!o.avail && unavail_k < 0) unavail_k = k;
    }
    CHECK(unavail_k >= (int)(P_F2_AVAIL_OFF_HOLD_SI / 0.09f) - 1 && on == 1 && f.down.st == 0 && !o.note);
    for (int k = 0; k < 60; k++) {
        f2_frame(&f, t += dt, &fr, &d_none, 0, &o);
        off += o.unavail_off;
    }
    CHECK(o.avail && off == 1);
}

int main(void) {
    test_columns();
    test_decide();
    test_time();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}
