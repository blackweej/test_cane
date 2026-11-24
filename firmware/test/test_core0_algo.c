/* 코어0 algo 시험 (명세 §4.4–§4.6, 식 4-4–4-7). 정답을 아는 합성 입력으로 본다.
 *   still:    중심화 계산이 식 4-4(double 직접 계산)와 맞다, 움직이면 Λ가 크다, 무효 표본은 W′에서 빠진다,
 *             창 밖 묶음은 빠진다, STILL.TH가 없으면 STILL을 선언하지 않는다
 *   acc_cal:  알려진 o·k로 만든 원시값을 되돌린다(식 8-1)
 *   stopinit: 첫 정지, 게이트 통과 시 정지 길이 가중 평균, 거부, 연속 일치(정지당 한 표), 경과 시간으로 넓어지는 폭(식 4-5),
 *             중력 재정렬(식 4-6)이 비력을 e_z로 돌린다, 뒤집힘 거부
 *   sweep:    알려진 스윕에서 반환점·T̂_sw·Ψ̂(식 4-7), 작은 진폭은 반환점 아님, 축이 연직이면 전방축 */
#include <math.h>
#include <stdio.h>

#include "acc_cal.h"
#include "params.h"
#include "quat.h"
#include "still.h"
#include "stopinit.h"
#include "sweep.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

static const double PI = 3.14159265358979323846;
static uint64_t lcg = 99;
static double gauss(void) {   /* 12개 균등 합 − 6 */
    double s = 0.0;
    for (int k = 0; k < 12; k++) {
        lcg = lcg * 6364136223846793005ull + 1442695040888963407ull;
        s += (double)(lcg >> 11) / 9007199254740992.0;
    }
    return s - 6.0;
}

#define BLK 17   /* 1667 Hz × 10 ms */

/* 정지 1 s: 중심화 계산 = 식 4-4 직접 계산(double) */
static void test_still_static(void) {
    static still_t st;
    still_init(&st);
    const float bias[3] = {0.001f, -0.002f, 0.0005f};
    double sum_f2 = 0, sf[3] = {0, 0, 0}, sww = 0;
    int n = 0, nv = 0;
    uint64_t t = 1000000;
    for (int b = 0; b < 100; b++) {
        for (int k = 0; k < BLK; k++, n++) {
            float f[3] = {(float)(0.3 + 0.02 * gauss()), (float)(-0.2 + 0.02 * gauss()), (float)(9.79 + 0.02 * gauss())};
            float w[3] = {(float)(bias[0] + 0.002 * gauss()), (float)(bias[1] + 0.002 * gauss()),
                          (float)(bias[2] + 0.002 * gauss())};
            int valid = (n % 10) != 3;   /* 구동 구간 표본 흉내 */
            still_sample(&st, f, w, bias, valid);
            if (valid) {
                nv++;
                for (int i = 0; i < 3; i++) sf[i] += f[i];
                sum_f2 += (double)f[0] * f[0] + (double)f[1] * f[1] + (double)f[2] * f[2];
                for (int i = 0; i < 3; i++) sww += ((double)w[i] - bias[i]) * ((double)w[i] - bias[i]);
            }
            t += 600;
        }
        still_block(&st, t);
    }
    still_stat_t s;
    still_eval(&st, t, 2000000ull, 0, &s);
    double nsf = sqrt(sf[0] * sf[0] + sf[1] * sf[1] + sf[2] * sf[2]);
    double g = G_STD;
    double resid = sum_f2 - 2.0 * g * nsf + nv * g * g;   /* 식 4-4의 합 형태(double) */
    double lam = (resid / (P_STILL_SIG_F_SI * (double)P_STILL_SIG_F_SI) +
                  sww / (P_STILL_SIG_W_SI * (double)P_STILL_SIG_W_SI)) / nv;
    printf("정지 Λ: 중심화 float %.6f, 직접 double %.6f, W′ %u (유효 %d)\n", s.lambda, lam, (unsigned)s.w, nv);
    CHECK((int)s.w == nv);
    CHECK(fabs(s.lambda - lam) < 1e-3 * lam);
    CHECK(fabsf(s.w_mean[0] - bias[0]) < 2e-4f && fabsf(s.w_mean[1] - bias[1]) < 2e-4f);
    CHECK(still_th_missing() ? s.still == 0 : 1);
    /* 창: 0.5 s 창이면 묶음 절반 */
    still_stat_t h;
    still_eval(&st, t, 500000ull, 0, &h);
    CHECK(h.w > 0 && h.w < s.w * 6 / 10);
}

static void test_still_moving(void) {
    static still_t st;
    still_init(&st);
    const float bias[3] = {0, 0, 0};
    uint64_t t = 0;
    for (int b = 0; b < 100; b++) {
        for (int k = 0; k < BLK; k++) {
            double ph = (b * BLK + k) / 1667.0 * 2 * PI * 1.0;
            float f[3] = {(float)(2.0 * sin(ph)), 0.0f, 9.8f};
            float w[3] = {0.0f, 0.0f, (float)(1.0 * cos(ph))};
            still_sample(&st, f, w, bias, 1);
            t += 600;
        }
        still_block(&st, t);
    }
    still_stat_t s;
    still_eval(&st, t, 2000000ull, 0, &s);
    printf("움직임 Λ: %.1f\n", s.lambda);
    CHECK(s.lambda > 100.0f);
}

/* (식 8-1) 알려진 o·k를 넣어 만든 원시값 f = o + k·f_참을 보정하면 f_참이 나온다(원시 1 LSB 반올림 안) */
static void test_acc_cal(void) {
    const double o[3] = {P_CAL_ACC_O_X_SI, P_CAL_ACC_O_Y_SI, P_CAL_ACC_O_Z_SI}, k[3] = {P_CAL_ACC_K_X, P_CAL_ACC_K_Y, P_CAL_ACC_K_Z};
    const double dir[7][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0.6, -0.48, 0.64}};
    for (int d = 0; d < 7; d++) {
        int16_t raw[3];
        for (int i = 0; i < 3; i++) raw[i] = (int16_t)lround((o[i] + k[i] * G_STD * dir[d][i]) / P_IMU_SENS_XL_SI);
        float f[3];
        acc_cal_apply(raw, f);
        for (int i = 0; i < 3; i++) CHECK(fabs(f[i] - G_STD * dir[d][i]) < 0.6 * P_IMU_SENS_XL_SI);
    }
    /* 보정 부호가 뒤집히면 걸린다: 영점만 있는 원시값은 0에 가깝다 */
    int16_t z[3];
    for (int i = 0; i < 3; i++) z[i] = (int16_t)lround(o[i] / P_IMU_SENS_XL_SI);
    float f0[3];
    acc_cal_apply(z, f0);
    for (int i = 0; i < 3; i++) CHECK(fabsf(f0[i]) < 0.6f * P_IMU_SENS_XL_SI);
}

static void test_bias(void) {
    si_t s;
    si_init(&s);
    float b1[3] = {0.010f, -0.020f, 0.005f};
    CHECK(si_bias(&s, b1, 0.5f, 1000000) == SI_FIRST);
    CHECK(s.b[0] == b1[0] && s.L == 0.5f);
    float big[3] = {P_IMU_GYRO_B0_MAX_SI * 1.5f, 0.0f, 0.0f};
    si_t s2;
    si_init(&s2);
    CHECK(si_bias(&s2, big, 0.5f, 0) == (SI_FIRST | SI_B0_BIG));
    /* 게이트 안: 가중 평균 (L·b_p + T·b_c)/(L + T) */
    float b2[3] = {b1[0] + 1e-4f, b1[1], b1[2]};
    CHECK(si_bias(&s, b2, 1.0f, 1500000) == SI_ACCEPT);
    CHECK(fabsf(s.b[0] - (0.5f * b1[0] + 1.0f * b2[0]) / 1.5f) < 1e-7f && fabsf(s.L - 1.5f) < 1e-6f);
    /* 게이트 밖(정지 중 느린 회전) → 거부, 서로 다른 후보는 계속 거부 */
    float r1[3] = {b1[0] + 0.01f, b1[1], b1[2]};
    float r2[3] = {b1[0] - 0.01f, b1[1], b1[2]};
    CHECK(si_bias(&s, r1, 1.0f, 2000000) == SI_REJECT);
    CHECK(si_bias(&s, r2, 1.0f, 2500000) == SI_REJECT);
    /* 같은 정지의 후보는 몇 번 같아도 표 하나다(정지 중 느린 회전이 바이어스가 되지 않는다) */
    for (int k = 0; k < 10; k++) CHECK(si_bias(&s, r1, 1.0f, 3000000 + (uint64_t)k * 500000) == SI_REJECT);
    CHECK(s.n_rej == 1);
    /* STILL.BIAS_VOTE_GAP 안에 다시 시작한 정지는 같은 정지다 */
    uint64_t gap = (uint64_t)P_STILL_BIAS_VOTE_GAP_US, now = 8000000;
    si_stop_end(&s, now);
    now += gap - 1;
    si_stop_begin(&s, now);
    CHECK(si_bias(&s, r1, 1.0f, now) == SI_REJECT && s.n_rej == 1);
    /* 다른 정지의 다른 값: 받지 않는다 */
    si_stop_end(&s, now);
    now += gap;
    si_stop_begin(&s, now);
    CHECK(si_bias(&s, r2, 1.0f, now) == SI_REJECT && s.n_rej == 2);
    /* 서로 다른 STILL.BIAS_AGREE번 연속 정지의 같은 값 → 마지막 후보로 바꾼다 */
    int fl = SI_REJECT;
    for (int k = 0; k < P_STILL_BIAS_AGREE; k++) {
        CHECK(fl == SI_REJECT);
        si_stop_end(&s, now);
        now += gap;
        si_stop_begin(&s, now);
        fl = si_bias(&s, r1, 1.0f, now);
    }
    CHECK(fl == SI_AGREE && s.b[0] == r1[0] && s.L == 1.0f && s.n_rej == 0 && !s.open);
    /* 경과 시간 Δt만큼 넓어진다(D·Δt): 바로 뒤에는 거부되는 차가 오래 뒤에는 통과 */
    float tol0 = (float)P_GND_BIAS_GATE_K_SIGMA * P_IMU_GYRO_ND_SI / sqrtf(1.0f) + P_GND_BIAS_GATE_ABS_SI;
    float c[3] = {s.b[0] + tol0 * 1.5f, s.b[1], s.b[2]};
    si_t s3 = s;
    CHECK(si_bias(&s3, c, 1.0f, s.t_accept + 1000) == SI_REJECT);
    uint64_t later = s.t_accept + (uint64_t)(tol0 / P_STILL_BIAS_DRIFT_SI * 1e6f);
    s3 = s;
    CHECK(si_bias(&s3, c, 1.0f, later) == SI_ACCEPT);
}

static void test_gravity(void) {
    double a = 7.0 * PI / 180.0;
    quatf q_true = {(float)cos(a / 2), (float)sin(a / 2), 0.0f, 0.0f};   /* 몸체가 x축으로 7° */
    quatf q_conj = {q_true.w, -q_true.x, -q_true.y, -q_true.z};
    float up[3] = {0.0f, 0.0f, (float)G_STD}, f_body[3];
    q_rotate(q_conj, up, f_body);                                         /* 정지 비력(몸체) */
    double e = 2.0 * PI / 180.0;
    quatf q_err = {(float)cos(e / 2), 0.3f * (float)sin(e / 2), (float)sin(e / 2), 0.0f};
    q_err = q_normalize(q_err);
    quatf q_est = q_mul(q_err, q_true);                                   /* 세계 쪽 기울기 오차 */
    quatf qc;
    CHECK(si_gravity(q_est, f_body, &qc));
    CHECK(qc.z == 0.0f);                                                  /* 축이 수평: 요는 그대로 */
    quatf q_new = q_normalize(q_mul(qc, q_est));
    float v[3];
    q_rotate(q_new, f_body, v);
    printf("중력 재정렬: v = (%.2e, %.2e, %.6f) / g\n", v[0] / G_STD, v[1] / G_STD, v[2] / G_STD);
    CHECK(fabsf(v[0]) < 1e-5f * G_STD && fabsf(v[1]) < 1e-5f * G_STD && fabsf(v[2] / G_STD - 1.0f) < 1e-5f);
    float down[3] = {0.0f, 0.0f, -(float)G_STD};                          /* 뒤집힘 */
    quatf keep = {9.0f, 0.0f, 0.0f, 0.0f};
    CHECK(!si_gravity(QUATF_IDENTITY, down, &keep) && keep.w == 9.0f);
}

/* ψ(t) = A·sin(2πft) 스윕. q = R_z(−ψ) ⊗ R_x(θ) (host/ref/synth.Motion과 같은 규약) */
static int run_sweep(double amp_deg, double f, double pitch_deg, double dur, sw_out_t *last_turn, int *n_turn,
                     int *n_switch) {
    sw_t s;
    sw_reset(&s);
    *n_turn = 0;
    *n_switch = 0;
    double A = amp_deg * PI / 180.0, th = pitch_deg * PI / 180.0;
    for (int k = 0; k < (int)(dur * 1667.0); k++) {
        double t = k / 1667.0;
        double psi = A * sin(2 * PI * f * t), dpsi = A * 2 * PI * f * cos(2 * PI * f * t);
        quatf qz = {(float)cos(-psi / 2), 0.0f, 0.0f, (float)sin(-psi / 2)};
        quatf qx = {(float)cos(th / 2), (float)sin(th / 2), 0.0f, 0.0f};
        quatf q = q_mul(qz, qx);
        quatf qc = {q.w, -q.x, -q.y, -q.z};
        float ww[3] = {0.0f, 0.0f, (float)-dpsi}, wb[3];
        q_rotate(qc, ww, wb);                                             /* 세계 각속도 → 몸체 */
        sw_out_t o;
        sw_sample(&s, q, wb, (uint64_t)(t * 1e6) + 1000000, &o);
        if (o.turn) {
            (*n_turn)++;
            *last_turn = o;
        }
        *n_switch += o.switched;
    }
    return 0;
}

static void test_sweep(void) {
    sw_out_t lt = {0};
    int nt, nsw;
    run_sweep(30.0, 0.5, 0.0, 6.2, &lt, &nt, &nsw);
    printf("스윕 ±30° 0.5 Hz: 반환점 %d, T̂_sw %.4f s, Ψ̂ %.3f°\n", nt, lt.T_sw, lt.Psi * 180.0 / PI);
    CHECK(nt == 6);                                     /* 0.5, 1.5, …, 5.5 s */
    CHECK(fabsf(lt.T_sw - 2.0f) < 0.002f);              /* t_k − t_{k−2} = 1/f */
    CHECK(fabsf(lt.Psi - (float)(30.0 * PI / 180.0)) < 1e-3f);
    run_sweep(4.0, 0.5, 0.0, 6.2, &lt, &nt, &nsw);      /* 진폭 F3.TP_MIN_AMP 아래 */
    CHECK(nt == 0);
    run_sweep(30.0, 0.5, 0.0, 2.2, &lt, &nt, &nsw);
    CHECK(nsw == 0);
    /* 축이 연직에 가까우면(지팡이 축이 몸체 −z쪽으로 49° 기운 장착에서 θ = −41°쯤) 전방축으로 바꾼다 */
    run_sweep(30.0, 0.5, -41.0, 2.2, &lt, &nt, &nsw);
    CHECK(nsw >= 1);
}

int main(void) {
    test_still_static();
    test_still_moving();
    test_acc_cal();
    test_bias();
    test_gravity();
    test_sweep();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}
