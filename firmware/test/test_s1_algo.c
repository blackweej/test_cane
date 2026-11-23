/* S1 algo 단위 시험 (호스트). 정답을 아는 합성 입력으로 먼저 본다(CLAUDE.md 테스트 원칙).
 *   clockfit: 알려진 a·β로 만든 DEN 쌍에서 복원, 잔차, 1시간 떨어진 시각 대응, 쌍 부족·범위 초과 거부
 *   quat:     q_propagate = 식 4-2를 손으로 계산한 값, 정규화
 *   us_decode: PIO 계수 → 시각(경계: 시간 초과 0xFFFFFFFF, 상승만 있고 하강 없음), 거리, 상태 비트
 *   us_start_check: 시작 시각 ↔ PIO FIFO 짝(코어1 정체, 실측된 6바퀴 밀림)
 *   imu_fifo: 자이로·가속도·타임스탬프 묶기, DEN LSB, 타임스탬프 없는 표본, CFG_CHANGE, 짝 없는 낱말 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "clockfit.h"
#include "imu_fifo.h"
#include "params.h"
#include "quat.h"
#include "us_decode.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

/* ── clockfit ── */
static uint64_t lcg_state = 12345;
static double urand(void) {  /* [−0.5, 0.5) */
    lcg_state = lcg_state * 6364136223846793005ull + 1442695040888963407ull;
    return (double)(lcg_state >> 11) / 9007199254740992.0 - 0.5;
}

static void test_clockfit(void) {
    /* 칩 시계가 Pico보다 β = +85 ppm 빠르게 가는 경우, a = 3.2 s, DEN 12.5 Hz × 10 s = 125쌍 */
    const double beta = 85e-6, a = 3.2e6;
    enum { N = 125 };
    uint64_t ti[N], tp[N];
    for (int i = 0; i < N; i++) {
        ti[i] = 1000000000ull + (uint64_t)i * 80000ull + (uint64_t)(i % 3) * 7ull;  /* 칩 시각 µs */
        double p = a + (1.0 + beta) * (double)ti[i] + 200.0 * urand();               /* ±100 µs 지터 */
        tp[i] = (uint64_t)llround(p);
    }
    clk_model_t m = {0};
    CHECK(clk_fit(ti, tp, N, &m) == 1);
    CHECK(fabs(m.beta - beta) < 2e-6);
    CHECK(m.rms_us > 30.0f && m.rms_us < 80.0f);   /* 균등 ±100 µs의 RMS 57.7 µs */
    CHECK(m.max_us <= 130.0f);   /* 지터 한계 100 µs + 맞춘 직선과 참 직선의 차 */
    /* 창 안 시각 대응: 지터 없는 참값과 ≤ 30 µs */
    uint64_t q = 0;
    uint64_t tq = ti[60] + 12345;
    CHECK(clk_map(&m, tq, &q) == 1);
    double truth = a + (1.0 + beta) * (double)tq;
    CHECK(fabs((double)q - truth) < 30.0);
    /* 원점에서 30분 떨어진 시각: β 오차 2e-6 × 1.8e9 µs = 3.6 ms까지 허용(식 그대로 외삽, 판정에는 창 안만 씀) */
    tq = ti[0] + 1800000000ull;
    CHECK(clk_map(&m, tq, &q) == 1);
    truth = a + (1.0 + beta) * (double)tq;
    CHECK(fabs((double)q - truth) < 4000.0);
    /* 원점 차가 int32를 넘으면 거부(코어0에서 int64↔float 변환을 쓰지 않기 위해) */
    CHECK(clk_map(&m, ti[0] + 2200000000ull, &q) == 0);
    /* 쌍 부족, 같은 시각만 */
    clk_model_t z = {0};
    CHECK(clk_fit(ti, tp, 1, &z) == 0 && z.valid == 0);
    uint64_t same[3] = {5, 5, 5};
    CHECK(clk_fit(same, same, 3, &z) == 0);
    CHECK(clk_map(&z, 5, &q) == 0);
    /* 실제 ODR: 1667 표본이 1.0006 s에 걸치면 1666 Hz */
    float r = clk_rate_hz(1667, 1000, 1000 + 1000600);
    CHECK(fabsf(r - 1665.0f) < 0.1f);
    CHECK(clk_rate_hz(1, 0, 10) == 0.0f);
}

/* ── quat ── */
static void test_quat(void) {
    const float w[3] = {0.3f, -1.2f, 2.0f}, b[3] = {0.01f, 0.02f, -0.03f};
    const float dt = 1.0f / (float)P_IMU_ODR;
    quatf q = {0.9f, 0.1f, -0.3f, 0.2f};
    q = q_normalize(q);
    quatf r = q_propagate(q, w, b, dt);
    /* 식 4-2를 double로 손계산 */
    double px = (w[0] - b[0]) * (double)dt, py = (w[1] - b[1]) * (double)dt, pz = (w[2] - b[2]) * (double)dt;
    double th = sqrt(px * px + py * py + pz * pz);
    double c = cos(th / 2), s = sin(th / 2) / th;
    double dq[4] = {c, s * px, s * py, s * pz};
    double e[4] = {q.w * dq[0] - q.x * dq[1] - q.y * dq[2] - q.z * dq[3],
                   q.w * dq[1] + q.x * dq[0] + q.y * dq[3] - q.z * dq[2],
                   q.w * dq[2] - q.x * dq[3] + q.y * dq[0] + q.z * dq[1],
                   q.w * dq[3] + q.x * dq[2] - q.y * dq[1] + q.z * dq[0]};
    double n = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2] + e[3] * e[3]);
    CHECK(fabs(r.w - e[0] / n) < 1e-6 && fabs(r.x - e[1] / n) < 1e-6);
    CHECK(fabs(r.y - e[2] / n) < 1e-6 && fabs(r.z - e[3] / n) < 1e-6);
    CHECK(fabsf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z - 1.0f) < 1e-6f);
    /* 각속도 = 바이어스면 자세가 변하지 않는다 */
    quatf u = q_propagate(q, b, b, dt);
    CHECK(fabsf(u.w - q.w) < 3e-7f && fabsf(u.z - q.z) < 3e-7f);   /* 재정규화 몇 ulp */
}

/* ── us_decode ── */
static void test_us_decode(void) {
    us_seq_cfg_t c = {(uint32_t)P_US_TRIG_PULSE_TICKS, (uint32_t)P_US_NOECHO_MAX_TICKS, (uint32_t)P_US_GUARD_TICKS,
                      (uint32_t)P_USU_NOECHO_HOLD_TICKS, (uint32_t)P_US_PIO_TICK_US};
    const uint64_t t0 = 5000000000ull;  /* u64 큰 시각 */
    /* 아래: 듣기 시작 200 틱 뒤 상승, 6000 틱 뒤 하강 → 폭 5800 µs → r = 343·5.8e-3/2 = 0.9947 m */
    uint32_t dw[2] = {c.down_wait_ticks - 200u, c.down_wait_ticks - 6000u};
    /* 위: 듣기 시작 400 틱 뒤 상승, 하강 없음(유지 시간 초과) */
    uint32_t uw[2] = {c.up_wait_ticks - 400u, US_PIO_TIMEOUT};
    us_edges_t d, u;
    us_decode_frame(t0, &c, dw, uw, &d, &u);
    const uint64_t tk = c.tick_us;
    CHECK(d.t_trig == t0 && d.t_listen == t0 + c.trig_ticks * tk);
    CHECK(d.rose && d.fell && d.t_rise == d.t_listen + 200 * tk && d.t_fall == d.t_listen + 6000 * tk);
    CHECK(u.t_trig == d.t_fall + c.guard_ticks * tk);
    CHECK(u.rose && !u.fell && u.t_fall == u.t_listen + (uint64_t)(c.up_wait_ticks + 1u) * tk);
    us_sample_t sd = us_down_sample(&d, 0), su = us_up_sample(&u, 1);
    CHECK(sd.status == 0 && sd.r_mm == 995);
    CHECK(sd.t_tx == d.t_rise && sd.t_rx == d.t_fall);
    CHECK(su.status == (US_ST_NOECHO | US_ST_FALL_TIMEOUT | US_ST_PTR_ACTIVE) && su.r_mm == US_R_INVALID);
    /* 둘 다 상승 없음: 위 트리거는 아래 듣기 구간 끝(N+1틱) + 잔향 대기 뒤 */
    uint32_t to[2] = {US_PIO_TIMEOUT, US_PIO_TIMEOUT};
    us_decode_frame(t0, &c, to, to, &d, &u);
    CHECK(!d.rose && d.t_fall == d.t_listen + (uint64_t)(c.down_wait_ticks + 1u) * tk);
    CHECK(u.t_trig == d.t_fall + c.guard_ticks * tk);
    sd = us_down_sample(&d, 0);
    su = us_up_sample(&u, 0);
    CHECK(sd.status == (US_ST_NOECHO | US_ST_NO_RESPONSE) && sd.t_tx == 0 && sd.t_rx == 0);
    CHECK(su.status == (US_ST_NOECHO | US_ST_NO_RESPONSE));
    /* 위: USU.ALIVE_T를 넘겨 오른 핑은 무응답 표시(거리는 그대로) */
    uint32_t alive_ticks = (uint32_t)(P_USU_ALIVE_T_US / P_US_PIO_TICK_US);
    uint32_t late[2] = {c.up_wait_ticks - (alive_ticks + 1u), c.up_wait_ticks - (alive_ticks + 3000u)};
    us_decode_frame(t0, &c, dw, late, &d, &u);
    su = us_up_sample(&u, 0);
    CHECK((su.status & US_ST_NO_RESPONSE) && !(su.status & US_ST_NOECHO) && su.r_mm == 514);  /* 2999 µs → 0.51433 m */
    /* 위: USU.R_MAX 넘는 에코는 무에코 */
    uint32_t far_w = (uint32_t)(2.0f * P_USU_R_MAX_SI / P_US_SOUND_SPEED_SI * 1e6f) + 100u;
    uint32_t far[2] = {c.up_wait_ticks - 300u, c.up_wait_ticks - 300u - far_w};
    us_decode_frame(t0, &c, dw, far, &d, &u);
    su = us_up_sample(&u, 0);
    CHECK(su.status == US_ST_NOECHO && su.r_mm == US_R_INVALID);
    /* 아래: 폭 ≥ US.ECHO_TIMEOUT이면 무에코 */
    uint32_t wide_w = (uint32_t)P_US_ECHO_TIMEOUT_US / (uint32_t)P_US_PIO_TICK_US;
    uint32_t wide[2] = {c.down_wait_ticks - 10u, c.down_wait_ticks - 10u - wide_w};
    us_decode_frame(t0, &c, wide, far, &d, &u);
    sd = us_down_sample(&d, 0);
    CHECK(sd.status == US_ST_NOECHO);
}

/* ── imu_fifo ── */
static void word(uint8_t w[7], uint8_t sensor, uint8_t cnt, int16_t a, int16_t b, int16_t c) {
    w[0] = (uint8_t)((sensor << 3) | (cnt << 1));
    w[1] = (uint8_t)a; w[2] = (uint8_t)((uint16_t)a >> 8);
    w[3] = (uint8_t)b; w[4] = (uint8_t)((uint16_t)b >> 8);
    w[5] = (uint8_t)c; w[6] = (uint8_t)((uint16_t)c >> 8);
}

static void test_imu_fifo(void) {
    imu_fifo_state_t s;
    imu_fifo_init(&s);
    imu_raw_t o;
    uint8_t w[7];
    /* 슬롯 0: TS, G(Z LSB 1 = DEN), XL → 셋이 차는 순간 나온다 */
    word(w, IMU_TAG_TS, 0, 0x5678, 0x1234, 0);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_GYRO, 0, -100, 200, 301);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_XL, 0, 1, -2, 2049);
    CHECK(imu_fifo_push(&s, w, &o) == 1);
    CHECK(o.chip_ts == 0x12345678u && o.gyro[0] == -100 && o.gyro[2] == 301 && o.accel[2] == 2049);
    CHECK(o.flags == IMU_FIFO_DEN);
    /* 슬롯 1: TS 없음, XL 먼저 → 다음 슬롯이 열릴 때 직전 칩 시각 + STALE로 나온다 */
    word(w, IMU_TAG_XL, 1, 5, 6, 7);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_GYRO, 1, 8, 9, 10);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_CFG_CHANGE, 1, 0, 0, 0);
    CHECK(imu_fifo_push(&s, w, &o) == 0 && s.n_cfg_change == 1);
    word(w, IMU_TAG_TS, 2, 0x0001, 0x0002, 0);
    CHECK(imu_fifo_push(&s, w, &o) == 1);
    CHECK(o.chip_ts == 0x12345678u && o.flags == IMU_FIFO_TS_STALE && o.gyro[2] == 10 && o.accel[0] == 5);
    /* 슬롯 2: 자이로만 오고 슬롯 3이 열림 → 짝 없는 낱말 1 */
    word(w, IMU_TAG_GYRO, 2, 1, 1, 1);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_GYRO, 3, 1, 1, 1);
    CHECK(imu_fifo_push(&s, w, &o) == 0 && s.n_orphan == 1);
    /* 모르는 태그 */
    word(w, 0x12, 3, 0, 0, 0);
    CHECK(imu_fifo_push(&s, w, &o) == 0 && s.n_unknown == 1);
    /* tag_cnt 3 → 0 순환 */
    word(w, IMU_TAG_XL, 3, 0, 0, 0);
    CHECK(imu_fifo_push(&s, w, &o) == 0);
    word(w, IMU_TAG_TS, 0, 0x0003, 0x0000, 0);
    /* 슬롯 3은 타임스탬프가 없어 직전 칩 시각(짝 없던 슬롯 2의 0x00020001) + STALE */
    CHECK(imu_fifo_push(&s, w, &o) == 1 && o.chip_ts == 0x00020001u &&
          o.flags == (IMU_FIFO_DEN | IMU_FIFO_TS_STALE));   /* 자이로 Z = 1 → DEN 비트 */
}

/* 짝 규칙(§13 #55): FIFO 4낱말 = 2바퀴, 대기열 8칸을 흉내 낸다. 코어1이 N바퀴 동안 못 꺼내도 짝이 밀리지 않아야 한다 */
static void test_us_pairing(void) {
    enum { DEPTH = 4, CAP = 8 };
    CHECK(us_start_check(0, CAP, 0, 0, DEPTH) == US_START_OK);
    CHECK(us_start_check(1, CAP, 2, 2, DEPTH) == US_START_OK);
    CHECK(us_start_check(2, CAP, 4, 4, DEPTH) == US_START_HOLD);    /* 자리 없음: 쏘지 않는다 */
    CHECK(us_start_check(8, CAP, 4, 4, DEPTH) == US_START_SYNC);    /* 실측된 상태: 대기열 8, FIFO 2바퀴 */
    CHECK(us_start_check(6, CAP, 0, 0, DEPTH) == US_START_SYNC);    /* 그 뒤 계속된 상태: 6바퀴 밀림 */
    CHECK(us_start_check(0, CAP, 2, 2, DEPTH) == US_START_SYNC);    /* 반대쪽(시각 없는 낱말) */
    CHECK(us_start_check(1, CAP, 2, 0, DEPTH) == US_START_SYNC);    /* 한쪽만 */
    CHECK(us_start_check(CAP, CAP, 2 * CAP, 2 * CAP, 64) == US_START_HOLD);   /* 대기열이 참 */
    /* 정체 20바퀴 뒤 정상 소비 100바퀴: 꺼낸 시각이 늘 그 낱말을 만든 바퀴의 것 */
    uint32_t pend[16], word[16], np = 0, nw = 0, held = 0;
    for (uint32_t k = 0; k < 120; k++) {
        us_start_t s = us_start_check(np, CAP, 2 * nw, 2 * nw, DEPTH);
        CHECK(s != US_START_SYNC);
        if (s == US_START_OK) {
            pend[np++] = k;
            if (2 * nw < DEPTH) word[nw++] = k;   /* push noblock */
        } else {
            held++;
        }
        while (k >= 20 && nw) {
            CHECK(np && pend[0] == word[0]);
            np--;
            nw--;
            memmove(pend, pend + 1, np * sizeof pend[0]);
            memmove(word, word + 1, nw * sizeof word[0]);
        }
    }
    CHECK(held > 0 && np == 0 && nw == 0);
}

int main(void) {
    test_us_pairing();
    test_clockfit();
    test_quat();
    test_us_decode();
    test_imu_fifo();
    if (fails) {
        printf("%d 실패\n", fails);
        return 1;
    }
    printf("S1 algo 시험 통과\n");
    return 0;
}
