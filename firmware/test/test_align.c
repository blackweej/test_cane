/* align 시험 (명세 §5.3, I4 깨뜨리기, 시험 3 T3-0.4·0.5).
 * 펌웨어의 core1/align.c를 그대로 호스트에서 빌드하고(CANE_HOST_REPLAY: fw_time.h 호스트 판), 자세 링을 att_prop.c와 같은
 * seqlock 순서로 채워 본다.
 *   I4: 최신 항목보다 늦은 시각 → NOT_READY(외삽하지 않는다). 링에서 이미 밀려난 시각 → DROPPED.
 *   보간: 이웃 두 항목 사이 정규화 선형 보간, 반구 맞춤(q와 −q).
 *   경계: epoch가 바뀌는 두 항목 사이는 보간하지 않고 가까운 항목 그대로, u32 µs 넘어가는 시각(2³²)을 끼는 보간,
 *         쓰는 중인 칸(lock 홀수)은 일관된 값을 못 읽음 → NOT_READY. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "align.h"
#include "core_shared.h"
#include "mathx.h"
#include "params.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define DT_US 600u                      /* 이웃 표본 간격(1667 Hz) */
#define RAD_PER_STEP 0.002f             /* 표본마다 z축 둘레 회전 [rad] */

static quatf yaw(float a) { return (quatf){mx_cosf(a / 2.0f), 0.0f, 0.0f, mx_sinf(a / 2.0f)}; }

/* att_prop_sample과 같은 순서: lock 홀수 → 자료 → lock 짝수 → widx++ */
static void push(uint64_t t, quatf q, uint16_t epoch) {
    pose_ring_t *r = &g_pose_ring;
    pose_entry_t *e = &r->e[r->widx & (P_TIME_RING_LEN - 1u)];
    e->lock++;
    e->t_pico = t;
    e->q = q;
    e->epoch = epoch;
    e->seq = (uint16_t)r->widx;
    e->lock++;
    r->widx = r->widx + 1u;
}

static float yaw_of(quatf q) { return 2.0f * mx_atan2f(q.z, q.w); }

static void reset(void) { memset(&g_pose_ring, 0, sizeof g_pose_ring); }

static void test_basic(uint64_t t0) {
    reset();
    quatf q;
    uint16_t ep;
    CHECK(al_pose_at(t0, &q, &ep) == AL_NOT_READY);   /* 빈 링 */
    for (uint32_t k = 0; k < 100; k++) push(t0 + k * DT_US, yaw(RAD_PER_STEP * (float)k), k < 50 ? 0u : 1u);
    uint64_t newest = t0 + 99u * DT_US;
    /* I4: 최신보다 1 µs라도 늦으면 외삽하지 않는다 */
    CHECK(al_pose_at(newest + 1u, &q, &ep) == AL_NOT_READY);
    CHECK(al_pose_at(newest, &q, &ep) == AL_OK && ep == 1u);
    CHECK(fabsf(yaw_of(q) - RAD_PER_STEP * 99.0f) < 1e-5f);
    /* 보간: 표본 10과 11 사이 1/4 지점(같은 epoch 0) */
    CHECK(al_pose_at(t0 + 10u * DT_US + DT_US / 4u, &q, &ep) == AL_OK && ep == 0u);
    CHECK(fabsf(yaw_of(q) - RAD_PER_STEP * 10.25f) < 1e-5f);
    /* epoch 경계(49 → 50): 보간하지 않고 가까운 항목 그대로 */
    CHECK(al_pose_at(t0 + 49u * DT_US + DT_US / 4u, &q, &ep) == AL_OK && ep == 0u);
    CHECK(fabsf(yaw_of(q) - RAD_PER_STEP * 49.0f) < 1e-6f);
    CHECK(al_pose_at(t0 + 49u * DT_US + 3u * DT_US / 4u, &q, &ep) == AL_OK && ep == 1u);
    CHECK(fabsf(yaw_of(q) - RAD_PER_STEP * 50.0f) < 1e-6f);
    /* 가장 오래된 항목보다 이르면 DROPPED */
    CHECK(al_pose_at(t0 - 1u, &q, &ep) == AL_DROPPED);
}

static void test_wrap(void) {
    /* 링이 여러 번 돌면 앞 시각은 밀려나 DROPPED, 최근은 OK */
    reset();
    uint64_t t0 = 1000000u;
    uint32_t n = 3u * P_TIME_RING_LEN;
    for (uint32_t k = 0; k < n; k++) push(t0 + k * DT_US, yaw(0.0f), 0);
    quatf q;
    uint16_t ep;
    CHECK(al_pose_at(t0 + 10u * DT_US, &q, &ep) == AL_DROPPED);
    CHECK(al_pose_at(t0 + (n - 10u) * DT_US, &q, &ep) == AL_OK);
}

static void test_hemisphere(void) {
    /* 이웃 항목이 −q로 저장돼도(같은 자세) 보간이 엉뚱한 쪽으로 돌지 않는다 */
    reset();
    quatf a = yaw(0.1f), b = yaw(0.102f);
    b = (quatf){-b.w, -b.x, -b.y, -b.z};
    push(5000000u, a, 0);
    push(5000000u + DT_US, b, 0);
    quatf q;
    uint16_t ep;
    CHECK(al_pose_at(5000000u + DT_US / 2u, &q, &ep) == AL_OK);
    float y = yaw_of(q.w < 0.0f ? (quatf){-q.w, -q.x, -q.y, -q.z} : q);
    CHECK(fabsf(y - 0.101f) < 1e-5f);
}

static void test_torn(void) {
    /* 최신 칸을 쓰는 중(lock 홀수)이면 일관된 값을 못 읽는다 → NOT_READY(다음 루프에 다시) */
    reset();
    for (uint32_t k = 0; k < 10; k++) push(2000000u + k * DT_US, yaw(0.0f), 0);
    pose_entry_t *e = &g_pose_ring.e[(g_pose_ring.widx - 1u) & (P_TIME_RING_LEN - 1u)];
    e->lock++;   /* 홀수 */
    quatf q;
    uint16_t ep;
    CHECK(al_pose_at(2000000u + 5u * DT_US, &q, &ep) == AL_NOT_READY);
    e->lock++;
    CHECK(al_pose_at(2000000u + 5u * DT_US, &q, &ep) == AL_OK);
}

int main(void) {
    test_basic(10u * 1000000u);
    test_basic(((uint64_t)1 << 32) - 30u * DT_US);   /* u32 µs가 넘어가는 시각(약 71.6분)을 낀다 */
    test_wrap();
    test_hemisphere();
    test_torn();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}
