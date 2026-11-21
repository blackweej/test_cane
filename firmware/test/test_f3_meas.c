/* F2 측정 순서·Pi 전원·균일성 시험 (명세 §6.5·§6.6, 식 6-7·6-8, 시험 3 층 0·1, T1-4.12 타임아웃 경로의 algo 쪽).
 *   f5_compare: 기준 벡터 uart.result_v3(셋째 단 19 mm 높음 → 심함), n = 2 반례(중앙값 편차 규칙이면 놓침), 짝수 중앙값,
 *               플래그 단 빼기, FIRST_FROM_IMU 포함, n ≤ 1 판정 불가, 기준 비교 단계·부호.
 *   pi_pwr:     기동 → READY(살아있음·READY 순서 둘 다), 기동 상한 → FAULT → 재시도 → 두 번째 실패면 세션 고정 + FAULT(PI),
 *               halt 규칙(WALK T_BE, STOP IDLE_HALT, MEAS 안 함), HALT 상한 강제 차단, 스스로 꺼짐, HALT 중 요청, 보류(I17).
 *   f3_meas:    정상 측정, 회전 불수용 → RETRY → ABORT 0x80, MOTION → RETRY → MOTION 0x80, 지난 req_id 버림,
 *               모든 시간 초과(Pi 기동·촬영·결과) → 0x83 + ABORT, FAIL·링크 실패·Pi 꺼짐 0x83, 모드 중단, Pi 비가용. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "f3_meas.h"
#include "f5_compare.h"
#include "mode_rules.h"
#include "params.h"
#include "pi_pwr.h"

static int fails;
#define CHECK(c)                                                \
    do {                                                        \
        if (!(c)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            fails++;                                            \
        }                                                       \
    } while (0)

#define MS 1000ull
#define S 1000000ull
#define MM 0.001f

static f5_step_t st(float h_mm, float sig_mm, uint8_t flags) { return (f5_step_t){h_mm * MM, sig_mm * MM, flags}; }

static void test_uniformity(void) {
    f5_unif_t u;
    /* uart.result_v3: 170.0·172.0·191.0 mm, σ 0.45·0.50·0.60 mm → med 172.0, 셋째 편차 19 > max(15, 2.3) → 심함 */
    f5_step_t v3[] = {st(170.0f, 0.45f, 0), st(172.0f, 0.50f, 0), st(191.0f, 0.60f, 0)};
    f5_uniformity(v3, 3, &u);
    CHECK(u.state == F5_UNIF_SEVERE && u.n == 3 && u.worst == 2);
    CHECK(fabsf(u.med - 0.172f) < 1e-6f && fabsf(u.dev - 0.019f) < 1e-6f && fabsf(u.thr - 0.015f) < 1e-6f);
    /* 같은 계단에서 셋째 단이 10 mm면 균일 */
    v3[2] = st(180.0f, 0.60f, 0);
    f5_uniformity(v3, 3, &u);
    CHECK(u.state == F5_UNIF_OK);
    /* n = 2 반례: 20 mm 차이. 중앙값 편차라면 10 mm < τ 15 mm로 놓치지만 차이 규칙은 잡는다 */
    f5_step_t two[] = {st(170.0f, 0.5f, 0), st(190.0f, 0.5f, 0)};
    f5_uniformity(two, 2, &u);
    CHECK(P_F2_UNIF_RULE_N2 ? u.state == F5_UNIF_SEVERE : u.state == F5_UNIF_UNKNOWN);
    CHECK(fabsf(u.med - 0.180f) < 1e-6f && fabsf(u.dev - 0.020f) < 1e-6f);
    /* σ가 크면 문턱이 3σ로 커진다: |Δ| 20 mm < 3·√(5² + 5²) = 21.2 mm → 균일 */
    two[0].sigma = two[1].sigma = 5.0f * MM;
    f5_uniformity(two, 2, &u);
    CHECK(!P_F2_UNIF_RULE_N2 || u.state == F5_UNIF_OK);
    /* 짝수 n = 4: med = 가운데 둘 평균, σ_med = √((σ_a² + σ_b²)/4) */
    f5_step_t four[] = {st(175.0f, 0.4f, 0), st(171.0f, 0.3f, 0), st(173.0f, 0.4f, 0), st(172.0f, 0.3f, 0)};
    f5_uniformity(four, 4, &u);
    CHECK(fabsf(u.med - 0.1725f) < 1e-6f && fabsf(u.sig_med - sqrtf((0.3f * 0.3f + 0.4f * 0.4f) / 4.0f) * MM) < 1e-7f);
    CHECK(u.state == F5_UNIF_OK);
    /* 플래그 단은 뺀다: 이상한 단이 EDGE_MIX면 남은 둘로 판정 */
    f5_step_t fl[] = {st(170.0f, 0.5f, 0), st(250.0f, 0.5f, F5_FLAG_EDGE_MIX), st(171.0f, 0.5f, F5_FLAG_FIRST_FROM_IMU)};
    f5_uniformity(fl, 3, &u);
    CHECK(u.n == 2 && (P_F2_UNIF_RULE_N2 ? u.state == F5_UNIF_OK : u.state == F5_UNIF_UNKNOWN));
    f5_step_t gap[] = {st(170.0f, 0.5f, F5_FLAG_GAP2), st(171.0f, 0.5f, F5_FLAG_FAR)};
    f5_uniformity(gap, 2, &u);
    CHECK(u.n == 0 && u.state == F5_UNIF_UNKNOWN && !u.has_med);
    f5_uniformity(two, 1, &u);
    CHECK(u.n == 1 && u.state == F5_UNIF_UNKNOWN && u.has_med);
    /* 기준 비교: riser 170 mm, sd 2 mm, 4표본 → σ_Δ = √(0.5² + 1²) = 1.118 mm, τ_c = max(10, 2·1.118) = 10 mm */
    f5_step_t c3[] = {st(172.0f, 0.5f, 0), st(171.0f, 0.5f, 0), st(173.0f, 0.5f, 0)};
    f5_uniformity(c3, 3, &u);
    f5_ref_t ref = {0.170f, 0.002f, 4};
    CHECK(f5_compare(&u, &ref) == 0);        /* Δ 2 mm */
    ref.riser = 0.158f;                      /* Δ +14 mm: 10 < 14 ≤ 20 */
    CHECK(f5_compare(&u, &ref) == 1);
    ref.riser = 0.195f;                      /* Δ −23 mm */
    CHECK(f5_compare(&u, &ref) == -2);
    CHECK(f5_compare(&u, 0) == F5_LEVEL_NONE);
    f5_uniformity(gap, 2, &u);
    CHECK(f5_compare(&u, &ref) == F5_LEVEL_NONE);
}

static uint64_t boot_limit(void) { return (uint64_t)((float)P_PI_T_BOOT_US * P_F2_MEAS_TIMEOUT_READY_FACTOR); }

static void test_pi_pwr(void) {
    pp_t p;
    pp_out_t o;
    uint64_t t = 1 * S;
    pp_init(&p, t);
    CHECK(!pp_en(&p) && !pp_defer(&p));
    CHECK(pp_request(&p, t, &o) == 0 && o.changed && o.next == PP_BOOT && o.en && pp_defer(&p));
    pp_ready(&p, 3, 0x1234567u, 6, t + 10 * S, &o);   /* READY가 살아있음보다 먼저 */
    CHECK(p.state == PP_BOOT);
    pp_alive(&p, 1, t + 11 * S, &o);
    CHECK(p.state == PP_READY && o.changed && p.calib_id == 0x1234567u && !pp_defer(&p));
    CHECK(pp_request(&p, t + 12 * S, &o) == 1);
    CHECK(pp_busy(&p, t + 12 * S, &o) && p.state == PP_BUSY && pp_defer(&p));
    pp_tick(&p, t + 200 * S, MD_STOP, &o);               /* BUSY에서는 halt하지 않는다 */
    CHECK(p.state == PP_BUSY);
    pp_idle(&p, t + 13 * S, &o);
    CHECK(p.state == PP_READY && p.t_last == t + 13 * S);
    pp_tick(&p, t + 13 * S + (uint64_t)P_PI_IDLE_HALT_US, MD_STOP, &o);   /* 경계: 넘지 않음 */
    CHECK(p.state == PP_READY);
    pp_tick(&p, t + 13 * S + (uint64_t)P_PI_IDLE_HALT_US + 20 * MS, MD_MEAS, &o);   /* MEAS에서는 halt하지 않는다 */
    CHECK(p.state == PP_READY);
    pp_tick(&p, t + 13 * S + (uint64_t)P_PI_IDLE_HALT_US + 20 * MS, MD_STOP, &o);
    CHECK(p.state == PP_HALT && o.send_halt && o.en);
    pp_request(&p, t + 80 * S, &o);                        /* HALT 중 요청: 꺼진 뒤 다시 켠다 */
    pp_alive(&p, 0, t + 81 * S, &o);
    CHECK(p.state == PP_OFF && !o.en);
    pp_tick(&p, t + 81 * S + 20 * MS, MD_STOP, &o);
    CHECK(p.state == PP_BOOT && o.en);

    /* WALK halt: T_BE */
    pp_init(&p, 0);
    pp_request(&p, 0, &o);
    pp_alive(&p, 1, 1 * S, &o);
    pp_ready(&p, 1, 1, 1, 1 * S, &o);
    pp_note(&p, 5 * S);
    pp_tick(&p, 5 * S + (uint64_t)P_PI_T_BE_US, MD_WALK, &o);
    CHECK(p.state == PP_READY);
    pp_tick(&p, 5 * S + (uint64_t)P_PI_T_BE_US + 20 * MS, MD_WALK, &o);
    CHECK(p.state == PP_HALT);
    pp_tick(&p, 5 * S + (uint64_t)P_PI_T_BE_US + 20 * MS + (uint64_t)P_PI_HALT_TIMEOUT_US + 20 * MS, MD_WALK, &o);
    CHECK(p.state == PP_OFF && o.forced && p.forced_off == 1 && !o.en);

    /* 기동 실패 두 번 → 세션 고정 */
    pp_init(&p, 0);
    pp_request(&p, 0, &o);
    pp_tick(&p, boot_limit(), MD_STOP, &o);
    CHECK(p.state == PP_BOOT);
    pp_tick(&p, boot_limit() + 20 * MS, MD_STOP, &o);
    CHECK(p.state == PP_FAULT && !o.en && !o.raise_fault && p.fails == 1);
    uint64_t tf = boot_limit() + 20 * MS;
    pp_tick(&p, tf + (uint64_t)P_PI_FAULT_RETRY_US, MD_STOP, &o);
    CHECK(p.state == PP_BOOT && o.en);
    pp_tick(&p, tf + (uint64_t)P_PI_FAULT_RETRY_US + boot_limit() + 20 * MS, MD_STOP, &o);
    CHECK(p.state == PP_FAULT && o.raise_fault && p.locked);
    pp_tick(&p, tf + 1000 * S, MD_STOP, &o);
    CHECK(p.state == PP_FAULT && !o.raise_fault);
    CHECK(pp_request(&p, tf + 1001 * S, &o) == -1);

    /* READY에서 살아있음이 떨어짐 → FAULT */
    pp_init(&p, 0);
    pp_request(&p, 0, &o);
    pp_alive(&p, 1, 1 * S, &o);
    pp_ready(&p, 1, 1, 1, 1 * S, &o);
    pp_alive(&p, 0, 2 * S, &o);
    CHECK(p.state == PP_FAULT && !o.en);
}

static const float QI[4] = {1.0f, 0.0f, 0.0f, 0.0f};

static void pulses(f3m_t *m, uint64_t t0, const float q_last[4], f3m_out_t *o) {
    int n = f3m_expo_count();
    for (int i = 0; i < n; i++) {
        uint64_t t = t0 + (uint64_t)i * (uint64_t)P_CAP_SWITCH_T_US / 2u;
        f3m_pulse(m, t, 1, i == n - 1 ? q_last : QI, t + 2 * MS, o);
    }
}

static void test_f3_meas(void) {
    f3m_t m;
    f3m_out_t o;
    f3m_init(&m);
    int n = f3m_expo_count();
    CHECK(n >= 2 && n <= F3M_EXPO_MAX);

    /* 정상: Pi 기동 → READY → CAPTURE_REQ → 펄스 → POSES → RESULT OK */
    f3m_start(&m, 1 * S, 0, &o);
    CHECK(m.state == F3M_WAIT_PI && o.status == F3M_ST_PI_BOOT && !(o.act & F3M_A_SEND_REQ));
    f3m_pi_ready(&m, 20 * S, &o);
    CHECK(m.state == F3M_CAPTURE && (o.act & F3M_A_SEND_REQ) && o.status == F3M_ST_CAPTURE && !f3m_accepted(&m));
    uint8_t req = m.req_id;
    const float qs[4] = {0.99999999f, 0.0001f, 0.0f, 0.0f};   /* 0.0115° < 0.1° */
    pulses(&m, 21 * S, qs, &o);
    CHECK(m.state == F3M_RESULT && (o.act & F3M_A_SEND_POSES) && o.status == F3M_ST_COMPUTE && f3m_accepted(&m));
    CHECK(o.n_poses == n && o.t_rel_us[0] == 0 && o.t_rel_us[1] == (uint32_t)(P_CAP_SWITCH_T_US / 2));
    CHECK(fabsf(o.q_rel[n - 1][1] - 0.0001f) < 1e-6f);
    CHECK(f3m_result(&m, (uint8_t)(req - 1), F3M_RS_OK, 22 * S, &o) == 0 && m.state == F3M_RESULT);   /* 지난 측정 */
    CHECK(f3m_result(&m, req, F3M_RS_OK, 22 * S, &o) == 1);
    CHECK((o.act & F3M_A_RESULT_OK) && (o.act & F3M_A_DONE) && (o.act & F3M_A_PI_IDLE) && m.state == F3M_IDLE);
    CHECK(o.result_status == F3M_RS_OK && o.status == F3M_ST_NONE);

    /* 회전 불수용 → RETRY → 다시 불수용 → ABORT(흔들림), 0x80 */
    f3m_start(&m, 30 * S, 1, &o);
    CHECK(o.act & F3M_A_SEND_REQ);
    const float qr[4] = {0.9999f, 0.0141f, 0.0f, 0.0f};   /* 약 1.6° */
    pulses(&m, 31 * S, qr, &o);
    CHECK((o.act & F3M_A_SEND_RETRY) && m.state == F3M_CAPTURE && m.retakes == 1 && !(o.act & F3M_A_SEND_POSES));
    pulses(&m, 33 * S, qr, &o);
    CHECK((o.act & F3M_A_SEND_ABORT) && o.abort_reason == F3M_AB_SHAKE && o.status == F3M_ST_FAIL_MOTION &&
          (o.act & F3M_A_DONE));
    /* 자세 조회가 버려진 노출 → 불수용 */
    f3m_start(&m, 40 * S, 1, &o);
    f3m_pulse(&m, 41 * S, 0, QI, 41 * S, &o);
    for (int i = 1; i < n; i++) f3m_pulse(&m, 41 * S + (uint64_t)i * MS, 1, QI, 41 * S, &o);
    CHECK(o.act & F3M_A_SEND_RETRY);
    f3m_abort(&m, 42 * S, &o);   /* 모드가 끝냄(MOVING) */
    CHECK((o.act & F3M_A_SEND_ABORT) && o.abort_reason == F3M_AB_MOVING && (o.act & F3M_A_ABORTED) &&
          !(o.act & F3M_A_DONE) && m.state == F3M_IDLE);

    /* RESULT MOTION → RETRY → MOTION → 0x80 */
    f3m_start(&m, 50 * S, 1, &o);
    pulses(&m, 51 * S, QI, &o);
    f3m_result(&m, m.req_id, F3M_RS_MOTION, 52 * S, &o);
    CHECK((o.act & F3M_A_SEND_RETRY) && m.state == F3M_CAPTURE && !f3m_accepted(&m));
    pulses(&m, 53 * S, QI, &o);
    f3m_result(&m, m.req_id, F3M_RS_MOTION, 54 * S, &o);
    CHECK(o.status == F3M_ST_FAIL_MOTION && (o.act & F3M_A_DONE));

    /* 실패 사유 표 */
    static const uint8_t rs[] = {F3M_RS_AMBIGUOUS, F3M_RS_FEW_BACK, F3M_RS_FEW_FWD, F3M_RS_NO_STAIR, F3M_RS_CAM_ERR,
                                 F3M_RS_OFF_AXIS};
    static const uint8_t code[] = {0x87, 0x88, 0x89, 0x82, 0x8A, 0x8B};
    for (size_t i = 0; i < sizeof rs; i++) {
        f3m_start(&m, 60 * S, 1, &o);
        pulses(&m, 61 * S, QI, &o);
        f3m_result(&m, m.req_id, rs[i], 62 * S, &o);
        CHECK(o.status == code[i] && (o.act & F3M_A_DONE) && !(o.act & F3M_A_SEND_RETRY) && o.result_status == rs[i]);
    }

    /* 시간 초과: Pi 기동 */
    uint64_t t0 = 100 * S, rl = boot_limit();
    f3m_start(&m, t0, 0, &o);
    f3m_tick(&m, t0 + rl - 20 * MS, &o);
    CHECK(m.state == F3M_WAIT_PI);
    f3m_tick(&m, t0 + rl, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_DONE) && !(o.act & F3M_A_SEND_ABORT));
    /* 촬영: 펄스가 모자람 */
    f3m_start(&m, 200 * S, 1, &o);
    f3m_pulse(&m, 200 * S + 10 * MS, 1, QI, 200 * S + 12 * MS, &o);
    f3m_tick(&m, 200 * S + (uint64_t)P_F2_MEAS_TIMEOUT_CAPTURE_US, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_SEND_ABORT) && o.abort_reason == F3M_AB_TIMEOUT &&
          (o.act & F3M_A_PI_IDLE));
    /* 결과 */
    f3m_start(&m, 300 * S, 1, &o);
    pulses(&m, 300 * S, QI, &o);
    uint64_t tp = m.t_state;
    f3m_tick(&m, tp + (uint64_t)P_F2_MEAS_TIMEOUT_RESULT_US - 1u, &o);
    CHECK(m.state == F3M_RESULT);
    f3m_tick(&m, tp + (uint64_t)P_F2_MEAS_TIMEOUT_RESULT_US, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_SEND_ABORT) && m.n_timeout == 3);
    /* 늦게 온 RESULT는 버린다 */
    CHECK(f3m_result(&m, m.req_id, F3M_RS_OK, tp + 4 * S, &o) == 0 && !(o.act & F3M_A_RESULT_OK));
    /* FAIL, 링크 실패, Pi 꺼짐, Pi 비가용 */
    f3m_start(&m, 400 * S, 1, &o);
    f3m_fail(&m, m.req_id, 401 * S, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_DONE));
    f3m_start(&m, 410 * S, 1, &o);
    f3m_link_fail(&m, 411 * S, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_DONE));
    f3m_start(&m, 420 * S, 0, &o);
    f3m_pi_down(&m, 421 * S, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_DONE) && !(o.act & F3M_A_PI_IDLE));
    f3m_start(&m, 430 * S, -1, &o);
    CHECK(o.status == F3M_ST_FAIL_DEVICE && (o.act & F3M_A_DONE) && m.state == F3M_IDLE);
    /* req_id는 측정마다 1 늘고 255 → 0으로 돈다 */
    uint8_t r0 = m.req_id;
    f3m_start(&m, 440 * S, -1, &o);
    CHECK(m.req_id == (uint8_t)(r0 + 1));
}

int main(void) {
    test_uniformity();
    test_pi_pwr();
    test_f3_meas();
    if (fails) {
        printf("%d개 실패\n", fails);
        return 1;
    }
    printf("f3_meas·pi_pwr·f5_compare: 모두 통과\n");
    return 0;
}
