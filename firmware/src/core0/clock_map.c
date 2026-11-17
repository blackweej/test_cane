/* clock_map (명세 §4.2). 판정 로직(식 4-1 맞춤)은 algo/clockfit.c, 여기는 쌍을 모으는 접착층이다.
 *
 * 짝짓기 [제안, S1]: DEN 표시가 새로 선 표본(앞 표본은 표시 없음)을, 그 표본이 든 FIFO 판독 시각 이전의 가장 최근 펄스와
 * 짝짓는다. 펄스가 판독보다 US.FRAME/2 넘게 앞서면 짝짓지 않는다(펄스 주기 US.FRAME의 절반 안이면 한 펄스로 정해진다).
 * 쓴 펄스는 버린다. 창은 TIME.CLK_WIN(Pico 시각). 쌍마다 그때까지의 표본 번호를 같이 두어 실제 ODR을 낸다.
 * 잔차 문턱(TIME.CLK_RESID) 판정과 FAULT는 S3(fault_mgr). S1은 통계만 낸다. */
#include "clock_map.h"

#include "clockfit.h"
#include "core_shared.h"
#include "mathx.h"
#include "params.h"

/* 배열 크기: TIME.CLK_WIN 10 s × US.RATE 10.5 Hz ≈ 105쌍보다 크게 */
#define PAIR_CAP 256u
#define PULSE_CAP 8u

static uint64_t s_pi[PAIR_CAP], s_pp[PAIR_CAP];  /* 창의 쌍: 칩 µs, Pico µs (오래된 것부터) */
static uint32_t s_pidx[PAIR_CAP];                /* 쌍 시점의 표본 번호 */
static uint32_t s_npairs;
static uint64_t s_pulse[PULSE_CAP];
static uint32_t s_npulse;
static uint32_t s_sample_idx;
static clk_model_t s_model;
static float s_dt = 1.0f / P_IMU_ODR_SI;

void __not_in_flash_func(clock_map_pulse)(uint64_t t_pico_us) {
    if (s_npulse == PULSE_CAP) {  /* 가장 오래된 것을 버림 */
        for (uint32_t i = 1; i < PULSE_CAP; i++) s_pulse[i - 1] = s_pulse[i];
        s_npulse--;
    }
    s_pulse[s_npulse++] = t_pico_us;
}

void __not_in_flash_func(clock_map_count_sample)(void) { s_sample_idx++; }

static void __not_in_flash_func(drop_front)(uint32_t k) {
    for (uint32_t i = k; i < s_npairs; i++) {
        s_pi[i - k] = s_pi[i];
        s_pp[i - k] = s_pp[i];
        s_pidx[i - k] = s_pidx[i];
    }
    s_npairs -= k;
}

void __not_in_flash_func(clock_map_den_sample)(uint64_t t_imu_us, uint64_t t_read_us) {
    core0_stats_t *st = &g_core0_stats;
    int best = -1;
    for (uint32_t i = 0; i < s_npulse; i++)
        if (s_pulse[i] <= t_read_us && t_read_us - s_pulse[i] <= (uint64_t)(P_US_FRAME_US / 2)) best = (int)i;
    if (best < 0) {
        st->den_unpaired++;
        return;
    }
    uint64_t tp = s_pulse[best];
    for (uint32_t i = (uint32_t)best + 1u; i < s_npulse; i++) s_pulse[i - (uint32_t)best - 1u] = s_pulse[i];
    s_npulse -= (uint32_t)best + 1u;
    if (s_npairs && t_imu_us <= s_pi[s_npairs - 1]) {  /* 칩 시각이 뒤로 감(재초기화 등): 창을 비운다 */
        s_npairs = 0;
    }
    if (s_npairs == PAIR_CAP) drop_front(1);
    s_pi[s_npairs] = t_imu_us;
    s_pp[s_npairs] = tp;
    s_pidx[s_npairs] = s_sample_idx;
    s_npairs++;
    st->den_paired++;
    uint32_t k = 0;
    while (k < s_npairs && tp - s_pp[k] > (uint64_t)P_TIME_CLK_WIN_US) k++;
    if (k) drop_front(k);

    if (clk_fit(s_pi, s_pp, (int)s_npairs, &s_model)) {
        st->clk_valid = 1;
        st->clk_rms_us = s_model.rms_us;
        st->clk_max_us = s_model.max_us;
        st->clk_beta = s_model.beta;
        st->clk_pairs = s_npairs;
        float hz = clk_rate_hz(s_pidx[s_npairs - 1] - s_pidx[0] + 1u, s_pp[0], s_pp[s_npairs - 1]);
        st->odr_est_hz = hz;
        /* θ = ω·Δt ≤ MX_QEXP_THETA_MAX를 풀스케일 각속도에서도 지키는 ODR만 받는다(식 4-2의 입력 범위) */
        if (hz >= P_IMU_FS_G_SI / MX_QEXP_THETA_MAX) s_dt = 1.0f / hz;
    }
}

int __not_in_flash_func(clock_map_time)(uint64_t t_imu_us, uint64_t *t_pico_us) {
    return clk_map(&s_model, t_imu_us, t_pico_us);
}

float __not_in_flash_func(clock_map_dt)(void) { return s_dt; }
