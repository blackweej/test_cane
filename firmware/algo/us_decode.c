#include "us_decode.h"

#include "params.h"

#define S_PER_US 1e-6f        /* µs → s, 단위 정의 */
#define MM_PER_M 1000.0f      /* m → mm, 단위 정의 */
#define R_MM_MAX 0xFFFEu      /* 0xFFFF는 무효값이라 그 아래에 고정 */

static void one(uint64_t t_listen, uint32_t n, const uint32_t w[2], uint32_t tick_us, us_edges_t *e) {
    e->t_listen = t_listen;
    e->rose = w[0] != US_PIO_TIMEOUT;
    e->fell = e->rose && w[1] != US_PIO_TIMEOUT;
    e->rise_ticks = e->rose ? n - w[0] : 0;
    e->elapsed_ticks = e->fell ? n - w[1] : n + 1u;
    e->t_rise = e->rose ? t_listen + (uint64_t)e->rise_ticks * tick_us : 0;
    e->t_fall = t_listen + (uint64_t)e->elapsed_ticks * tick_us;
}

void us_decode_frame(uint64_t t0, const us_seq_cfg_t *c, const uint32_t down_words[2], const uint32_t up_words[2],
                     us_edges_t *down, us_edges_t *up) {
    down->t_trig = t0;
    one(t0 + (uint64_t)c->trig_ticks * c->tick_us, c->down_wait_ticks, down_words, c->tick_us, down);
    up->t_trig = down->t_fall + (uint64_t)c->guard_ticks * c->tick_us;
    one(up->t_trig + (uint64_t)c->trig_ticks * c->tick_us, c->up_wait_ticks, up_words, c->tick_us, up);
}

us_start_t us_start_check(uint32_t n_pend, uint32_t pend_cap, uint32_t down_words, uint32_t up_words, uint32_t fifo_depth) {
    uint32_t want = n_pend * US_MEAS_WORDS;
    if (down_words != want || up_words != want) return US_START_SYNC;
    if (n_pend >= pend_cap || want + US_MEAS_WORDS > fifo_depth) return US_START_HOLD;
    return US_START_OK;
}

static uint16_t width_to_mm(uint64_t width_us) {
    /* r = c·Δt/2 */
    float r_m = 0.5f * P_US_SOUND_SPEED_SI * ((float)(uint32_t)width_us * S_PER_US);
    float r_mm = r_m * MM_PER_M + 0.5f;
    return r_mm >= (float)R_MM_MAX ? (uint16_t)R_MM_MAX : (uint16_t)r_mm;
}

static us_sample_t base(const us_edges_t *e, uint8_t ptr_active) {
    us_sample_t s = {0, 0, US_R_INVALID, (uint8_t)(ptr_active ? US_ST_PTR_ACTIVE : 0)};
    if (e->rose) {
        s.t_tx = e->t_rise;
        s.t_rx = e->t_fall;
        if (!e->fell) s.status |= US_ST_FALL_TIMEOUT | US_ST_NOECHO;
    } else {
        s.status |= US_ST_NOECHO | US_ST_NO_RESPONSE;
    }
    return s;
}

us_sample_t us_down_sample(const us_edges_t *e, uint8_t ptr_active) {
    us_sample_t s = base(e, ptr_active);
    if (!(s.status & US_ST_NOECHO)) {
        uint64_t w = s.t_rx - s.t_tx;
        if (w >= (uint64_t)P_US_ECHO_TIMEOUT_US) s.status |= US_ST_NOECHO;
        else s.r_mm = width_to_mm(w);
    }
    return s;
}

us_sample_t us_up_sample(const us_edges_t *e, uint8_t ptr_active) {
    us_sample_t s = base(e, ptr_active);
    if (e->rose && (uint64_t)e->rise_ticks * (uint64_t)P_US_PIO_TICK_US > (uint64_t)P_USU_ALIVE_T_US)
        s.status |= US_ST_NO_RESPONSE;
    if (!(s.status & US_ST_NOECHO)) {
        uint16_t r = width_to_mm(s.t_rx - s.t_tx);
        if ((float)r > P_USU_R_MAX_SI * MM_PER_M) s.status |= US_ST_NOECHO;
        else s.r_mm = r;
    }
    return s;
}
