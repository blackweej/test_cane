/* host/replay 본체. 설명은 replay.h. 처리 순서는 firmware/src/core1/core1_main.c와 같아야 한다(바꾸면 둘 다). */
#include "replay.h"

#include <string.h>

#include "align.h"
#include "ble_codec.h"
#include "ble_svc.h"
#include "core_shared.h"
#include "crc16.h"
#include "dist_pipe.h"
#include "f1_nav.h"
#include "f3_coord.h"
#include "f5_ref.h"
#include "f4_pipe.h"
#include "fault_mgr.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "pi_power.h"
#include "uart_link.h"

#define US_KEEP 64    /* 보관하는 US 레코드 수(배열 크기): ALIGN이 늦어도 TIME.ALIGN_WAIT 안이라 몇 개면 된다 */
#define TOF_KEEP 8
#define T_MASK 0x3FFFFFFFu
#define EVT_SRC_MODE 1

static uint64_t rd_u64(const uint8_t *p) {
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}
static uint32_t rd_u32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static float rd_f32(const uint8_t *p) {
    uint32_t u = rd_u32(p);
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}

typedef struct {
    uint8_t used, ch;
    uint64_t t;
    us_sample_t s;
} us_keep_t;

typedef struct {
    uint8_t used, halves;
    uint16_t seq;
    dist_tof_frame_t f;
} tof_keep_t;

static us_keep_t s_us[US_KEEP];
static int s_us_i;
static tof_keep_t s_tof[TOF_KEEP];
static int s_tof_i;
static uint64_t s_tick;
static uint64_t s_press_at;
static int s_imu_ok;

static void keep_us(uint64_t t, const uint8_t *p) {
    us_keep_t *k = &s_us[s_us_i];
    s_us_i = (s_us_i + 1) % US_KEEP;
    k->used = 1;
    k->ch = p[0] == LOG_US_CH_UP ? DP_USU : DP_US;
    k->t = t;
    k->s.t_tx = rd_u64(p + 1);
    k->s.t_rx = rd_u64(p + 9);
    k->s.r_mm = rd_u16(p + 17);
    k->s.status = p[19];
}

static void keep_tof(uint64_t t, const uint8_t *p) {
    uint16_t seq = rd_u16(p);
    uint8_t half = p[2];
    tof_keep_t *k = 0;
    for (int i = 0; i < TOF_KEEP; i++)
        if (s_tof[i].used && s_tof[i].seq == seq && s_tof[i].f.t_int == t) k = &s_tof[i];
    if (!k) {
        k = &s_tof[s_tof_i];
        s_tof_i = (s_tof_i + 1) % TOF_KEEP;
        memset(k, 0, sizeof *k);
        k->used = 1;
        k->seq = seq;
        k->f.seq = seq;
        k->f.t_int = t;   /* dist_tof: 레코드 t = INT 엣지 = 판정 경로의 t_int */
        k->f.t_read0 = rd_u64(p + 3);
        k->f.t_read1 = rd_u64(p + 11);
    }
    if (half > 1u) return;
    const uint8_t *z = p + 19;
    for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++, z += LOG_TOF_ZONE_LEN) {
        int k_z = half * LOG_TOF_ZONES_PER_HALF + i;
        k->f.dist_mm[k_z] = rd_u16(z);
        k->f.sigma_mm[k_z] = rd_u16(z + 2);
        k->f.status[k_z] = z[4];
    }
    k->halves |= (uint8_t)(1u << half);
}

/* core1_main 초기화의 판정 부분(진동 GPIO 다음부터 INIT_DONE까지) */
static void fw_init(uint64_t now) {
    stub_pi_reset();
    uart_link_init();
    out_arb_init();
    mode_mgr_init(now);
    f4_pipe_init(now);
    f1_nav_init(now);
    fault_mgr_init(now);
    f3_coord_init();
    f5_ref_init();
    pi_power_init(now);
    out_arb_ptr_init(now);   /* 대역: 부팅 PTR 레코드의 상태(엔코더 고장이면 FAULT 0x0B) */
    if (!s_imu_ok) fault_raise(FAULT_IMU, now);
    mode_mgr_event(MDE_INIT_DONE, now);
    s_tick = (now / (uint64_t)P_SYS_TICK_US + 1u) * (uint64_t)P_SYS_TICK_US;
}

/* core1_main 바퀴 맨 앞: 명목 시각 ≤ N인 틱 */
static void run_ticks(uint64_t N, replay_stats_t *st) {
    while (s_tick <= N) {
        f4_pipe_tick(s_tick, N);
        mode_mgr_tick(s_tick);
        f1_nav_tick(s_tick);
        pi_power_tick(s_tick);
        f3_coord_tick(s_tick);
        uart_link_tick(s_tick);
        out_arb_tick(s_tick, N);
        s_tick += (uint64_t)P_SYS_TICK_US;
        st->ticks++;
    }
    out_arb_step(N);
}

static int decode_core(const uint8_t *p, uint8_t len, c0_msg_t *m) {
    memset(m, 0, sizeof *m);
    m->type = p[0];
    switch (p[0]) {
        case LOG_CORE_STILL:
            if (len < LOG_CORE_STILL_LEN) return 0;
            m->epoch = rd_u16(p + 1);
            m->t = rd_u64(p + 3);
            for (int i = 0; i < 4; i++) m->qc[i] = rd_f32(p + 11 + 4 * i);
            for (int i = 0; i < 3; i++) m->bg[i] = rd_f32(p + 27 + 4 * i);
            for (int i = 0; i < 3; i++) m->f[i] = rd_f32(p + 39 + 4 * i);
            m->len_s = rd_f32(p + 51);
            return 1;
        case LOG_CORE_EPOCH:
            if (len < LOG_CORE_EPOCH_LEN) return 0;
            m->epoch = rd_u16(p + 1);
            m->t = rd_u64(p + 3);
            for (int i = 0; i < 4; i++) m->qc[i] = rd_f32(p + 11 + 4 * i);
            return 1;
        case LOG_CORE_MOVING:
            if (len < LOG_CORE_MOVING_LEN) return 0;
            m->t = rd_u64(p + 1);
            return 1;
        case LOG_CORE_TURN:
            if (len < LOG_CORE_TURN_LEN) return 0;
            m->t = rd_u64(p + 1);
            m->psi = rd_f32(p + 9);
            m->T_sw = rd_f32(p + 13);
            m->Psi = rd_f32(p + 17);
            return 1;
        case LOG_CORE_IMU_FAULT:
            if (len < LOG_CORE_IMU_FAULT_LEN) return 0;
            m->t = rd_u64(p + 1);
            m->code = p[9];
            return 1;
        default:
            return 0;
    }
}

static void do_core(uint64_t N, const uint8_t *p, uint8_t len) {   /* core1_main handle_core0와 같은 순서 */
    c0_msg_t m;
    if (!decode_core(p, len, &m)) return;
    f4_pipe_core_msg(&m, N);
    if (m.type == C0_STILL) {
        f3_coord_still(&m);
        mode_mgr_event(MDE_STILL, N);
    }
    else if (m.type == C0_MOVING) mode_mgr_event(MDE_MOVING, N);
}

static void do_align(uint64_t N, const uint8_t *p, replay_stats_t *st) {
    uint32_t id = rd_u32(p);
    uint8_t res = p[4];
    float q[4];
    for (int i = 0; i < 4; i++) q[i] = rd_f32(p + 7 + 4 * i);
    uint16_t ep = rd_u16(p + 23);
    st->align++;
    if ((id >> 30) == LOG_ALIGN_CH_CAPTURE) {   /* 촬영 펄스: f3_coord_poll이 조회한 결과(넘침 포함) */
        uint64_t key3 = id & T_MASK, ts = (N & ~(uint64_t)T_MASK) | key3;
        if (ts > N) ts -= (uint64_t)T_MASK + 1u;   /* 펄스 시각 ≤ 처리 시각 */
        st->capture++;
        f3_coord_pose_done(ts, res, q, N);
        return;
    }
    if (res == LOG_ALIGN_OVERFLOW) {   /* 실기도 받지 못한 사건: 판정·건강 어디에도 넣지 않았다 */
        st->align_overflow++;
        return;
    }
    uint8_t ch = (uint8_t)(id >> 30);
    uint32_t key = id & T_MASK;
    int found = 0;
    if (ch == DP_US || ch == DP_USU) {
        for (int i = 0; i < US_KEEP && !found; i++) {
            const us_keep_t *k = &s_us[(s_us_i - 1 - i + US_KEEP) % US_KEEP];
            if (k->used && k->ch == ch && (uint32_t)(k->t & T_MASK) == key) {
                f4_pipe_us_sample(ch, k->t, &k->s, N);
                found = 1;
            }
        }
    } else if (ch == DP_TOF) {
        for (int i = 0; i < TOF_KEEP && !found; i++) {
            tof_keep_t *k = &s_tof[i];
            if (k->used && k->halves == 3u && (uint32_t)(k->f.t_int & T_MASK) == key) {
                f4_pipe_tof_frame(&k->f, N);
                k->used = 0;
                found = 1;
            }
        }
    }
    if (!found) {
        st->align_no_src++;
        return;
    }
    stub_set_pose(res == LOG_ALIGN_OK ? AL_OK : AL_DROPPED, q, ep);
    f4_pipe_poll(N);
}

static void do_ble_in(uint64_t N, const uint8_t *p, uint8_t len) {   /* ble_svc rx_drain과 같은 처리 */
    if (len < 2) return;
    uint16_t ch = rd_u16(p);
    const uint8_t *d = p + 2;
    uint8_t n = (uint8_t)(len - 2);
    if (ch == BLE_IN_CONN && n >= 1) {
        f1_nav_conn(d[0], N);
        f5_ref_conn(d[0], N);
    } else if (ch == BLE_CH_REG_ARM || ch == BLE_CH_REF_SYNC || ch == BLE_CH_REF_SELECT) {
        f5_ref_rx(ch, d, n, N);
    } else if (ch == BLE_CH_NAV_INPUT) {
        f1_nav_rx(d, n, N);
    } else if (ch == BLE_CH_CONFIG) {
        const uint8_t *v;
        uint8_t l;
        if (ble_tlv_find(d, n, BLE_CFG_POINTER, &v, &l) && l == 1) f1_nav_config_ptr(v[0] != 0);
    }
}

static void do_btn(uint64_t N, const uint8_t *p) {   /* button.c button_poll과 같은 판정 */
    if (p[1]) {
        s_press_at = N;
        return;
    }
    if (N - s_press_at < (uint64_t)P_SYS_BTN_SHORT_MAX_US) mode_mgr_event(MDE_BTN_SHORT, N);
}

int replay_run(const uint8_t *buf, size_t len, FILE *out, replay_stats_t *st) {
    memset(st, 0, sizeof *st);
    memset(s_us, 0, sizeof s_us);
    memset(s_tof, 0, sizeof s_tof);
    s_us_i = s_tof_i = 0;
    s_imu_ok = 1;
    s_press_at = 0;
    stub_ptr_reset();
    stub_set_out(out);
    size_t i = 0;
    while (i + 2 + LOG_RECORD_HEADER_LEN + 2 <= len) {
        if (buf[i] != 0xA5 || buf[i + 1] != 0x5A) {
            i++;
            continue;
        }
        const uint8_t *r = buf + i + 2;
        uint8_t plen = r[9];
        size_t rec = LOG_RECORD_HEADER_LEN + plen;
        if (i + 2 + rec + 2 > len) break;
        if (crc16_ccitt_false(r, rec) != rd_u16(r + rec)) {
            st->bad_crc++;
            i++;
            continue;
        }
        i += 2 + rec + 2;
        st->frames++;
        uint64_t t = rd_u64(r);
        uint8_t kind = r[8];
        const uint8_t *p = r + LOG_RECORD_HEADER_LEN;
        if (kind == LK_US && plen >= LOG_US_PAYLOAD_LEN) {
            keep_us(t, p);
            continue;
        }
        if (kind == LK_TOF && plen >= LOG_TOF_PAYLOAD_LEN) {
            keep_tof(t, p);
            continue;
        }
        if (kind == LK_ACT && plen >= LOG_ACT_PAYLOAD_LEN) {   /* 서보 구동 구간(ToF ptr_active) */
            if (p[0] == LOG_ACT_SERVO) stub_ptr_span(rd_u16(p + 1), rd_u64(p + 3), rd_u64(p + 11), t);
            continue;
        }
        if (kind == LK_PTR && plen >= LOG_PTR_PAYLOAD_LEN) {   /* 포인터 상태: 걸림·고장은 그 루프의 out_arb_step이 처리 */
            stub_ptr_state(p[10]);
            if (st->started) run_ticks(t, st);
            continue;
        }
        if (kind == LK_TEXT && plen >= 6 && memcmp(p, "S1INIT", 6) == 0) {   /* "S1INIT imu=0|1 …" */
            const uint8_t *q = p;
            for (int k = 0; k + 5 < plen; k++)
                if (memcmp(q + k, "imu=", 4) == 0) s_imu_ok = q[k + 4] == '1';
            continue;
        }
        if (kind == LK_EVT && plen >= LOG_EVT_PAYLOAD_LEN && p[0] == EVT_SRC_MODE && p[1] == MD_BOOT && p[2] == MD_STOP) {
            fw_init(t);   /* 같은 로그에 재부팅이 있으면 그 시각부터 다시 시작 */
            st->started = 1;
            st->midstream = 0;
            st->t_init = t;
            continue;
        }
        int input = kind == LK_CORE || kind == LK_ALIGN || kind == LK_BTN || kind == LK_BLE_IN || kind == LK_UART_IN ||
                    kind == LK_GPIO_IN;
        if (!input) continue;
        if (!st->started) {   /* 초기화 표시가 없는 기록: 첫 입력에서 시작(비트 일치는 기대하지 않는다) */
            fw_init(t);
            st->started = 1;
            st->midstream = 1;
            st->t_init = t;
        }
        run_ticks(t, st);
        if (kind == LK_CORE) {
            st->core++;
            do_core(t, p, plen);
        } else if (kind == LK_ALIGN && plen >= LOG_ALIGN_PAYLOAD_LEN) {
            do_align(t, p, st);
        } else if (kind == LK_BTN && plen >= LOG_BTN_PAYLOAD_LEN) {
            st->btn++;
            do_btn(t, p);
        } else if (kind == LK_BLE_IN) {
            st->ble_in++;
            do_ble_in(t, p, plen);
        } else if (kind == LK_UART_IN) {   /* uart_link_poll이 그 루프에 읽은 바이트 */
            st->uart_in++;
            stub_uart_feed(p, plen);
            uart_link_poll(t);
        } else if (kind == LK_GPIO_IN && plen >= LOG_GPIO_IN_PAYLOAD_LEN && p[0] == (uint8_t)P_PI_PINS_ALIVE_GPIO) {
            st->gpio_in++;
            stub_pi_alive(p[1]);
            pi_power_poll(t);
        }
    }
    stub_set_out(0);
    return 0;
}
