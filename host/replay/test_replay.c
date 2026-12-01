/* host/replay 자기 시험 (시험 3 층 3: 재생 결정성, 층 4의 기제).
 * 1. 실기 흉내: 같은 코어1 접착층을 core1_main.c와 같은 바퀴 순서로 돌리며 합성 보행(스윕, 벽, 버튼, IMU 끊김, 자세 지연·폐기)을
 *    먹이고, 실기가 남기는 레코드(US, TOF, CORE, BTN, ALIGN, 출력)를 로그로 쓴다.
 * 2. 그 로그를 replay_run에 넣어 출력의 EVT·DECISION 열이 실기 흉내와 비트 단위로 같은지 본다.
 * 3. 재생을 두 번 해 출력 바이트가 같은지 본다(재생 결정성, §12.3).
 * 4. 시나리오 기대: 모드 전이, F1 경보(벽, IMU 무효 비상 경로의 위 채널), ToF 추정기 NORMAL, FAULT(PARAM_MISSING, IMU). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "align.h"
#include "core_shared.h"
#include "dist_pipe.h"
#include "ble_codec.h"
#include "ble_svc.h"
#include "f1_nav.h"
#include "f3_coord.h"
#include "f5_ref.h"
#include "pi_power.h"
#include "proto_bytes.h"
#include "uart_frame.h"
#include "uart_link.h"
#include "f4_pipe.h"
#include "fault_mgr.h"
#include "haptic_patterns.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "ptr_drv.h"
#include "rec.h"
#include "replay.h"
#include "tof_cols.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define S 1000000ull
#define MS 1000ull
#define H 0.93                     /* IMU 원점에서 지면까지 [m] (GND.PRIOR_H_INIT과 같게) */
#define WALL_Y 1.5                 /* 벽 [m] (진행 방향 +y) */
#define T0 (1 * S)                 /* 초기화 시각 */
#define T_END (12500 * MS)
#define US_DONE (80 * MS)          /* 바퀴 시작 → 끝(코어1이 받는 시각) */
#define US_UP_TRIG (35 * MS)       /* 바퀴 시작 → 위 트리거 */
#define TOF_PERIOD 66667ull
#define C_SOUND 343.0
#define PI_D 3.14159265358979323846

/* ── 합성 세계 ── */

typedef struct {
    double w, x, y, z;
} qd_t;

static qd_t qd_mul(qd_t a, qd_t b) {
    return (qd_t){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                  a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static qd_t qd_axis(double ax, double ay, double az, double ang) {
    double s = sin(ang / 2);
    return (qd_t){cos(ang / 2), ax * s, ay * s, az * s};
}
static void qd_rot(qd_t q, const double v[3], double o[3]) {
    qd_t p = {0, v[0], v[1], v[2]}, c = {q.w, -q.x, -q.y, -q.z};
    qd_t r = qd_mul(qd_mul(q, p), c);
    o[0] = r.x;
    o[1] = r.y;
    o[2] = r.z;
}

static double psi_at(uint64_t t) {   /* 스윕 방위(시계방향) [rad] */
    if (t < 2 * S) return 0.0;
    if (t >= 9000 * MS && t < 9500 * MS) t = 9000 * MS;   /* STILL(9.0 s) ~ MOVING(9.5 s): 정말 멈춤(F2 측정 수용, 세션 3) */
    return 0.4 * sin(2.0 * PI_D * ((double)(t - 2 * S) / 1e6) / 1.2);
}
static qd_t q_true(uint64_t t) { return qd_axis(0, 0, 1, -psi_at(t)); }   /* 방위 ψ = z축 둘레 −ψ 회전 */
static qd_t q_err(void) { return qd_axis(1, 0, 0, 1.0 * PI_D / 180.0); }  /* 첫 재정렬 전 자세 오차 1° */

static const uint64_t k_realign[3] = {1500 * MS, 9000 * MS, 11000 * MS};
static uint16_t epoch_at(uint64_t t) {
    uint16_t e = 0;
    for (int i = 0; i < 3; i++) e += t >= k_realign[i];
    return e;
}

static int wall_on(uint64_t t) { return t >= 5000 * MS && t < 6000 * MS; }
static int near_up_on(uint64_t t) { return t >= 10100 * MS && t < 10400 * MS; }   /* IMU 끊김 동안 위 채널 앞 0.5 m */

/* 광선 거리: 지면 z = −H, 벽 y = WALL_Y(|x| ≤ 1, 높이 1.5 m). 없거나 rmax 넘으면 −1 */
static double ray_range(const double u[3], int ground, int wall, double rmax) {
    double best = 1e9;
    if (ground && u[2] < -1e-9) best = H / -u[2];
    if (wall && u[1] > 1e-9) {
        double r = WALL_Y / u[1], x = r * u[0], z = r * u[2];
        if (fabs(x) <= 1.0 && z >= -H && z <= -H + 1.5 && r < best) best = r;
    }
    return best <= rmax ? best : -1.0;
}

static void body_unit(const float e[3], double o[3]) {
    double n = sqrt((double)e[0] * e[0] + (double)e[1] * e[1] + (double)e[2] * e[2]);
    for (int i = 0; i < 3; i++) o[i] = e[i] / n;
}

/* ── 실기 흉내의 자세 조회: 코어0 지연 LAG, 7.0–7.2 s는 링이 멈춘 것처럼(→ ALIGN_WAIT 넘어 DROPPED) ── */
static uint64_t s_now;

static int sim_pose(uint64_t t_s, float q[4], uint16_t *epoch, void *ctx) {
    (void)ctx;
    uint64_t lag = (s_now >= 7000 * MS && s_now < 7200 * MS) ? 200 * MS : 20 * MS;
    if (t_s + lag > s_now) return AL_NOT_READY;
    uint16_t e = epoch_at(t_s);
    qd_t qq = q_true(t_s);
    if (e == 0) qq = qd_mul(q_err(), qq);   /* 재정렬 전 추정 자세 = 오차 ⊗ 참 */
    q[0] = (float)qq.w;
    q[1] = (float)qq.x;
    q[2] = (float)qq.y;
    q[3] = (float)qq.z;
    *epoch = e;
    return AL_OK;
}

/* core1_main.c log_core와 같은 CORE 레코드 */
static void log_core(const c0_msg_t *m, uint64_t now) {
    uint8_t p[LOG_CORE_STILL_LEN];
    size_t n = 0;
    if (m->type == C0_STILL) n = log_core_still(p, m->epoch, m->t, m->qc, m->bg, m->f, m->len_s);
    else if (m->type == C0_EPOCH) n = log_core_epoch(p, m->epoch, m->t, m->qc);
    else if (m->type == C0_MOVING) n = log_core_moving(p, m->t);
    else if (m->type == C0_TURN) n = log_core_turn(p, m->t, m->psi, m->T_sw, m->Psi);
    else if (m->type == C0_IMU_FAULT) n = log_core_imu_fault(p, m->t, m->code);
    rec_put(now, LK_CORE, p, n);
}

#define NMSG 64
static c0_msg_t s_msg[NMSG];
static int s_nmsg;

static void add_msg(uint8_t type, uint64_t t, uint16_t epoch, const qd_t *qc, uint8_t code) {
    c0_msg_t *m = &s_msg[s_nmsg++];
    memset(m, 0, sizeof *m);
    m->type = type;
    m->t = t;
    m->epoch = epoch;
    m->code = code;
    m->qc[0] = 1.0f;
    if (qc) {
        m->qc[0] = (float)qc->w;
        m->qc[1] = (float)qc->x;
        m->qc[2] = (float)qc->y;
        m->qc[3] = (float)qc->z;
    }
}

static void build_msgs(void) {
    s_nmsg = 0;
    qd_t inv = q_err();
    inv.x = -inv.x;   /* q_C = 오차의 역 */
    qd_t id = {1, 0, 0, 0};
    add_msg(C0_STILL, 1500 * MS, 1, &inv, 0);
    add_msg(C0_MOVING, 2000 * MS, 0, 0, 0);
    double psi_prev = 0.0;
    int n_tp = 0;
    uint64_t t_tp[3] = {0};
    for (uint64_t t = 2300 * MS; t < 8000 * MS; t += 600 * MS) {   /* 스윕 끝(반환점) */
        double psi = psi_at(t);
        c0_msg_t *m = &s_msg[s_nmsg];
        add_msg(C0_TURN, t, 0, 0, 0);
        m->psi = (float)(psi < 0 ? psi + 2 * PI_D : psi);
        t_tp[2] = t_tp[1];
        t_tp[1] = t_tp[0];
        t_tp[0] = t;
        n_tp++;
        m->T_sw = n_tp >= 3 ? (float)((double)(t - t_tp[2]) / 1e6) : 0.0f;
        m->Psi = n_tp >= 2 ? (float)(fabs(psi - psi_prev) / 2) : 0.0f;
        psi_prev = psi;
    }
    add_msg(C0_STILL, 9000 * MS, 2, &id, 0);
    add_msg(C0_MOVING, 9500 * MS, 0, 0, 0);
    add_msg(C0_IMU_FAULT, 10000 * MS, 0, 0, 1);
    add_msg(C0_IMU_FAULT, 10500 * MS, 0, 0, 0);
    add_msg(C0_STILL, 11000 * MS, 3, &id, 0);
    add_msg(C0_MOVING, 11500 * MS, 0, 0, 0);
    /* 시각 순으로(TURN이 앞에 몰려 있어 삽입 정렬) */
    for (int i = 1; i < s_nmsg; i++)
        for (int j = i; j > 0 && s_msg[j].t < s_msg[j - 1].t; j--) {
            c0_msg_t k = s_msg[j];
            s_msg[j] = s_msg[j - 1];
            s_msg[j - 1] = k;
        }
}

static us_sample_t us_sample(uint64_t t_trig, double r, int up) {
    us_sample_t s;
    memset(&s, 0, sizeof s);
    if (r < 0) {
        s.r_mm = US_R_INVALID;
        s.status = US_ST_NOECHO;
        return s;
    }
    s.t_tx = t_trig + 600;
    s.t_rx = s.t_tx + (uint64_t)(2.0 * r / C_SOUND * 1e6);
    s.r_mm = (uint16_t)(r * 1000.0);
    (void)up;
    return s;
}

#define SIM_BLE_ON (1500 * MS)
#define SIM_BLE_OFF (12000 * MS)
#define SIM_NAV_SEQ0 250   /* 순번 넘어감(255 → 0)을 지나게 */
/* 세션 3 Reference: 2.0 s에 앱 배치(RefStairJson)의 기준 문서를 기본 MTU 조각(14 B)으로. 기준 170.0 mm, sd 2.0, samples 4 →
 * 9.30 s RESULT(170.0·172.0·191.0, 중앙값 172.0)와 비교: Δ 2 mm ≤ τ_c 10 mm → 단계 0 */
#define SIM_REF_SYNC (2000 * MS)
#define SIM_REF_VER 5
#define SIM_REF_CHUNK 14
static const char k_ref_doc[] =
    "{\"schema\":2,\"version\":5,\"active\":\"s1\",\"refs\":[{\"id\":\"s1\",\"label\":\"집 계단\",\"riser_mm\":170.0,"
    "\"tread_mm\":null,\"samples\":4,\"sd_mm\":2.0,\"ts\":1795400000000,\"calib_id\":3}]}";
static uint32_t s_ref_sent;
static uint8_t s_nav_seq = SIM_NAV_SEQ0;
static uint32_t s_nav_sent;

/* ── Pi 흉내(세션 3): MEAS 9.0 s(ARM → STILL)에 Pi를 켜 달라고 하면 9.01 s에 살아있음·READY, 노출 3번(9.10·9.15·9.20 s, 지팡이 정지),
 * 9.30 s RESULT(셋째 단 19 mm 높음 → 심함). Pico가 보낸 프레임마다 다음 ms에 ACK. MOVING(9.5 s) 전에 측정이 끝나 STOP으로 간다. */
#define SIM_PI_ON (9010 * MS)
#define SIM_PI_RESULT (9300 * MS)
static uint32_t s_pi_tx_seen;
static uint8_t s_pi_seq;
static int s_pi_ack_due;
static uint8_t s_pi_ack_seq;
static int s_pi_on;
static void pi_send(uint8_t type, const uint8_t *p, size_t n) {
    uint8_t f[UART_FRAME_MAX];
    size_t k = uart_frame_encode(f, sizeof f, type, s_pi_seq++, p, n);
    stub_uart_feed(f, k);
}
static void sim_pi(uint64_t now) {
    uint8_t ty, sq;
    uint32_t c = stub_uart_last_tx(&ty, &sq);
    if (c != s_pi_tx_seen) {
        s_pi_tx_seen = c;
        if (ty != UT_ACK) {
            s_pi_ack_due = 1;
            s_pi_ack_seq = sq;
        }
    } else if (s_pi_ack_due) {
        s_pi_ack_due = 0;
        uint8_t f[UART_FRAME_MAX];
        stub_uart_feed(f, uart_frame_encode(f, sizeof f, UT_ACK, s_pi_ack_seq, 0, 0));
        return;
    }
    if (now == SIM_PI_ON && pi_power_state() != 0) {   /* EN이 켜졌으면(BOOT) 살아있음·READY */
        s_pi_on = 1;
        stub_pi_alive(1);
        ready_t r = {3, 0x00030007u, 6};
        uint8_t b[READY_LEN];
        pi_send(UT_READY, b, ready_encode(b, &r));
    }
    if (s_pi_on && (now == 9100 * MS || now == 9150 * MS || now == 9200 * MS)) stub_pulse_push(now - 12 * MS);   /* 흉내 자세 지연 20 ms: 펄스 처리 루프 뒤 8 ms에 조회 성공(TIME.ALIGN_WAIT 안, 기다림 경로) */
    if (s_pi_on && now == SIM_PI_RESULT) {
        result_t r;
        memset(&r, 0, sizeof r);
        r.req_id = 1;
        r.status = 0;
        r.direction = 1;
        r.n = 3;
        r.params_version = 6;
        int16_t h[3] = {1700, 1720, 1910};
        uint16_t sg[3] = {45, 50, 60};
        for (int i = 0; i < 3; i++) {
            r.steps[i].h_0p1mm = h[i];
            r.steps[i].w_mm = 280;
            r.steps[i].sigma_h_0p01mm = sg[i];
        }
        uint8_t b[RESULT_MAX_LEN];
        pi_send(UT_RESULT, b, result_encode(b, &r));
    }
}

static void sim_device(FILE *log) {
    stub_set_out(log);
    stub_ptr_reset();
    stub_ptr_device(1);   /* 실기 흉내: 서보 구간을 out_arb 호출로 적는다 */
    stub_set_pose_fn(sim_pose, 0);
    build_msgs();
    double e_us[3], e_usu[3];
    static const float k_us[3] = P_MNT_US_POSE_E_BODY, k_usu[3] = P_MNT_USU_POSE_E_BODY, k_r[4] = P_MNT_TOF_POSE_R_BODY_QUAT_WXYZ;
    body_unit(k_us, e_us);
    body_unit(k_usu, e_usu);
    double rn = sqrt((double)k_r[0] * k_r[0] + (double)k_r[1] * k_r[1] + (double)k_r[2] * k_r[2] + (double)k_r[3] * k_r[3]);
    qd_t R = {k_r[0] / rn, k_r[1] / rn, k_r[2] / rn, k_r[3] / rn};

    /* core1_main 초기화의 판정 부분 */
    uint64_t now = T0;
    s_now = now;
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
    out_arb_ptr_init(now);
    const char *init = "S1INIT imu=1 whoami=0x6b tof=1 tof_st=0 us=1";
    rec_put(now, LK_TEXT, (const uint8_t *)init, strlen(init));
    mode_mgr_event(MDE_INIT_DONE, now);
    uint64_t tick = (now / (uint64_t)P_SYS_TICK_US + 1u) * (uint64_t)P_SYS_TICK_US;

    uint64_t us_start = T0 + 10 * MS, tof_next = T0 + 30 * MS, press_at = 0;
    uint16_t tof_seq = 0;
    int mi = 0;
    static dist_tof_frame_t fr;
    for (now = T0 + MS; now <= T_END; now += MS) {
        s_now = now;
        while (tick <= now) {   /* 0. 틱 */
            f4_pipe_tick(tick, now);
            mode_mgr_tick(tick);
            f1_nav_tick(tick);
            pi_power_tick(tick);
            f3_coord_tick(tick);
            uart_link_tick(tick);
            out_arb_tick(tick, now);
            tick += (uint64_t)P_SYS_TICK_US;
        }
        out_arb_step(now);
        while (mi < s_nmsg && s_msg[mi].t <= now) {   /* 1. 코어0 */
            const c0_msg_t *m = &s_msg[mi++];
            log_core(m, now);
            f4_pipe_core_msg(m, now);
            if (m->type == C0_STILL) {
                f3_coord_still(m);
                mode_mgr_event(MDE_STILL, now);
            } else if (m->type == C0_MOVING) {
                mode_mgr_event(MDE_MOVING, now);
            }
        }
        if (now >= us_start + US_DONE) {   /* 2. 초음파 바퀴 */
            uint64_t trig = us_start, trig_up = us_start + US_UP_TRIG;
            double u[3];
            /* 아래 초음파 에코는 원뿔(반각 US.BETA) 안에서 가장 가까운 면에서 온다(D1, 식 5-1a의 전제): 원뿔을 훑어 최소 거리 */
            double r_dn = -1.0;
            for (int ig = 0; ig <= 4; ig++) {
                double g = (double)P_US_BETA_SI * ig / 4.0;
                for (int ip = 0; ip < 16; ip++) {
                    double ph = 2.0 * PI_D * ip / 16.0, bx[3] = {1.0, 0.0, 0.0}, by[3];
                    by[0] = e_us[1] * bx[2] - e_us[2] * bx[1];   /* e × x̂ (e_us는 x 성분이 0) */
                    by[1] = e_us[2] * bx[0] - e_us[0] * bx[2];
                    by[2] = e_us[0] * bx[1] - e_us[1] * bx[0];
                    double v[3];
                    for (int k = 0; k < 3; k++) v[k] = cos(g) * e_us[k] + sin(g) * (cos(ph) * bx[k] + sin(ph) * by[k]);
                    qd_rot(q_true(trig), v, u);
                    double r = ray_range(u, 1, wall_on(trig), 4.0);
                    if (r > 0 && (r_dn < 0 || r < r_dn)) r_dn = r;
                }
            }
            us_sample_t d = us_sample(trig, r_dn, 0);
            qd_rot(q_true(trig_up), e_usu, u);
            double r_up = near_up_on(trig_up) ? 0.5 : ray_range(u, 0, wall_on(trig_up), (double)P_USU_R_MAX_SI);
            us_sample_t up = us_sample(trig_up, r_up, 1);
            uint8_t p[LOG_US_PAYLOAD_LEN];
            size_t n = log_us_payload(p, LOG_US_CH_DOWN, d.t_tx, d.t_rx, d.r_mm, d.status);
            rec_put(trig, LK_US, p, n);
            n = log_us_payload(p, LOG_US_CH_UP, up.t_tx, up.t_rx, up.r_mm, up.status);
            rec_put(trig_up, LK_US, p, n);
            f4_pipe_us_sample(DP_US, trig, &d, now);
            f4_pipe_us_sample(DP_USU, trig_up, &up, now);
            us_start += (uint64_t)P_US_FRAME_US;
        }
        if (now >= tof_next + 6 * MS) {   /* ToF: INT 뒤 판독이 끝난 시각에 받는다 */
            uint64_t t_int = tof_next;
            uint64_t t_s = t_int - (uint64_t)P_TOF_INT_DELAY_US - (uint64_t)P_TOF_INT_T_US / 2u;
            memset(&fr, 0, sizeof fr);
            fr.t_int = t_int;
            fr.t_read0 = t_int + MS;
            fr.t_read1 = t_int + 6 * MS;
            fr.seq = tof_seq;
            for (int z = 0; z < TC_ZONES; z++) {
                float dz[3];
                tc_zone_dir(z, dz);
                double db[3] = {dz[0], dz[1], dz[2]}, ub[3], u[3];
                qd_rot(R, db, ub);
                qd_rot(q_true(t_s), ub, u);
                double r = ray_range(u, 1, wall_on(t_s), 3.5);
                fr.dist_mm[z] = r < 0 ? 0u : (uint16_t)(r * 1000.0);
                fr.sigma_mm[z] = r < 0 ? 0u : 6u;
                fr.status[z] = r < 0 ? 255u : 5u;
            }
            log_tof_zone_t zz[LOG_TOF_ZONES_PER_HALF];
            uint8_t p[LOG_TOF_PAYLOAD_LEN];
            for (int half = 0; half < 2; half++) {
                for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++) {
                    int k = half * LOG_TOF_ZONES_PER_HALF + i;
                    zz[i].dist_mm = fr.dist_mm[k];
                    zz[i].sigma_mm = fr.sigma_mm[k];
                    zz[i].status = fr.status[k];
                }
                size_t n = log_tof_payload(p, tof_seq, (uint8_t)half, fr.t_read0, fr.t_read1, zz);
                rec_put(t_int, LK_TOF, p, n);
            }
            f4_pipe_tof_frame(&fr, now);
            tof_seq++;
            tof_next += TOF_PERIOD;
        }
        f4_pipe_poll(now);
        if (now == 8000 * MS || now == 8300 * MS) {   /* 4. 버튼: 8.0 s 누름, 8.3 s 뗌(짧게) */
            uint8_t pressed = now == 8000 * MS;
            uint8_t p[LOG_BTN_PAYLOAD_LEN];
            size_t n = log_btn_payload(p, 0, pressed);
            rec_put(now, LK_BTN, p, n);
            if (pressed) press_at = now;
            else if (now - press_at < (uint64_t)P_SYS_BTN_SHORT_MAX_US) mode_mgr_event(MDE_BTN_SHORT, now);
        }
        /* BLE(ble_svc rx_drain과 같은 자리·시각): 1.5 s 연결, 그 뒤 1 s마다 nav_input(순번 250부터 → 255 → 0 넘어감,
         * T3-0.5), 12.0 s 끊김. 레코드 t = 처리한 루프 시각 */
        if (now == SIM_BLE_ON || now == SIM_BLE_OFF) {
            uint8_t c = now == SIM_BLE_ON, p[LOG_PAYLOAD_MAX];
            size_t n = log_ble_in_payload(p, BLE_IN_CONN, &c, 1);
            rec_put(now, LK_BLE_IN, p, n);
            f1_nav_conn(c, now);
            f5_ref_conn(c, now);
        }
        if (now == SIM_REF_SYNC) {   /* ref_sync 조각들(같은 루프 시각, 앱 Codec.chunkRefSync 순서) */
            size_t total = sizeof k_ref_doc - 1u;
            for (size_t off = 0; off < total; off += SIM_REF_CHUNK) {
                size_t l = total - off < SIM_REF_CHUNK ? total - off : SIM_REF_CHUNK;
                uint8_t b[REF_SYNC_HEADER_LEN + SIM_REF_CHUNK], p[LOG_PAYLOAD_MAX];
                pb_put_u16(b, SIM_REF_VER);
                pb_put_u16(b + 2, (uint16_t)off);
                pb_put_u16(b + 4, (uint16_t)total);
                memcpy(b + REF_SYNC_HEADER_LEN, k_ref_doc + off, l);
                size_t n = log_ble_in_payload(p, BLE_CH_REF_SYNC, b, REF_SYNC_HEADER_LEN + l);
                rec_put(now, LK_BLE_IN, p, n);
                f5_ref_rx(BLE_CH_REF_SYNC, b, REF_SYNC_HEADER_LEN + l, now);
                s_ref_sent++;
            }
        }
        if (now >= SIM_BLE_ON && now < SIM_BLE_OFF && (now - SIM_BLE_ON) % S == 0) {
            uint8_t b[NAV_INPUT_LEN], p[LOG_PAYLOAD_MAX];
            nav_input_encode(b, 200.0f, 300.0f, NAV_STATE_NAV, 100.0f, 1.2f, 5.0f, 8.0f, s_nav_seq++, 0);
            size_t n = log_ble_in_payload(p, BLE_CH_NAV_INPUT, b, sizeof b);
            rec_put(now, LK_BLE_IN, p, n);
            f1_nav_rx(b, sizeof b, now);
            s_nav_sent++;
        }
        sim_pi(now);   /* Pi 흉내(core1_main의 uart_link_poll·pi_power_poll·f3_coord_poll 자리) */
        uart_link_poll(now);
        pi_power_poll(now);
        f3_coord_poll(now);
    }
    stub_set_pose_fn(0, 0);
    stub_set_out(0);
}

/* ── 로그 읽기 ── */

typedef struct {
    uint64_t t;
    uint8_t kind, len;
    uint8_t p[LOG_PAYLOAD_MAX];
} rec_t;

static uint8_t *slurp(FILE *f, size_t *n) {
    fflush(f);
    fseek(f, 0, SEEK_END);
    long m = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(m > 0 ? (size_t)m : 1u);
    *n = fread(b, 1, (size_t)m, f);
    return b;
}

static size_t parse(const uint8_t *b, size_t n, rec_t *out, size_t cap, uint8_t kind) {
    size_t k = 0, i = 0;
    while (i + 14 <= n) {
        uint8_t len = b[i + 11];
        uint64_t t = 0;
        for (int j = 7; j >= 0; j--) t = (t << 8) | b[i + 2 + j];
        if (b[i + 10] == kind && k < cap) {
            out[k].t = t;
            out[k].kind = kind;
            out[k].len = len;
            memcpy(out[k].p, b + i + 12, len);
            k++;
        }
        i += 14 + len;
    }
    return k;
}

static int32_t evt_arg(const rec_t *r) {
    return (int32_t)((uint32_t)r->p[3] | (uint32_t)r->p[4] << 8 | (uint32_t)r->p[5] << 16 | (uint32_t)r->p[6] << 24);
}

#define CAP 200000
static rec_t s_a[CAP], s_b[CAP];

static int same_seq(const uint8_t *da, size_t na, const uint8_t *db, size_t nb, uint8_t kind, size_t *count) {
    size_t ka = parse(da, na, s_a, CAP, kind), kb = parse(db, nb, s_b, CAP, kind);
    *count = ka;
    if (ka != kb) {
        printf("  종류 0x%02X: 실기 %zu개, 재생 %zu개\n", kind, ka, kb);
        return 0;
    }
    for (size_t i = 0; i < ka; i++)
        if (s_a[i].len != s_b[i].len || memcmp(s_a[i].p, s_b[i].p, s_a[i].len) != 0) {
            printf("  종류 0x%02X: %zu번째가 다르다(실기 t=%llu, 재생 t=%llu)\n", kind, i, (unsigned long long)s_a[i].t,
                   (unsigned long long)s_b[i].t);
            return 0;
        }
    return 1;
}

/* EVT (출처, 이전, 새) 가 [t_lo, t_hi) 안에 있는가 */
static int has_evt(const rec_t *e, size_t n, uint8_t src, int prev, int next, uint64_t t_lo, uint64_t t_hi) {
    for (size_t i = 0; i < n; i++)
        if (e[i].p[0] == src && (prev < 0 || e[i].p[1] == prev) && (next < 0 || e[i].p[2] == next) && e[i].t >= t_lo &&
            e[i].t < t_hi)
            return 1;
    return 0;
}

int main(void) {
    FILE *dev = tmpfile(), *r1 = tmpfile(), *r2 = tmpfile();
    CHECK(dev && r1 && r2);
    if (!dev || !r1 || !r2) return 1;
    sim_device(dev);
    f1_nav_stats_t ns;
    f1_nav_get_stats(&ns);
    CHECK(ns.rx == s_nav_sent && s_nav_sent > 6);   /* 순번 250 → 255 → 0 → …: 넘어감은 누락이 아니다(T3-0.5) */
    CHECK(ns.missed == 0 && ns.dup == 0);
    printf("  F3: nav_input %lu개(순번 %d → %d), 관측 사용 %lu · 게이트 닫힘 %lu, 포인터 요청 %lu\n", (unsigned long)ns.rx,
           SIM_NAV_SEQ0, (int)(uint8_t)(s_nav_seq - 1), (unsigned long)ns.obs_used, (unsigned long)ns.obs_gated,
           (unsigned long)ns.ptr_req);
    size_t nd, n1, n2;
    uint8_t *bd = slurp(dev, &nd);
    const char *dump = getenv("REPLAY_DUMP");   /* 디버깅: 실기 흉내 로그를 파일로 */
    if (dump) {
        FILE *df = fopen(dump, "wb");
        if (df) {
            fwrite(bd, 1, nd, df);
            fclose(df);
        }
    }

    replay_stats_t st;
    replay_run(bd, nd, r1, &st);
    CHECK(st.started && !st.midstream && st.t_init == T0);
    CHECK(st.bad_crc == 0 && st.align_no_src == 0);
    CHECK(st.align > 0 && st.core > 0 && st.btn == 2);
    CHECK(st.ble_in == s_nav_sent + 2 + s_ref_sent);   /* 연결·끊김 + nav_input + ref_sync 조각 */
    replay_stats_t st2;
    replay_run(bd, nd, r2, &st2);
    uint8_t *b1 = slurp(r1, &n1), *b2 = slurp(r2, &n2);

    /* 3. 재생 두 번 = 바이트 같음 */
    CHECK(n1 == n2 && memcmp(b1, b2, n1) == 0);

    /* 2. 실기 흉내 = 재생 (EVT·DECISION 열) */
    size_t n_evt = 0, n_dec = 0;
    CHECK(same_seq(bd, nd, b1, n1, LK_EVT, &n_evt));
    CHECK(same_seq(bd, nd, b1, n1, LK_DECISION, &n_dec));
    CHECK(n_evt > 10 && n_dec > 1000);

    /* 4. 시나리오 기대 (실기 흉내 로그의 EVT) */
    size_t ne = parse(bd, nd, s_a, CAP, LK_EVT);
    CHECK(has_evt(s_a, ne, 1, MD_BOOT, MD_STOP, T0, T0 + 1));
    CHECK(has_evt(s_a, ne, 1, MD_STOP, MD_WALK, 2000 * MS, 2001 * MS));
    CHECK(has_evt(s_a, ne, 1, MD_WALK, MD_ARM, 8300 * MS, 8301 * MS));
    CHECK(has_evt(s_a, ne, 1, MD_ARM, MD_MEAS, 9000 * MS, 9001 * MS));
    /* 세션 3: Pi 기동 → 촬영 → 결과 → MEAS 끝 → STOP, 9.5 s MOVING에 WALK */
    CHECK(has_evt(s_a, ne, 9, 0 /* OFF */, 1 /* BOOT */, 9000 * MS, 9001 * MS));
    CHECK(has_evt(s_a, ne, 9, 1, 2 /* READY */, SIM_PI_ON, SIM_PI_ON + MS));
    CHECK(has_evt(s_a, ne, 10, 1 /* WAIT_PI */, 2 /* CAPTURE */, SIM_PI_ON, SIM_PI_ON + MS));
    CHECK(has_evt(s_a, ne, 10, 2, 3 /* RESULT */, 9200 * MS, 9220 * MS));
    CHECK(has_evt(s_a, ne, 1, MD_MEAS, MD_STOP, SIM_PI_RESULT, SIM_PI_RESULT + 5 * MS));
    CHECK(has_evt(s_a, ne, 16, -1, -1, 9000 * MS, SIM_PI_RESULT + 30 * MS) == 0 ||
          has_evt(s_a, ne, 14, 0, 1, 9000 * MS, 9021 * MS));   /* 측정 중 포인터 요청이 있으면 보류(EVT 14)가 먼저 */
    CHECK(has_evt(s_a, ne, 1, MD_STOP, MD_WALK, 9500 * MS, 9501 * MS));
    {
        size_t nm = parse(bd, nd, s_b, CAP, LK_MEAS);
        CHECK(nm == 1 && s_b[0].len > 3 && s_b[0].p[s_b[0].len - 2] == 1 /* 심함 */ &&
              (int8_t)s_b[0].p[s_b[0].len - 1] == 0 /* 기준 170.0 mm와 Δ 2 mm → 단계 0 */);
        f3_coord_stats_t fc;
        f3_coord_get_stats(&fc);
        CHECK(fc.n_ok == 1 && fc.n_pulse == 3 && fc.status_n[2][0] == 1);
        printf("  F2 측정: Pi 기동 → READY → 노출 %lu → RESULT OK(방향 +1, 심함, 기준 비교 단계 0), MEAS 레코드 %zu\n",
               (unsigned long)fc.n_pulse, nm);
        /* Reference: 조각 n개 중 마지막에만 sync_ack 0(적용), 버전 5, 활성 기준 1개 */
        f5_ref_stats_t rs;
        f5_ref_get_stats(&rs);
        CHECK(s_ref_sent > 1 && rs.sync_applied == 1 && rs.sync_err == 0 && rs.have_doc && rs.doc_version == SIM_REF_VER &&
              rs.n_refs == 1 && rs.active == 0);
        CHECK(has_evt(s_a, ne, EVT_SRC_F5REF, F5E_SYNC, 0 /* 적용 */, SIM_REF_SYNC, SIM_REF_SYNC + 1));
        printf("  Reference: ref_sync 조각 %lu개 → sync_ack 0(v%u), 기준 %u개, 활성 %d\n", (unsigned long)s_ref_sent,
               rs.doc_version, rs.n_refs, rs.active);
    }
    CHECK(has_evt(s_a, ne, 1, MD_WALK, MD_STOP, 11000 * MS, 11001 * MS));
#if defined(P_STILL_TH_MISSING) || defined(P_PTR_ENC_ZERO_MISSING)
    CHECK(has_evt(s_a, ne, 15, 0, 1, T0, T0 + 1));                         /* 부팅 때 FAULT(PARAM_MISSING) 섬 */
#endif
    CHECK(has_evt(s_a, ne, 8, 4 /* LOST */, -1, SIM_BLE_ON, SIM_BLE_ON + 2 * S));   /* 연결·첫 nav_input 뒤 LOST를 벗어남 */
    CHECK(has_evt(s_a, ne, 8, -1, 4 /* LOST */, SIM_BLE_OFF, SIM_BLE_OFF + 2 * (uint64_t)P_SYS_TICK_US));   /* 끊기면 다음 틱에 LOST */
    CHECK(has_evt(s_a, ne, 16, 0, -1, T0, T0 + 2 * (uint64_t)P_SYS_TICK_US));      /* 부팅 첫 틱: 포인터 중립 요청 */
    int pm = 0, imu_on = 0, imu_off = 0, up_alert = 0, wall_alert = 0;
    for (size_t i = 0; i < ne; i++) {
        int32_t a = evt_arg(&s_a[i]);
        if (s_a[i].p[0] == 15 && a == FAULT_PARAM_MISSING && s_a[i].p[2] == 1) pm = 1;
        if (s_a[i].p[0] == 15 && a == FAULT_IMU && s_a[i].p[2] == 1 && s_a[i].t == 10000 * MS) imu_on = 1;
        if (s_a[i].p[0] == 15 && a == FAULT_IMU && s_a[i].p[2] == 0 && s_a[i].t == 10500 * MS) imu_off = 1;
        if (s_a[i].p[0] == 4 && s_a[i].p[1] == F1_CLEAR && s_a[i].p[2] == F1_ALERT && s_a[i].t >= 5000 * MS &&
            s_a[i].t < 6300 * MS)
            wall_alert = 1;
        if (s_a[i].p[0] == 4 && s_a[i].p[1] == F1_CLEAR && s_a[i].p[2] == F1_ALERT && s_a[i].t >= 10100 * MS &&
            s_a[i].t < 10500 * MS && ((a >> 16) & (1 << F1_USU)))
            up_alert = 1;
    }
#if defined(P_STILL_TH_MISSING) || defined(P_PTR_ENC_ZERO_MISSING)
    CHECK(pm);   /* STILL.TH·PTR.ENC_ZERO 중 하나라도 null → FAULT(PARAM_MISSING) (규칙 3) */
#else
    (void)pm;
#endif
    CHECK(imu_on && imu_off);
    CHECK(wall_alert);   /* 벽: 경보 시작 */
    CHECK(up_alert);     /* IMU 무효: 위 초음파 r < USU.IMU_FAIL_R 비상 경로(§6.1) */
    CHECK(has_evt(s_a, ne, 3, GE_COLD, GE_NORMAL, 1500 * MS, 2000 * MS));   /* 첫 STILL 뒤 ToF 추정기가 평지에서 NORMAL */
    CHECK(!has_evt(s_a, ne, 2, -1, GE_LOCKED, 1500 * MS, 5000 * MS));      /* 평지 보행에서 아래 초음파가 지면을 잃지 않음 */
    CHECK(!has_evt(s_a, ne, 3, -1, GE_LOCKED, 1500 * MS, 5000 * MS));

    /* ALIGN: 기다린 사건과 버린 사건(7.0–7.2 s 링 멈춤)이 모두 있어야 시험이 그 경로를 지난 것이다 */
    size_t na = parse(bd, nd, s_a, CAP, LK_ALIGN);
    int waited = 0, dropped = 0, nopose = 0;
    for (size_t i = 0; i < na; i++) {
        uint16_t w = (uint16_t)(s_a[i].p[5] | s_a[i].p[6] << 8);
        waited += s_a[i].p[4] == LOG_ALIGN_OK && w > 0;
        dropped += s_a[i].p[4] == LOG_ALIGN_DROPPED;
        nopose += s_a[i].p[4] == LOG_ALIGN_NOPOSE;
    }
    CHECK(waited > 0 && dropped > 0 && nopose > 0);

    /* I9: 구동 전에 구동 구간 등록. 길이가 있는 재생(F1 리듬·상기, 부호표의 부호)마다 바로 앞 레코드가 같은 시각의 ACT(진동)여야 한다 */
    {
        size_t i = 0, plays = 0, ordered = 0, codes = 0;
        uint8_t prev_kind = 0;
        uint64_t prev_t = 0;
        uint8_t prev_act = 0;
        while (i + 14 <= nd) {
            uint8_t len = bd[i + 11], kind = bd[i + 10];
            uint64_t t = 0;
            for (int j = 7; j >= 0; j--) t = (t << 8) | bd[i + 2 + j];
            const uint8_t *p = bd + i + 12;
            int32_t param = (int32_t)((uint32_t)p[1] | (uint32_t)p[2] << 8 | (uint32_t)p[3] << 16 | (uint32_t)p[4] << 24);
            int f1 = p[0] == HP_F1_ALERT || p[0] == HP_F1_REMIND;
            if (kind == LK_VIBW && p[5] == 0 && (f1 || hp_length(p[0], param) > 0)) {
                plays++;
                codes += !f1;
                ordered += prev_kind == LK_ACT && prev_act == LOG_ACT_VIB && prev_t == t;
            }
            prev_kind = kind;
            prev_t = t;
            prev_act = kind == LK_ACT ? p[0] : 0;
            i += 14 + len;
        }
        CHECK(plays > 0 && ordered == plays);
        printf("  I9 순서: 재생 %zu번(부호 %zu번) 모두 바로 앞에 ACT_SPAN 기록 %s\n", plays, codes, ordered == plays ? "있음" : "없음(위반)");
    }

    /* 5. 영점이 없는 동안의 엔코더 고장은 고정하지 않는다(2026-12-01 사용자 결정, §13 #53 ⑦): PTR 상태 6 → 5 → 6이면
     *    FAULT 0x0B가 났다가 풀린다. 6이 아닌 쪽(걸림 3)으로 바뀌면 풀지 않는다 */
    {
        uint64_t t = 1000 * MS;
        stub_ptr_reset();
        stub_ptr_state(PTR_ST_NO_ZERO);
        out_arb_init();
        fault_mgr_init(t);
        CHECK(out_arb_ptr_init(t) == 0 && !fault_active(FAULT_POINTER));
        stub_ptr_state(PM_FAULT);
        out_arb_step(t += 20 * MS);
        int lost = fault_active(FAULT_POINTER);
        stub_ptr_state(PTR_ST_NO_ZERO);
        out_arb_step(t += 20 * MS);
        int back = !fault_active(FAULT_POINTER);
        stub_ptr_state(PM_FAULT);
        out_arb_step(t += 20 * MS);
        int again = fault_active(FAULT_POINTER);
        stub_ptr_state(PM_STALLED);
        out_arb_step(t += 20 * MS);
        int kept = fault_active(FAULT_POINTER);
        CHECK(lost && back && again && kept);
        printf("  엔코더(영점 없음): 잃음 → FAULT 0x0B %s, 다시 읽힘 → 풀림 %s, 다시 잃음 %s, 걸림에서는 유지 %s\n", lost ? "예" : "아니오",
               back ? "예" : "아니오", again ? "예" : "아니오", kept ? "예" : "아니오");
    }

    printf("재생 자기 시험: EVT %zu, DECISION %zu, ALIGN %zu (기다림 %d, 버림 %d, 자세 없음 %d) — %s\n", n_evt, n_dec, na,
           waited, dropped, nopose, fails ? "실패" : "통과");
    free(bd);
    free(b1);
    free(b2);
    return fails ? 1 : 0;
}
