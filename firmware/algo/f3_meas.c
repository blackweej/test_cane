#include "f3_meas.h"

#include <string.h>

#include "f2_detect.h"
#include "ground_est.h"
#include "mathx.h"
#include "quat.h"

#define NO_STATUS 0xFFu

int f3m_expo_count(void) {
    int n = 1;
    for (const char *s = P_CAP_SEQ; *s; s++) n += *s == '-';
    return n > F3M_EXPO_MAX ? F3M_EXPO_MAX : n;
}

static uint64_t ready_limit_us(void) { return (uint64_t)((float)P_PI_T_BOOT_US * P_F2_MEAS_TIMEOUT_READY_FACTOR); }

static void clear(f3m_out_t *o) {
    memset(o, 0, sizeof *o);
    o->result_status = NO_STATUS;
}

static void go(f3m_t *m, uint8_t next, uint64_t now, uint64_t limit, f3m_out_t *o) {
    if (m->state != next) {
        o->changed = 1;
        o->prev = m->state;
        o->next = next;
    }
    m->state = next;
    m->t_state = now;
    m->deadline = limit ? now + limit : 0u;
}

static void done(f3m_t *m, uint64_t now, uint8_t status, uint8_t result_status, f3m_out_t *o) {
    o->act |= F3M_A_DONE;
    if (m->state == F3M_CAPTURE || m->state == F3M_RESULT) o->act |= F3M_A_PI_IDLE;
    if (status) o->status = status;
    o->result_status = result_status;
    if (result_status == F3M_RS_OK) m->n_ok++;
    else m->n_fail++;
    m->accepted = 0;
    go(m, F3M_IDLE, now, 0, o);
}

static void capture(f3m_t *m, uint64_t now, uint32_t send, f3m_out_t *o) {
    o->act |= send;
    m->n_got = 0;
    m->accepted = 0;
    if (send == F3M_A_SEND_REQ) o->status = F3M_ST_CAPTURE;
    go(m, F3M_CAPTURE, now, (uint64_t)P_F2_MEAS_TIMEOUT_CAPTURE_US, o);
}

static void retake(f3m_t *m, uint64_t now, f3m_out_t *o) {
    if (m->retakes < (uint8_t)P_F2_RETAKE_MOTION) {
        m->retakes++;
        m->n_retake++;
        capture(m, now, F3M_A_SEND_RETRY, o);
        return;
    }
    o->act |= F3M_A_SEND_ABORT;
    o->abort_reason = F3M_AB_SHAKE;
    done(m, now, F3M_ST_FAIL_MOTION, F3M_RS_MOTION, o);
}

void f3m_init(f3m_t *m) {
    memset(m, 0, sizeof *m);
    m->state = F3M_IDLE;
    m->n_exp = (uint8_t)f3m_expo_count();
    m->last_status = NO_STATUS;
}

int f3m_active(const f3m_t *m) { return m->state != F3M_IDLE; }

int f3m_accepted(const f3m_t *m) { return m->accepted; }

void f3m_start(f3m_t *m, uint64_t now, int pi, f3m_out_t *o) {
    clear(o);
    if (f3m_active(m)) return;   /* 이미 측정 중: 무시 */
    m->req_id++;
    m->retakes = 0;
    m->n_start++;
    if (pi < 0) {
        o->status = F3M_ST_FAIL_DEVICE;
        o->act |= F3M_A_DONE;
        o->result_status = NO_STATUS;
        m->n_fail++;
        return;
    }
    if (pi > 0) {
        capture(m, now, F3M_A_SEND_REQ, o);
        return;
    }
    o->status = F3M_ST_PI_BOOT;
    go(m, F3M_WAIT_PI, now, ready_limit_us(), o);
}

void f3m_pi_ready(f3m_t *m, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (m->state == F3M_WAIT_PI) capture(m, now, F3M_A_SEND_REQ, o);
}

void f3m_pi_down(f3m_t *m, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (f3m_active(m)) done(m, now, F3M_ST_FAIL_DEVICE, NO_STATUS, o);
}

static float rel_angle(const float a[4], const float b[4], float q_rel[4]) {
    quatf qa = {a[0], -a[1], -a[2], -a[3]};   /* q_A1* */
    quatf qb = {b[0], b[1], b[2], b[3]};
    quatf r = q_mul(qa, qb);                  /* body_i → body_A1 */
    q_rel[0] = r.w;
    q_rel[1] = r.x;
    q_rel[2] = r.y;
    q_rel[3] = r.z;
    return mx_quat_angle(r.w, r.x, r.y, r.z);
}

void f3m_pulse(f3m_t *m, uint64_t t, int ok, const float q[4], uint64_t now, f3m_out_t *o) {
    clear(o);
    if (m->state != F3M_CAPTURE) return;
    if (m->n_got >= m->n_exp) {
        m->n_extra_pulse++;
        return;
    }
    f3m_expo_t *e = &m->ex[m->n_got++];
    e->t = t;
    e->ok = (uint8_t)(ok != 0);
    for (int i = 0; i < 4; i++) e->q[i] = q[i];
    if (m->n_got < m->n_exp) return;
    /* 수용 조건(FR-F3-01): 각 노출의 A1 기준 상대 회전각 < F2.ROT_ACCEPT, 자세 모두 있음 */
    int accept = 1;
    m->rot_max = 0.0f;
    o->n_poses = m->n_exp;
    for (int i = 0; i < m->n_exp; i++) {
        if (!m->ex[i].ok) {
            accept = 0;
            continue;
        }
        float ang = rel_angle(m->ex[0].q, m->ex[i].q, o->q_rel[i]);
        if (ang > m->rot_max) m->rot_max = ang;
        if (!(ang < P_F2_ROT_ACCEPT_SI)) accept = 0;
        o->t_rel_us[i] = (uint32_t)(m->ex[i].t - m->ex[0].t);
    }
    if (!m->ex[0].ok) accept = 0;
    if (!accept) {
        o->n_poses = 0;
        retake(m, now, o);
        return;
    }
    m->accepted = 1;
    o->act |= F3M_A_SEND_POSES;
    o->status = F3M_ST_COMPUTE;
    go(m, F3M_RESULT, now, (uint64_t)P_F2_MEAS_TIMEOUT_RESULT_US, o);
}

int f3m_result(f3m_t *m, uint8_t req_id, uint8_t status, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (m->state != F3M_RESULT || req_id != m->req_id) {
        m->n_stale++;
        return 0;
    }
    m->last_status = status;
    switch (status) {
        case F3M_RS_OK:
            o->act |= F3M_A_RESULT_OK;
            done(m, now, F3M_ST_NONE, F3M_RS_OK, o);
            break;
        case F3M_RS_MOTION:
            retake(m, now, o);
            break;
        case F3M_RS_AMBIGUOUS:   /* 재촬영 없음(F2.RETAKE.ambiguous 0) */
            done(m, now, F3M_ST_FAIL_AMBIGUOUS, status, o);
            break;
        case F3M_RS_FEW_BACK:
            done(m, now, F3M_ST_FAIL_FEW_BACK, status, o);
            break;
        case F3M_RS_FEW_FWD:
            done(m, now, F3M_ST_FAIL_FEW_FWD, status, o);
            break;
        case F3M_RS_NO_STAIR:
            done(m, now, F3M_ST_FAIL_NO_STAIR, status, o);
            break;
        case F3M_RS_CAM_ERR:
            done(m, now, F3M_ST_FAIL_CAM, status, o);
            break;
        case F3M_RS_OFF_AXIS:
            done(m, now, F3M_ST_FAIL_OFF_AXIS, status, o);
            break;
        default:   /* 디코더가 범위를 막지만, 모르는 상태는 장치 오류로 */
            done(m, now, F3M_ST_FAIL_DEVICE, NO_STATUS, o);
            break;
    }
    return 1;
}

void f3m_fail(f3m_t *m, uint8_t req_id, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (!f3m_active(m) || req_id != m->req_id) {
        m->n_stale++;
        return;
    }
    done(m, now, F3M_ST_FAIL_DEVICE, NO_STATUS, o);
}

void f3m_link_fail(f3m_t *m, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (f3m_active(m)) done(m, now, F3M_ST_FAIL_DEVICE, NO_STATUS, o);
}

void f3m_abort(f3m_t *m, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (!f3m_active(m)) return;
    if (m->state == F3M_CAPTURE || m->state == F3M_RESULT) {
        o->act |= F3M_A_SEND_ABORT | F3M_A_PI_IDLE;
        o->abort_reason = F3M_AB_MOVING;
    }
    o->act |= F3M_A_ABORTED;
    m->n_fail++;
    m->accepted = 0;
    go(m, F3M_IDLE, now, 0, o);
}

void f3m_tick(f3m_t *m, uint64_t now, f3m_out_t *o) {
    clear(o);
    if (!f3m_active(m) || !m->deadline || now < m->deadline) return;
    m->n_timeout++;
    if (m->state == F3M_CAPTURE || m->state == F3M_RESULT) {
        o->act |= F3M_A_SEND_ABORT;
        o->abort_reason = F3M_AB_TIMEOUT;
    }
    done(m, now, F3M_ST_FAIL_DEVICE, NO_STATUS, o);
}

#define QUALITY_HIGH 255u
#define QUALITY_LOW 0u
enum { M_SRC_US = 0, M_SRC_TOF = 1, M_SRC_HREF = 2 };

static int usable(const f3m_chan_t *c) { return c->mode == GE_NORMAL || c->mode == GE_PRIOR; }

int f3m_pick_plane(const f3m_chan_t *us, const f3m_chan_t *tof, float m_w[3], uint8_t *quality) {
    const f3m_chan_t *c = 0;
    int src = -1;
    if (usable(us) && usable(tof)) {
        int pick_us = us->sig_th < tof->sig_th || (us->sig_th == tof->sig_th && us->rho > tof->rho);
        c = pick_us ? us : tof;
        src = pick_us ? M_SRC_US : M_SRC_TOF;
    } else if (usable(tof)) {
        c = tof;
        src = M_SRC_TOF;
    } else if (usable(us)) {
        c = us;
        src = M_SRC_US;
    }
    if (c) {
        for (int i = 0; i < 3; i++) m_w[i] = c->m[i];
        *quality = c->mode == GE_NORMAL ? QUALITY_HIGH : QUALITY_LOW;
        return src;
    }
    float h = tof->h_ref > 0.0f ? tof->h_ref : us->h_ref;
    if (!(h > 0.0f)) return -1;
    m_w[0] = 0.0f;   /* m = −e_z / h_ref */
    m_w[1] = 0.0f;
    m_w[2] = -1.0f / h;
    *quality = QUALITY_LOW;
    return M_SRC_HREF;
}

int8_t f3m_stair_hint(int have_note, uint8_t kind, uint64_t t_note, uint64_t now) {
    if (!have_note || now < t_note || now - t_note > (uint64_t)P_F2_REARM_T_US) return 0;
    if (kind == F2K_UP) return 1;
    if (kind == F2K_DOWN || kind == F2K_DROP) return -1;
    return 0;
}
