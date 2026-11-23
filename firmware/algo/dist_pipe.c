/* 거리 사건 하나의 처리 (명세 §3.3). 설명은 dist_pipe.h */
#include "dist_pipe.h"

#include <string.h>

#include "mathx.h"
#include "mode_rules.h"
#include "params.h"

#define MM_PER_M 1000.0f    /* 단위 정의 */
#define US_PER_S 1000000.0f
#define PSI_RATE_DT_MAX 0.5f   /* 요 속도 차분에 쓰는 표본 간격 상한 [s]: 그보다 멀면 속도를 모름(0) [해석, 배열 크기 성격 아님] */

static void unit3(const float a[3], float o[3]) {
    float n = mx_sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (int i = 0; i < 3; i++) o[i] = n > 0.0f ? a[i] / n : 0.0f;
}

void dp_init(dp_t *p, uint64_t now) {
    memset(p, 0, sizeof *p);
    gc_init(&p->us, GE_CH_US, P_GND_PRIOR_H_INIT_SI);
    gc_init(&p->tof, GE_CH_TOF, P_GND_PRIOR_H_INIT_SI);
    f1_init(&p->f1);
    f1h_init(&p->h, now);
    f2_init(&p->f2);
    thc_init(&p->thc);
    static const float e_us[3] = P_MNT_US_POSE_E_BODY, t_us[3] = P_MNT_US_POSE_T_BODY_SI;
    static const float e_usu[3] = P_MNT_USU_POSE_E_BODY, t_usu[3] = P_MNT_USU_POSE_T_BODY_SI;
    static const float t_tof[3] = P_MNT_TOF_POSE_T_BODY_SI, r_tof[4] = P_MNT_TOF_POSE_R_BODY_QUAT_WXYZ;
    unit3(e_us, p->e_us);
    unit3(e_usu, p->e_usu);
    for (int i = 0; i < 3; i++) {
        p->t_us[i] = t_us[i];
        p->t_usu[i] = t_usu[i];
        p->t_tof[i] = t_tof[i];
    }
    quatf R = q_normalize((quatf){r_tof[0], r_tof[1], r_tof[2], r_tof[3]});
    for (int z = 0; z < TC_ZONES; z++) {   /* §3.3 4단계: ToF 존은 e = R_ToF·d_ij */
        float d[3];
        tc_zone_dir(z, d);
        q_rotate(R, d, p->tof_dir[z]);
    }
}

/* ── epoch ── */

void dp_epoch(dp_t *p, uint16_t epoch, const float qc[4]) {
    int i = epoch % DP_QC_HIST;
    p->qc[i] = q_normalize((quatf){qc[0], qc[1], qc[2], qc[3]});
    p->qc_ep[i] = epoch;
    p->qc_have[i] = 1;
}

static int qc_get(const dp_t *p, uint16_t ep, quatf *q) {
    int i = ep % DP_QC_HIST;
    if (!p->qc_have[i] || p->qc_ep[i] != ep) return 0;
    *q = p->qc[i];
    return 1;
}

/* (I10) 추정기를 표본 epoch로 올리거나, 더 오래된 표본의 자세를 추정기 epoch로 올린다. 반환: 돌리지 못한 epoch 수 */
static uint16_t sync_epoch(dp_t *p, ge_chan_t *c, uint16_t *ep_c, dp_pose_t *pose) {
    uint16_t gap = 0;
    while ((int16_t)(uint16_t)(pose->epoch - *ep_c) > 0) {   /* u16 돌아감에도 맞게 차이로 비교 */
        uint16_t e = (uint16_t)(*ep_c + 1u);
        quatf qc;
        if (qc_get(p, e, &qc)) gc_rotate(c, qc);   /* (식 5-7) */
        else gap++;
        *ep_c = e;
    }
    uint16_t e = pose->epoch;
    while ((int16_t)(uint16_t)(*ep_c - e) > 0) {
        e = (uint16_t)(e + 1u);
        quatf qc;
        if (qc_get(p, e, &qc)) pose->q = q_normalize(q_mul(qc, pose->q));   /* (식 4-6) q ← q_C ⊗ q */
        else gap++;
    }
    pose->epoch = *ep_c;
    p->epoch_gap += gap;
    return gap;
}

void dp_still(dp_t *p) {
    p->imu_fail = 0;
    gc_warm(&p->us);
    gc_warm(&p->tof);
}

void dp_turn(dp_t *p, uint64_t t, float psi, float T_sw) {
    thc_turn(&p->thc, t, psi);
    if (T_sw > 0.0f) p->T_sw = T_sw;
}

void dp_tp_reset(dp_t *p) {   /* 반환점 기록을 지우면 T̂_sw도 없다(식 6-3: T̂_sw 없음 → still) */
    thc_reset_tp(&p->thc);
    p->T_sw = 0.0f;
}

void dp_imu_fault(dp_t *p, int on) {
    if (!on || p->imu_fail) {
        if (!on) p->imu_fail = 0;   /* 복귀해도 지면 모델은 다음 STILL(중력 재정렬)까지 COLD */
        return;
    }
    p->imu_fail = 1;
    float h_us = p->us.h_ref, h_tof = p->tof.h_ref;   /* 지면 높이 기억(h_ref)은 자세와 무관해 남긴다 */
    gc_init(&p->us, GE_CH_US, h_us);
    gc_init(&p->tof, GE_CH_TOF, h_tof);
    p->have_psi = 0;
}

/* ── 공통 ── */

static void out_clear(dp_out_t *o, int ch) {
    memset(o, 0, sizeof *o);
    o->ch = (uint8_t)ch;
}

static void est_after(dp_t *p, const ge_chan_t *c, uint64_t t, dp_out_t *o) {
    o->est_changed = c->mode_changed;
    o->est_prev = c->mode_prev;
    o->est_mode = c->mode;
    uint8_t was = p->mount_latched;
    o->mount_on = (uint8_t)gc_mount_check(&p->us, &p->tof, t, &p->mount_since, &p->mount_latched);
    o->mount_off = was && !p->mount_latched;
}

/* 고착 판정에 쓰는 |ω_z|: 초음파 표본 자세의 지팡이 방위 차분 [rad/s] */
static float yaw_rate(dp_t *p, uint64_t t, quatf q) {
    float psi = thc_heading(q);
    float w = 0.0f;
    if (p->have_psi && t > p->t_psi_prev) {
        uint64_t d = t - p->t_psi_prev;
        float dt = (float)(d > UINT32_MAX ? UINT32_MAX : (uint32_t)d) / US_PER_S;
        if (dt <= PSI_RATE_DT_MAX) {
            float dpsi = mx_wrap_pi(psi - p->psi_prev);
            w = (dpsi < 0.0f ? -dpsi : dpsi) / dt;
        }
    }
    p->psi_prev = psi;
    p->t_psi_prev = t;
    p->have_psi = 1;
    return w;
}

static void ray(quatf q, const float e[3], const float tb[3], cl_sample_t *s) {   /* §3.3 4단계 */
    q_rotate(q, tb, s->t);
    q_rotate(q, e, s->u);
}

/* ── 아래 초음파 ── */

void dp_us_down(dp_t *p, const dp_us_in_t *in, int mode, dp_out_t *o) {
    out_clear(o, DP_US);
    o->n = 1;
    float w_abs = in->have_pose ? yaw_rate(p, in->t_s, in->pose.q) : 0.0f;
    if (in->have_pose || p->imu_fail) f1h_judged(&p->h, F1_US, in->t_s);   /* IMU 무효는 비상 경로·FAULT 0x01이 맡는다 */
    f1h_us_ping(&p->h, in->t_s, in->noecho, in->r, mode == MD_WALK, w_abs);
    if (!in->have_pose) {   /* IMU 무효: 아래 고정 문턱 F1.IMU_FAIL_R(enabled false면 양성 없음) */
        int pos = p->imu_fail && !in->noecho && f1_imu_fail_positive(F1_US, in->r);
        f1_event(&p->f1, F1_US, in->t_s, pos, in->r);
        o->cls[0] = CL_INVALID;
        o->pos[0] = (uint8_t)pos;
        return;
    }
    ge_chan_t *c = &p->us;
    dp_pose_t pose = in->pose;
    o->epoch_gap = sync_epoch(p, c, &p->ep_us, &pose);   /* 3 */
    cl_sample_t s;
    ray(pose.q, p->e_us, p->t_us, &s);                   /* 4 */
    s.r = in->noecho ? 0.0f : in->r;
    s.sigma_r = P_US_SIGMA_R_SI;
    s.beta = P_US_BETA_SI;                               /* D1: 지면 판정은 u*(식 5-1a), 높이는 원뿔 중심 */
    s.valid = (uint8_t)!in->noecho;
    gc_begin(c);                                         /* 5 */
    cl_out_t jo;
    ge_tok_t tok;
    gc_judge(c, &s, &jo, &tok);                          /* 6 */
    float m[3], sig;
    gc_plane(c, m, &sig);
    int pos = f1_sample_positive(&jo, F1_US, sig, c->mode == GE_COLD, 0);   /* 8 */
    f1_event(&p->f1, F1_US, in->t_s, pos, jo.x);
    if (!in->ptr_active) gc_add(c, &tok);                /* 10 */
    gc_end(c, in->t_s);                                  /* 11 */
    o->cls[0] = jo.cls;
    o->pos[0] = (uint8_t)pos;
    est_after(p, c, in->t_s, o);
}

/* ── 위 초음파 (추정기 없음: ToF 추정기의 평면을 읽기만 한다, add하지 않는다) ── */

void dp_us_up(dp_t *p, const dp_us_in_t *in, int mode, dp_out_t *o) {
    (void)mode;
    out_clear(o, DP_USU);
    o->n = 1;
    float w_abs = in->have_pose ? yaw_rate(p, in->t_s, in->pose.q) : 0.0f;
    if (in->have_pose || p->imu_fail) f1h_judged(&p->h, F1_USU, in->t_s);   /* IMU 무효는 비상 경로·FAULT 0x01이 맡는다 */
    f1h_usu_ping(&p->h, in->t_s, in->no_response, in->noecho, in->r, w_abs);
    if (!in->have_pose) {   /* IMU 무효 비상 경로(§6.1): r < USU.IMU_FAIL_R이면 양성, x = r */
        int pos = p->imu_fail && !in->noecho && f1_imu_fail_positive(F1_USU, in->r);
        f1_event(&p->f1, F1_USU, in->t_s, pos, in->r);
        o->cls[0] = in->noecho ? CL_INVALID : CL_NEAR;
        o->pos[0] = (uint8_t)pos;
        return;
    }
    dp_pose_t pose = in->pose;
    o->epoch_gap = sync_epoch(p, &p->tof, &p->ep_tof, &pose);   /* 빌리는 ToF 추정기와 같은 epoch로 */
    cl_sample_t s;
    ray(pose.q, p->e_usu, p->t_usu, &s);
    s.r = in->noecho ? 0.0f : in->r;
    s.sigma_r = P_USU_SIGMA_R_SI;
    s.beta = 0.0f;
    s.valid = (uint8_t)!in->noecho;   /* 무에코는 고장이 아니라 "앞이 비어 있음"(규칙 17): 양성 없음 */
    float m[3], sig;
    gc_plane_for_upper(&p->tof, m, &sig);   /* §5.4, v2 §3.3 */
    cl_out_t jo;
    cl_judge(m, &s, &jo);
    int pos = f1_sample_positive(&jo, F1_USU, sig, p->tof.mode == GE_COLD, 0);
    f1_event(&p->f1, F1_USU, in->t_s, pos, jo.x);
    o->cls[0] = jo.cls;
    o->pos[0] = (uint8_t)pos;
}

/* ── ToF ── */

static int zone_valid(uint8_t status, uint16_t sigma_mm, uint16_t dist_mm) {   /* §5.6: 상태 ∈ VALID_STATUS, σ ≤ SIGMA_MAX */
    static const uint8_t ok[P_TOF_VALID_STATUS_LEN] = P_TOF_VALID_STATUS;
    int st = 0;
    for (int i = 0; i < P_TOF_VALID_STATUS_LEN; i++)
        if (status == ok[i]) st = 1;
    return st && dist_mm > 0u && (float)sigma_mm / MM_PER_M <= P_TOF_SIGMA_MAX_SI;
}

void dp_tof(dp_t *p, const dp_tof_in_t *in, int mode, dp_out_t *o) {
    out_clear(o, DP_TOF);
    o->n = TC_ZONES;
    int n_valid = 0;
    for (int z = 0; z < TC_ZONES; z++) n_valid += zone_valid(in->status[z], in->sigma_mm[z], in->dist_mm[z]);
    if (in->have_pose || p->imu_fail) f1h_judged(&p->h, F1_TOF, in->t_s);   /* IMU 무효는 비상 경로·FAULT 0x01이 맡는다 */
    f1h_tof_frame(&p->h, in->t_s, n_valid);
    if (!in->have_pose) {   /* 자세 없이는 ToF 판정이 없다(IMU 무효 비상 경로는 위 초음파만) */
        for (int z = 0; z < TC_ZONES; z++) o->cls[z] = CL_INVALID;
        f1_event(&p->f1, F1_TOF, in->t_s, 0, 0.0f);
        return;
    }
    ge_chan_t *c = &p->tof;
    dp_pose_t pose = in->pose;
    o->epoch_gap = sync_epoch(p, c, &p->ep_tof, &pose);             /* 3 */
    thc_update(&p->thc, in->t_s, thc_heading(pose.q), mode == MD_WALK, mode == MD_IDLE);
    for (int z = 0; z < TC_ZONES; z++) {                             /* 4 */
        cl_sample_t *s = &p->s[z];
        ray(pose.q, p->tof_dir[z], p->t_tof, s);
        s->valid = (uint8_t)zone_valid(in->status[z], in->sigma_mm[z], in->dist_mm[z]);
        s->r = s->valid ? (float)in->dist_mm[z] / MM_PER_M : 0.0f;
        s->sigma_r = (float)in->sigma_mm[z] / MM_PER_M;   /* TOF.SIGMA_FIELD null: M8 전에는 sigma 필드를 그대로(§5.6) */
        s->beta = 0.0f;
    }
    gc_begin(c);                                                     /* 5 */
    for (int z = 0; z < TC_ZONES; z++) gc_judge(c, &p->s[z], &p->jo[z], &p->tok[z]);   /* 6 */
    float m[3], sig;
    gc_plane(c, m, &sig);
    tc_frame(m, p->s, p->jo, p->thc.theta, p->f2.avail, &p->fr);     /* 7 (무리턴 해석은 F2 가용일 때만) */
    o->shift = p->fr.shift;
    int n_pos = 0, cold = c->mode == GE_COLD;
    float x_min = 0.0f;
    for (int z = 0; z < TC_ZONES; z++) {                             /* 8 */
        int pos = f1_sample_positive(&p->jo[z], F1_TOF, sig, cold, p->fr.zone_asc[z]);
        o->cls[z] = p->jo[z].cls;
        o->pos[z] = (uint8_t)pos;
        if (pos && (!n_pos || p->jo[z].x < x_min)) x_min = p->jo[z].x;
        n_pos += pos;
    }
    f1_event(&p->f1, F1_TOF, in->t_s, n_pos, x_min);
    if (mode != MD_IDLE && !cold) {                                  /* 9 (전제: 모드 ≠ IDLE, ToF 추정기 ≠ COLD) */
        f2_decide(&p->fr, &o->f2d);
        f2_frame(&p->f2, in->t_s, &p->fr, &o->f2d, c->mode == GE_LOCKED, &o->f2);
        o->f2_run = 1;
    }
    if (!in->ptr_active)                                             /* 10 */
        for (int z = 0; z < TC_ZONES; z++) gc_add(c, &p->tok[z]);
    gc_end(c, in->t_s);                                              /* 11 */
    est_after(p, c, in->t_s, o);
}

/* ── F1 상태 ── */

void dp_f1_update(dp_t *p, uint64_t now, int mode, f1_out_t *out) {
    f1_update(&p->f1, now, mode == MD_WALK, p->T_sw, mode == MD_STOP, out);
}

void dp_health_tick(dp_t *p, uint64_t now, int mode, f1_health_ev_t *ev) {
    if (mode == MD_IDLE) f1h_suspend(&p->h, now);
    f1h_tick(&p->h, now, ev);
}

int dp_theta_center(const dp_t *p, float *theta) {
    *theta = p->thc.theta;
    return p->thc.have;
}

int dp_cold(const dp_t *p) { return !(p->us.warm && p->tof.warm); }
