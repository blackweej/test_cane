/* att_prop (명세 §4.3). 식 4-2는 algo/quat.c q_propagate.
 * 원시 → rad/s 변환은 호출자(still_det)가 한 번 한다(× IMU.SENS_G_SI).
 * 바이어스는 stop_init이 받은 b̂_stop(식 4-3, 정지 사이 고정, 온도 모델 없음). 첫 정지 전에는 0.
 * 중력 재정렬(식 4-6)은 왼쪽 곱 q ← q_C ⊗ q이고 epoch를 하나 올린다(I10: 코어1 추정기가 새 epoch 표본 전에 같은 q_C로 돈다).
 * 링버퍼 seqlock(§3.2): lock 홀수 → 데이터 → dmb → lock 짝수. */
#include "att_prop.h"

#include "core_shared.h"
#include "fw_time.h"
#include "params.h"

static quatf s_q = {1.0f, 0.0f, 0.0f, 0.0f};
static uint16_t s_seq, s_epoch;
static float s_bias[3];  /* const로 두면 .rodata(플래시)에 들어가 코어0이 플래시를 읽게 된다 */

void __not_in_flash_func(att_prop_sample)(const float w[3], uint64_t t_pico_us, float dt_s) {
    s_q = q_propagate(s_q, w, s_bias, dt_s);

    pose_ring_t *r = &g_pose_ring;
    uint32_t i = r->widx & (P_TIME_RING_LEN - 1u);
    pose_entry_t *e = &r->e[i];
    e->lock++;  /* 홀수: 쓰는 중 */
    fw_dmb();
    e->t_pico = t_pico_us;
    e->q = s_q;
    e->epoch = s_epoch;
    e->seq = s_seq;
    fw_dmb();
    e->lock++;  /* 짝수 */
    fw_dmb();
    r->widx = r->widx + 1u;
    s_seq++;
    g_core0_stats.pose_seq = s_seq;
}

quatf __not_in_flash_func(att_prop_q)(void) { return s_q; }

const float *__not_in_flash_func(att_prop_bias)(void) { return s_bias; }

void __not_in_flash_func(att_prop_set_bias)(const float b[3]) {
    s_bias[0] = b[0];
    s_bias[1] = b[1];
    s_bias[2] = b[2];
}

uint16_t __not_in_flash_func(att_prop_realign)(quatf qc) {
    s_q = q_normalize(q_mul(qc, s_q));   /* (식 4-6) 중력 재정렬은 {W}의 보정이라 왼쪽에 곱한다 */
    s_epoch++;
    g_core0_stats.epoch = s_epoch;
    return s_epoch;
}

uint16_t __not_in_flash_func(att_prop_epoch)(void) { return s_epoch; }
