/* att_prop (명세 §4.3). 식 4-2는 algo/quat.c q_propagate.
 * 원시 → rad/s: × IMU.SENS_G_SI (ST from_fs2000dps_to_mdps = lsb × 70 mdps의 SI판).
 * S1: 바이어스는 0이다(still_det·stop_init이 S3). 그래서 이 자세는 떠내려가며 판정에 쓰지 않는다. epoch는 0에 머문다.
 * 링버퍼 seqlock(§3.2): lock 홀수 → 데이터 → dmb → lock 짝수. */
#include "att_prop.h"

#include "core_shared.h"
#include "fw_time.h"
#include "params.h"
#include "quat.h"

static quatf s_q = {1.0f, 0.0f, 0.0f, 0.0f};
static uint16_t s_seq;
static float s_zero_bias[3];  /* const로 두면 .rodata(플래시)에 들어가 코어0이 플래시를 읽게 된다 */

void __not_in_flash_func(att_prop_sample)(const int16_t gyro_raw[3], uint64_t t_pico_us, float dt_s) {
    float w[3];
    for (int i = 0; i < 3; i++) w[i] = (float)gyro_raw[i] * P_IMU_SENS_G_SI;
    s_q = q_propagate(s_q, w, s_zero_bias, dt_s);

    pose_ring_t *r = &g_pose_ring;
    uint32_t i = r->widx & (P_TIME_RING_LEN - 1u);
    pose_entry_t *e = &r->e[i];
    e->lock++;  /* 홀수: 쓰는 중 */
    fw_dmb();
    e->t_pico = t_pico_us;
    e->q = s_q;
    e->epoch = 0;
    e->seq = s_seq;
    fw_dmb();
    e->lock++;  /* 짝수 */
    fw_dmb();
    r->widx = r->widx + 1u;
    s_seq++;
    g_core0_stats.pose_seq = s_seq;
}
