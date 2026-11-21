#include "core_shared.h"

/* 모두 SRAM(.bss). 코어0은 플래시 데이터도 읽지 않는다(명세 §7.2: 플래시 쓰기 동안 코어0이 계속 돌아야 한다) */
imu_log_q_t g_imu_log_q;
den_q_t g_den_q;
pose_ring_t g_pose_ring;
core0_stats_t g_core0_stats;
volatile uint32_t g_core1_ready;
c0_msg_q_t g_c0_msg_q;
c1_cmd_q_t g_c1_cmd_q;
yaw_slot_t g_yaw;
