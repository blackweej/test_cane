/* 코어 사이 공유물 (명세 §3.2, §9.1). 정의는 core_shared.c 하나.
 *   imu_log_q   코어0 → 코어1: IMU 원시 표본(로그용)
 *   den_q       코어1 → 코어0: DEN 펄스 Pico 시각(us_seq 바퀴 시작). §9.1 표에 없는 메시지 [제안, S1]: clock_map(코어0)이
 *               DEN 표시 표본과 짝짓는 데 필요하다(명세 §4.2 "t_pico는 초음파 트리거와 같은 PIO 명령에서 GP11 펄스를 낸 시각")
 *   pose_ring   코어0 → 코어1: 자세 링버퍼, 항목마다 seqlock (§3.2)
 *   core0_stats 코어0만 쓰는 계수기. 코어1은 1 s마다 읽어 TEXT로 남긴다(찢어진 값은 계수기라 다음 초에 맞는다). */
#ifndef CANE_SHARED_CORE_SHARED_H
#define CANE_SHARED_CORE_SHARED_H

#include <stdint.h>

#include "imu_fifo.h"
#include "params.h"
#include "quat.h"
#include "spsc.h"

typedef struct {
    uint64_t t_read;  /* 이 표본이 든 FIFO 판독을 시작한 Pico 시각 (IMU 로그 레코드의 t) */
    imu_raw_t raw;
} imu_log_entry_t;

/* 칸 수(배열 크기): IMU 로그 512칸 = 1667 Hz에서 0.3 s. 코어1이 ToF 판독(TOF.READ_T)으로 막혀도 넘치지 않을 만큼 */
#define IMU_LOG_Q_CAP 512
#define DEN_Q_CAP 16
SPSC_DEFINE(imu_log_q, imu_log_entry_t, IMU_LOG_Q_CAP)
SPSC_DEFINE(den_q, uint64_t, DEN_Q_CAP)

/* 링버퍼 항목 (§9.1: t_pico u64, q f32×4, epoch u16, seq u16 = 28 B) + seqlock 순번 */
typedef struct {
    volatile uint32_t lock;  /* 홀수 = 쓰는 중 */
    uint64_t t_pico;
    quatf q;
    uint16_t epoch, seq;
} pose_entry_t;

typedef struct {
    volatile uint32_t widx;  /* 다음에 쓸 칸 (단조 증가) */
    pose_entry_t e[P_TIME_RING_LEN];
} pose_ring_t;
_Static_assert((P_TIME_RING_LEN & (P_TIME_RING_LEN - 1)) == 0, "TIME.RING_LEN은 2의 거듭제곱");

/* 코어0 → 1 사건 (§9.1 STILL·EPOCH·MOVING·TURN·IMU_FAULT). 한 형에 모든 필드를 둔다(종류별로 쓰는 것만 채움) */
enum { C0_STILL = 1, C0_EPOCH = 2, C0_MOVING = 3, C0_TURN = 4, C0_IMU_FAULT = 5 };
typedef struct {
    uint8_t type;
    uint8_t code;          /* IMU_FAULT: 1 표본 끊김, 0 복귀 */
    uint16_t epoch;        /* STILL·EPOCH: 새 epoch */
    uint64_t t;            /* 사건 시각(Pico) */
    float qc[4];           /* STILL·EPOCH: q_C (w, x, y, z), 재정렬이 없으면 단위 */
    float bg[3];           /* STILL: b̂_g [rad/s] */
    float f[3];            /* STILL: f̄ [m/s²] (몸체) */
    float len_s;           /* STILL: 정지 길이 [s] */
    float psi, T_sw, Psi;  /* TURN */
} c0_msg_t;

/* 코어1 → 0 명령 (§9.1 ACT_SPAN·ACT_END·MODE). MODE의 id = 1이면 반환점 기록 초기화(MDA_TP_RESET) */
enum { C1_ACT_SPAN = 1, C1_ACT_END = 2, C1_MODE = 3 };
typedef struct {
    uint8_t type;
    uint8_t kind;          /* ACT_SPAN: 액추에이터(LOG_ACT_*), MODE: 모드 */
    uint16_t id;
    uint64_t t_on, t_off;  /* t_off는 IMU.T_SETTLE 포함 */
} c1_cmd_t;

#define C0_MSG_Q_CAP 32
#define C1_CMD_Q_CAP 16
SPSC_DEFINE(c0_msg_q, c0_msg_t, C0_MSG_Q_CAP)
SPSC_DEFINE(c1_cmd_q, c1_cmd_t, C1_CMD_Q_CAP)

/* 요 상태 슬롯 (§3.2, seqlock 단일 슬롯). 코어0이 표본마다 쓰고 코어1이 읽는다 */
typedef struct {
    volatile uint32_t lock;
    uint64_t t;
    float psi, wz;         /* ψ [rad], ω_z [rad/s] (식 4-7) */
    uint8_t still;         /* 정지 판정 */
    uint8_t fwd;           /* 지팡이 축이 연직이라 전방축으로 ψ를 냄 */
    uint8_t switches;      /* 축 전환 횟수(u8 돌아감). 바뀌면 ψ가 튈 수 있다(코어1이 앞 값과 비교) */
} yaw_slot_t;

typedef struct {
    volatile uint32_t fifo_reads, fifo_words, samples, int_miss, read_gap_violations, fifo_overrun;
    volatile uint32_t read_gap_max_us, log_q_drops, den_marks, den_paired, den_unpaired, orphan_words, cfg_change;
    volatile uint32_t ts_stale, imu_ok, spi_whoami, boot_skip;
    volatile float clk_rms_us, clk_max_us, clk_beta, odr_est_hz;
    volatile uint32_t clk_valid, clk_pairs, pose_seq;
    volatile float still_lambda;            /* 마지막 Λ (식 4-4) */
    volatile uint32_t still_n, bias_accept, bias_reject, realign, realign_flip, turns, msg_q_full, act_spans;
    volatile uint32_t act_end_ignored;      /* 구간을 늘리려던 ACT_END(결함, algo/act_span.c) */
    volatile uint32_t epoch;
} core0_stats_t;

extern imu_log_q_t g_imu_log_q;
extern den_q_t g_den_q;
extern pose_ring_t g_pose_ring;
extern core0_stats_t g_core0_stats;
extern c0_msg_q_t g_c0_msg_q;
extern c1_cmd_q_t g_c1_cmd_q;
extern yaw_slot_t g_yaw;
/* 코어1이 초기화(ToF 펌웨어 적재 등, 수백 ms)를 마치고 로그를 비우기 시작하면 1. 그 전 IMU 표본은 로그 큐에 넣지 않고 센다 */
extern volatile uint32_t g_core1_ready;

#endif
