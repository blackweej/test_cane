/* dist_tof (명세 §5.6) — VL53L8CX 8×8, 거리·sigma·상태 원시 수집. S1은 TOF 레코드(반 프레임 둘)만 남긴다.
 * 존 유효 판정(TOF.VALID_STATUS, TOF.SIGMA_MAX)과 광선 변환은 S3. */
#ifndef CANE_CORE1_DIST_TOF_H
#define CANE_CORE1_DIST_TOF_H

#include <stdint.h>

typedef struct {
    uint32_t frames, int_frames, poll_frames, read_errors, init_status, noframe_events;
    uint32_t read_us_max;
    uint32_t int_dup;   /* 새 프레임 없이 온 INT 엣지(읽지 않고 버림) */
    uint32_t go2_status;   /* check_data_ready가 낸 마지막 0이 아닌 상태(GO2 오류 상태 포함, ULD 2.0.0 api.c 732–736행), 0 = 없음 */
} dist_tof_stats_t;

/* I²C 초기화, ULD init(펌웨어 적재, 수백 ms), 8×8·모드·주기·적분 시간, 연속 측정 시작. 반환 1 = 성공 */
int dist_tof_init(void);
/* INT가 왔거나 FLT.TOF_NOFRAME 주기 동안 프레임이 없으면, 새 프레임인지 확인한 뒤 읽는다 */
void dist_tof_poll(uint64_t now_us);
void dist_tof_get_stats(dist_tof_stats_t *out);

/* 판정 경로(f4_pipe)에 넘길 프레임 하나: INT 시각, 판독 시작·끝, 존 64개 원시값 */
#define DIST_TOF_ZONES 64
typedef struct {
    uint64_t t_int, t_read0, t_read1;
    uint16_t seq;
    uint16_t dist_mm[DIST_TOF_ZONES];
    uint16_t sigma_mm[DIST_TOF_ZONES];
    uint8_t status[DIST_TOF_ZONES];
} dist_tof_frame_t;
/* 새로 읽은 프레임이 있으면 *out에 담고 1(한 번만) */
int dist_tof_take_frame(dist_tof_frame_t *out);

#endif
