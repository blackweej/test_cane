/* us_seq — 두 초음파 순차 발사 (명세 §5.6, I13). 트리거 핀(GP10, GP28)과 DEN(GP11)은 이 모듈의 PIO만 쓴다(규칙 17).
 * I7: 이 파일과 us_seq.c는 pi_power.h·ble_svc.h·f1_nav.h·f3_coord.h를 포함하지 않는다(check_includes). */
#ifndef CANE_CORE1_US_SEQ_H
#define CANE_CORE1_US_SEQ_H

#include <stdint.h>

#include "us_decode.h"

typedef struct {
    uint32_t frame_id;
    us_edges_t down, up;
} us_frame_t;

typedef struct {
    uint32_t frames_started, frames_done, overruns, restarts, den_q_full;
} us_seq_stats_t;

/* PIO 적재, 핀 설정, US.FRAME 주기 타이머 시작(코어1 전용 알람 풀). 반환 1 = 성공 */
int us_seq_init(void);
/* 끝난 바퀴가 있으면 *out을 채우고 1 */
int us_seq_poll(us_frame_t *out);
void us_seq_get_stats(us_seq_stats_t *out);

#endif
