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
    uint32_t holds;    /* 결과를 꺼내 가지 않아 쏘지 않은 바퀴(코어1 바퀴가 길다) */
    uint32_t resyncs;  /* 거리와 시작 시각의 짝이 어긋나 비우고 다시 시작한 횟수 */
} us_seq_stats_t;

/* PIO 적재, 핀 설정, 코어1 전용 알람 풀. 아직 쏘지 않는다. 반환 1 = 성공 */
int us_seq_init(void);
/* US.FRAME 주기 발사 시작. us_seq_init이 성공했을 때만, 오래 걸리는 초기화(BLE 등)가 모두 끝난 뒤 부른다. 반환 1 = 성공 */
int us_seq_start(void);
/* 끝난 바퀴가 있으면 *out을 채우고 1 */
int us_seq_poll(us_frame_t *out);
void us_seq_get_stats(us_seq_stats_t *out);

#endif
