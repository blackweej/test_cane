/* 두 초음파 순차 발사 한 바퀴의 PIO 계수 → Pico 시각, 거리, 상태 (명세 §5.6, us_seq·dist_us·dist_usu).
 *
 * PIO 쪽(firmware/src/drv/us_seq.pio)의 약속:
 *   - 바퀴 시작 시각 t0 = 순차기 상태기계가 트리거(GP10)와 DEN(GP11)을 올리는 순간(CPU가 두 번째 FIFO 낱말을 넣은 시각).
 *   - 아래 트리거 trig틱 → 아래 듣기(측정 상태기계 1, 최대 down_wait틱) → guard틱 → 위 트리거 trig틱 → 위 듣기(측정 2, up_wait틱).
 *   - 측정 상태기계는 계수 x를 N(= 대기 틱)에서 한 틱마다 1씩 줄이며, 핀이 오른 순간과 내린 순간의 x를 하나씩 민다.
 *     시간 초과면 x = 0xFFFFFFFF(0에서 한 번 더 뺀 값)를 민다. 경과 틱 = N − x, 초과는 N + 1.
 *   - PIO 명령 몇 개의 지연(분주 뒤 1 사이클 = 틱의 1/US_SEQ_LOOP_CYCLES)은 무시한다(≤ 1 µs, 주석으로만 남김).
 * 이 파일은 그 약속을 시각으로 바꾸는 순수 함수다(규칙 13). 호스트 시험: firmware/test/test_s1_algo.c test_us_decode() */
#ifndef CANE_ALGO_US_DECODE_H
#define CANE_ALGO_US_DECODE_H

#include <stdint.h>

#define US_PIO_TIMEOUT 0xFFFFFFFFu

typedef struct {
    uint32_t trig_ticks, down_wait_ticks, guard_ticks, up_wait_ticks;
    uint32_t tick_us;
} us_seq_cfg_t;

typedef struct {
    uint64_t t_trig;     /* 트리거 올린 시각 */
    uint64_t t_listen;   /* 듣기 시작(트리거 내린 시각) */
    uint64_t t_rise;     /* rose일 때만 */
    uint64_t t_fall;     /* rose일 때: 내린 시각, 내리지 않았으면 듣기 끝 */
    uint32_t rise_ticks; /* 듣기 시작부터 상승까지 */
    uint32_t elapsed_ticks;
    uint8_t rose, fell;
} us_edges_t;

/* 바퀴를 시작해도 되는가(§5.6, §13 #55). 세 상태기계가 모두 쉬고 있을 때, 시작 시각 대기열(n_pend 바퀴)과 두 측정 RX FIFO
 * (down·up 낱말, 바퀴마다 US_MEAS_WORDS개)는 같은 바퀴들을 담고 있어야 한다. 측정 프로그램이 push noblock이라 FIFO가 차면
 * 낱말이 조용히 사라지고, 그 뒤로 모든 거리가 앞 바퀴의 시각과 짝지어진다(2026-11-23 실측: 6바퀴 = 570 ms 밀림).
 *   US_START_OK   짝이 맞고 이번 바퀴의 낱말이 들어갈 자리가 있다
 *   US_START_HOLD 짝은 맞지만 자리가 없다(코어1이 아직 안 꺼내 감): 쏘지 않는다
 *   US_START_SYNC 짝이 어긋났다: 모두 비우고 다시 시작한다 */
#define US_MEAS_WORDS 2u
typedef enum { US_START_OK = 0, US_START_HOLD = 1, US_START_SYNC = 2 } us_start_t;
us_start_t us_start_check(uint32_t n_pend, uint32_t pend_cap, uint32_t down_words, uint32_t up_words, uint32_t fifo_depth);

/* words: 측정 상태기계가 민 (상승 x, 하강 x) */
void us_decode_frame(uint64_t t0, const us_seq_cfg_t *c, const uint32_t down_words[2], const uint32_t up_words[2],
                     us_edges_t *down, us_edges_t *up);

/* 로그 US 레코드 필드 (명세 §10.2 0x02, §5.6 dist_us·dist_usu). status 비트는 firmware/src/proto/log_frame.h LOG_US_ST_*와 같다. */
typedef struct {
    uint64_t t_tx, t_rx;
    uint16_t r_mm;
    uint8_t status;
} us_sample_t;

#define US_ST_NOECHO 0x01u
#define US_ST_PTR_ACTIVE 0x02u
#define US_ST_NO_RESPONSE 0x04u
#define US_ST_FALL_TIMEOUT 0x08u
#define US_R_INVALID 0xFFFFu

/* 아래 초음파(SEN0388): r = c·(t_rx − t_tx)/2. 상승 없음 → 무에코 + 무응답(핀이 아예 오르지 않음).
 * 하강 없음 또는 폭 ≥ US.ECHO_TIMEOUT → 무에코. */
us_sample_t us_down_sample(const us_edges_t *e, uint8_t ptr_active);
/* 위 초음파(HC-SR04P): 상승이 듣기 시작 뒤 USU.ALIVE_T 안에 없으면 무응답. r > USU.R_MAX 또는 하강 없음 → 무에코.
 * "무에코는 고장이 아니라 앞이 비어 있음"(규칙 17) — 이 함수는 표시만 하고 판정하지 않는다. */
us_sample_t us_up_sample(const us_edges_t *e, uint8_t ptr_active);

#endif
