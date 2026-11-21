/* f2_pipe — F2 감지(명세 §6.2 5–8단계)의 코어1 접착층. 판정은 algo/f2_detect.c이고 dist_pipe가 ToF 사건마다 부른다.
 * 이 파일은 결과의 실행만 한다.
 *   예고(NOTE 진입, 7단계): out_arb에 HP_F2_DOWN(하강·낙차) 또는 HP_F2_UP(param = 분류), EVT 5·6.
 *   가용성(8단계): HP_F2_UNAVAIL_ON·OFF, EVT 7.
 *   마지막 예고 슬롯: 분류·x_e·깊이·시각. f3_coord(계단 방향 힌트)와 pi_power(투기적 기동)가 세션 3에서 읽는다.
 * BLE 사건 0x10–0x12는 ble_svc가 f2_pipe_last_note·f2_pipe_unavail_ev를 읽어 보낸다(이 모듈은 BLE를 모른다).
 * I7: pi_power.h·ble_svc.h·f1_nav.h·f3_coord.h를 포함하지 않는다. 투기적 기동은 pi_power가 슬롯을 읽어 정한다. 코어1. */
#ifndef CANE_CORE1_F2_PIPE_H
#define CANE_CORE1_F2_PIPE_H

#include <stdint.h>

#include "dist_pipe.h"

typedef struct {
    uint8_t kind;      /* f2_kind_t (1 상승, 2 하강, 3 낙차) */
    float x_e, depth;  /* [m] */
    uint64_t t;        /* 예고 시각(표본 시각) */
    uint32_t seq;      /* 예고마다 1 증가(0 = 아직 없음) */
} f2_note_t;

void f2_pipe_init(void);
/* ToF 사건 하나의 결과(dist_pipe 출력) */
void f2_pipe_frame(const dp_out_t *o, uint64_t now);
/* out_arb가 끊긴 F2 패턴을 다시 내기 직전에 묻는다(§6.7) */
int f2_pipe_still_valid(int hp_id);
/* 마지막 예고. 없으면 0 */
int f2_pipe_last_note(f2_note_t *out);
/* 비가용 알림(진입·복귀, f2_detect가 알리기로 한 것만)마다 seq가 1 는다. BLE 사건 0x11·0x12는 ble_svc가 읽어 보낸다(I7) */
void f2_pipe_unavail_ev(uint32_t *seq, uint8_t *unavail);
/* 지금 F2 감지 가용(f2_detect 8단계의 avail, 알림 여부와 무관). metrics 0x05 비율 */
int f2_pipe_available(void);
/* 비가용 진입 알림 수(부팅 뒤 누적, metrics 0x05) */
uint32_t f2_pipe_unavail_alerts(void);

#endif
