/* still_det · stop_init · sweep_tp (명세 §4.4–§4.6) — 코어0 RAM 접착층. 판정은 algo(still, stopinit, sweep).
 *   표본마다: 정지 통계 합(구동 구간 표본 제외), 요·반환점(식 4-7), 요 상태 슬롯, TURN 사건
 *   FIFO 묶음마다: 정지 판정(식 4-4) → STILL 진입이면 바이어스(식 4-5)·중력 재정렬(식 4-6) → STILL 사건,
 *                 정지가 이어지면 STILL.REAPPLY_T마다 누적 창으로 다시(EPOCH 사건), 깨지면 MOVING 사건
 *   처음 상태는 "모름"이다. 첫 창이 차면 STILL이나 MOVING을 하나 보낸다(걷는 중에 켜도 WALK로 간다).
 *   STILL.TH가 없으면(규칙 3) 정지가 선언되지 않으므로 첫 창에서 MOVING을 보내고 그대로 둔다(안전 쪽: IDLE로 가지 않음). */
#ifndef CANE_CORE0_STILL_DET_H
#define CANE_CORE0_STILL_DET_H

#include <stdint.h>

void still_det_init(void);
/* 표본 하나(att_prop_sample 뒤). w = ω̃ [rad/s], acc_raw = 가속도 원시값 */
void still_det_sample(const float w[3], const int16_t acc_raw[3], uint64_t t);
/* FIFO 판독 하나의 끝 */
void still_det_batch(uint64_t now);
/* 루프마다: 코어1 명령(ACT_SPAN·ACT_END·MODE)과 IMU 표본 끊김(FLT.IMU_GAP) */
void still_det_poll(uint64_t now);

#endif
