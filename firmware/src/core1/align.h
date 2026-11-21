/* align — 자세 조회 (명세 §5.3). 코어0 링버퍼(seqlock)에서 t_s를 끼는 두 항목을 찾아 보간한다. 코어1.
 * I4: 외삽하지 않는다. 최신 항목이 t_s보다 이르면 NOT_READY(호출자가 TIME.ALIGN_WAIT까지 다시), 가장 오래된 항목보다
 * 이르면 DROPPED. 두 항목의 epoch가 다르면 보간하지 않고 가까운 쪽 항목을 쓴다(로직 §2.3 규칙 3).
 * 보간은 정규화 선형(nlerp): 이웃 표본 사이 회전은 0.6 ms × 190 °/s ≈ 0.11°라 slerp와의 차는 1e-7 rad 아래다. */
#ifndef CANE_CORE1_ALIGN_H
#define CANE_CORE1_ALIGN_H

#include <stdint.h>

#include "quat.h"

typedef enum { AL_OK = 0, AL_NOT_READY = 1, AL_DROPPED = 2 } al_status_t;

al_status_t al_pose_at(uint64_t t_s, quatf *q, uint16_t *epoch);

#endif
