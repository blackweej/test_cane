/* 구동 구간 표 (명세 §3.5 I9, §6.7 "구동 구간 등록", §9.1 ACT_SPAN·ACT_END). 순수 C11(규칙 13), ALGO_RAM(규칙 5).
 * 코어0 still_det이 정지 통계에서 구동 구간 표본을 뺄 때(§4.4), 코어1 out_arb가 거리 표본의 ptr_active(FR-OUT-06)를 정할 때 쓴다.
 *
 *   열기(ACT_SPAN): [t_on, t_off]. t_off는 예상 끝 + IMU.T_SETTLE(진동은 패턴 길이, 포인터는 걸림 타임아웃으로 정한 상한).
 *   닫기(ACT_END):  같은 id 구간의 끝을 실제 끝(+ IMU.T_SETTLE)으로 줄인다. **늘리지 않는다**(명세 §6.7 "코어0은 같은 id의
 *                   구간을 실제 끝으로 줄인다"). 예상 끝이 실제보다 짧은 일은 포인터 걸림 타임아웃이 막으므로, 더 늦은 ACT_END는
 *                   그 자체가 결함이다: 무시하고 2를 돌려준다(호출자가 센다).
 * id는 액추에이터(진동·서보)를 통틀어 하나의 순번이다(out_arb). 칸이 차면 창 밖(끝 + keep_us 지남)이거나 가장 앞 칸을 덮는다. */
#ifndef CANE_ALGO_ACT_SPAN_H
#define CANE_ALGO_ACT_SPAN_H

#include <stdint.h>

#define AS_MAX 8   /* 동시에 기억하는 구간 수(배열 크기) */

typedef struct {
    uint16_t id;
    uint8_t used;
    uint64_t t_on, t_off;
} as_span_t;

typedef struct {
    as_span_t s[AS_MAX];
} as_tab_t;

enum { AS_END_NONE = 0, AS_END_SHRUNK = 1, AS_END_IGNORED = 2 };

void as_init(as_tab_t *t);
/* 구간 열기. keep_us: 끝난 구간을 이만큼 지난 뒤에야 덮어 쓴다(정지 창이 아직 그 표본을 볼 수 있으므로) */
void as_open(as_tab_t *t, uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now, uint64_t keep_us);
/* AS_END_*: 같은 id가 없으면 NONE, 줄였으면 SHRUNK(같은 끝 포함), 늘리려 했으면 IGNORED */
int as_end(as_tab_t *t, uint16_t id, uint64_t t_off);
/* t가 어느 구간 안이면 1 */
int as_in(const as_tab_t *t, uint64_t ts);

#endif
