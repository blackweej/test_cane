/* 구동 구간 표 (명세 §6.7, §9.1). 설명은 act_span.h. 코어0에서 부르므로 모든 함수 ALGO_RAM(ram_required.txt). */
#include "act_span.h"

#include "algo_ram.h"

void ALGO_RAM(as_init)(as_tab_t *t) {
    for (int i = 0; i < AS_MAX; i++) t->s[i].used = 0;   /* memset은 플래시 함수일 수 있어 쓰지 않는다(규칙 5) */
}

void ALGO_RAM(as_open)(as_tab_t *t, uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now, uint64_t keep_us) {
    int slot = -1;
    for (int i = 0; i < AS_MAX; i++)
        if (!t->s[i].used || t->s[i].t_off + keep_us < now) {   /* 빈 칸 또는 창 밖 */
            slot = i;
            break;
        }
    if (slot < 0) {   /* 가득: 끝이 가장 이른 칸을 덮는다 */
        slot = 0;
        for (int i = 1; i < AS_MAX; i++)
            if (t->s[i].t_off < t->s[slot].t_off) slot = i;
    }
    t->s[slot].used = 1;
    t->s[slot].id = id;
    t->s[slot].t_on = t_on;
    t->s[slot].t_off = t_off;
}

int ALGO_RAM(as_end)(as_tab_t *t, uint16_t id, uint64_t t_off) {
    int r = AS_END_NONE;
    for (int i = 0; i < AS_MAX; i++) {
        if (!t->s[i].used || t->s[i].id != id) continue;
        if (t_off <= t->s[i].t_off) {
            t->s[i].t_off = t_off < t->s[i].t_on ? t->s[i].t_on : t_off;
            r = AS_END_SHRUNK;
        } else {
            r = AS_END_IGNORED;   /* 늘리지 않는다 */
        }
    }
    return r;
}

int ALGO_RAM(as_in)(const as_tab_t *t, uint64_t ts) {
    for (int i = 0; i < AS_MAX; i++)
        if (t->s[i].used && ts >= t->s[i].t_on && ts <= t->s[i].t_off) return 1;
    return 0;
}
