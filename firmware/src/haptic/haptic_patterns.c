/* haptic_patterns (명세 §6.7). 설명은 haptic_patterns.h */
#include "haptic_patterns.h"

#include "arb_rules.h"
#include "haptic_table.h"
#include "params.h"
#include "vib_gpio.h"

#define MM_PER_M 1000.0f   /* 단위 정의 */

/* id·param → 구간 열. 반환 구간 수 */
static int segments(int id, int32_t param, uint32_t *seg, uint32_t *len) {
    *len = 0;
    if (id == HP_F1_ALERT) {
        arb_f1_rhythm((float)param / MM_PER_M, &seg[0], &seg[1]);
        *len = seg[0] + seg[1];
        return 2;
    }
    if (id == HP_F1_REMIND) {
        seg[0] = (uint32_t)P_VIB_F1_RHYTHM_ON_US;
        seg[1] = (uint32_t)P_VIB_STOP_US;
        *len = seg[0] + seg[1];
        return 2;
    }
    const hp_code_t *c = hp_table_find(id, param);
    if (!c) return 0;   /* 표에 없는 부호: 진동 없이 VIBW만 남는다 */
    int n = hp_bits_segments(c->bits, seg, VIB_SEG_MAX);
    if (n == 0) return 0;
    for (int k = 0; k < n; k++) *len += seg[k];
    *len += (uint32_t)P_VIB_STOP_US;   /* 1회 길이 = 구간 합 + VIB.STOP */
    return n;
}

uint32_t hp_length(int id, int32_t param) {
    uint32_t seg[VIB_SEG_MAX], len;
    segments(id, param, seg, &len);
    return len;
}

uint32_t hp_play(int id, int32_t param) {
    uint32_t seg[VIB_SEG_MAX], len;
    int n = segments(id, param, seg, &len);
    if (n) vib_gpio_play(seg, n);
    return len;
}

void hp_stop(void) { vib_gpio_stop(); }

uint16_t hp_codebook_version(void) { return hp_table_version(); }
