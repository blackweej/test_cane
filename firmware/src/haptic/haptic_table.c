/* 부호표 데이터 (명세 §6.7). 설명은 haptic_table.h.
 * 출처: 패턴 담당 "진동 패턴 카탈로그"(2026-11-05, VIB.CODEBOOK 1). 10-31의 4–5비트 결정은 2026-11-19 사용자 결정으로 뺐고,
 * 칸 타이밍(VIB.SLOT)과 부호 길이(VIB.CODE_LEN)는 임시값이다(H3, T2-5.1에서 고친다).
 *
 * 카탈로그에서 아직 쓰지 않는 것(명세 §6.7 "카탈로그 중 쓰지 않는 것"):
 *   1·2 F1 경보·정지 중 상기(101 / 11011 / 1110111): F1은 부호 밖 연속 리듬(CLAUDE.md, VIB.F1_RHYTHM). 2–3 m 구간은 F1.BAND.x_max 밖
 *   12 남은 단 수(1을 N개): 단 수 촉각 안내는 10-31 보류
 *   새 기능, 사용자 결정 전: 5 측정 중 100011, 8 측정 실패 1111101, 9 멈춰 주세요 1101011,
 *     10 다가가 주세요 10110111 / 물러서 주세요 11101101, 15 잠시 멈춰 주세요 1001001, 16 배터리 곧 꺼짐 1111001 */
#include "haptic_table.h"

#include <stddef.h>

#include "arb_rules.h"
#include "params.h"

_Static_assert(P_VIB_SLOT_ON_SI >= P_VIB_MIN_ON_SI, "VIB.SLOT.on ≥ VIB.MIN.on (모든 켜짐 구간)");
_Static_assert(P_VIB_SLOT_GAP_SI >= P_VIB_MIN_OFF_SI, "VIB.SLOT.gap ≥ VIB.MIN.off (가장 짧은 꺼짐 구간)");
_Static_assert(2 * P_VIB_CODE_LEN_MAX - 1 <= VIB_SEG_MAX, "가장 긴 부호(모두 1)의 구간 수 ≤ VIB_SEG_MAX");

/* HP_F2_RESULT param = 방향(−1 하강, 0 모름, +1 상승) × 3 + 균일성(0 균일, 1 심함, 2 판정 불가) (명세 §6.7, f3_result §9.3).
 * 카탈로그 7번은 방향 없이 균일성 3상태라 방향마다 같은 부호를 둔다. */
#define UNIF_OK "11011011"      /* 7 균일 */
#define UNIF_SEVERE "10101"     /* 7 불균일 심함 */
#define UNIF_UNKNOWN "1010011"  /* 7 판정 불가 */
#define STAIR_NOTE "1011111"    /* 11 하강/상승 계단·낙차 예고 (카탈로그가 하강·상승을 한 부호로 둠) */

static const hp_code_t g_codes[] = {
    {HP_FAULT, 1, 0, "100001"},          /* 3 감지 일부 상실 (채널 하나 무효, IMU 고장 등) */
    {HP_BOTH_INVALID, 1, 0, "111111"},   /* 4 감지 전부 상실 */
    {HP_F2_DOWN, 1, 0, STAIR_NOTE},
    {HP_F2_UP, 1, 0, STAIR_NOTE},
    {HP_F2_RESULT, 0, -3, UNIF_OK},
    {HP_F2_RESULT, 0, -2, UNIF_SEVERE},
    {HP_F2_RESULT, 0, -1, UNIF_UNKNOWN},
    {HP_F2_RESULT, 0, 0, UNIF_OK},
    {HP_F2_RESULT, 0, 1, UNIF_SEVERE},
    {HP_F2_RESULT, 0, 2, UNIF_UNKNOWN},
    {HP_F2_RESULT, 0, 3, UNIF_OK},
    {HP_F2_RESULT, 0, 4, UNIF_SEVERE},
    {HP_F2_RESULT, 0, 5, UNIF_UNKNOWN},
    {HP_F2_LEVEL, 0, -2, "1"},           /* 6 기준 대비 훨씬 낮음 */
    {HP_F2_LEVEL, 0, -1, "11"},          /* 6 낮음 */
    {HP_F2_LEVEL, 0, 0, "111"},          /* 6 같음 */
    {HP_F2_LEVEL, 0, 1, "1111"},         /* 6 높음 */
    {HP_F2_LEVEL, 0, 2, "11111"},        /* 6 훨씬 높음 */
    {HP_F2_UNAVAIL_ON, 1, 0, "1100001"},  /* 13 계단 감지 비가용 */
    {HP_F2_UNAVAIL_OFF, 1, 0, "1011101"}, /* 14 계단 감지 복귀 */
};
static const int g_n_codes = (int)(sizeof g_codes / sizeof g_codes[0]);

const hp_code_t *hp_table_find(int id, int32_t param) {
    for (int i = 0; i < g_n_codes; i++)
        if (g_codes[i].id == id && (g_codes[i].any_param || g_codes[i].param == param)) return &g_codes[i];
    return NULL;
}

int hp_bits_segments(const char *bits, uint32_t *seg, int max) {
    if (!bits || bits[0] != '1') return 0;
    int n = 0, len = 0;
    uint32_t off = 0;   /* 아직 내지 않은 꺼짐 */
    for (const char *c = bits; *c; c++) {
        if (++len > P_VIB_CODE_LEN_MAX) return 0;
        if (*c == '1') {
            if (n > 0) {
                if (n >= max) return 0;
                seg[n++] = off;
            }
            if (n >= max) return 0;
            seg[n++] = (uint32_t)P_VIB_SLOT_ON_US;
            off = (uint32_t)P_VIB_SLOT_GAP_US;
        } else if (*c == '0') {
            off += (uint32_t)(P_VIB_SLOT_ON_US + P_VIB_SLOT_GAP_US);
        } else {
            return 0;
        }
    }
    return n;   /* 끝의 꺼짐은 버린다(1회 길이에 VIB.STOP이 붙는다) */
}

uint16_t hp_table_version(void) {
#ifdef P_VIB_CODEBOOK_MISSING
    return 0;
#else
    return (uint16_t)P_VIB_CODEBOOK;
#endif
}

int hp_table_count(void) { return g_n_codes; }

const hp_code_t *hp_table_at(int i) { return (i >= 0 && i < g_n_codes) ? &g_codes[i] : NULL; }
