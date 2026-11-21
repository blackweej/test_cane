/* 부호표 시험 (명세 §6.7, VIB.CODEBOOK·VIB.SLOT·VIB.CODE_LEN).
 * 칸 열 → 구간 열 변환, 표의 모든 구간이 VIB.MIN을 지키는지(생성 시 정적 검사의 실행판), 뜻이 다른 부호끼리 칸 열이 같지 않은지,
 * 기능 모듈이 요청하는 모든 (id, param)에 부호가 있는지. */
#include <stdio.h>
#include <string.h>

#include "arb_rules.h"
#include "haptic_table.h"
#include "params.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define ON ((uint32_t)P_VIB_SLOT_ON_US)
#define GAP ((uint32_t)P_VIB_SLOT_GAP_US)
#define SLOT (ON + GAP)

static void test_expand(void) {
    uint32_t s[VIB_SEG_MAX];
    CHECK(hp_bits_segments("1", s, VIB_SEG_MAX) == 1 && s[0] == ON);
    CHECK(hp_bits_segments("11", s, VIB_SEG_MAX) == 3 && s[0] == ON && s[1] == GAP && s[2] == ON);   /* 이어진 1은 따로 셀 수 있는 펄스 */
    CHECK(hp_bits_segments("101", s, VIB_SEG_MAX) == 3 && s[1] == GAP + SLOT);                        /* 쉼 한 칸 */
    CHECK(hp_bits_segments("100001", s, VIB_SEG_MAX) == 3 && s[1] == GAP + 4 * SLOT);
    CHECK(hp_bits_segments("110", s, VIB_SEG_MAX) == 3);                                              /* 끝의 꺼짐은 버린다 */
    /* 형식 오류 → 0 */
    CHECK(hp_bits_segments("", s, VIB_SEG_MAX) == 0);
    CHECK(hp_bits_segments("01", s, VIB_SEG_MAX) == 0);
    CHECK(hp_bits_segments("121", s, VIB_SEG_MAX) == 0);
    CHECK(hp_bits_segments(NULL, s, VIB_SEG_MAX) == 0);
    CHECK(hp_bits_segments("111", s, 2) == 0);   /* 배열 부족 */
    char longest[P_VIB_CODE_LEN_MAX + 2];
    memset(longest, '1', sizeof longest);
    longest[P_VIB_CODE_LEN_MAX] = 0;
    CHECK(hp_bits_segments(longest, s, VIB_SEG_MAX) == 2 * P_VIB_CODE_LEN_MAX - 1);   /* 길이 상한까지는 된다 */
    longest[P_VIB_CODE_LEN_MAX] = '1';
    longest[P_VIB_CODE_LEN_MAX + 1] = 0;
    CHECK(hp_bits_segments(longest, s, VIB_SEG_MAX) == 0);                              /* 넘으면 0 */
}

/* 뜻: 하강·상승 예고는 카탈로그가 한 부호로 두었고, HP_F2_RESULT는 방향 없이 균일성만 */
static int meaning(const hp_code_t *c) {
    if (c->id == HP_F2_UP) return HP_F2_DOWN * 16;
    if (c->id == HP_F2_RESULT) return c->id * 16 + ((c->param % 3) + 3) % 3;
    if (c->id == HP_F2_LEVEL) return c->id * 16 + c->param + 2;
    return c->id * 16;
}

static void test_table(void) {
    int n = hp_table_count();
    CHECK(n > 0);
    CHECK(hp_table_version() == P_VIB_CODEBOOK && hp_table_version() >= 1);
    for (int i = 0; i < n; i++) {
        const hp_code_t *c = hp_table_at(i);
        uint32_t s[VIB_SEG_MAX];
        int k = hp_bits_segments(c->bits, s, VIB_SEG_MAX);
        CHECK(k > 0);
        for (int j = 0; j < k; j++) {
            if (j % 2 == 0) CHECK(s[j] >= (uint32_t)P_VIB_MIN_ON_US);
            else CHECK(s[j] >= (uint32_t)P_VIB_MIN_OFF_US);
        }
        CHECK(c->id != HP_F1_ALERT && c->id != HP_F1_REMIND);   /* F1은 부호 밖 연속 리듬 */
        if (!c->any_param) CHECK(hp_table_find(c->id, c->param) == c);   /* 앞 항목에 가려지지 않는다 */
        for (int j = i + 1; j < n; j++) {
            const hp_code_t *d = hp_table_at(j);
            if (meaning(c) != meaning(d) && strcmp(c->bits, d->bits) == 0) {
                printf("FAIL 뜻이 다른 부호가 같은 칸 열: id %d/%d param %d/%d '%s'\n", c->id, d->id, c->param, d->param, c->bits);
                fails++;
            }
        }
    }
}

/* 기능 모듈이 낼 수 있는 모든 요청에 부호가 있다(빈 패턴 = 조용히 멈춤, 규칙 10) */
static void test_coverage(void) {
    CHECK(hp_table_find(HP_FAULT, 0x02) && hp_table_find(HP_FAULT, 0x0C));
    CHECK(hp_table_find(HP_BOTH_INVALID, 0x04));
    CHECK(hp_table_find(HP_F2_DOWN, 2) && hp_table_find(HP_F2_DOWN, 3) && hp_table_find(HP_F2_UP, 1));
    CHECK(hp_table_find(HP_F2_UNAVAIL_ON, 0) && hp_table_find(HP_F2_UNAVAIL_OFF, 0));
    for (int lv = -2; lv <= 2; lv++) CHECK(hp_table_find(HP_F2_LEVEL, lv) != NULL);
    CHECK(hp_table_find(HP_F2_LEVEL, 3) == NULL);
    for (int dir = -1; dir <= 1; dir++)
        for (int u = 0; u <= 2; u++) CHECK(hp_table_find(HP_F2_RESULT, dir * 3 + u) != NULL);
    CHECK(strcmp(hp_table_find(HP_F2_RESULT, -3)->bits, hp_table_find(HP_F2_RESULT, 3)->bits) == 0);   /* 방향 없음 */
    CHECK(strcmp(hp_table_find(HP_F2_RESULT, 1)->bits, hp_table_find(HP_F2_RESULT, 0)->bits) != 0);    /* 균일 ≠ 심함 */
}

int main(void) {
    test_expand();
    test_table();
    test_coverage();
    printf("haptic_table: 부호 %d개, 칸 %d ms (켜짐 %d + 쉼 %d) — %s\n", hp_table_count(), (int)(SLOT / 1000), (int)(ON / 1000),
           (int)(GAP / 1000), fails ? "실패" : "통과");
    return fails ? 1 : 0;
}
