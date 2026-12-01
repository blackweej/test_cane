/* F2 기준 문서(ref_sync)와 활성 기준 (명세 §6.6 "ref_sync 수신"·"ref_select", §9.3). 순수 C11(규칙 13). 코어1(f5_ref가 부른다).
 *
 * 문서는 앱의 기준 계단 JSON schema 2(앱 RefStairJson, 폰이 마스터)다:
 *   {"schema":2,"version":V,"active":"id"|null,"refs":[{"id","label","riser_mm","tread_mm","samples","sd_mm","ts","calib_id"},…]}
 *   쓰는 필드: schema(= 2), version(= ref_sync 머리의 버전), active, refs[].{id, riser_mm, sd_mm, samples, calib_id}.
 *   나머지 키는 건너뛴다(앱도 ignoreUnknownKeys). 해석은 jsmn(third_party, JSMN_STRICT).
 * 수는 정수 산술로만 읽는다(재생 결정성, 규칙 13): riser_mm·sd_mm는 µm 정수로 반올림(중간은 0에서 먼 쪽), 지수 표기(1.0E-4)도 받는다.
 *
 * 조립 [해석, 명세 §13 #59]: 오프셋 0 조각이 새 조립을 연다. 이어지는 조각은 같은 (버전, 전체 길이)이고 오프셋 ≤ 받은 끝이어야 한다
 *   (겹침은 덮어쓴다). 빈틈·길이 넘침·여는 조각 없이 온 조각 → 상태 2(조각 누락), 전체 길이 > F2.REF_DOC_MAX → 4(크기 초과).
 *   실패하거나 끝난 (버전, 길이)의 나머지 조각은 다음 오프셋 0까지 말없이 버린다(sync_ack를 조각마다 내지 않게).
 * 끝까지 받으면: 지금 문서와 같은 버전 → 6(해석하지 않음). 아니면 해석해 성공하면 표를 바꾸고 0(적용, 저장 대기), 실패하면 표는
 *   그대로 두고 3(JSON 오류) 또는 4(기준·토큰 수가 배열보다 많다). 버전이 작아도 받는다(폰이 마스터, §6.6).
 * 활성: 문서의 active가 정하고, ref_select가 바꾼다. 다음 문서의 active가 이긴다(§6.6 [제안, 합의]). id가 표에 없으면 활성 기준 없음. */
#ifndef CANE_ALGO_F5_REFDOC_H
#define CANE_ALGO_F5_REFDOC_H

#include <stddef.h>
#include <stdint.h>

#include "f5_compare.h"
#include "params.h"

#define F5R_ID_MAX 16      /* 기준 id UTF-8 바이트 상한(§9.3 ref_select ≤ 16 B) */
#define F5R_REFS_MAX 32    /* 배열 크기: 문서 하나의 기준 수 상한(넘으면 상태 4) */
#define F5R_TOK_MAX 600    /* 배열 크기: jsmn 토큰(앱 배치는 기준 하나에 17개, 32개면 553) */

/* sync_ack 상태(§9.3 [합의], proto의 SYNC_ACK_*와 같은 값: f5_ref가 정적 단언) */
enum { F5R_ACK_APPLIED = 0, F5R_ACK_MISSING = 2, F5R_ACK_JSON = 3, F5R_ACK_TOO_BIG = 4, F5R_ACK_SAME = 6 };

typedef struct {
    char id[F5R_ID_MAX];
    uint8_t id_len;
    int32_t riser_um, sd_um;   /* riser_mm·sd_mm [µm] */
    uint32_t samples;          /* ≥ 1 */
    uint32_t calib_id;
    uint8_t has_calib;         /* calib_id가 null이거나 없으면 0 */
} f5r_entry_t;

typedef struct {
    uint8_t have;              /* 적용한 문서가 있다 */
    uint16_t version;
    uint8_t n;
    f5r_entry_t e[F5R_REFS_MAX];
    uint8_t has_act, act_len;
    char act[F5R_ID_MAX];
} f5r_table_t;

typedef struct {
    uint8_t asm_on, dead_on;
    uint16_t asm_ver, asm_total, asm_next;
    uint16_t dead_ver, dead_total;
    uint8_t buf[P_F2_REF_DOC_MAX];
    f5r_table_t cur;
} f5r_t;

void f5r_init(f5r_t *s);
/* 조각 하나(ref_sync 머리를 푼 값). 반환 1 = sync_ack를 낸다(*ack_ver, *ack_st = F5R_ACK_*), 0 = 더 기다린다·버린다 */
int f5r_chunk(f5r_t *s, uint16_t ver, uint16_t off, uint16_t total, const uint8_t *data, size_t len, uint16_t *ack_ver,
              uint8_t *ack_st);
/* 조립 중인 문서를 버린다(연결이 끊김). 적용한 표는 그대로 */
void f5r_drop_assembly(f5r_t *s);
/* 문서 해석(시험용으로도 연다). 반환 F5R_ACK_APPLIED·F5R_ACK_JSON·F5R_ACK_TOO_BIG. 성공하면 out을 채운다(have = 1) */
int f5r_parse(const uint8_t *js, size_t len, uint16_t ver, f5r_table_t *out);
/* ref_select: 활성 id를 바꾼다(1–F5R_ID_MAX B, 밖이면 무시하고 0) */
int f5r_select(f5r_t *s, const uint8_t *id, size_t n);
/* 활성 기준의 표 번호, 없으면 −1 */
int f5r_active(const f5r_t *s);
/* 표 항목 → 비교 입력(식 6-7의 riser_ref·sd_ref·samples_ref, SI) */
void f5r_entry_ref(const f5r_entry_t *e, f5_ref_t *out);

#endif
