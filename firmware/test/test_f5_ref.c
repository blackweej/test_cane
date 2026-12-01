/* F2 기준 문서·등록 시험 (명세 §6.6, §9.3, 시험 3 층 0·1).
 *   f5_refdoc: 앱 배치 문서(RefStairJson 그대로: label·tread_mm null·ts·calib_id null) 해석, 지수 표기 수, 정수 반올림,
 *              기본 MTU 조각(14 B)으로 조립(마지막 조각에만 sync_ack 0), 같은 버전 → 6, 작은 버전도 받음(폰이 마스터),
 *              빈틈 → 2 한 번(나머지 조각은 말없이 버림) → 오프셋 0부터 다시 → 0, 크기 초과 → 4, 기준 33개 → 4,
 *              schema·버전 불일치·필수 필드 없음·범위 밖 → 3(표는 그대로), 빈 문서 → 3, 여는 조각 없이 → 2,
 *              ref_select(표에 있음·없음), 다음 문서의 active가 이김, active null → 활성 없음, 연결 끊김 → 조립 버림.
 *   f5_compare: 등록 후보(중앙값·표본 표준편차·경고 비트·단 수 부족) → reg_candidate 바이트 = 기준 벡터 ble.reg_candidate,
 *              활성 기준으로 비교(식 6-7). */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ble_codec.h"
#include "f5_compare.h"
#include "f5_refdoc.h"
#include "params.h"
#include "proto_conv.h"

static int fails;
#define CHECK(c)                                                \
    do {                                                        \
        if (!(c)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            fails++;                                            \
        }                                                       \
    } while (0)

#define MM 0.001f
#define APP_CHUNK 14   /* 앱 Codec.chunkRefSync: MTU 23 − 9 */

static f5r_t s_r;
static uint8_t s_doc[P_F2_REF_DOC_MAX + 64];

/* 앱 RefStairJson.encode와 같은 배치(필드 순서 고정) */
static const char k_app[] =
    "{\"schema\":2,\"version\":12,\"active\":\"home\",\"refs\":["
    "{\"id\":\"home\",\"label\":\"집 계단\",\"riser_mm\":172.5,\"tread_mm\":null,\"samples\":6,\"sd_mm\":1.0E-4,"
    "\"ts\":1795400000000,\"calib_id\":null},"
    "{\"id\":\"work\",\"label\":\"회사\",\"riser_mm\":165.0,\"tread_mm\":280.0,\"samples\":3,\"sd_mm\":2.25,"
    "\"ts\":1795400000001,\"calib_id\":7}]}";

/* 문서를 조각으로 보낸다. 반환: sync_ack 수(마지막 것을 *ver, *st) */
static int send(const char *doc, uint16_t ver, size_t chunk, uint16_t *av, uint8_t *as) {
    size_t total = strlen(doc);
    int acks = 0;
    size_t off = 0;
    do {
        size_t l = total - off < chunk ? total - off : chunk;
        uint16_t v;
        uint8_t s;
        if (f5r_chunk(&s_r, ver, (uint16_t)off, (uint16_t)total, (const uint8_t *)doc + off, l, &v, &s)) {
            acks++;
            *av = v;
            *as = s;
        }
        off += l;
    } while (off < total);
    return acks;
}

static int parse_str(const char *doc, uint16_t ver, f5r_table_t *t) {
    return f5r_parse((const uint8_t *)doc, strlen(doc), ver, t);
}

static void test_parse(void) {
    static f5r_table_t t;
    CHECK(parse_str(k_app, 12, &t) == F5R_ACK_APPLIED);
    CHECK(t.have && t.version == 12 && t.n == 2 && t.has_act && t.act_len == 4 && !memcmp(t.act, "home", 4));
    CHECK(t.e[0].id_len == 4 && !memcmp(t.e[0].id, "home", 4) && t.e[0].riser_um == 172500 && t.e[0].samples == 6);
    CHECK(t.e[0].sd_um == 0 && !t.e[0].has_calib);   /* 1.0E-4 mm = 0.1 µm → 0 */
    CHECK(t.e[1].riser_um == 165000 && t.e[1].sd_um == 2250 && t.e[1].samples == 3 && t.e[1].has_calib && t.e[1].calib_id == 7);
    /* 반올림(중간은 0에서 먼 쪽)·지수 */
    const char *d1 = "{\"schema\":2,\"version\":1,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":1.7E2,\"sd_mm\":0.0005,\"samples\":1}]}";
    CHECK(parse_str(d1, 1, &t) == F5R_ACK_APPLIED && t.e[0].riser_um == 170000 && t.e[0].sd_um == 1 && !t.has_act);
    const char *d2 = "{\"schema\":2,\"version\":1,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":170.00049,\"sd_mm\":0,\"samples\":1}]}";
    CHECK(parse_str(d2, 1, &t) == F5R_ACK_APPLIED && t.e[0].riser_um == 170000 && t.e[0].sd_um == 0);
    /* 빈 refs, 모르는 키 */
    CHECK(parse_str("{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[],\"extra\":{\"x\":[1,2]}}", 3, &t) == F5R_ACK_APPLIED &&
          t.n == 0);
    /* 오류 → 3 */
    static const char *bad[] = {
        "{\"schema\":1,\"version\":3,\"active\":null,\"refs\":[]}",                       /* schema */
        "{\"schema\":2,\"version\":4,\"active\":null,\"refs\":[]}",                       /* 머리 버전 3과 다름 */
        "{\"schema\":2,\"version\":3,\"refs\":[]}",                                       /* active 없음 */
        "{\"schema\":2,\"version\":3,\"active\":null}",                                   /* refs 없음 */
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":170,\"sd_mm\":1}]}",   /* samples 없음 */
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":-1,\"sd_mm\":1,\"samples\":1}]}",
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":170,\"sd_mm\":1,\"samples\":0}]}",
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":1e400,\"sd_mm\":1,\"samples\":1}]}",
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"a\",\"riser_mm\":\"170\",\"sd_mm\":1,\"samples\":1}]}",
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[{\"id\":\"01234567890123456\",\"riser_mm\":170,\"sd_mm\":1,\"samples\":1}]}",
        "{\"schema\":2,\"version\":3,\"active\":\"a\\\"b\",\"refs\":[]}",                 /* id에 탈출 문자 */
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[]}{}",                      /* 최상위가 둘 */
        "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[]",                         /* 닫히지 않음 */
        "[1,2]",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        int r = parse_str(bad[i], 3, &t);
        if (r != F5R_ACK_JSON) printf("  bad[%zu] → %d\n", i, r);
        CHECK(r == F5R_ACK_JSON);
    }
    /* 기준 33개 → 4(크기 초과) */
    char *p = (char *)s_doc;
    p += sprintf(p, "{\"schema\":2,\"version\":3,\"active\":null,\"refs\":[");
    for (int i = 0; i <= F5R_REFS_MAX; i++)
        p += sprintf(p, "%s{\"id\":\"r%d\",\"riser_mm\":170,\"sd_mm\":1,\"samples\":1}", i ? "," : "", i);
    sprintf(p, "]}");
    CHECK(strlen((char *)s_doc) < P_F2_REF_DOC_MAX);
    CHECK(parse_str((char *)s_doc, 3, &t) == F5R_ACK_TOO_BIG);
}

static void test_assembly(void) {
    uint16_t v = 0;
    uint8_t s = 0xFF;
    f5r_init(&s_r);
    CHECK(f5r_active(&s_r) == -1);
    /* 기본 MTU 조각: 마지막 조각에만 ack 0 */
    CHECK(send(k_app, 12, APP_CHUNK, &v, &s) == 1 && v == 12 && s == F5R_ACK_APPLIED);
    CHECK(s_r.cur.have && s_r.cur.n == 2 && f5r_active(&s_r) == 0);
    f5_ref_t ref;
    f5r_entry_ref(&s_r.cur.e[0], &ref);
    CHECK(fabsf(ref.riser - 0.1725f) < 1e-7f && ref.sd == 0.0f && ref.samples == 6);
    /* 같은 버전 다시(앱 재시도) → 6, 해석하지 않음 */
    CHECK(send(k_app, 12, APP_CHUNK, &v, &s) == 1 && s == F5R_ACK_SAME);
    /* ref_select: 표에 있는 id, 없는 id */
    CHECK(f5r_select(&s_r, (const uint8_t *)"work", 4) && f5r_active(&s_r) == 1);
    CHECK(f5r_select(&s_r, (const uint8_t *)"nope", 4) && f5r_active(&s_r) == -1);
    CHECK(!f5r_select(&s_r, (const uint8_t *)"", 0) && !f5r_select(&s_r, (const uint8_t *)"01234567890123456", 17));
    /* 작은 버전도 받는다(폰이 마스터). 문서의 active가 ref_select를 이긴다 */
    const char *d9 = "{\"schema\":2,\"version\":9,\"active\":\"home\",\"refs\":[{\"id\":\"home\",\"riser_mm\":170,\"sd_mm\":1,"
                     "\"samples\":2},{\"id\":\"work\",\"riser_mm\":160,\"sd_mm\":1,\"samples\":2}]}";
    CHECK(send(d9, 9, 50, &v, &s) == 1 && s == F5R_ACK_APPLIED && s_r.cur.version == 9 && f5r_active(&s_r) == 0);
    /* active null → 활성 없음 */
    const char *dn = "{\"schema\":2,\"version\":10,\"active\":null,\"refs\":[{\"id\":\"home\",\"riser_mm\":170,\"sd_mm\":1,\"samples\":2}]}";
    CHECK(send(dn, 10, APP_CHUNK, &v, &s) == 1 && s == F5R_ACK_APPLIED && f5r_active(&s_r) == -1);
    /* 오류 문서는 표를 바꾸지 않는다 */
    const char *bad = "{\"schema\":1,\"version\":11,\"active\":\"home\",\"refs\":[]}";
    CHECK(send(bad, 11, APP_CHUNK, &v, &s) == 1 && s == F5R_ACK_JSON && s_r.cur.version == 10 && s_r.cur.n == 1);
    /* 빈틈 → 2 한 번, 같은 전송의 나머지 조각은 말없이 버림 */
    size_t total = strlen(k_app);
    int acks = 0;
    for (size_t off = 0; off < total; off += APP_CHUNK) {
        if (off == APP_CHUNK) continue;   /* 둘째 조각 빠짐 */
        size_t l = total - off < APP_CHUNK ? total - off : APP_CHUNK;
        if (f5r_chunk(&s_r, 13, (uint16_t)off, (uint16_t)total, (const uint8_t *)k_app + off, l, &v, &s)) {
            acks++;
            CHECK(s == F5R_ACK_MISSING && v == 13);
        }
    }
    CHECK(acks == 1 && s_r.cur.version == 10);
    /* 다시 오프셋 0부터 → 버전 12 문서, 하지만 헤더 버전 13이면 문서 안 버전과 달라 3 */
    CHECK(send(k_app, 13, APP_CHUNK, &v, &s) == 1 && s == F5R_ACK_JSON);
    CHECK(send(k_app, 12, APP_CHUNK, &v, &s) == 1 && s == F5R_ACK_APPLIED && s_r.cur.version == 12);
    /* 여는 조각 없이 온 조각 → 2, 이어지는 같은 전송은 버림 */
    CHECK(f5r_chunk(&s_r, 20, 14, 100, (const uint8_t *)"xxxxxxxxxxxxxx", 14, &v, &s) == 1 && s == F5R_ACK_MISSING);
    CHECK(f5r_chunk(&s_r, 20, 28, 100, (const uint8_t *)"xxxxxxxxxxxxxx", 14, &v, &s) == 0);
    /* 길이 넘침 → 2 */
    CHECK(f5r_chunk(&s_r, 21, 0, 10, (const uint8_t *)"01234567890", 11, &v, &s) == 1 && s == F5R_ACK_MISSING);
    /* 크기 초과(첫 조각에서) → 4, 나머지 버림 */
    CHECK(f5r_chunk(&s_r, 22, 0, P_F2_REF_DOC_MAX + 1, (const uint8_t *)"{", 1, &v, &s) == 1 && s == F5R_ACK_TOO_BIG);
    CHECK(f5r_chunk(&s_r, 22, 1, P_F2_REF_DOC_MAX + 1, (const uint8_t *)"\"", 1, &v, &s) == 0);
    /* 빈 문서 → 3 */
    CHECK(f5r_chunk(&s_r, 23, 0, 0, 0, 0, &v, &s) == 1 && s == F5R_ACK_JSON);
    /* 겹치는 조각(재전송)은 덮어쓰고 이어진다 */
    CHECK(f5r_chunk(&s_r, 30, 0, (uint16_t)strlen(dn), (const uint8_t *)dn, 20, &v, &s) == 0);
    CHECK(f5r_chunk(&s_r, 30, 10, (uint16_t)strlen(dn), (const uint8_t *)dn + 10, 20, &v, &s) == 0);
    /* 연결이 끊기면 조립을 버린다: 이어진 조각은 여는 조각 없이 온 것 → 2 */
    f5r_drop_assembly(&s_r);
    CHECK(f5r_chunk(&s_r, 30, 30, (uint16_t)strlen(dn), (const uint8_t *)dn + 30, 10, &v, &s) == 1 && s == F5R_ACK_MISSING);
    CHECK(s_r.cur.version == 12 && f5r_active(&s_r) == 0);   /* 적용한 표는 그대로 */
}

static f5_step_t st(float h_mm, float sig_mm, uint8_t flags) { return (f5_step_t){h_mm * MM, sig_mm * MM, flags}; }

static uint16_t q01(float m) { return (uint16_t)cv_scale_round_sat(m, 1e4f, 0, UINT16_MAX, 0); }

static void test_candidate(void) {
    /* 기준 벡터 ble.reg_candidate: 171.0·172.3·173.6 mm(셋째가 FIRST_FROM_IMU), 넷째는 EDGE_MIX라 뺀다 */
    f5_step_t s[] = {st(171.0f, 0.5f, 0), st(172.3f, 0.5f, 0), st(173.6f, 1.5f, F5_FLAG_FIRST_FROM_IMU),
                     st(240.0f, 0.5f, F5_FLAG_EDGE_MIX)};
    f5_unif_t u;
    f5_uniformity(s, 4, &u);
    f5_cand_t c;
    CHECK(f5_reg_candidate(s, 4, &u, &c) == 1);
    CHECK(c.n == 3 && fabsf(c.med - 0.1723f) < 1e-6f && fabsf(c.sd - 0.0013f) < 1e-6f && c.warn == F5_WARN_FIRST_FROM_IMU);
    reg_candidate_t r;
    memset(&r, 0, sizeof r);
    r.median_0p1mm = q01(c.med);
    r.sd_0p1mm = q01(c.sd);
    r.n = c.n;
    for (int i = 0; i < c.n; i++) r.risers_0p1mm[i] = q01(c.h[i]);
    r.warn = c.warn;
    uint8_t b[REG_CANDIDATE_MAX_LEN];
    static const uint8_t want[] = {0xBB, 0x06, 0x0D, 0x00, 0x03, 0xAE, 0x06, 0xBB, 0x06, 0xC8, 0x06, 0x02};
    CHECK(reg_candidate_encode(b, sizeof b, &r) == sizeof want && !memcmp(b, want, sizeof want));
    /* sd > F2.REG_SD_WARN, 심함 → bit0·bit2 */
    f5_step_t w[] = {st(160.0f, 0.5f, 0), st(170.0f, 0.5f, 0), st(195.0f, 0.5f, 0)};
    f5_uniformity(w, 3, &u);
    CHECK(f5_reg_candidate(w, 3, &u, &c) == 1 && c.warn == (F5_WARN_SD | F5_WARN_SEVERE));
    /* 쓸 수 있는 단 2개 < F2.REG_MIN_STEPS → 0 */
    f5_step_t f[] = {st(170.0f, 0.5f, 0), st(171.0f, 0.5f, F5_FLAG_GAP2), st(172.0f, 0.5f, 0)};
    f5_uniformity(f, 3, &u);
    CHECK(f5_reg_candidate(f, 3, &u, &c) == 0 && c.n == 2);
}

static void test_compare_active(void) {
    /* 활성 기준(170.0 mm, sd 2.0, samples 4)과 172.0 중앙값: Δ 2 mm ≤ 10 → 0, 185.0 → +1, 140.0 → −2 */
    f5r_init(&s_r);
    const char *d = "{\"schema\":2,\"version\":1,\"active\":\"s\",\"refs\":[{\"id\":\"s\",\"riser_mm\":170.0,\"sd_mm\":2.0,\"samples\":4}]}";
    uint16_t v;
    uint8_t s;
    CHECK(send(d, 1, 200, &v, &s) == 1 && s == F5R_ACK_APPLIED);
    int a = f5r_active(&s_r);
    CHECK(a == 0);
    f5_ref_t ref;
    f5r_entry_ref(&s_r.cur.e[a], &ref);
    f5_step_t c3[] = {st(172.0f, 0.5f, 0), st(171.0f, 0.5f, 0), st(173.0f, 0.5f, 0)};
    f5_unif_t u;
    f5_uniformity(c3, 3, &u);
    CHECK(f5_compare(&u, &ref) == 0);
    for (int i = 0; i < 3; i++) c3[i].h += 0.013f;
    f5_uniformity(c3, 3, &u);
    CHECK(f5_compare(&u, &ref) == 1);
    for (int i = 0; i < 3; i++) c3[i].h -= 0.045f;
    f5_uniformity(c3, 3, &u);
    CHECK(f5_compare(&u, &ref) == -2);
}

int main(void) {
    test_parse();
    test_assembly();
    test_candidate();
    test_compare_active();
    if (fails) {
        printf("f5_refdoc·등록: 실패 %d\n", fails);
        return 1;
    }
    printf("f5_refdoc·등록: 모두 통과\n");
    return 0;
}
