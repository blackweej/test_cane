/* f5_refdoc (명세 §6.6, §9.3). 설명은 f5_refdoc.h. */
#include "f5_refdoc.h"

#include <string.h>

#define JSMN_STATIC
#define JSMN_STRICT
#define JSMN_PARENT_LINKS
#include "jsmn.h"   /* third_party/jsmn v1.1.0 (README.cane.md) */

#define DOC_SCHEMA 2           /* 문서 schema(§6.6, 앱 RefStairDoc.SCHEMA) */
#define UM_PER_MM_EXP10 3      /* mm → µm: 10³ */
#define DEC 10                 /* 10진 */
#define MANT_DIGITS_MAX 18     /* int64에 넘치지 않는 10진 자릿수 */
#define EXP_ABS_MAX 400        /* 지수 절댓값 상한(넘으면 JSON 오류) */
#define SCALE_EXP_MAX 12       /* µm 값이 10¹²보다 크면 넘침으로 본다 */
#define UM_TO_M 1e-6f          /* µm → m */

/* 해석 작업 공간(코어1 하나에서만 부른다: 재진입하지 않음) */
static jsmntok_t s_tok[F5R_TOK_MAX];
static f5r_table_t s_tmp;

_Static_assert(P_F2_REF_DOC_MAX <= UINT16_MAX, "ref_sync 전체 길이는 u16");
_Static_assert(F5R_REFS_MAX <= UINT8_MAX, "f5r_table_t.n은 u8");

void f5r_init(f5r_t *s) { memset(s, 0, sizeof *s); }

void f5r_drop_assembly(f5r_t *s) {
    s->asm_on = 0;
    s->dead_on = 0;
}

/* ── 수 읽기(정수 산술만) ── */

/* JSON 수 → µm 정수(× 10³, 반올림은 중간에서 0에서 먼 쪽). 반환 0 성공 */
static int num_um(const char *p, int n, int32_t *out) {
    int i = 0, neg = 0, nd = 0, nfrac = 0;
    int64_t mant = 0;
    if (i < n && p[i] == '-') {
        neg = 1;
        i++;
    }
    int int_start = i;
    while (i < n && p[i] >= '0' && p[i] <= '9') {
        if (++nd > MANT_DIGITS_MAX) return -1;
        mant = mant * DEC + (p[i] - '0');
        i++;
    }
    if (i == int_start) return -1;
    if (i < n && p[i] == '.') {
        i++;
        int fs = i;
        while (i < n && p[i] >= '0' && p[i] <= '9') {
            if (++nd > MANT_DIGITS_MAX) return -1;
            mant = mant * DEC + (p[i] - '0');
            nfrac++;
            i++;
        }
        if (i == fs) return -1;
    }
    int ex = 0;
    if (i < n && (p[i] == 'e' || p[i] == 'E')) {
        i++;
        int eneg = 0;
        if (i < n && (p[i] == '+' || p[i] == '-')) {
            eneg = p[i] == '-';
            i++;
        }
        int es = i;
        while (i < n && p[i] >= '0' && p[i] <= '9') {
            ex = ex * DEC + (p[i] - '0');
            if (ex > EXP_ABS_MAX) return -1;
            i++;
        }
        if (i == es) return -1;
        if (eneg) ex = -ex;
    }
    if (i != n) return -1;
    int e10 = ex - nfrac + UM_PER_MM_EXP10;
    if (e10 >= 0) {
        if (mant != 0 && e10 > SCALE_EXP_MAX) return -1;
        for (int k = 0; k < e10; k++) {
            if (mant > INT32_MAX) return -1;
            mant *= DEC;
        }
    } else {
        int64_t div = 1;
        int k = -e10;
        if (k > MANT_DIGITS_MAX) {
            mant = 0;   /* 10⁻¹⁸ µm보다 작다 */
        } else {
            for (int j = 0; j < k; j++) div *= DEC;
            int64_t q = mant / div, r = mant % div;
            if (2 * r >= div) q++;
            mant = q;
        }
    }
    if (mant > INT32_MAX) return -1;
    *out = (int32_t)(neg ? -mant : mant);
    return 0;
}

/* 부호 없는 10진 정수(소수점·지수 없이). 반환 0 성공 */
static int num_u32(const char *p, int n, uint32_t *out) {
    if (n <= 0) return -1;
    uint64_t v = 0;
    for (int i = 0; i < n; i++) {
        if (p[i] < '0' || p[i] > '9') return -1;
        v = v * DEC + (uint64_t)(p[i] - '0');
        if (v > UINT32_MAX) return -1;
    }
    *out = (uint32_t)v;
    return 0;
}

/* ── jsmn 토큰 걷기 ── */

static int tlen(const jsmntok_t *t) { return t->end - t->start; }

static int is_key(const char *js, const jsmntok_t *t, const char *lit) {
    size_t l = strlen(lit);
    return t->type == JSMN_STRING && (size_t)tlen(t) == l && memcmp(js + t->start, lit, l) == 0;
}

static int is_null(const char *js, const jsmntok_t *t) {
    return t->type == JSMN_PRIMITIVE && tlen(t) == 4 && memcmp(js + t->start, "null", 4) == 0;
}

/* i 다음 형제 토큰(값의 하위 토큰을 건너뛴다). 토큰은 시작 위치 순이고 하위 토큰은 부모 범위 안에 있다 */
static int skip(const jsmntok_t *t, int i, int count) {
    int j = i + 1;
    while (j < count && t[j].start < t[i].end) j++;
    return j;
}

static int prim_u32(const char *js, const jsmntok_t *t, uint32_t *out) {
    return t->type == JSMN_PRIMITIVE ? num_u32(js + t->start, tlen(t), out) : -1;
}

/* id 문자열: 1–F5R_ID_MAX B, 탈출 문자 없음(ref_select가 날 바이트로 오므로 그대로 비교한다) [해석] */
static int id_str(const char *js, const jsmntok_t *t, char *out, uint8_t *len) {
    int l = tlen(t);
    if (t->type != JSMN_STRING || l < 1 || l > F5R_ID_MAX) return -1;
    if (memchr(js + t->start, '\\', (size_t)l)) return -1;
    memcpy(out, js + t->start, (size_t)l);
    *len = (uint8_t)l;
    return 0;
}

static int parse_ref(const char *js, const jsmntok_t *t, int i, int count, f5r_entry_t *e) {
    if (t[i].type != JSMN_OBJECT) return -1;
    memset(e, 0, sizeof *e);
    int have_id = 0, have_riser = 0, have_sd = 0, have_samples = 0;
    int k = i + 1;
    for (int p = 0; p < t[i].size; p++) {
        if (k + 1 >= count) return -1;
        const jsmntok_t *key = &t[k], *val = &t[k + 1];
        if (is_key(js, key, "id")) {
            if (id_str(js, val, e->id, &e->id_len)) return -1;
            have_id = 1;
        } else if (is_key(js, key, "riser_mm")) {
            if (val->type != JSMN_PRIMITIVE || num_um(js + val->start, tlen(val), &e->riser_um) || e->riser_um <= 0) return -1;
            have_riser = 1;
        } else if (is_key(js, key, "sd_mm")) {
            if (val->type != JSMN_PRIMITIVE || num_um(js + val->start, tlen(val), &e->sd_um) || e->sd_um < 0) return -1;
            have_sd = 1;
        } else if (is_key(js, key, "samples")) {
            if (prim_u32(js, val, &e->samples) || e->samples == 0u) return -1;
            have_samples = 1;
        } else if (is_key(js, key, "calib_id")) {
            if (is_null(js, val)) {
                e->has_calib = 0;
            } else {
                if (prim_u32(js, val, &e->calib_id)) return -1;
                e->has_calib = 1;
            }
        }
        k = skip(t, k + 1, count);
    }
    return have_id && have_riser && have_sd && have_samples ? 0 : -1;
}

int f5r_parse(const uint8_t *doc, size_t len, uint16_t ver, f5r_table_t *out) {
    const char *js = (const char *)doc;
    jsmn_parser jp;
    jsmn_init(&jp);
    int count = jsmn_parse(&jp, js, len, s_tok, F5R_TOK_MAX);
    if (count == JSMN_ERROR_NOMEM) return F5R_ACK_TOO_BIG;
    if (count < 1) return F5R_ACK_JSON;
    const jsmntok_t *t = s_tok;
    if (t[0].type != JSMN_OBJECT || skip(t, 0, count) != count) return F5R_ACK_JSON;   /* 최상위 객체 하나 */
    memset(out, 0, sizeof *out);
    int have_schema = 0, have_ver = 0, have_act = 0, have_refs = 0;
    int k = 1;
    for (int p = 0; p < t[0].size; p++) {
        if (k + 1 >= count) return F5R_ACK_JSON;
        const jsmntok_t *key = &t[k], *val = &t[k + 1];
        uint32_t u;
        if (is_key(js, key, "schema")) {
            if (prim_u32(js, val, &u) || u != DOC_SCHEMA) return F5R_ACK_JSON;
            have_schema = 1;
        } else if (is_key(js, key, "version")) {
            if (prim_u32(js, val, &u) || u != ver) return F5R_ACK_JSON;   /* 문서 안 버전 = 머리 버전 [해석] */
            have_ver = 1;
        } else if (is_key(js, key, "active")) {
            if (is_null(js, val)) {
                out->has_act = 0;
            } else {
                if (id_str(js, val, out->act, &out->act_len)) return F5R_ACK_JSON;
                out->has_act = 1;
            }
            have_act = 1;
        } else if (is_key(js, key, "refs")) {
            if (val->type != JSMN_ARRAY) return F5R_ACK_JSON;
            if (val->size > F5R_REFS_MAX) return F5R_ACK_TOO_BIG;
            int j = k + 2;
            for (int r = 0; r < val->size; r++) {
                if (j >= count || parse_ref(js, t, j, count, &out->e[r])) return F5R_ACK_JSON;
                j = skip(t, j, count);
            }
            out->n = (uint8_t)val->size;
            have_refs = 1;
        }
        k = skip(t, k + 1, count);
    }
    if (!(have_schema && have_ver && have_act && have_refs)) return F5R_ACK_JSON;
    out->have = 1;
    out->version = ver;
    return F5R_ACK_APPLIED;
}

/* ── 조립 ── */

static int ack(uint16_t ver, uint8_t st, uint16_t *av, uint8_t *as) {
    *av = ver;
    *as = st;
    return 1;
}

static int fail(f5r_t *s, uint16_t ver, uint16_t total, uint8_t st, uint16_t *av, uint8_t *as) {
    s->asm_on = 0;
    s->dead_on = 1;
    s->dead_ver = ver;
    s->dead_total = total;
    return ack(ver, st, av, as);
}

int f5r_chunk(f5r_t *s, uint16_t ver, uint16_t off, uint16_t total, const uint8_t *data, size_t len, uint16_t *av,
              uint8_t *as) {
    if (off == 0) {   /* 새 조립 */
        s->dead_on = 0;
        if (total > P_F2_REF_DOC_MAX) return fail(s, ver, total, F5R_ACK_TOO_BIG, av, as);
        s->asm_on = 1;
        s->asm_ver = ver;
        s->asm_total = total;
        s->asm_next = 0;
    } else if (!(s->asm_on && ver == s->asm_ver && total == s->asm_total)) {
        if (s->dead_on && ver == s->dead_ver && total == s->dead_total) return 0;   /* 실패·끝난 전송의 나머지 */
        return fail(s, ver, total, F5R_ACK_MISSING, av, as);                       /* 여는 조각 없이 온 조각 */
    }
    if ((size_t)off + len > total || off > s->asm_next) return fail(s, ver, total, F5R_ACK_MISSING, av, as);
    memcpy(s->buf + off, data, len);
    if (off + len > s->asm_next) s->asm_next = (uint16_t)(off + len);
    if (s->asm_next < total) return 0;
    /* 끝까지 받음 */
    s->asm_on = 0;
    s->dead_on = 1;   /* 같은 전송의 늦은 조각은 버린다 */
    s->dead_ver = ver;
    s->dead_total = total;
    if (total == 0) return ack(ver, F5R_ACK_JSON, av, as);   /* 빈 문서 [해석] */
    if (s->cur.have && ver == s->cur.version) return ack(ver, F5R_ACK_SAME, av, as);
    int st = f5r_parse(s->buf, total, ver, &s_tmp);
    if (st == F5R_ACK_APPLIED) s->cur = s_tmp;
    return ack(ver, (uint8_t)st, av, as);
}

/* ── 활성 ── */

int f5r_select(f5r_t *s, const uint8_t *id, size_t n) {
    if (n < 1 || n > F5R_ID_MAX) return 0;
    memcpy(s->cur.act, id, n);
    s->cur.act_len = (uint8_t)n;
    s->cur.has_act = 1;
    return 1;
}

int f5r_active(const f5r_t *s) {
    const f5r_table_t *c = &s->cur;
    if (!c->have || !c->has_act) return -1;
    for (int i = 0; i < c->n; i++)
        if (c->e[i].id_len == c->act_len && memcmp(c->e[i].id, c->act, c->act_len) == 0) return i;
    return -1;
}

void f5r_entry_ref(const f5r_entry_t *e, f5_ref_t *out) {
    out->riser = (float)e->riser_um * UM_TO_M;
    out->sd = (float)e->sd_um * UM_TO_M;
    out->samples = e->samples;
}
