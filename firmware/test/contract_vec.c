/* 기준 벡터 C 하네스 (tools/check_contract.py가 부른다). 호스트 전용.
 *
 *   contract_vec crc <hex>                         → CRC 4자리 16진
 *   contract_vec enc <종류> <인자...>              → 바이트 16진(대문자, 공백 구분)
 *   contract_vec dec <종류> <hex>                  → 정규화한 필드(k=v ...) 또는 "REJECT <코드>"
 *
 * float 인자는 0x로 시작하는 32비트 패턴으로 받는다(10진 파싱 차이를 없애기 위해). 정수는 10진.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ble_codec.h"
#include "crc16.h"
#include "events.h"
#include "log_frame.h"
#include "uart_frame.h"

static long ai(const char *s) { return strtol(s, NULL, 0); }
static float af(const char *s) {
    unsigned long u = strtoul(s, NULL, 16);
    uint32_t b = (uint32_t)u;
    float f;
    memcpy(&f, &b, sizeof f);
    return f;
}
static uint32_t fb(float f) { uint32_t b; memcpy(&b, &f, sizeof b); return b; }

static void put_hex(const uint8_t *b, size_t n) {
    for (size_t i = 0; i < n; i++) printf(i ? " %02X" : "%02X", b[i]);
    printf("\n");
}

static size_t parse_hex(const char *s, uint8_t *out, size_t cap) {
    size_t n = 0;
    while (*s && n < cap) {
        while (*s == ' ') s++;
        if (!s[0] || !s[1]) break;
        char t[3] = {s[0], s[1], 0};
        out[n++] = (uint8_t)strtoul(t, NULL, 16);
        s += 2;
    }
    return n;
}

static int need(int argc, int n) {
    if (argc < n) { fprintf(stderr, "인자 부족\n"); exit(2); }
    return 0;
}

static int do_enc(int argc, char **a) {
    const char *k = a[0];
    uint8_t buf[512];
    size_t n = 0;
    uint32_t sat = 0;
    if (!strcmp(k, "nav_input")) {
        need(argc, 9);
        n = nav_input_encode(buf, af(a[1]), af(a[2]), (uint8_t)ai(a[3]), af(a[4]), af(a[5]), af(a[6]), af(a[7]),
                             (uint8_t)ai(a[8]), &sat);
    } else if (!strcmp(k, "nav_status")) {
        need(argc, 5);
        n = nav_status_encode(buf, af(a[1]), (uint8_t)ai(a[2]), (uint8_t)ai(a[3]), (uint8_t)ai(a[4]), &sat);
    } else if (!strcmp(k, "event_f1_on")) {
        need(argc, 4);
        n = event_encode_f1_on(buf, (uint32_t)ai(a[1]), (uint16_t)ai(a[2]), (uint8_t)ai(a[3]));
    } else if (!strcmp(k, "event_f2_status")) {
        need(argc, 3);
        n = event_encode_f2_status(buf, (uint32_t)ai(a[1]), (uint8_t)ai(a[2]));
    } else if (!strcmp(k, "event_fault")) {
        need(argc, 3);
        n = event_encode_fault(buf, (uint32_t)ai(a[1]), (uint8_t)ai(a[2]));
    } else if (!strcmp(k, "event_f2_preview")) {
        need(argc, 5);
        n = event_encode_f2_preview(buf, (uint32_t)ai(a[1]), (uint8_t)ai(a[2]), (uint16_t)ai(a[3]), (int16_t)ai(a[4]));
    } else if (!strcmp(k, "event_mode")) {
        need(argc, 3);
        n = event_encode_mode(buf, (uint32_t)ai(a[1]), (uint8_t)ai(a[2]));
    } else if (!strcmp(k, "event_hint")) {
        need(argc, 3);
        n = event_encode_hint(buf, (uint32_t)ai(a[1]), (uint8_t)ai(a[2]));
    } else if (!strcmp(k, "config")) {
        need(argc, 4);
        ble_config_t c = {(uint16_t)ai(a[1]), (uint8_t)ai(a[2]), (uint16_t)ai(a[3])};
        n = ble_config_encode(buf, sizeof buf, &c);
    } else if (!strcmp(k, "metrics")) {
        /* present 뒤 필드 순서는 ble_metrics_t 그대로, 0x0C 횟수는 방향 −1, 0, +1 순으로 8개씩 */
        need(argc, 18 + BLE_MET_F2_DIRS * BLE_MET_F2_STATES + 3);
        ble_metrics_t m;
        memset(&m, 0, sizeof m);
        int i = 1;
        m.present = (uint16_t)ai(a[i++]);
        m.pose_drop_pm = (uint16_t)ai(a[i++]); m.clk_rms_us = (uint16_t)ai(a[i++]);
        m.normal_us_pct = (uint8_t)ai(a[i++]); m.normal_tof_pct = (uint8_t)ai(a[i++]);
        m.f1_count = (uint16_t)ai(a[i++]); m.f1_mean_ms = (uint16_t)ai(a[i++]);
        m.f2_unavail_pct = (uint8_t)ai(a[i++]); m.f2_unavail_alerts = (uint16_t)ai(a[i++]);
        m.pi_boots = (uint16_t)ai(a[i++]); m.pi_false_boots = (uint16_t)ai(a[i++]);
        m.servo_duty_pm = (uint16_t)ai(a[i++]);
        m.nav_missed = (uint16_t)ai(a[i++]); m.ptr_stall = (uint16_t)ai(a[i++]); m.ptr_slip = (uint16_t)ai(a[i++]);
        m.usu_echo_pct = (uint8_t)ai(a[i++]);
        m.f2_dir_present = (uint8_t)ai(a[i++]);
        for (int d = 0; d < BLE_MET_F2_DIRS; d++)
            for (int t = 0; t < BLE_MET_F2_STATES; t++) m.f2_status_n[d][t] = (uint8_t)ai(a[i++]);
        m.resets = (uint16_t)ai(a[i++]); m.pi_power = (uint8_t)ai(a[i++]); m.ptr_defer = (uint16_t)ai(a[i++]);
        n = ble_metrics_encode(buf, sizeof buf, &m);
    } else if (!strcmp(k, "f3_result")) {
        need(argc, 8);
        f3_result_t r = {(uint8_t)ai(a[1]), (uint8_t)ai(a[2]), (int8_t)ai(a[3]), (uint8_t)ai(a[4]), (int8_t)ai(a[5]),
                         (uint8_t)ai(a[6]), (uint8_t)ai(a[7])};
        n = f3_result_encode(buf, &r);
    } else if (!strcmp(k, "reg_candidate")) {   /* reg_candidate <중앙값> <sd> <경고> <n> <단차...> */
        need(argc, 5);
        reg_candidate_t c;
        memset(&c, 0, sizeof c);
        c.median_0p1mm = (uint16_t)ai(a[1]);
        c.sd_0p1mm = (uint16_t)ai(a[2]);
        c.warn = (uint8_t)ai(a[3]);
        c.n = (uint8_t)ai(a[4]);
        need(argc, 5 + c.n);
        for (uint8_t i = 0; i < c.n && i < REG_CAND_N_MAX; i++) c.risers_0p1mm[i] = (uint16_t)ai(a[5 + i]);
        n = reg_candidate_encode(buf, sizeof buf, &c);
    } else if (!strcmp(k, "sync_ack")) {
        need(argc, 3);
        n = sync_ack_encode(buf, (uint16_t)ai(a[1]), (uint8_t)ai(a[2]));
    } else if (!strcmp(k, "ping") || !strcmp(k, "ack")) {
        need(argc, 2);
        n = uart_frame_encode(buf, sizeof buf, !strcmp(k, "ping") ? UT_PING : UT_ACK, (uint8_t)ai(a[1]), NULL, 0);
    } else if (!strcmp(k, "ready")) {
        need(argc, 5);
        ready_t r = {(uint16_t)ai(a[2]), (uint32_t)strtoul(a[3], NULL, 0), (uint16_t)ai(a[4])};
        uint8_t p[READY_LEN];
        size_t pl = ready_encode(p, &r);
        n = uart_frame_encode(buf, sizeof buf, UT_READY, (uint8_t)ai(a[1]), p, pl);
    } else if (!strcmp(k, "reqid")) {   /* reqid <type> <seq> <req_id> [사유] */
        need(argc, 4);
        uint8_t p[2] = {(uint8_t)ai(a[3]), argc > 4 ? (uint8_t)ai(a[4]) : 0u};
        n = uart_frame_encode(buf, sizeof buf, (uint8_t)ai(a[1]), (uint8_t)ai(a[2]), p, argc > 4 ? 2u : 1u);
    } else if (!strcmp(k, "empty")) {   /* empty <type> <seq> */
        need(argc, 3);
        n = uart_frame_encode(buf, sizeof buf, (uint8_t)ai(a[1]), (uint8_t)ai(a[2]), NULL, 0);
    } else if (!strcmp(k, "capture_req")) {
        need(argc, 12);
        capture_req_t r;
        r.req_id = (uint8_t)ai(a[2]);
        for (int i = 0; i < 3; i++) r.g_body[i] = af(a[3 + i]);
        for (int i = 0; i < 3; i++) r.m_body[i] = af(a[6 + i]);
        r.m_src = (uint8_t)ai(a[9]); r.quality = (uint8_t)ai(a[10]); r.stair_hint = (int8_t)ai(a[11]);
        uint8_t p[CAPTURE_REQ_LEN];
        size_t pl = capture_req_encode(p, &r);
        n = pl ? uart_frame_encode(buf, sizeof buf, UT_CAPTURE_REQ, (uint8_t)ai(a[1]), p, pl) : 0;
    } else if (!strcmp(k, "poses")) {
        need(argc, 4);
        uint8_t cnt = (uint8_t)ai(a[3]);
        need(argc, 4 + 5 * cnt);
        pose_t ps[POSES_N_MAX];
        for (uint8_t i = 0; i < cnt && i < POSES_N_MAX; i++) {
            ps[i].t_rel_us = (uint32_t)strtoul(a[4 + 5 * i], NULL, 0);
            for (int q = 0; q < 4; q++) ps[i].q_wxyz[q] = af(a[5 + 5 * i + q]);
        }
        uint8_t p[POSES_MAX_LEN];
        size_t pl = poses_encode(p, (uint8_t)ai(a[2]), ps, cnt);
        n = pl ? uart_frame_encode(buf, sizeof buf, UT_POSES, (uint8_t)ai(a[1]), p, pl) : 0;
    } else if (!strcmp(k, "result")) {
        need(argc, 9);
        result_t r;
        memset(&r, 0, sizeof r);
        r.req_id = (uint8_t)ai(a[2]); r.status = (uint8_t)ai(a[3]); r.direction = (int8_t)ai(a[4]);
        r.psi_0p01deg = (int16_t)ai(a[5]); r.first_nosing_mm = (uint16_t)ai(a[6]);
        r.params_version = (uint16_t)ai(a[7]); r.n = (uint8_t)ai(a[8]);
        need(argc, 9 + 4 * r.n);
        for (uint8_t i = 0; i < r.n && i < P_F2_STEPS_MAX; i++) {
            r.steps[i].h_0p1mm = (int16_t)ai(a[9 + 4 * i]);
            r.steps[i].w_mm = (uint16_t)ai(a[10 + 4 * i]);
            r.steps[i].sigma_h_0p01mm = (uint16_t)ai(a[11 + 4 * i]);
            r.steps[i].flags = (uint8_t)ai(a[12 + 4 * i]);
        }
        uint8_t p[RESULT_MAX_LEN];
        size_t pl = result_encode(p, &r);
        n = pl ? uart_frame_encode(buf, sizeof buf, UT_RESULT, (uint8_t)ai(a[1]), p, pl) : 0;
    } else if (!strcmp(k, "log_imu")) {
        need(argc, 11);
        int16_t w[3], f[3];
        for (int i = 0; i < 3; i++) w[i] = (int16_t)ai(a[3 + i]);
        for (int i = 0; i < 3; i++) f[i] = (int16_t)ai(a[6 + i]);
        uint8_t p[LOG_IMU_PAYLOAD_LEN];
        log_imu_payload(p, w, f, (uint32_t)strtoul(a[9], NULL, 0), (uint8_t)ai(a[10]));
        n = log_frame_encode(buf, strtoull(a[1], NULL, 0), (uint8_t)ai(a[2]), p, sizeof p);
    } else {
        fprintf(stderr, "모르는 종류 %s\n", k);
        return 2;
    }
    if (!n) { printf("ENCODE_REFUSED\n"); return 0; }
    put_hex(buf, n);
    return 0;
}

static int dec_payload(uint8_t type, const uint8_t *p, size_t pl) {
    if (type == UT_CAPTURE_REQ) {
        capture_req_t r;
        int rc = capture_req_decode(p, pl, &r);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("req_id=%u g=0x%08x,0x%08x,0x%08x m=0x%08x,0x%08x,0x%08x m_src=%u quality=%u hint=%d\n", r.req_id,
               fb(r.g_body[0]), fb(r.g_body[1]), fb(r.g_body[2]), fb(r.m_body[0]), fb(r.m_body[1]), fb(r.m_body[2]),
               r.m_src, r.quality, r.stair_hint);
    } else if (type == UT_POSES) {
        uint8_t req, cnt;
        pose_t ps[POSES_N_MAX];
        int rc = poses_decode(p, pl, &req, ps, &cnt);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("req_id=%u n=%u", req, cnt);
        for (uint8_t i = 0; i < cnt; i++)
            printf(" t%u=%lu q%u=0x%08x,0x%08x,0x%08x,0x%08x", i, (unsigned long)ps[i].t_rel_us, i,
                   fb(ps[i].q_wxyz[0]), fb(ps[i].q_wxyz[1]), fb(ps[i].q_wxyz[2]), fb(ps[i].q_wxyz[3]));
        printf("\n");
    } else if (type == UT_RESULT) {
        result_t r;
        int rc = result_decode(p, pl, &r);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("req_id=%u status=%u dir=%d n=%u psi=%d first=%u pver=%u", r.req_id, r.status, r.direction, r.n,
               r.psi_0p01deg, r.first_nosing_mm, r.params_version);
        for (uint8_t i = 0; i < r.n; i++)
            printf(" s%u=%d,%u,%u,%u", i, r.steps[i].h_0p1mm, r.steps[i].w_mm, r.steps[i].sigma_h_0p01mm,
                   r.steps[i].flags);
        printf("\n");
    } else if (type == UT_READY) {
        ready_t r;
        int rc = ready_decode(p, pl, &r);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("sw=%u calib=%lu pver=%u\n", r.sw_version, (unsigned long)r.calib_id, r.params_version);
    } else if (type == UT_RETRY || type == UT_CAPTURE_DONE || type == UT_ABORT || type == UT_FAIL) {
        int two = type == UT_ABORT || type == UT_FAIL;
        uint8_t req, why;
        int rc = req_id_decode(p, pl, two ? 2u : 1u, &req, &why);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        if (two) printf("req_id=%u reason=%u\n", req, why);
        else printf("req_id=%u\n", req);
    } else {
        printf("len=%lu\n", (unsigned long)pl);
    }
    return 0;
}

static int do_dec(const char *k, const char *hex) {
    uint8_t b[512];
    size_t n = parse_hex(hex, b, sizeof b);
    if (!strcmp(k, "nav_input")) {
        nav_input_t v;
        int rc = nav_input_decode(b, n, &v);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("th=%u thv=%u rem=%u remv=%u st=%u chi=%u chiv=%u spd=%u spdv=%u sig=%u sigv=%u acc=%u accv=%u seq=%u\n",
               v.theta_target_x10, v.theta_valid, v.remaining_m, v.remaining_valid, v.nav_state, v.chi_x10, v.chi_valid,
               v.speed_cmps, v.speed_valid, v.sigma_chi_deg, v.sigma_valid, v.accuracy_m, v.accuracy_valid, v.seq);
    } else if (!strcmp(k, "f3_result")) {
        f3_result_t r;
        int rc = f3_result_decode(b, n, &r);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("req_id=%u status=%u dir=%d unif=%u level=%d n=%u calib=%u\n", r.req_id, r.status, r.direction,
               r.uniformity, r.level, r.n, r.calib_id);
    } else if (!strcmp(k, "ref_sync")) {
        ref_sync_chunk_t c;
        int rc = ref_sync_decode(b, n, &c);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("ver=%u off=%u total=%u len=%lu\n", c.version, c.offset, c.total, (unsigned long)c.len);
    } else if (!strncmp(k, "refw_", 5)) {   /* Reference 쓰기 길이 검사(ble_ref_write_check): refw_<특성 16진> */
        int rc = ble_ref_write_check((uint16_t)strtoul(k + 5, NULL, 16), b, n);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("OK\n");
    } else if (!strcmp(k, "config")) {   /* 쓰기 검사(ble_config_check) */
        int rc = ble_config_check(b, n);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("OK\n");
    } else if (!strcmp(k, "frame")) {
        uint8_t type, seq;
        const uint8_t *p;
        size_t pl;
        int rc = uart_frame_decode(b, n, &type, &seq, &p, &pl);
        if (rc) { printf("REJECT %d\n", rc); return 0; }
        printf("type=0x%02X seq=%u ", type, seq);
        return dec_payload(type, p, pl);
    } else {
        fprintf(stderr, "모르는 종류 %s\n", k);
        return 2;
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 3 && !strcmp(argv[1], "crc")) {
        uint8_t b[512];
        size_t n = parse_hex(argv[2], b, sizeof b);
        printf("%04X\n", crc16_ccitt_false(b, n));
        return 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "enc")) return do_enc(argc - 2, argv + 2);
    if (argc >= 4 && !strcmp(argv[1], "dec")) return do_dec(argv[2], argv[3]);
    fprintf(stderr, "사용: contract_vec crc <hex> | enc <종류> <인자...> | dec <종류> <hex>\n");
    return 2;
}
