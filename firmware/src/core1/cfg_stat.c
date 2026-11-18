#include "cfg_stat.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core_shared.h"
#include "dist_tof.h"
#include "hardware/structs/powman.h"
#include "hardware/watchdog.h"
#include "log_frame.h"
#include "params.h"
#include "pwr_sw.h"
#include "rec.h"
#include "uart_in.h"
#include "us_seq.h"

#define FW_STAGE 1
#define CODEBOOK_VERSION 0   /* VIB.CODEBOOK이 비어 있음 → 버전 0 (명세 §13 #37) */
#define PI_PARAMS_VERSION 0  /* Pi READY 전 */
#define TEXT_MAX LOG_PAYLOAD_MAX
#define HEX_RADIX 16
#define SHA32_HEX_CHARS 8
#define PPB 1e9f   /* β → ppb, 단위 정의 */
#define MILLI 1e3f

extern volatile uint32_t g_algo_assert_count;
extern volatile int g_algo_assert_line;

static uint64_t s_next_stat;

static uint8_t reboot_cause(uint32_t raw) {
    /* POWMAN CHIP_RESET HAD_* (pico-sdk 2.3.1 hardware/regs/powman.h 492–711행) */
    if (watchdog_caused_reboot() ||
        (raw & (POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_PSM_BITS | POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE_BITS |
                POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_BITS | POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC_BITS)))
        return LOG_REBOOT_WATCHDOG;
    if (raw & POWMAN_CHIP_RESET_HAD_GLITCH_DETECT_BITS) return LOG_REBOOT_GLITCH;
    if (raw & POWMAN_CHIP_RESET_HAD_BOR_BITS) return LOG_REBOOT_BOR;
    if (raw & POWMAN_CHIP_RESET_HAD_POR_BITS) return LOG_REBOOT_POR;
    if (raw & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) return LOG_REBOOT_RUN_PIN;
    if (raw) return LOG_REBOOT_OTHER;
    return LOG_REBOOT_UNKNOWN;
}

static uint32_t sha32(void) {
    /* P_REGISTRY_SHA256 앞 8자(4 B), 첫 바이트가 최하위 (host/cane_log/kinds.py sha32_of와 같음) */
    const char *h = P_REGISTRY_SHA256;
    uint32_t v = 0;
    for (int i = 0; i < SHA32_HEX_CHARS / 2; i++) {
        char t[3] = {h[2 * i], h[2 * i + 1], 0};
        v |= (uint32_t)strtoul(t, NULL, HEX_RADIX) << (8 * i);
    }
    return v;
}

static uint16_t build_opts(void) {
    uint16_t b = 0;
#if CANE_LOG_USB
    b |= LOG_BUILD_LOG_USB;
#endif
#if CANE_LOG_DECISION
    b |= LOG_BUILD_LOG_DECISION;
#endif
#if CANE_BLE_BACKGROUND
    b |= LOG_BUILD_BLE_BACKGROUND;
#endif
#if CANE_FLASH_STOP_IDLE
    b |= LOG_BUILD_FLASH_STOP_IDLE;
#endif
#if CANE_CAL_SVC
    b |= LOG_BUILD_CAL_SVC;
#endif
#if CANE_VIB_CHECK
    b |= LOG_BUILD_VIB_CHECK;
#endif
    return b;
}

void cfg_emit(uint64_t now_us) {
    uint32_t raw = powman_hw->chip_reset;
    log_cfg_t c = {(uint16_t)P_REGISTRY_VERSION, PI_PARAMS_VERSION, CODEBOOK_VERSION, build_opts(), FW_STAGE,
                   reboot_cause(raw), raw, sha32(), 0};
    const char *list = P_PROVISIONAL_LIST;
    size_t total = strlen(list);
    size_t nparts = total ? (total + LOG_CFG_TEXT_MAX - 1) / LOG_CFG_TEXT_MAX : 1;
    uint8_t p[LOG_PAYLOAD_MAX];
    for (size_t i = 0; i < nparts; i++) {
        size_t off = i * LOG_CFG_TEXT_MAX;
        size_t k = total - off > LOG_CFG_TEXT_MAX ? LOG_CFG_TEXT_MAX : total - off;
        size_t n = log_cfg_payload(p, &c, (uint8_t)i, (uint8_t)nparts, list + off, k);
        rec_put(now_us, LK_CFG, p, n);
    }
}

static void text(uint64_t t, const char *s, int n) {
    if (n <= 0) return;
    if (n > TEXT_MAX) n = TEXT_MAX;
    rec_put(t, LK_TEXT, (const uint8_t *)s, (size_t)n);
}

static struct {
    int imu_ok, tof_ok, us_ok;
    uint32_t whoami, tof_status;
} s_init;

void stat_init_emit(uint64_t now_us) {
    char s[TEXT_MAX + 1];
    int n = snprintf(s, sizeof s, "S1INIT imu=%d whoami=0x%02lx tof=%d tof_st=%lu us=%d", s_init.imu_ok,
                     (unsigned long)s_init.whoami, s_init.tof_ok, (unsigned long)s_init.tof_status, s_init.us_ok);
    text(now_us, s, n);
}

void stat_init_report(uint64_t now_us, int imu_ok, uint32_t whoami, int tof_ok, uint32_t tof_status, int us_ok) {
    s_init.imu_ok = imu_ok;
    s_init.tof_ok = tof_ok;
    s_init.us_ok = us_ok;
    s_init.whoami = whoami;
    s_init.tof_status = tof_status;
    stat_init_emit(now_us);
    s_next_stat = now_us + (uint64_t)P_SYS_LOG_STATS_T_US;
}

void stat_tick(uint64_t now_us) {
    if (now_us < s_next_stat) return;
    s_next_stat += (uint64_t)P_SYS_LOG_STATS_T_US;
    if (s_next_stat <= now_us) s_next_stat = now_us + (uint64_t)P_SYS_LOG_STATS_T_US;
    const core0_stats_t *c0 = &g_core0_stats;
    rec_stats_t r;
    us_seq_stats_t u;
    dist_tof_stats_t t;
    pwr_sw_stats_t pw;
    uart_in_stats_t ui;
    rec_get_stats(&r);
    us_seq_get_stats(&u);
    dist_tof_get_stats(&t);
    pwr_sw_get_stats(&pw);
    uart_in_get_stats(&ui);
    char s[TEXT_MAX + 1];
    /* 세 줄로 나눈다(한 레코드 ≤ 255 B) */
    int n = snprintf(s, sizeof s,
                     "S1STAT a imu_put=%lu imu_drop=%lu oth_drop=%lu q0_drop=%lu boot_skip=%lu samp=%lu fifo_ovr=%lu "
                     "gap_max=%lu gap_viol=%lu int_miss=%lu den=%lu den_pair=%lu den_unp=%lu orphan=%lu ts_stale=%lu "
                     "free_min=%lu conn=%lu assert=%lu@%d",
                     (unsigned long)r.imu_put, (unsigned long)r.imu_drop, (unsigned long)r.other_drop,
                     (unsigned long)c0->log_q_drops, (unsigned long)c0->boot_skip, (unsigned long)c0->samples,
                     (unsigned long)c0->fifo_overrun, (unsigned long)c0->read_gap_max_us,
                     (unsigned long)c0->read_gap_violations, (unsigned long)c0->int_miss, (unsigned long)c0->den_marks,
                     (unsigned long)c0->den_paired, (unsigned long)c0->den_unpaired, (unsigned long)c0->orphan_words,
                     (unsigned long)c0->ts_stale, (unsigned long)r.free_min, (unsigned long)r.usb_connects,
                     (unsigned long)g_algo_assert_count, g_algo_assert_line);
    text(now_us, s, n);
    n = snprintf(s, sizeof s,
                 "S1STAT b clk_ok=%lu clk_n=%lu clk_rms_us=%ld clk_max_us=%ld clk_beta_ppb=%ld odr_mhz=%ld pose=%lu "
                 "us_start=%lu us_done=%lu us_ovr=%lu us_rst=%lu den_full=%lu ka=%lu uart_b=%lu uart_f=%lu",
                 (unsigned long)c0->clk_valid, (unsigned long)c0->clk_pairs, (long)c0->clk_rms_us, (long)c0->clk_max_us,
                 (long)(c0->clk_beta * PPB), (long)(c0->odr_est_hz * MILLI), (unsigned long)c0->pose_seq,
                 (unsigned long)u.frames_started, (unsigned long)u.frames_done, (unsigned long)u.overruns,
                 (unsigned long)u.restarts, (unsigned long)u.den_q_full, (unsigned long)pw.keepalive_pulses,
                 (unsigned long)ui.bytes, (unsigned long)ui.frames);
    text(now_us, s, n);
    /* ToF는 셋째 줄: 줄 b가 긴 기록에서 255 B를 넘어 끝이 잘린다. unconn(포트가 닫혀 넣지 않은 레코드)도 줄 a가 차서 여기 둔다 */
    n = snprintf(s, sizeof s,
                 "S1STAT c tof=%lu tof_int=%lu tof_poll=%lu tof_err=%lu tof_rd_max=%lu tof_dup=%lu unconn=%lu",
                 (unsigned long)t.frames, (unsigned long)t.int_frames, (unsigned long)t.poll_frames,
                 (unsigned long)t.read_errors, (unsigned long)t.read_us_max, (unsigned long)t.int_dup,
                 (unsigned long)r.unconn);
    text(now_us, s, n);
}
