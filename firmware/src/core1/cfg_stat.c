#include "cfg_stat.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ble_svc.h"
#include "core_shared.h"
#include "dist_tof.h"
#include "f1_nav.h"
#include "f4_pipe.h"
#include "haptic_patterns.h"
#include "hardware/structs/powman.h"
#include "hardware/watchdog.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "pwr_sw.h"
#include "rec.h"
#include "f3_coord.h"
#include "pi_hw.h"
#include "pi_power.h"
#include "uart_link.h"
#include "us_seq.h"

#define FW_STAGE 13   /* 펌웨어 판: 1 = S1 로그 빌드(판정 없음), 11–14 = 개발 세션 1–4 (docs/dev_sessions.md) */
#define PI_PARAMS_VERSION 0  /* Pi READY 전 */
#define TEXT_MAX LOG_PAYLOAD_MAX
#define HEX_RADIX 16
#define SHA32_HEX_CHARS 8
#define PPB 1e9f   /* β → ppb, 단위 정의 */
#define MILLI 1e3f
#define US_PER_MS_U 1000u   /* 포인터 구간 누적 µs → ms */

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
#if CANE_LOG_WAIT_HOST
    b |= LOG_BUILD_LOG_WAIT_HOST;
#endif
    return b;
}

void cfg_emit(uint64_t now_us) {
    uint32_t raw = powman_hw->chip_reset;
    log_cfg_t c = {(uint16_t)P_REGISTRY_VERSION, PI_PARAMS_VERSION, hp_codebook_version(), build_opts(), FW_STAGE,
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
    int imu_ok, tof_ok, us_ok, ptr_ok, ble_ok;
    uint32_t whoami, tof_status;
} s_init;

void stat_init_emit(uint64_t now_us) {
    char s[TEXT_MAX + 1];
    /* ptr = 구동할 수 있다(영점이 없으면 늘 0). enc = 서보 피드백(GP28 ADC)이 지금 PTR.FB_VALID 안, enc_why = 마지막 실패 사유
     * (PTR_WHY_*: 1 원값이 낮음(선 끊김·서보 전원 없음), 2 높음(포화·단락)). 포트가 열릴 때 다시 내므로 그때의 값이다 */
    out_arb_ptr_stats_t pt;
    out_arb_ptr_stats(&pt);
    int n = snprintf(s, sizeof s, "S1INIT imu=%d whoami=0x%02lx tof=%d tof_st=%lu us=%d ptr=%d ble=%d enc=%u enc_why=%u",
                     s_init.imu_ok, (unsigned long)s_init.whoami, s_init.tof_ok, (unsigned long)s_init.tof_status,
                     s_init.us_ok, s_init.ptr_ok, s_init.ble_ok, pt.enc_ok, pt.enc_why);
    text(now_us, s, n);
}

void stat_init_report(uint64_t now_us, int imu_ok, uint32_t whoami, int tof_ok, uint32_t tof_status, int us_ok, int ptr_ok,
                      int ble_ok) {
    s_init.ptr_ok = ptr_ok;
    s_init.ble_ok = ble_ok;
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
    uart_link_stats_t ui;
    rec_get_stats(&r);
    us_seq_get_stats(&u);
    dist_tof_get_stats(&t);
    pwr_sw_get_stats(&pw);
    uart_link_get_stats(&ui);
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
                 (unsigned long)ui.rx_bytes, (unsigned long)ui.rx_frames);
    text(now_us, s, n);
    /* ToF는 셋째 줄: 줄 b가 긴 기록에서 255 B를 넘어 끝이 잘린다. unconn(포트가 닫혀 넣지 않은 레코드)도 줄 a가 차서 여기 둔다 */
    n = snprintf(s, sizeof s,
                 "S1STAT c tof=%lu tof_int=%lu tof_poll=%lu tof_err=%lu tof_rd_max=%lu tof_dup=%lu unconn=%lu "
                 "us_hold=%lu us_sync=%lu tof_nofr=%lu tof_go2=%lu",
                 (unsigned long)t.frames, (unsigned long)t.int_frames, (unsigned long)t.poll_frames,
                 (unsigned long)t.read_errors, (unsigned long)t.read_us_max, (unsigned long)t.int_dup,
                 (unsigned long)r.unconn, (unsigned long)u.holds, (unsigned long)u.resyncs,
                 (unsigned long)t.noframe_events, (unsigned long)t.go2_status);
    text(now_us, s, n);
    /* 넷째 줄(세션 1): 거리 사건 처리(§3.3)와 코어0 정지·반환점. 폐기율 = al_drop / (ev_us + ev_usu + ev_tof) (T1 층 2) */
    f4_pipe_stats_t f;
    f4_pipe_get_stats(&f);
    n = snprintf(s, sizeof s,
                 "S1STAT d ev_us=%lu ev_usu=%lu ev_tof=%lu al_ok=%lu al_wait=%lu al_wait_max=%lu al_drop=%lu "
                 "al_nopose=%lu pend_full=%lu ep_gap=%lu still=%lu bias_ok=%lu bias_rej=%lu realign=%lu turns=%lu "
                 "c0q_full=%lu spans=%lu arb_drop=%lu mode=%d",
                 (unsigned long)f.ev[0], (unsigned long)f.ev[1], (unsigned long)f.ev[2], (unsigned long)f.al_ok,
                 (unsigned long)f.al_waited, (unsigned long)f.al_wait_max_us, (unsigned long)f.al_drop,
                 (unsigned long)f.al_nopose, (unsigned long)f.pend_full, (unsigned long)f.epoch_gap,
                 (unsigned long)c0->still_n, (unsigned long)c0->bias_accept, (unsigned long)c0->bias_reject,
                 (unsigned long)c0->realign, (unsigned long)c0->turns, (unsigned long)c0->msg_q_full,
                 (unsigned long)c0->act_spans, (unsigned long)out_arb_dropped(), mode_mgr_mode());
    text(now_us, s, n);
    /* 다섯째 줄(세션 2): BLE, F3, 포인터(T1-4.2–4.9, T2-4.5) */
    ble_svc_stats_t b;
    f1_nav_stats_t nv;
    out_arb_ptr_stats_t pt;
    ble_svc_get_stats(&b);
    f1_nav_get_stats(&nv);
    out_arb_ptr_stats(&pt);
    n = snprintf(s, sizeof s,
                 "S1STAT e ble_rdy=%u ble_conn=%u ble_enc=%u ble_mtu=%u ble_cn=%lu ble_rx=%lu ble_rxdrop=%lu ble_ev=%lu "
                 "ble_evdrop=%lu ble_nfail=%lu pair_ok=%lu pair_no=%lu",
                 b.ready, b.connected, b.encrypted, b.mtu, (unsigned long)b.connects, (unsigned long)b.rx,
                 (unsigned long)b.rx_drop, (unsigned long)b.ev_sent, (unsigned long)b.ev_drop, (unsigned long)b.notify_fail,
                 (unsigned long)b.pair_ok, (unsigned long)b.pair_declined);
    text(now_us, s, n);
    n = snprintf(s, sizeof s,
                 "S1STAT f nav_rx=%lu nav_bad=%lu nav_miss=%lu nav_used=%lu nav_gated=%lu nav_st=%u ptr_req=%lu ptr_exec=%lu "
                 "ptr_ref=%lu ptr_def=%lu ptr_slip=%lu ptr_stall=%lu ptr_encf=%lu ptr_on_ms=%lu end_ign=%lu",
                 (unsigned long)nv.rx, (unsigned long)nv.rx_bad_len, (unsigned long)nv.missed, (unsigned long)nv.obs_used,
                 (unsigned long)nv.obs_gated, nv.state, (unsigned long)pt.ptr_req, (unsigned long)pt.ptr_exec,
                 (unsigned long)pt.ptr_refused, (unsigned long)pt.ptr_deferred, (unsigned long)pt.ptr_resend,
                 (unsigned long)pt.ptr_stall, (unsigned long)pt.ptr_enc_fault, (unsigned long)(pt.ptr_on_us / US_PER_MS_U),
                 (unsigned long)c0->act_end_ignored);
    text(now_us, s, n);
    /* 피드백 진단(T1-1.22): 줄 f가 255 B에 가까워 따로. 값은 모두 정수(host/s1 STAT_RE). enc_raw = ADC 평균 원값(범위 밖이어도),
     * enc_d10 = 지금 피드백각 0.1°(영점이 없으면 0), ptr_st = PTR 레코드 상태, ptr_pwr = 서보 전원(GP8) */
    n = snprintf(s, sizeof s,
                 "S1STAT i enc_ok=%u enc_why=%u enc_raw=%u enc_err=%lu enc_try=%u ptr_st=%u ptr_pwr=%u enc_d10=%ld",
                 pt.enc_ok, pt.enc_why, pt.enc_raw, (unsigned long)pt.enc_err, pt.enc_boot_tries, pt.ptr_state,
                 pt.ptr_power, (long)(pt.enc_deg * 10.0f));
    text(now_us, s, n);
    /* 일곱째 줄(세션 3): Pi 전원·UART·F2 측정(T1-1.22 Pi, T1-3.3·3.4, T1-4.10–4.12) */
    pi_power_stats_t pp;
    f3_coord_stats_t fc;
    pi_power_get_stats(&pp);
    f3_coord_get_stats(&fc);
    n = snprintf(s, sizeof s,
                 "S1STAT g pi_st=%u pi_en=%u pi_lock=%u pi_boot=%lu pi_false=%lu pi_ready=%lu pi_halt=%lu pi_forced=%lu "
                 "pi_fault=%lu pi_sw=%u pi_pver=%u pi_calib=%lu ul_rx=%lu ul_crc=%lu ul_junk=%lu ul_dup=%lu ul_tx=%lu "
                 "ul_resend=%lu ul_fail=%lu ul_full=%lu",
                 pp.state, pp.en, pp.locked, (unsigned long)pp.boots, (unsigned long)pp.false_boots,
                 (unsigned long)pp.ready_n, (unsigned long)pp.halts, (unsigned long)pp.forced_off,
                 (unsigned long)pp.faults, pp.sw_version, pp.params_version, (unsigned long)pp.calib_id,
                 (unsigned long)ui.rx_frames, (unsigned long)ui.rx_crc, (unsigned long)ui.rx_junk,
                 (unsigned long)ui.rx_dup, (unsigned long)ui.tx_frames, (unsigned long)ui.tx_resend,
                 (unsigned long)ui.tx_fail, (unsigned long)ui.tx_full);
    text(now_us, s, n);
    n = snprintf(s, sizeof s,
                 "S1STAT h f3_st=%u f3_start=%lu f3_ok=%lu f3_fail=%lu f3_retake=%lu f3_tmo=%lu f3_stale=%lu f3_pulse=%lu "
                 "f3_extra=%lu f3_pdrop=%lu f3_link=%lu pulse_qdrop=%lu",
                 fc.state, (unsigned long)fc.n_start, (unsigned long)fc.n_ok, (unsigned long)fc.n_fail,
                 (unsigned long)fc.n_retake, (unsigned long)fc.n_timeout, (unsigned long)fc.n_stale,
                 (unsigned long)fc.n_pulse, (unsigned long)fc.n_pulse_extra, (unsigned long)fc.n_pose_drop,
                 (unsigned long)fc.n_link_fail, (unsigned long)pi_hw_pulse_dropped());
    text(now_us, s, n);
}
