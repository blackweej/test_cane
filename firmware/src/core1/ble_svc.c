/* ble_svc (명세 §9.3). 설명은 ble_svc.h. 코어1.
 * BTstack·pico-sdk 함수는 pico-sdk 2.3.1의 헤더에서 확인했다: att_server_init·att_server_notify(ble/att_server.h 80·155행),
 * att_read_callback_handle_blob(ble/att_db.h 282행), sm_set_io_capabilities·sm_set_authentication_requirements·sm_just_works_confirm·
 * sm_bonding_decline(ble/sm.h 125·119·156·150행), gap_advertisements_*(gap.h 682–714행), le_device_db_tlv_configure
 * (ble/le_device_db_tlv.h 62행), btstack_tlv_flash_bank_init_instance·hal_flash_bank_memory_init_instance(platform/embedded),
 * cyw43_arch_init·cyw43_arch_poll·cyw43_arch_async_context(pico/cyw43_arch.h 174·244·211행).
 * VERIFY(실기, T1-4.8·T1-4.9): 폰과 본딩·재연결, MTU 교환, 광고 간격(BLE.ADV_INT prov), 무선 처리 차단 시간(SYS.BLE_BLOCK_MAX). */
#include "ble_svc.h"

#include <string.h>

#include "ble/le_device_db_tlv.h"
#include "btstack.h"
#include "btstack_tlv.h"
#include "btstack_tlv_flash_bank.h"
#include "hal_flash_bank_memory.h"
#include "pico/async_context.h"
#include "pico/cyw43_arch.h"
#include "pico/time.h"

#include "ble_codec.h"
#include "cane.h"   /* firmware/src/ble/cane.gatt → pico_btstack_make_gatt_header */
#include "contract.h"
#include "core_shared.h"
#include "events.h"
#include "f1_nav.h"
#include "f2_pipe.h"
#include "f3_coord.h"
#include "f4_pipe.h"
#include "f5_ref.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "pi_power.h"
#include "params.h"
#include "proto_bytes.h"
#include "proto_conv.h"
#include "rec.h"
#include "spsc.h"

/* GATT 핸들(cane.h가 만든 이름) */
#define VH(x) ATT_CHARACTERISTIC_0593##x##_ce51_418b_ab31_b87f0401c57d_01_VALUE_HANDLE
#define CH(x) ATT_CHARACTERISTIC_0593##x##_ce51_418b_ab31_b87f0401c57d_01_CLIENT_CONFIGURATION_HANDLE
#define VH_NAME ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE
#define VH_BATT ATT_CHARACTERISTIC_ORG_BLUETOOTH_CHARACTERISTIC_BATTERY_LEVEL_01_VALUE_HANDLE
#define CH_BATT ATT_CHARACTERISTIC_ORG_BLUETOOTH_CHARACTERISTIC_BATTERY_LEVEL_01_CLIENT_CONFIGURATION_HANDLE

/* 단위·프로토콜 정의 */
#define US_PER_MS 1000u
#define MM_PER_M 1000.0f
#define PERMILLE 1000u
#define ADV_UNIT_US 625u           /* 광고 간격 단위 0.625 ms (Core Spec Vol 4 Part E §7.8.5) */
#define ADV_FLAGS_LE_GENERAL 0x06u /* AD Flags: LE General Discoverable(bit 1) | BR/EDR Not Supported(bit 2) (CSS Part A §1.3) */
#define ADV_CHANNELS_ALL 0x07u     /* 37·38·39 */
#define ADV_MAX 31u                /* 광고·스캔 응답 데이터 상한(레거시 광고) */
#define UUID128_LEN 16
#define UUID_STR_LEN 36            /* "0593xxxx-ce51-418b-ab31-b87f0401c57d" */

/* 배열 크기 */
#define RX_Q_CAP 8
#define EV_Q_CAP 16
#define READ_MAX BLE_METRICS_MAX_LEN   /* 읽기 값 중 가장 긴 것(metrics) */
#define PCT 100u
#define TLV_RAM_BYTES 2048         /* 본딩 RAM 저장소(두 뱅크) */

typedef struct {
    uint16_t ch;
    uint8_t len;
    uint8_t data[LOG_BLE_IN_DATA_MAX];
} rx_t;
SPSC_DEFINE(ble_rx_q, rx_t, RX_Q_CAP)

/* 알림(notify) 특성: CCC 비트 자리 */
enum { N_NAV_STATUS, N_EVENT, N_F3_RESULT, N_METRICS, N_REG_CAND, N_SYNC_ACK, N_CAL_STATE, N_CAL_STAT, N_BATT, N_COUNT };
static const uint16_t k_ccc[N_COUNT] = {CH(0102), CH(0201), CH(0202), CH(0203), CH(0302),
                                        CH(0305), CH(0502), CH(0503), CH_BATT};
/* 쓰기 특성 → BLE_IN 특성 칸 */
static const struct {
    uint16_t handle, ch;
} k_wr[] = {
    {VH(0101), BLE_CH_NAV_INPUT}, {VH(0301), BLE_CH_REG_ARM}, {VH(0303), BLE_CH_REF_SYNC},
    {VH(0304), BLE_CH_REF_SELECT}, {VH(0401), BLE_CH_CONFIG},  {VH(0501), BLE_CH_CAL_CTRL},
};

static ble_rx_q_t s_rx;
static volatile hci_con_handle_t s_con = HCI_CON_HANDLE_INVALID;
static volatile uint16_t s_ccc;
static volatile uint8_t s_pair_open;
static uint64_t s_pair_until;
static uint64_t s_next_status, s_next_metrics;
static ble_svc_stats_t s_st;
static btstack_packet_callback_registration_t s_hci_cb, s_sm_cb;
static hal_flash_bank_memory_t s_mem;
static uint8_t s_mem_store[TLV_RAM_BYTES];
static btstack_tlv_flash_bank_t s_tlv;
static uint8_t s_adv[ADV_MAX], s_scan[ADV_MAX];
/* 사건 대기열(메인 루프에서만 넣고 뺀다) */
static uint8_t s_ev[EV_Q_CAP][EVENT_MAX_LEN];
static uint8_t s_ev_len[EV_Q_CAP];
static uint8_t s_ev_head, s_ev_n;
/* 감지 경로 상태를 읽어 낸 사건의 순번 */
static uint32_t s_f1_seq, s_note_seq, s_unav_seq;
/* metrics 0x07 듀티: 지난 송신 이후 서보 구간 누적 */
static uint64_t s_met_t, s_met_on_us;
static uint16_t s_cfg_h0_mm;   /* config 0x01(저장은 세션 4) */

static uint32_t pico_ms(uint64_t now) { return (uint32_t)(now / US_PER_MS); }

/* ── 받은 쓰기 링(콜백 → 메인 루프) ── */

static void rx_push(uint16_t ch, const uint8_t *d, uint16_t n) {
    static rx_t e;   /* 콜백 하나씩만 돈다(같은 문맥) */
    e.ch = ch;
    e.len = (uint8_t)(n > LOG_BLE_IN_DATA_MAX ? LOG_BLE_IN_DATA_MAX : n);
    memcpy(e.data, d, e.len);
    if (ble_rx_q_push(&s_rx, &e)) s_st.rx++;
    else s_st.rx_drop++;
}

static void rx_conn(uint8_t on) { rx_push(BLE_IN_CONN, &on, 1); }

/* ── UUID(contract.h 한 곳) ── */

static int hexv(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* CANE_CONTRACT_UUID_BASE의 xxxx를 part로 채운 128비트 UUID, 리틀 엔디언(광고 데이터 순서) */
static int uuid128_le(uint16_t part, uint8_t out[UUID128_LEN]) {
    const char *s = CANE_CONTRACT_UUID_BASE;
    if (strlen(s) != UUID_STR_LEN) return 0;
    uint8_t be[UUID128_LEN];
    int k = 0, hi = -1;
    for (int i = 0; i < UUID_STR_LEN; i++) {
        char c = s[i];
        if (c == '-') continue;
        int v;
        if (c == 'x') {
            int nib = k * 2 + (hi >= 0);   /* 바이트 2·3의 네 니블 = part */
            v = (part >> (12 - 4 * (nib - 4))) & 0xF;
        } else {
            v = hexv(c);
        }
        if (v < 0) return 0;
        if (hi < 0) {
            hi = v;
        } else {
            be[k++] = (uint8_t)(hi << 4 | v);
            hi = -1;
        }
    }
    if (k != UUID128_LEN) return 0;
    for (int i = 0; i < UUID128_LEN; i++) out[i] = be[UUID128_LEN - 1 - i];
    return 1;
}

/* ── 광고 ── */

static void adv_start(void) {
    uint8_t n = 0;
    s_adv[n++] = 2;
    s_adv[n++] = BLUETOOTH_DATA_TYPE_FLAGS;
    s_adv[n++] = ADV_FLAGS_LE_GENERAL;
    s_adv[n++] = 1 + UUID128_LEN;
    s_adv[n++] = BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS;
    if (!uuid128_le(BLE_SVC_NAVIGATION, s_adv + n)) return;
    n += UUID128_LEN;
    uint8_t m = 0;
    size_t name = strlen(P_BLE_NAME);
    if (name > ADV_MAX - 2u) name = ADV_MAX - 2u;
    s_scan[m++] = (uint8_t)(name + 1u);
    s_scan[m++] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(s_scan + m, P_BLE_NAME, name);
    m = (uint8_t)(m + name);
    bd_addr_t none = {0};
    gap_advertisements_set_params((uint16_t)(P_BLE_ADV_INT_MIN_US / ADV_UNIT_US), (uint16_t)(P_BLE_ADV_INT_MAX_US / ADV_UNIT_US),
                                  0 /* ADV_IND: 연결 가능 */, 0, none, ADV_CHANNELS_ALL, 0);
    gap_advertisements_set_data(n, s_adv);
    gap_scan_response_set_data(m, s_scan);
    gap_advertisements_enable(1);
}

/* ── config·metrics TLV ── */

/* 쓰기 검사(콜백 문맥, 상태 없음, 코덱 ble_config_check). 반환 0 또는 ATT 오류 */
static int config_check(const uint8_t *b, uint16_t n) {
    switch (ble_config_check(b, n)) {
        case BLE_CFG_OK:
            return 0;
        case BLE_CFG_ERR_LEN:
            return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        default:
            return ATT_ERROR_VALUE_NOT_ALLOWED;
    }
}

static void config_apply(const uint8_t *b, uint8_t n) {   /* config_check를 통과한 것만 링에 온다 */
    const uint8_t *v;
    uint8_t l;
    if (ble_tlv_find(b, n, BLE_CFG_POINTER, &v, &l) && l == 1) f1_nav_config_ptr(v[0] != 0);   /* 재생도 같은 해석(host/replay) */
    if (ble_tlv_find(b, n, BLE_CFG_H0, &v, &l) && l == 2) s_cfg_h0_mm = pb_get_u16(v);   /* VERIFY: h₀를 쓰는 곳·저장(세션 4) */
}

static uint16_t config_build(uint8_t *out, size_t cap) {
    ble_config_t c = {s_cfg_h0_mm, (uint8_t)(f1_nav_config_ptr_get() != 0), (uint16_t)P_VIB_CODEBOOK};
    return (uint16_t)ble_config_encode(out, cap, &c);
}

static uint16_t sat_u16(uint64_t x) { return (uint16_t)(x > UINT16_MAX ? UINT16_MAX : x); }

/* 반올림한 백분율 n/d. d = 0이면 0(호출자가 TLV를 싣지 않는다) */
static uint8_t pct(uint64_t n, uint64_t d) {
    if (!d) return 0;
    uint64_t v = (n * PCT + d / 2u) / d;
    return (uint8_t)(v > PCT ? PCT : v);
}

/* metrics TLV(§9.3, 코덱 ble_metrics_encode). 원천이 있는 항목만 싣는다:
 *   0x06·0x0E  pi_power: 기동 수·헛기동 수(측정 없이 꺼진 기동), 전원(EN)
 *   0x0C       f3_coord: 방향별 RESULT 상태 횟수(결과가 있었던 방향만)
 *   0x0D       리셋을 부팅 너머로 세려면 저장(flash_q, 세션 4)이 있어야 한다: 싣지 않음
 *   비율의 분모가 0이면(아직 STOP·WALK 틱이나 위 초음파 표본이 없음) 그 TLV를 싣지 않는다 */
static uint16_t metrics_build(uint8_t *out, size_t cap, uint64_t now, int advance) {
    ble_metrics_t m;
    memset(&m, 0, sizeof m);
    f4_pipe_stats_t fs;
    f4_pipe_get_stats(&fs);
    f4_pipe_metrics_t fm;
    f4_pipe_get_metrics(&fm);
    out_arb_ptr_stats_t ps;
    out_arb_ptr_stats(&ps);
    f1_nav_stats_t ns;
    f1_nav_get_stats(&ns);
    uint64_t tot = (uint64_t)fs.al_ok + fs.al_waited + fs.al_drop;
    m.present = (uint16_t)(1u << BLE_MET_POSE_DROP | 1u << BLE_MET_CLK_RMS | 1u << BLE_MET_F1 | 1u << BLE_MET_PI_BOOT |
                           1u << BLE_MET_SERVO_DUTY | 1u << BLE_MET_NAV_MISSED | 1u << BLE_MET_PTR_STALL |
                           1u << BLE_MET_PTR_SLIP | 1u << BLE_MET_PI_POWER | 1u << BLE_MET_PTR_DEFER);
    m.pose_drop_pm = sat_u16(tot ? (uint64_t)fs.al_drop * PERMILLE / tot : 0);   /* 0x01 자세 지연 폐기율 ‰ */
    m.clk_rms_us = (uint16_t)cv_scale_round_sat(g_core0_stats.clk_rms_us, 1.0f, 0, UINT16_MAX, 0);   /* 0x02 µs */
    if (fm.ticks) {   /* 0x03·0x05 */
        m.present |= (uint16_t)(1u << BLE_MET_NORMAL | 1u << BLE_MET_F2_UNAVAIL);
        m.normal_us_pct = pct(fm.us_normal, fm.ticks);
        m.normal_tof_pct = pct(fm.tof_normal, fm.ticks);
        m.f2_unavail_pct = pct(fm.f2_unavail, fm.ticks);
    }
    m.f2_unavail_alerts = sat_u16(f2_pipe_unavail_alerts());
    m.f1_count = sat_u16(fm.f1_on);   /* 0x04 경보 수, 끝난 경보의 평균 지속 ms */
    m.f1_mean_ms = sat_u16(fm.f1_done ? fm.f1_on_us / fm.f1_done / US_PER_MS : 0);
    uint64_t dt = now > s_met_t ? now - s_met_t : 0;
    uint64_t on = ps.ptr_on_us > s_met_on_us ? ps.ptr_on_us - s_met_on_us : 0;
    m.servo_duty_pm = sat_u16(dt ? on * PERMILLE / dt : 0);   /* 0x07 지난 송신 이후 서보 듀티 ‰ */
    if (advance) {
        s_met_t = now;
        s_met_on_us = ps.ptr_on_us;
    }
    m.nav_missed = sat_u16(ns.missed);
    m.ptr_stall = sat_u16(ps.ptr_stall);
    m.ptr_slip = sat_u16(ps.ptr_resend);
    if (fm.usu_pings) {   /* 0x0B */
        m.present |= (uint16_t)(1u << BLE_MET_USU_ECHO);
        m.usu_echo_pct = pct(fm.usu_echo, fm.usu_pings);
    }
    pi_power_stats_t pp;
    pi_power_get_stats(&pp);
    m.pi_boots = sat_u16(pp.boots);
    m.pi_false_boots = sat_u16(pp.false_boots);
    m.pi_power = pp.en;
    f3_coord_stats_t fc;
    f3_coord_get_stats(&fc);
    if (fc.dir_seen) {
        m.present |= (uint16_t)(1u << BLE_MET_F2_STATUS);
        m.f2_dir_present = fc.dir_seen;
        memcpy(m.f2_status_n, fc.status_n, sizeof m.f2_status_n);
    }
    m.ptr_defer = sat_u16(ps.ptr_deferred);
    return (uint16_t)ble_metrics_encode(out, cap, &m);
}

/* ── ATT 콜백(BTstack 문맥: background면 IRQ) ── */

static uint16_t att_read_cb(hci_con_handle_t con, uint16_t h, uint16_t off, uint8_t *buf, uint16_t bsz) {
    (void)con;
    uint8_t v[READ_MAX];
    uint16_t n = 0;
    if (h == VH_NAME) {
        size_t l = strlen(P_BLE_NAME);
        n = (uint16_t)(l > sizeof v ? sizeof v : l);
        memcpy(v, P_BLE_NAME, n);
    } else if (h == VH(0203)) {
        n = metrics_build(v, sizeof v, time_us_64(), 0);
    } else if (h == VH(0401)) {
        n = config_build(v, sizeof v);
    } else if (h == VH(0202)) {
        n = (uint16_t)f3_coord_last_result(v);   /* 측정이 없었으면 길이 0 */
    } else if (h == VH(0305)) {
        n = (uint16_t)f5_ref_sync_ack_read(v, sizeof v);   /* 마지막으로 낸 sync_ack, 아직 없으면 길이 0 */
    }
    /* cal_record(0504)·Battery: 값이 생기는 세션 4까지 길이 0 */
    return att_read_callback_handle_blob(v, n, off, buf, bsz);
}

static int att_write_cb(hci_con_handle_t con, uint16_t h, uint16_t mode, uint16_t off, uint8_t *buf, uint16_t size) {
    (void)con;
    for (int i = 0; i < N_COUNT; i++) {
        if (h != k_ccc[i]) continue;
        uint16_t v = size >= 2 ? little_endian_read_16(buf, 0) : 0;
        if (v & GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION) s_ccc = (uint16_t)(s_ccc | (1u << i));
        else s_ccc = (uint16_t)(s_ccc & ~(1u << i));
        return 0;
    }
    uint16_t ch = 0;
    for (size_t i = 0; i < sizeof k_wr / sizeof k_wr[0]; i++)
        if (k_wr[i].handle == h) ch = k_wr[i].ch;
    if (!ch) return 0;
    if (mode == ATT_TRANSACTION_MODE_CANCEL) return 0;
    if (mode != ATT_TRANSACTION_MODE_NONE) return ATT_ERROR_REQUEST_NOT_SUPPORTED;   /* 긴 쓰기 없음: ref_sync는 조각으로 */
    if (off) return ATT_ERROR_INVALID_OFFSET;
#if !CANE_CAL_SVC
    if (ch == BLE_CH_CAL_CTRL) return ATT_ERROR_REQUEST_NOT_SUPPORTED;   /* 합의표 "끔: 서비스 없음"은 표를 둘로 나눌 때 */
#endif
    if (ch == BLE_CH_CONFIG) {
        int e = config_check(buf, size);
        if (e) return e;
    }
    if (ble_ref_write_check(ch, buf, size) != BLE_CFG_OK) return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;   /* Reference 길이 */
    rx_push(ch, buf, size);
    return 0;
}

/* ── HCI·ATT·SM 사건(BTstack 문맥) ── */

static void on_packet(uint8_t type, uint16_t channel, uint8_t *pkt, uint16_t size) {
    (void)channel;
    (void)size;
    if (type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(pkt)) {
        case BTSTACK_EVENT_STATE:
            if (btstack_event_state_get_state(pkt) == HCI_STATE_WORKING) {
                s_st.ready = 1;
                adv_start();
            }
            break;
        case ATT_EVENT_CONNECTED:
            s_con = att_event_connected_get_handle(pkt);
            s_ccc = 0;
            s_st.connected = 1;
            s_st.connects++;
            rx_conn(1);
            break;
        case ATT_EVENT_DISCONNECTED:   /* 광고는 BTstack이 다시 켠다(gap_advertisements_enable 상태 유지) */
            s_con = HCI_CON_HANDLE_INVALID;
            s_ccc = 0;
            s_st.connected = 0;
            s_st.encrypted = 0;
            s_st.disconnects++;
            rx_conn(0);
            break;
        case ATT_EVENT_MTU_EXCHANGE_COMPLETE:
            s_st.mtu = att_event_mtu_exchange_complete_get_MTU(pkt);
            break;
        case HCI_EVENT_ENCRYPTION_CHANGE:
            s_st.encrypted = hci_event_encryption_change_get_encryption_enabled(pkt);
            break;
        case SM_EVENT_JUST_WORKS_REQUEST: {
            hci_con_handle_t hc = sm_event_just_works_request_get_handle(pkt);
            if (s_pair_open || !CANE_CONTRACT_PAIR_WINDOW) {
                sm_just_works_confirm(hc);
                s_st.pair_ok++;
            } else {
                sm_bonding_decline(hc);   /* 창 밖의 새 페어링은 거절 */
                s_st.pair_declined++;
            }
            break;
        }
        default:
            break;
    }
}

/* ── 사건 대기열 ── */

void ble_svc_event(const uint8_t *ev, size_t len) {
    if (!len || len > EVENT_MAX_LEN) return;
    if (s_con == HCI_CON_HANDLE_INVALID) {   /* 연결이 없으면 버린다(사건은 그때의 것) */
        s_st.ev_drop++;
        return;
    }
    if (s_ev_n == EV_Q_CAP) {   /* 가득: 가장 오래된 것을 버린다 */
        s_ev_head = (uint8_t)((s_ev_head + 1u) % EV_Q_CAP);
        s_ev_n--;
        s_st.ev_drop++;
    }
    uint8_t i = (uint8_t)((s_ev_head + s_ev_n) % EV_Q_CAP);
    memcpy(s_ev[i], ev, len);
    s_ev_len[i] = (uint8_t)len;
    s_ev_n++;
}

static void post(uint8_t code, uint64_t now, const uint8_t *content, size_t len) {
    uint8_t b[EVENT_MAX_LEN];
    size_t n = event_encode(b, code, pico_ms(now), content, len);
    ble_svc_event(b, n);
}

/* 감지 경로(f4_pipe·f2_pipe)의 상태를 읽어 바뀌면 사건으로(I7: 그 모듈은 BLE를 모른다) */
static void pull_events(uint64_t now) {
    uint8_t b[EVENT_MAX_LEN];
    f4_f1_ev_t f1;
    f4_pipe_f1_ev(&f1);
    if (f1.seq != s_f1_seq) {
        s_f1_seq = f1.seq;
        if (f1.active) ble_svc_event(b, event_encode_f1_on(b, pico_ms(now), f1.x_mm, f1.ch_bits));
        else post(EVT_F1_OFF, now, 0, 0);
    }
    f2_note_t nt;
    if (f2_pipe_last_note(&nt) && nt.seq != s_note_seq) {
        s_note_seq = nt.seq;
        ble_svc_event(b, event_encode_f2_preview(b, pico_ms(now), nt.kind,   /* 1 상승, 2 하강, 3 낙차 */
                                                 (uint16_t)cv_scale_round_sat(nt.x_e, MM_PER_M, 0, UINT16_MAX, 0),
                                                 (int16_t)cv_scale_round_sat(nt.depth, MM_PER_M, INT16_MIN, INT16_MAX, 0)));
    }
    uint32_t us;
    uint8_t un;
    f2_pipe_unavail_ev(&us, &un);
    if (us != s_unav_seq) {
        s_unav_seq = us;
        post(un ? EVT_F2_UNAVAIL : EVT_F2_AVAIL, now, 0, 0);
    }
}

/* 받은 것 처리(메인 루프): BLE_IN 레코드 → 모듈.
 * 레코드 시각과 처리 시각은 이 루프의 시각 now다(받은 순간이 아니라). 틱은 루프 맨 앞에서 명목 시각 ≤ now까지 돌았으므로,
 * 재생이 "입력 레코드 t 앞에서 틱 ≤ t"라는 규칙 하나로 같은 틱에 같은 nav_input을 보게 된다(§12.3). */
static void rx_drain(uint64_t now) {
    static rx_t e;
    while (ble_rx_q_pop(&s_rx, &e)) {
        uint8_t p[LOG_PAYLOAD_MAX];
        size_t n = log_ble_in_payload(p, e.ch, e.data, e.len);
        rec_put(now, LK_BLE_IN, p, n);
        switch (e.ch) {
            case BLE_IN_CONN:
                f1_nav_conn(e.data[0], now);
                if (e.data[0]) {   /* 막 연결된 폰에 지금 모드, 아직 COLD면 HINT 1(잠시 멈춰 주세요) */
                    uint8_t b[EVENT_MAX_LEN];
                    ble_svc_event(b, event_encode_mode(b, pico_ms(now), (uint8_t)mode_mgr_mode()));
                    if (f4_pipe_cold()) ble_svc_event(b, event_encode_hint(b, pico_ms(now), HINT_COLD));
                } else {
                    s_ev_n = 0;
                }
                f5_ref_conn(e.data[0], now);
                break;
            case BLE_CH_NAV_INPUT:
                f1_nav_rx(e.data, e.len, now);
                break;
            case BLE_CH_CONFIG:
                config_apply(e.data, e.len);
                break;
            case BLE_CH_REG_ARM:
            case BLE_CH_REF_SYNC:
            case BLE_CH_REF_SELECT:
                f5_ref_rx(e.ch, e.data, e.len, now);   /* 재생도 같은 처리(host/replay do_ble_in) */
                break;
            default:   /* Calibration: 기록만(세션 4) */
                break;
        }
    }
}

static int can_notify(int which) { return s_con != HCI_CON_HANDLE_INVALID && (s_ccc & (1u << which)); }

static void notify(int which, uint16_t handle, const uint8_t *v, uint16_t n) {
    if (!can_notify(which)) return;
    if (att_server_notify(s_con, handle, v, n) != ERROR_CODE_SUCCESS) s_st.notify_fail++;
}

/* ── 공개 함수 ── */

int ble_svc_init(uint64_t now) {
    memset(&s_st, 0, sizeof s_st);
    if (cyw43_arch_init()) return 0;   /* 안에서 btstack_cyw43_init이 플래시 뱅크 TLV를 단다(쓰기는 flash_guard가 막음) */
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    /* 본딩 저장소를 RAM으로(규칙 12): 전원을 끄면 사라진다 */
    const hal_flash_bank_t *hb = hal_flash_bank_memory_init_instance(&s_mem, s_mem_store, sizeof s_mem_store);
    const btstack_tlv_t *tlv = btstack_tlv_flash_bank_init_instance(&s_tlv, hb, &s_mem);
    btstack_tlv_set_instance(tlv, &s_tlv);
    le_device_db_tlv_configure(tlv, &s_tlv);
    l2cap_init();
    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING);
    att_server_init(profile_data, att_read_cb, att_write_cb);
    s_hci_cb.callback = &on_packet;
    hci_add_event_handler(&s_hci_cb);
    s_sm_cb.callback = &on_packet;
    sm_add_event_handler(&s_sm_cb);
    att_server_register_packet_handler(on_packet);
    hci_power_control(HCI_POWER_ON);
    async_context_release_lock(ctx);
    s_next_status = now + (uint64_t)P_BLE_PERIODS_NAV_STATUS_US;
    s_next_metrics = now + (uint64_t)P_BLE_PERIODS_METRICS_US;
    s_met_t = now;
    return 1;
}

void ble_svc_poll(uint64_t now) {
#if !CANE_BLE_BACKGROUND
    cyw43_arch_poll();   /* BTstack 콜백이 여기서 돈다 */
#endif
    if (s_pair_open && now >= s_pair_until) s_pair_open = 0;
    rx_drain(now);
    pull_events(now);
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    while (s_ev_n && can_notify(N_EVENT)) {
        if (att_server_notify(s_con, VH(0201), s_ev[s_ev_head], s_ev_len[s_ev_head]) != ERROR_CODE_SUCCESS) {
            s_st.notify_fail++;
            break;   /* 버퍼가 차면 다음 바퀴 */
        }
        s_ev_head = (uint8_t)((s_ev_head + 1u) % EV_Q_CAP);
        s_ev_n--;
        s_st.ev_sent++;
    }
    if (now >= s_next_status) {
        s_next_status += (uint64_t)P_BLE_PERIODS_NAV_STATUS_US;
        if (s_next_status <= now) s_next_status = now + (uint64_t)P_BLE_PERIODS_NAV_STATUS_US;
        uint8_t b[NAV_STATUS_LEN];
        size_t n = f1_nav_status(b);
        notify(N_NAV_STATUS, VH(0102), b, (uint16_t)n);
    }
    if (now >= s_next_metrics) {
        s_next_metrics += (uint64_t)P_BLE_PERIODS_METRICS_US;
        if (s_next_metrics <= now) s_next_metrics = now + (uint64_t)P_BLE_PERIODS_METRICS_US;
        uint8_t b[READ_MAX];
        uint16_t n = metrics_build(b, sizeof b, now, 1);
        notify(N_METRICS, VH(0203), b, n);
    }
    async_context_release_lock(ctx);
}

void ble_svc_pair_window(uint64_t now) {
    s_pair_until = now + (uint64_t)P_SYS_PAIR_HOLD_WINDOW_US;
    s_pair_open = 1;
    uint8_t b[EVENT_MAX_LEN];
    ble_svc_event(b, event_encode_hint(b, pico_ms(now), HINT_PAIR_WINDOW));   /* CANE_CONTRACT_HINT가 0이면 길이 0 */
}

int ble_svc_connected(void) { return s_con != HCI_CON_HANDLE_INVALID; }

void ble_svc_get_stats(ble_svc_stats_t *out) { *out = s_st; }

static void notify_locked(int which, uint16_t handle, const uint8_t *v, size_t len) {
    if (s_con == HCI_CON_HANDLE_INVALID) return;
    async_context_t *ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    notify(which, handle, v, (uint16_t)len);
    async_context_release_lock(ctx);
}

void ble_svc_f3_result(const uint8_t *v, size_t len) { notify_locked(N_F3_RESULT, VH(0202), v, len); }

void ble_svc_reg_candidate(const uint8_t *v, size_t len) { notify_locked(N_REG_CAND, VH(0302), v, len); }

void ble_svc_sync_ack(const uint8_t *v, size_t len) { notify_locked(N_SYNC_ACK, VH(0305), v, len); }
