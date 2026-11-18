#include "rec.h"

#include <string.h>

#include "log_frame.h"
#include "params.h"
#if CANE_LOG_USB
#include "tusb.h"
#endif

#if CANE_LOG_USB
#define REC_BUF_LEN ((uint32_t)P_SYS_LOG_BUF_BYTES)
#else
#define REC_BUF_LEN 1024u  /* CANE_LOG=off: 버퍼를 쓰지 않는다(배열 크기만) */
#endif
_Static_assert((REC_BUF_LEN & (REC_BUF_LEN - 1u)) == 0, "SYS.LOG_BUF는 2의 거듭제곱 바이트");
#define REC_RESERVE ((uint32_t)(P_SYS_LOG_EVT_RESERVE_FRAC * (float)REC_BUF_LEN))

#if CANE_LOG_USB
static uint8_t s_buf[REC_BUF_LEN];
#endif
static uint32_t s_head, s_tail;  /* 쓰기·읽기 위치(단조 증가). 메인 루프 하나에서만 쓴다 */
static rec_stats_t s_st;
static volatile uint8_t s_connected, s_connect_event;

void rec_init(void) {
    s_head = s_tail = 0;
    memset(&s_st, 0, sizeof s_st);
    s_st.free_min = REC_BUF_LEN;
}

#if CANE_LOG_USB
static uint32_t rec_free(void) { return REC_BUF_LEN - (s_head - s_tail); }
#endif

static int put_frame(uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len, uint32_t keep_free) {
#if !CANE_LOG_USB
    (void)t_us; (void)kind; (void)payload; (void)len; (void)keep_free;
    return 1;  /* CANE_LOG=off: 기록 경로가 없다. 버림으로 세지 않는다 */
#else
    uint8_t f[LOG_FRAME_MAX];
    size_t n = log_frame_encode(f, t_us, kind, payload, len);
    if (n == 0) return 0;
    uint32_t fr = rec_free();
    if (fr < n + keep_free) return 0;
    uint32_t pos = s_head & (REC_BUF_LEN - 1u);
    uint32_t first = REC_BUF_LEN - pos < n ? REC_BUF_LEN - pos : (uint32_t)n;
    memcpy(s_buf + pos, f, first);
    memcpy(s_buf, f + first, n - first);
    s_head += (uint32_t)n;
    fr = rec_free();
    if (fr < s_st.free_min) s_st.free_min = fr;
    return 1;
#endif
}

/* 포트가 닫혀 있으면 1(넣지 않고 unconn만 센다). CANE_LOG=off에는 포트가 없다 */
static int skip_unconnected(void) {
#if CANE_LOG_USB
    if (!s_connected) {
        s_st.unconn++;
        return 1;
    }
#endif
    return 0;
}

int rec_put(uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len) {
    if (skip_unconnected()) return 0;
    int ok = put_frame(t_us, kind, payload, len, 0);
    if (ok) s_st.other_put++;
    else s_st.other_drop++;
    return ok;
}

int rec_put_imu(uint64_t t_us, const uint8_t *payload, size_t len) {
    if (skip_unconnected()) return 0;
    int ok = put_frame(t_us, LK_IMU, payload, len, REC_RESERVE);
    if (ok) s_st.imu_put++;
    else s_st.imu_drop++;
    return ok;
}

void rec_pump(void) {
#if CANE_LOG_USB
    tud_task();
    int conn = tud_cdc_connected();
    if (conn != s_connected) {
        /* 열림·닫힘 모두: 보내지 못한 나머지를 버린다. 다음 연결의 기록은 그 연결 뒤의 레코드로만 시작한다 */
        s_tail = s_head;
        if (conn) {
            s_connect_event = 1;
            s_st.usb_connects++;
            s_st.free_min = REC_BUF_LEN;
        }
    }
    s_connected = (uint8_t)conn;
    if (!conn) return;
    uint32_t moved = 0;
    while (s_head != s_tail) {
        uint32_t avail = tud_cdc_write_available();
        if (!avail) break;
        uint32_t pos = s_tail & (REC_BUF_LEN - 1u);
        uint32_t len = s_head - s_tail;
        if (len > REC_BUF_LEN - pos) len = REC_BUF_LEN - pos;
        if (len > avail) len = avail;
        uint32_t w = tud_cdc_write(s_buf + pos, len);
        if (!w) break;
        s_tail += w;
        moved += w;
    }
    if (moved) {
        tud_cdc_write_flush();
        s_st.bytes_out += moved;
    }
#endif
}

int rec_host_connected(void) { return s_connected; }

int rec_take_connect_event(void) {
    int e = s_connect_event;
    s_connect_event = 0;
    return e;
}

void rec_get_stats(rec_stats_t *out) { *out = s_st; }
