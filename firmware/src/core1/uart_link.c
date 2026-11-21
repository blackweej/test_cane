/* uart_link (명세 §9.2). 설명은 uart_link.h. 코어1. */
#include "uart_link.h"

#include <string.h>

#include "f3_coord.h"
#include "log_frame.h"
#include "params.h"
#include "pi_hw.h"
#include "pi_power.h"
#include "proto_bytes.h"
#include "rec.h"
#include "uart_frame.h"

#define MAGIC0 0xA5u
#define MAGIC1 0x5Au
#define LEN_LO 4
#define LEN_HI 5
#define TXQ 4                 /* 보낼 칸(배열 크기): 측정 하나에 CAPTURE_REQ·POSES·RETRY·ABORT·HALT 중 많아야 둘이 겹친다 */
#define TX_PAYLOAD_MAX POSES_MAX_LEN   /* Pico가 보내는 가장 긴 페이로드(POSES 62 B) */
#define RX_CHUNK 64           /* 한 루프에 읽는 바이트 상한(배열 크기, 루프 공정성) */

typedef struct {
    uint8_t type, len, seq, tries;
    uint8_t p[TX_PAYLOAD_MAX];
} txe_t;

static txe_t s_q[TXQ];
static uint8_t s_qh, s_qn, s_wait;   /* s_wait = 머리 프레임이 ACK를 기다림 */
static uint64_t s_deadline;
static uint8_t s_tx_seq;
static uint8_t s_buf[UART_FRAME_MAX];
static uint32_t s_n;
static uint8_t s_in_frame;
static uint8_t s_have_rx;
static uint8_t s_rx_seq;
static uint16_t s_rx_crc;
static uart_link_stats_t s_st;

static void tx_raw(uint8_t type, uint8_t seq, const uint8_t *p, size_t n) {
    uint8_t f[UART_HEADER_LEN + TX_PAYLOAD_MAX + UART_CRC_LEN];
    size_t k = uart_frame_encode(f, sizeof f, type, seq, p, n);
    if (k) pi_hw_uart_write(f, k);
}

static void tx_head(uint64_t now) {
    txe_t *e = &s_q[s_qh];
    tx_raw(e->type, e->seq, e->p, e->len);
    e->tries++;
    s_wait = 1;
    s_deadline = now + (uint64_t)P_UART_LINK_ACK_TIMEOUT_US;
    s_st.tx_frames++;
}

static void pop_head(void) {
    s_qh = (uint8_t)((s_qh + 1u) % TXQ);
    s_qn--;
    s_wait = 0;
}

static void kick(uint64_t now) {
    if (!s_wait && s_qn) tx_head(now);
}

int uart_link_send(uint8_t type, const uint8_t *payload, size_t len, uint64_t now) {
    if (s_qn == TXQ || len > TX_PAYLOAD_MAX) {
        s_st.tx_full++;
        return 0;
    }
    txe_t *e = &s_q[(s_qh + s_qn) % TXQ];
    e->type = type;
    e->len = (uint8_t)len;
    e->seq = s_tx_seq++;
    e->tries = 0;
    if (len) memcpy(e->p, payload, len);
    s_qn++;
    kick(now);
    return 1;
}

void uart_link_reset(void) {
    s_qn = 0;
    s_wait = 0;
    s_have_rx = 0;
    s_in_frame = 0;
    s_n = 0;
}

void uart_link_init(void) {
    memset(&s_st, 0, sizeof s_st);
    s_qh = s_qn = s_wait = 0;
    s_tx_seq = 0;
    uart_link_reset();
}

static void on_frame(const uint8_t *f, size_t n, uint64_t now) {
    uint8_t type, seq;
    const uint8_t *p;
    size_t pl;
    if (uart_frame_decode(f, n, &type, &seq, &p, &pl) != UF_OK) {
        s_st.rx_crc++;
        return;
    }
    s_st.rx_frames++;
    if (type == UT_ACK) {
        s_st.acks++;
        if (s_wait && seq == s_q[s_qh].seq) {
            pop_head();
            kick(now);
        }
        return;
    }
    tx_raw(UT_ACK, seq, 0, 0);
    uint16_t crc = pb_get_u16(f + n - UART_CRC_LEN);
    if (s_have_rx && seq == s_rx_seq && crc == s_rx_crc) {
        s_st.rx_dup++;
        return;
    }
    s_have_rx = 1;
    s_rx_seq = seq;
    s_rx_crc = crc;
    switch (type) {
        case UT_READY: {
            ready_t r;
            if (ready_decode(p, pl, &r) == UF_OK) pi_power_on_ready(&r, now);
            else s_st.rx_unknown++;
            break;
        }
        case UT_RESULT:
        case UT_FAIL:
        case UT_CAPTURE_DONE:
            f3_coord_frame(type, p, pl, now);
            break;
        case UT_PONG:
            break;
        default:
            s_st.rx_unknown++;
            break;
    }
}

static void rx_byte(uint8_t b, uint64_t now) {
    if (!s_in_frame) {
        if (b != MAGIC0) {
            s_st.rx_junk++;
            return;
        }
        s_in_frame = 1;
        s_n = 0;
    }
    s_buf[s_n++] = b;
    if (s_n == 2 && b != MAGIC1) {
        s_in_frame = 0;
        s_st.rx_junk += 2u;
        return;
    }
    if (s_n < UART_HEADER_LEN) return;
    uint32_t plen = (uint32_t)s_buf[LEN_LO] | ((uint32_t)s_buf[LEN_HI] << 8);
    if (plen > P_UART_LINK_PAYLOAD_MAX) {
        s_in_frame = 0;
        s_st.rx_junk += s_n;
        return;
    }
    if (s_n == UART_HEADER_LEN + plen + UART_CRC_LEN) {
        s_in_frame = 0;
        on_frame(s_buf, s_n, now);
    }
}

void uart_link_poll(uint64_t now) {
    uint8_t b[RX_CHUNK];
    size_t n = pi_hw_uart_read(b, sizeof b);
    if (!n) return;
    s_st.rx_bytes += (uint32_t)n;
    rec_put(now, LK_UART_IN, b, n);   /* 재생 입력: 이 루프 시각에 이 바이트(§12.3) */
    for (size_t i = 0; i < n; i++) rx_byte(b[i], now);
}

void uart_link_tick(uint64_t t_tick) {
    if (!s_wait || t_tick < s_deadline) return;
    txe_t *e = &s_q[s_qh];
    if (e->tries <= (uint8_t)P_UART_LINK_RETRIES) {
        s_st.tx_resend++;
        tx_head(t_tick);
        return;
    }
    uint8_t type = e->type;
    s_st.tx_fail++;
    pop_head();
    f3_coord_link_fail(type, t_tick);
    kick(t_tick);
}

void uart_link_get_stats(uart_link_stats_t *out) { *out = s_st; }
