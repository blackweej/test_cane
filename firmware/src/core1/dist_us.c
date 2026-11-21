/* dist_us (명세 §5.6) — 아래 초음파. 레코드 시각 = 트리거(= DEN 펄스) 시각 t0. */
#include "dist_us.h"

#include "log_frame.h"
#include "rec.h"

void dist_us_log(uint64_t t_trig, const us_sample_t *s) {
    uint8_t p[LOG_US_PAYLOAD_LEN];
    size_t n = log_us_payload(p, LOG_US_CH_DOWN, s->t_tx, s->t_rx, s->r_mm, s->status);
    rec_put(t_trig, LK_US, p, n);
}
