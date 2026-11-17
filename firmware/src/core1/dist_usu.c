/* dist_usu (명세 §5.6) — 위 초음파 HC-SR04P (Trig GP28 / Echo GP9). 레코드 시각 = 위 트리거 시각.
 * 무에코는 고장이 아니라 "앞이 비어 있음"이다(규칙 17). 무응답(USU.ALIVE_T) 표시만 남기고 판정(USU.DEAD_N, FAULT 0x0C)은 S3.
 * I7: Pi·폰 상태 헤더를 포함하지 않는다. */
#include "dist_us.h"

#include "log_frame.h"
#include "rec.h"

void dist_usu_log(const us_frame_t *f) {
    us_sample_t s = us_up_sample(&f->up, 0);
    uint8_t p[LOG_US_PAYLOAD_LEN];
    size_t n = log_us_payload(p, LOG_US_CH_UP, s.t_tx, s.t_rx, s.r_mm, s.status);
    rec_put(f->up.t_trig, LK_US, p, n);
}
