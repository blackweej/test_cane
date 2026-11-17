/* 로그 기록 (명세 §10). 코어1 전용. 레코드를 프레임(A5 5A | 레코드 | crc16)으로 만들어 SYS.LOG_BUF 바이트 링에 넣고
 * USB CDC로 내보낸다(CANE_LOG=usb). 버퍼가 차면 IMU 레코드를 먼저 버린다(§10.3):
 * IMU 레코드는 여유가 SYS.LOG_EVT_RESERVE를 넘을 때만 넣고, 그 밖의 레코드는 프레임이 들어갈 자리만 있으면 넣는다.
 * 레코드는 통째로 넣거나 통째로 버린다(반쪽 프레임이 없어 버림이 CRC 오류로 보이지 않는다). */
#ifndef CANE_LOG_REC_H
#define CANE_LOG_REC_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t imu_put, imu_drop, other_put, other_drop;
    uint32_t bytes_out, usb_connects;
    uint32_t free_min;
} rec_stats_t;

void rec_init(void);
/* IMU가 아닌 레코드 */
int rec_put(uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len);
/* IMU 레코드(먼저 버림) */
int rec_put_imu(uint64_t t_us, const uint8_t *payload, size_t len);
/* USB 처리(tud_task)와 링 → CDC. 메인 루프에서 자주 부른다 */
void rec_pump(void);
/* 호스트가 포트를 열었는가(DTR) */
int rec_host_connected(void);
/* 포트가 새로 열린 뒤 한 번 1을 돌려준다(그때 CFG를 다시 낸다) */
int rec_take_connect_event(void);
void rec_get_stats(rec_stats_t *out);

#endif
