/* 로그 기록 (명세 §10). 코어1 전용. 레코드를 프레임(A5 5A | 레코드 | crc16)으로 만들어 SYS.LOG_BUF 바이트 링에 넣고
 * USB CDC로 내보낸다(CANE_LOG=usb). 버퍼가 차면 IMU 레코드를 먼저 버린다(§10.3):
 * IMU 레코드는 여유가 SYS.LOG_EVT_RESERVE를 넘을 때만 넣고, 그 밖의 레코드는 프레임이 들어갈 자리만 있으면 넣는다.
 * 레코드는 통째로 넣거나 통째로 버린다(반쪽 프레임이 없어 버림이 CRC 오류로 보이지 않는다).
 * 호스트가 포트를 열지 않은 동안에는 버퍼에 넣지 않는다(unconn으로만 센다). 넣어 두면 포트를 여는 순간 부팅 직후의
 * 묵은 레코드가 먼저 나가 기록에 가짜 공백이 생긴다(S1 기동 2026-11-17: 늦게 붙인 기록에서 공백 8–907 s).
 * 그래서 imu_drop·other_drop은 포트가 열린 동안 버퍼가 차서 버린 수만 뜻한다. */
#ifndef CANE_LOG_REC_H
#define CANE_LOG_REC_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t imu_put, imu_drop, other_put, other_drop;
    uint32_t bytes_out, usb_connects;
    uint32_t free_min;   /* 마지막으로 포트가 열린 뒤의 최소 여유 */
    uint32_t unconn;     /* 포트가 닫혀 있어 넣지 않은 레코드 수 */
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
/* 포트가 새로 열린 뒤 한 번 1을 돌려준다(그때 CFG와 S1INIT를 다시 낸다) */
int rec_take_connect_event(void);
void rec_get_stats(rec_stats_t *out);

#endif
