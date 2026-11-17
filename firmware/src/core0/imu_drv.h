/* imu_drv (명세 §4.1) — ISM330DHCX, SPI, FIFO 배치, INT1 워터마크.
 * imu_drv_boot_init()은 코어0 루프 진입 전 부팅 때 한 번(플래시 코드, ST 드라이버·SDK 사용 가능).
 * imu_drv_poll()은 코어0 RAM 루프에서 돈다(레지스터 직접 접근, 규칙 5). */
#ifndef CANE_CORE0_IMU_DRV_H
#define CANE_CORE0_IMU_DRV_H

#include <stdint.h>

/* 반환 1 = WHO_AM_I 일치·설정 완료 */
int imu_drv_boot_init(void);
/* INT1이 섰거나 워터마크 시간이 지났으면 FIFO를 비운다. 표본마다 clock_map·att_prop·로그 큐로 보낸다. */
void imu_drv_poll(uint64_t now_us);

#endif
