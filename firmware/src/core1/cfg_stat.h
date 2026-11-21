/* 부팅 CFG 레코드와 1 s 통계 TEXT (명세 §10.2 CFG, §10.3 "버린 수를 1 s마다 TEXT로"). 코어1.
 * CFG는 부팅 때와 호스트가 포트를 열 때마다 낸다(늦게 붙은 기록기도 형식 버전을 받도록).
 * TEXT "S1STAT ..." 한 줄: key=value 누적값(빠진 줄이 있어도 다음 줄로 차이를 구할 수 있게). 호스트 host/s1/analyze.py가 읽는다. */
#ifndef CANE_CORE1_CFG_STAT_H
#define CANE_CORE1_CFG_STAT_H

#include <stdint.h>

void cfg_emit(uint64_t now_us);
void stat_tick(uint64_t now_us);
/* 부팅 때 한 번: 각 장치 초기화 결과를 보관하고 TEXT "S1INIT ..."를 낸다 */
void stat_init_report(uint64_t now_us, int imu_ok, uint32_t whoami, int tof_ok, uint32_t tof_status, int us_ok, int ptr_ok,
                      int ble_ok);
/* 보관한 초기화 결과를 다시 낸다(포트가 열릴 때. 부팅 때의 줄은 포트가 닫혀 있어 남지 않는다) */
void stat_init_emit(uint64_t now_us);

#endif
