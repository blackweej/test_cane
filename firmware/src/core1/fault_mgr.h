/* fault_mgr — 고장 모음과 알림 (명세 §6.8, FAULT 코드 §9.4). 코어1.
 * 고장이 서면 out_arb에 HP_FAULT(세 채널 무효는 HP_BOTH_INVALID)를 요청하고 EVT 레코드(출처 15 [제안])를 남긴다.
 * 고장이 서면 BLE 사건 0x20(ble_svc, 연결이 없으면 버린다)도 보낸다. 알림을 끄는 설정은 없다(규칙 10). */
#ifndef CANE_CORE1_FAULT_MGR_H
#define CANE_CORE1_FAULT_MGR_H

#include <stdint.h>

#include "events.h"   /* FAULT_* 코드(§9.4, 앱 계약) */
#include "f1_alarm.h"

#define EVT_SRC_FAULT 15   /* EVT 출처 [제안]: 고장 코드(인자), 새 상태 1 섬 · 0 풀림 */

/* 부팅 때 한 번: 필수 키가 null이면 FAULT(PARAM_MISSING) (STILL.TH, 규칙 3) */
void fault_mgr_init(uint64_t now);
void fault_raise(uint8_t code, uint64_t now);
void fault_clear(uint8_t code, uint64_t now);
int fault_active(uint8_t code);
/* f1 채널 무효 전이(f1h_tick)를 고장 코드로 */
void fault_mgr_health(const f1_health_ev_t *ev, uint64_t now);

#endif
