/* 택트 버튼 하나 (명세 §5.2, SYS.BTN_PIN GP6). 디바운스 SYS.BTN_DEBOUNCE, BTN 레코드(버튼 0, 눌림 1 · 뗌 0).
 * 레코드 시각 = 바뀐 값을 받아들인(디바운스 끝) 루프 시각. 재생은 이 시각으로 눌림 길이를 다시 재고, 같은 루프의 다른
 * 입력 레코드와 같은 자리에서 모드 사건을 낸다(명세 §12.3).
 * 짧게(< SYS.BTN_SHORT_MAX) = 측정(mode_mgr MDE_BTN_SHORT). 길게(SYS.PAIR_HOLD.hold 동안 누르고 있음) = 페어링 창(ble_svc),
 * 눌린 채 hold가 차는 순간 한 번. 길게는 재생 입력이 아니다(페어링은 판정 모듈에 닿지 않는다).
 * 극성: 내부 풀업 + 접지 쪽 스위치(누르면 0)로 가정한다(VERIFY: 회로). */
#ifndef CANE_DRV_BUTTON_H
#define CANE_DRV_BUTTON_H

#include <stdint.h>

enum { BTN_EV_NONE = 0, BTN_EV_SHORT = 1, BTN_EV_LONG = 2 };

void button_init(void);
/* BTN_EV_*: 뗌을 받아들인 순간 눌림이 SYS.BTN_SHORT_MAX보다 짧았으면 BTN_EV_SHORT, 눌린 채 SYS.PAIR_HOLD.hold가 차면 BTN_EV_LONG */
int button_poll(uint64_t now_us);

#endif
