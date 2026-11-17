/* 택트 버튼 하나 (명세 §5.2, SYS.BTN_PIN GP6). 디바운스 SYS.BTN_DEBOUNCE, BTN 레코드(버튼 0, 눌림 1 · 뗌 0).
 * 극성: 내부 풀업 + 접지 쪽 스위치(누르면 0)로 가정한다(VERIFY: 회로). 짧게·길게 해석은 S3(mode_mgr), S4(페어링). */
#ifndef CANE_DRV_BUTTON_H
#define CANE_DRV_BUTTON_H

#include <stdint.h>

void button_init(void);
void button_poll(uint64_t now_us);

#endif
