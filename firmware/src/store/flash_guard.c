/* flash_guard — flash_safe_execute를 막는다 (CLAUDE.md 규칙 12, I11).
 * 플래시 쓰기는 정책 대기열(store/flash_q.c, 세션 4) 하나로만 한다. flash_safe_execute는 다른 코어를 multicore lockout으로
 * 멈추게 하는데, 코어0(IMU)은 멈추면 안 된다. 코어0은 SRAM에서만 돌므로(규칙 5) flash_q는 lockout 없이 쓴다.
 * pico-sdk 2.3.1 pico_flash/flash.c: get_flash_safety_helper는 약한 정의이고(60–62행, 헤더 pico/flash.h 30행 "the user can provide
 * their own mechanism by providing a strong definition"), NULL이면 flash_safe_execute가 아무것도 하지 않고 PICO_ERROR_NOT_PERMITTED를
 * 돌려준다(74–77행). 이것을 쓰는 곳은 BTstack 본딩 저장소(pico_btstack/btstack_flash_bank.c)뿐이고, ble_svc가 RAM 저장소로 바꿔 단다. */
#include "pico/flash.h"

flash_safety_helper_t *get_flash_safety_helper(void) { return 0; }
