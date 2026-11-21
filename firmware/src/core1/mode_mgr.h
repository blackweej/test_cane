/* mode_mgr — 시스템 모드의 유일한 작성자(명세 §5.2, I5). 전이 규칙은 algo/mode_rules.c. 코어1.
 * 다른 모듈은 mode_mgr_event로 사건을 보내고 mode_mgr_mode로 읽기만 한다. */
#ifndef CANE_CORE1_MODE_MGR_H
#define CANE_CORE1_MODE_MGR_H

#include <stdint.h>

#include "mode_rules.h"

void mode_mgr_init(uint64_t now);
/* MDE_* 사건 */
void mode_mgr_event(int ev, uint64_t now);
/* 20 ms 틱: 시간 조건 */
void mode_mgr_tick(uint64_t now);
int mode_mgr_mode(void);

#endif
