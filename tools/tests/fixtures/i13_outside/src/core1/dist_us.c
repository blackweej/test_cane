/* 깨뜨리는 시험 자료(I13): us_seq 밖에서 아래 초음파 트리거 핀을 쓴다 */
#include "params.h"
void bad(void) { gpio_put(P_US_PINS_IO_GPIO, 1); }
