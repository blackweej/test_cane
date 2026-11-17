#ifndef CANE_CORE0_MAIN_H
#define CANE_CORE0_MAIN_H

#include "pico.h"

/* 코어0 루프. 돌아오지 않는다. */
void core0_loop(void) __attribute__((noreturn));

#endif
