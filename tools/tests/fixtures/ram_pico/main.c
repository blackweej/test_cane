/* check_ram 시험 자료. core0_ok는 RAM 함수만, core0_bad는 플래시 함수를 부른다. */
#include "pico/stdlib.h"

static int __noinline flash_helper(int x) { return x * 3 + 1; }
int __noinline __not_in_flash_func(ram_helper)(int x) { return x + 1; }
int __noinline __not_in_flash_func(core0_ok)(int x) { return ram_helper(x) * 2; }
int __noinline __not_in_flash_func(core0_bad)(int x) { return flash_helper(x) + 1; }

volatile int sink;
int main(void) {
    for (int i = 0;; i++) sink = core0_ok(i) + core0_bad(i);
}
