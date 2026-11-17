/* algo 공통 단언. algo는 pico-sdk를 포함하지 않으므로(규칙 13) 단언 구현은 빌드가 정한다.
 * 기본(호스트)은 C 표준 assert. 시험은 -DALGO_ASSERT=... 로 바꿔 끼워 단언 실패를 센다.
 * 펌웨어 빌드(CANE_FW)는 RAM에 있는 처리기 cane_algo_assert_fail()을 부른다(firmware/src/shared/fw_assert.c).
 * 표준 assert의 __assert_func는 플래시에 있어 코어0에서 부를 수 없기 때문이다(규칙 5). */
#ifndef CANE_ALGO_ASSERT_H
#define CANE_ALGO_ASSERT_H

#ifndef ALGO_ASSERT
#if defined(CANE_FW)
void cane_algo_assert_fail(int line);
#define ALGO_ASSERT(cond) do { if (!(cond)) cane_algo_assert_fail(__LINE__); } while (0)
#else
#include <assert.h>
#define ALGO_ASSERT(cond) assert(cond)
#endif
#endif

#endif
