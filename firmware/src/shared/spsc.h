/* 단일 생산자·단일 소비자 링 (명세 §3.2). SRAM, 칸 수 2의 거듭제곱, head/tail u32, 장벽 dmb.
 * pico_util의 queue_t는 플래시 함수라 쓰지 않는다. 함수는 모두 always_inline이라 부르는 쪽(코어0이면 RAM 함수)에 들어간다.
 *   SPSC_DEFINE(이름, 항목 형, 칸 수) → 이름_t, 이름_push(), 이름_pop(), 이름_count()
 * push는 생산자 하나, pop은 소비자 하나만 부른다. 가득 차면 push가 0을 돌려준다(덮어쓰지 않는다).
 * 항목 복사는 volatile 바이트 반복문이다: 큰 구조체 대입은 컴파일러가 memcpy(플래시) 호출로 바꿔 코어0 규칙을 깨므로(check_ram). */
#ifndef CANE_SHARED_SPSC_H
#define CANE_SHARED_SPSC_H

#include <stdint.h>

#include "fw_time.h"

static inline __attribute__((always_inline)) void spsc_copy_(void *dst, const void *src, uint32_t n) {
    volatile unsigned char *d = (volatile unsigned char *)dst;
    const volatile unsigned char *s = (const volatile unsigned char *)src;
    for (uint32_t i = 0; i < n; i++) d[i] = s[i];
}

#define SPSC_DEFINE(name, type, cap)                                                                         \
    _Static_assert(((cap) & ((cap) - 1)) == 0 && (cap) > 1, #name ": 칸 수는 2의 거듭제곱");                  \
    typedef struct {                                                                                         \
        volatile uint32_t head; /* 생산자만 쓴다 */                                                          \
        volatile uint32_t tail; /* 소비자만 쓴다 */                                                          \
        type buf[cap];                                                                                       \
    } name##_t;                                                                                              \
    static inline __attribute__((always_inline)) int name##_push(name##_t *r, const type *v) {               \
        uint32_t h = r->head;                                                                                \
        if (h - r->tail >= (uint32_t)(cap)) return 0;                                                        \
        spsc_copy_(&r->buf[h & ((cap) - 1u)], v, (uint32_t)sizeof(type));                                    \
        fw_dmb();                                                                                            \
        r->head = h + 1u;                                                                                    \
        return 1;                                                                                            \
    }                                                                                                        \
    static inline __attribute__((always_inline)) int name##_pop(name##_t *r, type *v) {                      \
        uint32_t t = r->tail;                                                                                \
        if (r->head == t) return 0;                                                                          \
        fw_dmb();                                                                                            \
        spsc_copy_(v, &r->buf[t & ((cap) - 1u)], (uint32_t)sizeof(type));                                    \
        fw_dmb();                                                                                            \
        r->tail = t + 1u;                                                                                    \
        return 1;                                                                                            \
    }                                                                                                        \
    static inline __attribute__((always_inline)) uint32_t name##_count(const name##_t *r) {                  \
        return r->head - r->tail;                                                                            \
    }

#endif
