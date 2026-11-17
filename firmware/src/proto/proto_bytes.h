/* 리틀 엔디언 바이트 쓰기·읽기 (명세 §9: 모든 다바이트 수치는 리틀 엔디언). 호스트에서도 빌드. */
#ifndef CANE_PROTO_BYTES_H
#define CANE_PROTO_BYTES_H

#include <stdint.h>
#include <string.h>

static inline void pb_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void pb_put_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline void pb_put_u64(uint8_t *p, uint64_t v) {
    pb_put_u32(p, (uint32_t)v); pb_put_u32(p + 4, (uint32_t)(v >> 32));
}
static inline void pb_put_f32(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, sizeof u); pb_put_u32(p, u); }

static inline uint16_t pb_get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t pb_get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t pb_get_u64(const uint8_t *p) { return pb_get_u32(p) | ((uint64_t)pb_get_u32(p + 4) << 32); }
static inline float pb_get_f32(const uint8_t *p) { uint32_t u = pb_get_u32(p); float f; memcpy(&f, &u, sizeof f); return f; }

#endif /* CANE_PROTO_BYTES_H */
