#include "proto_conv.h"

#include <math.h>

int32_t cv_scale_round_sat(float x, float scale, int32_t lo, int32_t hi, uint32_t *sat) {
    float v = x * scale;
    /* lroundf가 long 범위를 넘지 않게 먼저 고정한다 */
    if (v < (float)lo - 1.0f) { if (sat) (*sat)++; return lo; }
    if (v > (float)hi + 1.0f) { if (sat) (*sat)++; return hi; }
    long r = lroundf(v);
    if (r < lo) { if (sat) (*sat)++; return lo; }
    if (r > hi) { if (sat) (*sat)++; return hi; }
    return (int32_t)r;
}
