/* 수학 사용 위반 시험 자료 */
#include <math.h>
float dot3(const float *a, const float *b);
float bad_trig(float x) { return sinf(x) + atan2(x, 1.0); }
float bad_angle(const float *a, const float *b) { return mx_acosf(dot3(a, b)); }
float bad_quat(float qw) { return 2.0f * mx_acosf(qw); }
