/* 수학 사용 통과 시험 자료: mathx만 쓰고, acos는 각도가 아닌 비율에 쓴다. 주석의 sinf(x)는 무시된다 */
float mx_sinf(float x);
float mx_acosf(float x);
float ok_trig(float x) { return mx_sinf(x); }
float ok_ratio(float h, float r) { return mx_acosf(h / r); }
const char *s = "cos(x) 문자열도 무시";
