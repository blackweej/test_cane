/* 지면 추정 C 구현 ↔ Python 기준 구현 비교용 하네스 (tools/check_algo_ref.py가 부른다, 시험 3 T3-3.1의 앞 단계).
 * 표준 입력의 명령을 algo/ground_est·classify로 실행하고 결과를 한 줄씩 찍는다.
 *   I <채널 0 아래 초음파|1 ToF> <h0>          채널 초기화(COLD로 둔다: 모드 없이 본 추정기만 돈다 = 기준 구현과 같은 경로)
 *   B                                            begin (식 5-4, h_prior = ĥ, λ = 채널 값)
 *   S tx ty tz ux uy uz r sigma beta valid       judge → "S cls d z x sin_eps z_g w f1양성"(식 6-1, 사건 앞 σ_θ)
 *   A                                            이 사건에서 판정한 표본을 모두 add (지면만 들어간다)
 *   E t_us                                       solve·품질 → "E m0 m1 m2 sig_th sig_h"
 *   R qw qx qy qz                                rotate (식 5-7) */
#include <stdio.h>
#include <stdlib.h>

#include "f1_alarm.h"
#include "ground_est.h"

#define MAX_PER_EVENT 128

int main(void) {
    static ge_chan_t c;
    static ge_tok_t toks[MAX_PER_EVENT];
    int ntok = 0;
    char cmd[4];
    while (scanf("%3s", cmd) == 1) {
        if (cmd[0] == 'I') {
            int ch;
            float h0;
            if (scanf("%d %f", &ch, &h0) != 2) return 2;
            gc_init(&c, (uint8_t)ch, h0);
        } else if (cmd[0] == 'B') {
            gc_begin(&c);
            ntok = 0;
        } else if (cmd[0] == 'S') {
            cl_sample_t s;
            int valid;
            if (scanf("%f %f %f %f %f %f %f %f %f %d", &s.t[0], &s.t[1], &s.t[2], &s.u[0], &s.u[1], &s.u[2], &s.r,
                      &s.sigma_r, &s.beta, &valid) != 10)
                return 2;
            s.valid = (uint8_t)valid;
            cl_out_t o;
            if (ntok >= MAX_PER_EVENT) return 3;
            float sig = c.sig_th;   /* 이 사건 앞의 품질(식 6-2의 σ_θ) */
            gc_judge(&c, &s, &o, &toks[ntok++]);
            int pos = f1_sample_positive(&o, c.chan == GE_CH_US ? F1_US : F1_TOF, sig, 0, 0);
            printf("S %d %.9g %.9g %.9g %.9g %.9g %.9g %d\n", o.cls, o.d, o.z, o.x, o.sin_eps, o.z_g, o.w, pos);
        } else if (cmd[0] == 'A') {
            for (int k = 0; k < ntok; k++) gc_add(&c, &toks[k]);
        } else if (cmd[0] == 'E') {
            unsigned long long t;
            if (scanf("%llu", &t) != 1) return 2;
            gc_end(&c, (uint64_t)t);
            printf("E %.17g %.17g %.17g %.9g %.9g\n", c.est.m[0], c.est.m[1], c.est.m[2], c.sig_th, c.sig_h);
        } else if (cmd[0] == 'R') {
            quatf q;
            if (scanf("%f %f %f %f", &q.w, &q.x, &q.y, &q.z) != 4) return 2;
            gc_rotate(&c, q);
        } else {
            return 2;
        }
    }
    return 0;
}
