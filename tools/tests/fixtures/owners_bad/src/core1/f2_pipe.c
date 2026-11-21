/* 위반 시험 자료(check_owners): 기능 모듈이 재생 엔진을 직접 부르고(I9) 모드를 직접 쓴다(I5) */
#include "haptic_patterns.h"
#include "mode_rules.h"

void f2_pipe_frame_bad(md_state_t *s, const md_out_t *o) {
    hp_play(5, 2);
    md_apply(s, o, 0);
}
