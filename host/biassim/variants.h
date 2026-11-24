/* 바이어스 연속 일치 규칙의 후보 안 (host/biassim, 시뮬 전용. 펌웨어가 아니다).
 * 게이트(식 4-5), 정지 길이 가중 평균, 첫 정지 수용은 원본 algo/stopinit.c와 같다. 다른 것은 "거부된 후보를 언제 받는가" 하나다.
 *   V_CUR 옛 규칙      2026-11-24까지의 si_bias 사본(재적용마다 한 표). 회귀 기준
 *   V_FW  펌웨어       원본 si_bias·si_stop_begin·si_stop_end를 그대로 부른다(A gap = STILL.BIAS_VOTE_GAP과 비트 단위로 같아야 한다)
 *   V_A   정지당 한 표  한 정지의 거부 후보는 하나(재적용은 덮어씀). 다른 정지의 후보끼리만 일치를 본다.
 *                      앞 정지가 끝난 뒤 gap_min 안에 다시 시작한 정지는 같은 정지로 친다
 *   V_B   지속 시간     겹치지 않는 창의 평균끼리 계속 일치한 유효 정지 시간이 t_agree 이상이면 받는다(정지 사이를 이어서 셈)
 *   V_C   규칙 제거     D·Δt로 넓어지는 게이트에만 맡긴다 */
#ifndef BIASSIM_VARIANTS_H
#define BIASSIM_VARIANTS_H

#include <stdint.h>

#include "stopinit.h"

enum { V_CUR = 0, V_A = 1, V_B = 2, V_C = 3, V_FW = 4 };

typedef struct {
    int variant;
    float gap_min, t_agree;   /* A, B의 문턱 [s] */
    si_t s;
    uint8_t open;             /* A: 지금 정지의 표가 rej의 마지막 칸에 있다 */
    uint64_t t_stop_end;      /* A: 앞 정지가 끝난 시각 */
    uint8_t had_stop;
    float last[3], sum[3], chain_t;   /* B: 앞 창 평균, 사슬의 (평균 × 시간) 합, 사슬 시간 */
    uint8_t have_last;
} vs_t;

void vs_init(vs_t *v, int variant, float gap_min, float t_agree);
void vs_stop_begin(vs_t *v, uint64_t now);   /* STILL 진입 */
void vs_stop_end(vs_t *v, uint64_t now);     /* MOVING */
/* bc·T = 누적 창 후보(원본과 같음), seg·T_seg = 앞 후보 뒤의 겹치지 않는 창. 반환: SI_* */
int vs_bias(vs_t *v, const float bc[3], float T, const float seg[3], float T_seg, uint64_t now);

#endif
