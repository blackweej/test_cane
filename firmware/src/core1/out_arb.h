/* out_arb — 촉각 중재(명세 §6.7). 진동 모듈과 포인터 서보를 움직이는 함수는 이 파일 안에서만 부른다(I9).
 * 기능 모듈은 아래 요청 API만 부른다. 규칙은 algo/arb_rules.c(재생에서 같은 결정). 코어1.
 * 포인터(세션 2): f1_nav의 arb_pointer 요청(20 ms 틱 안)은 같은 틱의 out_arb_tick에서 실행한다. 보류 판정과 EVT 14도 틱에서
 *   한다(재생이 명목 시각으로 같은 결정을 다시 만든다, §12.3). 엔코더 판독·도착·걸림은 out_arb_step(루프마다). 구동 직전에 ACT_SPAN(서보, 예상 끝은
 *   ptr_drv_expect)을 등록하고, 도착·걸림·중단·새 명령으로 멈추는 순간 ACT_END로 줄인다(§6.7 "구동 구간 등록").
 *   I17: 모드 MEAS(그리고 세션 3부터 pi_power BOOT·BUSY) 동안에는 요청을 실행하지 않고 마지막 하나만 보관하며, 구동 중이면
 *   즉시 멈추고 서보 전원을 끊는다. 보류가 풀리면 보관한 명령을 한 번 낸다(algo/arb_rules.c arb_ptr_*). 이 규칙은 끌 수 없다.
 *   걸림·엔코더 이상이면 FAULT 0x0B(fault_mgr)를 내고 그 세션 동안 요청을 받지 않는다(ptr_drv_usable = 0). */
#ifndef CANE_CORE1_OUT_ARB_H
#define CANE_CORE1_OUT_ARB_H

#include <stdint.h>

#include "arb_rules.h"

#define EVT_SRC_ARB_PLAY 11    /* EVT 출처 11 out_arb 재생 (§10.2) */
#define EVT_SRC_PTR_DEFER 14   /* EVT 출처 14 포인터 유보: 새 상태 1 보류 시작 · 0 풀림, 인자 = 보류한 요청 수 누계 */

typedef struct {
    uint32_t ptr_req, ptr_exec, ptr_refused, ptr_deferred, ptr_resend, ptr_stall, ptr_enc_fault;
    uint64_t ptr_on_us;    /* 서보 구간(ACT_SPAN 열림 ~ ACT_END)의 누적 길이: 실제 듀티(metrics 0x07) */
    /* 피드백 진단(ptr_drv_stats_t에서 옮김, S1INIT·S1STAT i): 판독 성공, 실패 사유 PTR_WHY_*, 판독 실패 수, 부팅 판독 시도 수,
     * 지금 상태(PTR 레코드 상태), 서보 전원, ADC 평균 원값, 지금 피드백각 [°](영점이 없으면 0) */
    uint32_t enc_err;
    uint8_t enc_ok, enc_why, enc_boot_tries, ptr_state, ptr_power;
    uint16_t enc_raw;
    float enc_deg;
} out_arb_ptr_stats_t;

void out_arb_init(void);
/* 포인터 하드웨어(ptr_drv) 초기화. out_arb_init 뒤 한 번. 반환 1 = 구동할 수 있다 */
int out_arb_ptr_init(uint64_t now);
/* 사건 요청(fault_mgr, f2_pipe, …): hp_id, param */
void arb_post(int id, int32_t param);
/* F1 상태 요청(f4_pipe만): 켜짐, x_alarm [m], REMIND, 상기 펄스를 지금 */
void arb_f1(int active, float x_m, int remind, int pulse);
/* 포인터 요청(f1_nav만): 명령각 [°] (PTR.RANGE 안), 중립 표시. 같은 틱의 out_arb_tick에서 실행하거나 보류한다 */
void arb_pointer(float theta_cmd_deg, int neutral);
/* 20 ms 틱(f1_nav_tick 뒤): I17 보류 판정(EVT 14는 t_tick), 포인터 요청 실행·보관(구동은 now) */
void out_arb_tick(uint64_t t_tick, uint64_t now);
/* 사건 뒤와 루프마다: 중재 규칙대로 끊고·내고, 구동 전에 ACT_SPAN 등록, ACT·VIBW 레코드. 포인터 판독·도착·걸림·밀림 */
void out_arb_step(uint64_t now);
uint32_t out_arb_dropped(void);
/* 포인터 요청을 낼 만한가(영점·엔코더 정상, 걸림 없음). f1_nav의 ptr_ok 일부 */
int out_arb_ptr_usable(void);
/* t가 서보 구동 구간 안(거리 표본의 ptr_active, FR-OUT-06) */
int out_arb_ptr_active(uint64_t t);
void out_arb_ptr_stats(out_arb_ptr_stats_t *out);

#endif
