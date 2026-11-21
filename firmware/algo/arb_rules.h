/* 촉각 중재 규칙 (명세 §6.7 out_arb). 무엇을 언제 울릴지만 정하는 순수 C11(규칙 13), now를 인자로.
 * 실제 구동(hp_play·hp_stop·서보)은 out_arb.c 안에서만 한다(I9). 코어1.
 *
 * 우선(§6.7 표, 작을수록 높음): 1 F1 경보·상기(상태, 선점되지 않음) > 2 FAULT·BOTH_INVALID > 3 F2 하강·낙차 > 4 F2 상승
 *   > 5 F2 측정 결과(묶음 부호 + 기준 단계) > 6 F2 비가용 진입·복귀.
 * 높은 요청은 낮은 패턴을 즉시 끊는다. 끊긴 사건은 표시되지 않은 것으로 보고 한 번 다시 낸다(직전에 유효성을 다시 본다).
 * 출처가 다른 패턴 사이는 F4.GAP 이상(측정 결과 → 기준 단계는 F4.F2_RESULT_GAP). F1 시작은 간격을 기다리지 않는다(300 ms 요구).
 * F1 반복은 앞 리듬이 끝날 때마다 최신 x_alarm으로 다시 낸다. 세 채널 무효면 F1이 없으므로 1과 경쟁하지 않는다.
 * I17: Pi 기동·측정 중(pi_power BOOT·BUSY 또는 모드 MEAS) 포인터 요청은 실행하지 않고 마지막 하나만 보관한다. */
#ifndef CANE_ALGO_ARB_RULES_H
#define CANE_ALGO_ARB_RULES_H

#include <stdint.h>

typedef enum {
    HP_NONE = 0,
    HP_F1_ALERT,
    HP_F1_REMIND,
    HP_FAULT,
    HP_BOTH_INVALID,
    HP_F2_DOWN,
    HP_F2_UP,
    HP_F2_RESULT,
    HP_F2_LEVEL,
    HP_F2_UNAVAIL_ON,
    HP_F2_UNAVAIL_OFF,
    HP_COUNT
} hp_id_t;

/* §6.7 표의 우선(1이 가장 높음). HP_NONE은 0 */
int arb_prio(int id);
/* F1 연속 리듬(VIB.F1_RHYTHM): 켜짐은 on, 꺼짐은 x_near–x_far 사이에서 off_near–off_far로 선형 [µs] */
void arb_f1_rhythm(float x_m, uint32_t *on_us, uint32_t *off_us);

#define ARB_Q 8   /* 대기 사건 수(배열 크기) */

typedef struct {
    uint8_t id;
    int32_t param;
    uint8_t replay;   /* 1 = 끊겨서 다시 내는 사건(한 번만, 직전에 유효성 확인) */
} arb_ev_t;

typedef struct {
    uint8_t f1_on, f1_remind, f1_pulse;
    float f1_x;
    uint8_t cur;            /* 재생 중 hp_id (HP_NONE = 쉼) */
    int32_t cur_param;
    uint8_t cur_replay;
    uint64_t t_end;
    uint8_t last_id;        /* 마지막으로 끝난 패턴 */
    uint64_t t_last_end;
    arb_ev_t q[ARB_Q];
    uint8_t nq;
    uint32_t dropped;       /* 대기열이 넘쳐 버린 사건 수 */
} arb_t;

typedef struct {
    uint8_t stop;     /* 지금 패턴을 끊는다(hp_stop) */
    uint8_t cut_id;   /* 끊긴 패턴 */
    uint8_t play;     /* hp_play(id, param)를 부르고 길이를 arb_started로 알린다 */
    uint8_t id;
    int32_t param;
    uint8_t replay;   /* 다시 내는 사건(VIBW 끊김 여부 로그) */
} arb_cmd_t;

/* 재표시 직전 유효성(예: 하강 상태기계가 아직 NOTE, 고장이 아직 있음, 비가용 상태가 그대로). 0이면 버린다 */
typedef int (*arb_valid_fn)(int id, int32_t param, void *ctx);

void arb_init(arb_t *a);
/* F1 상태 요청(f4_pipe만): 켜짐, x_alarm, REMIND, 상기 펄스를 지금 */
void arb_set_f1(arb_t *a, int active, float x_m, int remind, int pulse);
/* 사건 요청(기능 모듈) */
void arb_post_ev(arb_t *a, int id, int32_t param);
/* 지금 할 일 하나. 사건과 F1 요청 뒤, 그리고 20 ms 틱마다 부른다 */
void arb_step(arb_t *a, uint64_t now, arb_valid_fn valid, void *ctx, arb_cmd_t *cmd);
/* cmd.play를 실행한 뒤 hp_play가 돌려준 길이로 알린다(0이면 바로 끝난 것으로 본다) */
void arb_started(arb_t *a, uint64_t now, uint32_t len_us);

/* ── 포인터 보류 (I17) ── */
typedef struct {
    uint8_t have;        /* 보관한 명령이 있다 */
    float theta;
    uint8_t neutral;
    uint8_t deferred;    /* 지금 보류 중(서보 전원 끔) */
    uint32_t n_deferred; /* 보류한 요청 수(metrics) */
} arb_ptr_t;

void arb_ptr_init(arb_ptr_t *p);
/* 포인터 요청. defer = pi_power BOOT·BUSY 또는 모드 MEAS. 반환 1 = 지금 실행, 0 = 보관(서보 전원 끈 채) */
int arb_ptr_request(arb_ptr_t *p, float theta, int neutral, int defer);
/* 틱마다: 보류가 풀리면 보관한 마지막 명령을 한 번 실행(반환 1, theta·neutral에 담는다). 보류 중이면 0 */
int arb_ptr_poll(arb_ptr_t *p, int defer, float *theta, uint8_t *neutral);

#endif
