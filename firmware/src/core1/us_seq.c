/* us_seq (명세 §5.6). PIO 프로그램은 firmware/src/drv/us_seq.pio, 계수 → 시각은 algo/us_decode.c.
 *
 * 바퀴 시작: 코어1 전용 알람 풀의 반복 타이머가 US.FRAME마다(음수 지연 = 예정 시각 기준 고정 주기) 부른다.
 *   콜백에서 측정 SM 둘에 대기 틱을, 순차기에 트리거 틱을 넣고, 인터럽트를 끈 채 Pico 시각 t0를 읽은 바로 뒤 잔향 대기 틱을
 *   넣는다. 순차기는 그 낱말을 꺼내는 순간부터 4 PIO 사이클(≈ 0.8 µs) 안에 트리거와 DEN을 올린다.
 *   t0는 DEN 펄스 시각으로 코어0(clock_map)에 보낸다. US 레코드(아래)의 레코드 시각도 t0다.
 * 겹침 방지: 시작 때 세 SM이 모두 첫 명령(pull)에 서 있고 TX FIFO가 비어 있어야 한다. 아니면 그 바퀴를 건너뛰고(overrun),
 *   두 번 이어지면 세 SM을 처음부터 다시 시작한다(restart). 에코 핀이 계속 높아 측정 SM이 갇힌 경우를 푼다.
 *   다시 시작하면 시작 시각 대기열도 함께 비운다(콜백과 us_seq_poll은 같은 코어이고 poll은 인터럽트를 끄고 꺼낸다).
 * 짝 지키기(§13 #55): 측정 SM은 push noblock이라 RX FIFO(2바퀴분)가 차면 낱말이 사라진다. 그래서 (1) 발사는 초기화가 모두 끝난
 *   뒤 us_seq_start로 시작하고, (2) 바퀴마다 us_start_check로 대기열과 FIFO가 같은 바퀴를 담는지, 자리가 있는지 본다.
 * pico-sdk 함수(pio_*, alarm_pool_*, time_us_64)는 코어1이라 쓸 수 있다.
 * PIO IRQ 레지스터는 쓰기 1 = 지움(RP2350 데이터시트 PIO: IRQ Register 0x030, SDK regs/pio.h PIO_IRQ_ACCESS "WC").
 * VERIFY: SEN0388 단일 핀의 입력 풀 설정(모듈 출력 형식). */
#include "us_seq.h"

#include "core_shared.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "params.h"
#include "pico/time.h"
#include "spsc.h"
#include "us_seq.pio.h"

#define SM_SEQ 0u
#define SM_DOWN 1u
#define SM_UP 2u
#define SM_MASK ((1u << SM_SEQ) | (1u << SM_DOWN) | (1u << SM_UP))
/* PIO 프로그램의 IRQ 번호 약속: 측정 SM은 rel로 (0 + sm), (4 + sm)을 쓴다 → SM1: 1·5, SM2: 2·6 */
_Static_assert(SM_SEQ == 0 && SM_DOWN == 1 && SM_UP == 2, "us_seq.pio의 irq 번호가 SM 번호에 묶여 있다");
#define PIO_IRQ_FLAGS ((1u << 1) | (1u << 2) | (1u << 5) | (1u << 6))
#define PEND_CAP 8u               /* 시작 시각 대기열 칸 수(배열 크기) */
#define RESTART_AFTER 2u          /* 연속 overrun이 이 횟수면 다시 시작 */
#define ALARM_POOL_TIMERS 2u

_Static_assert(P_US_PINS_DEN_GPIO == P_US_PINS_IO_GPIO + 1, "SET 핀 두 개(트리거·DEN)는 이웃해야 한다");
/* 한 바퀴의 최장 길이가 US.FRAME 안이고, 위 듣기 끝과 다음 아래 트리거 사이에도 잔향 대기가 남아야 한다 */
_Static_assert((uint64_t)P_US_PIO_TICK_US *
                   (2u * (P_US_TRIG_PULSE_TICKS + 1u) + P_US_NOECHO_MAX_TICKS + P_USU_NOECHO_HOLD_TICKS +
                    2u * (P_US_GUARD_TICKS + 1u) + 2u) <
                   (uint64_t)P_US_FRAME_US,
               "US.FRAME < 2·트리거 + US.NOECHO_MAX + USU.NOECHO_HOLD + 2·US.GUARD");

typedef struct {
    uint64_t t0;
    uint32_t id;
} pend_t;
SPSC_DEFINE(pend_q, pend_t, PEND_CAP)

static PIO const s_pio = pio0;
static uint s_off_seq, s_off_meas;
static us_seq_cfg_t s_cfg;
static alarm_pool_t *s_pool;
static repeating_timer_t s_rt;
static pend_q_t s_pend;
static volatile uint32_t s_bad_run, s_next_id;
static uint32_t s_fifo_depth;
static us_seq_stats_t s_st;

static uint32_t pin_mask_seq(void) {
    return (1u << P_US_PINS_IO_GPIO) | (1u << P_US_PINS_DEN_GPIO) | (1u << P_USU_PINS_TRIG_GPIO);
}

static void set_idle_pins(void) {
    /* 모두 낮게. GP10은 입력(에코 듣기 상태), GP11·GP28은 출력 */
    pio_sm_set_pins_with_mask(s_pio, SM_SEQ, 0, pin_mask_seq());
    pio_sm_set_pindirs_with_mask(s_pio, SM_SEQ, (1u << P_US_PINS_DEN_GPIO) | (1u << P_USU_PINS_TRIG_GPIO),
                                 pin_mask_seq());
}

static int all_idle(void) {
    return pio_sm_get_pc(s_pio, SM_SEQ) == s_off_seq && pio_sm_is_tx_fifo_empty(s_pio, SM_SEQ) &&
           pio_sm_get_pc(s_pio, SM_DOWN) == s_off_meas && pio_sm_is_tx_fifo_empty(s_pio, SM_DOWN) &&
           pio_sm_get_pc(s_pio, SM_UP) == s_off_meas && pio_sm_is_tx_fifo_empty(s_pio, SM_UP);
}

static void restart_sms(void) {
    pio_set_sm_mask_enabled(s_pio, SM_MASK, false);
    for (uint sm = SM_SEQ; sm <= SM_UP; sm++) {
        pio_sm_clear_fifos(s_pio, sm);
        pio_sm_restart(s_pio, sm);
        pio_sm_exec(s_pio, sm, pio_encode_jmp(sm == SM_SEQ ? s_off_seq : s_off_meas));
    }
    s_pio->irq = PIO_IRQ_FLAGS;  /* 쓰기 1 = 지움 */
    set_idle_pins();
    pend_t p;
    while (pend_q_pop(&s_pend, &p)) {}
    pio_set_sm_mask_enabled(s_pio, SM_MASK, true);
}

static bool frame_cb(repeating_timer_t *rt) {
    (void)rt;
    if (!all_idle()) {
        s_st.overruns++;
        if (++s_bad_run >= RESTART_AFTER) {
            restart_sms();
            s_st.restarts++;
            s_bad_run = 0;
        }
        return true;
    }
    s_bad_run = 0;
    us_start_t sc = us_start_check(pend_q_count(&s_pend), PEND_CAP, pio_sm_get_rx_fifo_level(s_pio, SM_DOWN),
                                   pio_sm_get_rx_fifo_level(s_pio, SM_UP), s_fifo_depth);
    if (sc == US_START_HOLD) {
        s_st.holds++;
        return true;
    }
    if (sc == US_START_SYNC) {
        restart_sms();
        s_st.resyncs++;
        return true;
    }
    pio_sm_put(s_pio, SM_DOWN, s_cfg.down_wait_ticks);
    pio_sm_put(s_pio, SM_UP, s_cfg.up_wait_ticks);
    pio_sm_put(s_pio, SM_SEQ, s_cfg.trig_ticks);
    uint32_t irq = save_and_disable_interrupts();
    uint64_t t0 = time_us_64();
    pio_sm_put(s_pio, SM_SEQ, s_cfg.guard_ticks);  /* 이 낱말이 트리거를 연다 */
    restore_interrupts(irq);
    pend_t p = {t0, s_next_id};
    s_next_id = s_next_id + 1u;
    (void)pend_q_push(&s_pend, &p);   /* 자리는 us_start_check가 보았다 */
    if (!den_q_push(&g_den_q, &t0)) s_st.den_q_full++;
    s_st.frames_started++;
    return true;
}

int us_seq_init(void) {
    s_cfg.trig_ticks = (uint32_t)P_US_TRIG_PULSE_TICKS;
    s_cfg.down_wait_ticks = (uint32_t)P_US_NOECHO_MAX_TICKS;
    s_cfg.guard_ticks = (uint32_t)P_US_GUARD_TICKS;
    s_cfg.up_wait_ticks = (uint32_t)P_USU_NOECHO_HOLD_TICKS;
    s_cfg.tick_us = (uint32_t)P_US_PIO_TICK_US;

    if (!pio_can_add_program(s_pio, &us_seq_seq_program)) return 0;
    s_off_seq = pio_add_program(s_pio, &us_seq_seq_program);
    if (!pio_can_add_program(s_pio, &us_seq_meas_program)) return 0;
    s_off_meas = pio_add_program(s_pio, &us_seq_meas_program);
    for (uint sm = SM_SEQ; sm <= SM_UP; sm++) pio_sm_claim(s_pio, sm);

    pio_gpio_init(s_pio, P_US_PINS_IO_GPIO);
    pio_gpio_init(s_pio, P_US_PINS_DEN_GPIO);
    pio_gpio_init(s_pio, P_USU_PINS_TRIG_GPIO);
    pio_gpio_init(s_pio, P_USU_PINS_ECHO_GPIO);

    /* 한 틱 = US_SEQ_LOOP_CYCLES 사이클 = US.PIO_TICK → 분주비 = clk_sys × 틱[s] / 사이클 수 */
    float div = (float)clock_get_hz(clk_sys) * P_US_PIO_TICK_SI / (float)US_SEQ_LOOP_CYCLES;

    pio_sm_config c0 = us_seq_seq_program_get_default_config(s_off_seq);
    sm_config_set_set_pins(&c0, P_US_PINS_IO_GPIO, 2);
    sm_config_set_out_pins(&c0, P_USU_PINS_TRIG_GPIO, 1);
    sm_config_set_sideset_pins(&c0, P_US_PINS_DEN_GPIO);
    sm_config_set_clkdiv(&c0, div);
    pio_sm_init(s_pio, SM_SEQ, s_off_seq, &c0);
    set_idle_pins();

    pio_sm_config c1 = us_seq_meas_program_get_default_config(s_off_meas);
    sm_config_set_jmp_pin(&c1, P_US_PINS_IO_GPIO);
    sm_config_set_clkdiv(&c1, div);
    pio_sm_init(s_pio, SM_DOWN, s_off_meas, &c1);

    pio_sm_config c2 = us_seq_meas_program_get_default_config(s_off_meas);
    sm_config_set_jmp_pin(&c2, P_USU_PINS_ECHO_GPIO);
    sm_config_set_clkdiv(&c2, div);
    pio_sm_init(s_pio, SM_UP, s_off_meas, &c2);

    s_pio->irq = PIO_IRQ_FLAGS;
    pio_set_sm_mask_enabled(s_pio, SM_MASK, true);

    /* 코어1에서 만든 풀이라 알람 IRQ가 코어1에 걸린다(기본 알람 풀은 PICO_TIME_DEFAULT_ALARM_POOL_DISABLED로 껐다) */
    s_pool = alarm_pool_create_with_unused_hardware_alarm(ALARM_POOL_TIMERS);
    /* FIFO 깊이는 칩에 묻는다(낱말 수, RP2350 hardware_regs/pio.h PIO_DBG_CFGINFO_FIFO_DEPTH) */
    s_fifo_depth = (s_pio->dbg_cfginfo & PIO_DBG_CFGINFO_FIFO_DEPTH_BITS) >> PIO_DBG_CFGINFO_FIFO_DEPTH_LSB;
    return s_pool != NULL;
}

int us_seq_start(void) {
    return alarm_pool_add_repeating_timer_us(s_pool, -(int64_t)P_US_FRAME_US, frame_cb, NULL, &s_rt) ? 1 : 0;
}

int us_seq_poll(us_frame_t *out) {
    uint32_t w[2 * US_MEAS_WORDS];
    pend_t p;
    int got = 0;
    uint32_t irq = save_and_disable_interrupts();
    if (pio_sm_get_rx_fifo_level(s_pio, SM_DOWN) >= US_MEAS_WORDS && pio_sm_get_rx_fifo_level(s_pio, SM_UP) >= US_MEAS_WORDS) {
        w[0] = pio_sm_get(s_pio, SM_DOWN);
        w[1] = pio_sm_get(s_pio, SM_DOWN);
        w[2] = pio_sm_get(s_pio, SM_UP);
        w[3] = pio_sm_get(s_pio, SM_UP);
        got = pend_q_pop(&s_pend, &p);
    }
    restore_interrupts(irq);
    if (!got) return 0;
    out->frame_id = p.id;
    us_decode_frame(p.t0, &s_cfg, &w[0], &w[2], &out->down, &out->up);
    s_st.frames_done++;
    return 1;
}

void us_seq_get_stats(us_seq_stats_t *out) { *out = s_st; }
