/* ptr_drv (명세 §6.4). 설명은 ptr_drv.h. 코어1.
 * pico-sdk 2.3.1 출처: hardware/pwm.h — pwm_gpio_to_slice_num(126행), pwm_gpio_to_channel(138행), pwm_config_set_clkdiv_int(210행),
 *   pwm_config_set_wrap(253행), pwm_init(268행: 비교값을 0으로 되돌린다), pwm_set_chan_level(332행: 다음 주기부터 적용).
 *   hardware/adc.h — adc_init(85행, adc.c 11–22행: 블록을 리셋하고 EN 뒤 READY를 기다린다), adc_gpio_init(94행: GPIO 기능 NULL,
 *   풀업·풀다운 끔, 디지털 입력 끔), adc_select_input(117행), adc_read(174행: START_ONCE 뒤 READY를 기다려 결과를 읽는다).
 *   rp2350 platform_defs.h 38–40행 — RP2350A(Pico 2 W)는 ADC_BASE_PIN 26, NUM_ADC_CHANNELS 5(마지막이 온도 센서).
 *   rp2350 hardware/regs/adc.h 115행 — ADC_RESULT_BITS 0xfff(12비트). clk_adc는 runtime_init_clocks.c 106행에서 설정된다.
 *   hardware/timer.h — busy_wait_us_32(259행).
 * 피드백 = 서보 퍼텐쇼미터 와이퍼 → GP28 ADC(2026-12-02 사용자 결정, registry v23). AS5600 I²C는 지웠다.
 * 서보 전원(안 (나), 2026-12-02 사용자 결정): 퍼텐쇼미터가 서보 전원으로 돌므로 쉬는 동안에도 GP8을 켜 두고 펄스만 끊는다.
 *   끄는 때: 걸림·피드백 고장(세션 동안), I17 보류(out_arb가 ptr_drv_power(0)). 켠 뒤 PTR.FB_SETTLE 동안은 읽지 않고,
 *   그 뒤 첫 판독이 성공해야 구동한다(ptr_drv_ready). 전원이 꺼진 동안의 판독 없음은 고장이 아니다.
 * 판독 실패 = 평균 원값이 PTR.FB_VALID 밖(선 끊김·단락·포화). §13 #53 ⑦의 규칙(PTR.STALL.window 동안 이어진 실패만 고장,
 *   영점이 없는 동안은 고정하지 않고 다시 읽음)은 그대로다. 부팅 판독도 같은 창으로 본다.
 * ADC는 이 파일만 쓴다(셀 전압 GP26 판독은 아직 없다. 생기면 adc_select_input을 같은 문맥에서 나눠 써야 한다).
 * VERIFY: GP8 → AO3401 + AO3400 극성(높음 = 서보 전원 켬)과 부팅 중 게이트 풀다운(§6.4), MG996R이 펄스 없이 전원만 있을 때
 *   힘을 놓고 가만히 있는지, 와이퍼 전압이 3.3 V 안인지(넘으면 분압), clk_sys가 1 MHz의 정수배인지(150 MHz 기본, 1 계수 = 1 µs). */
#include "ptr_drv.h"

#include <string.h>

#include "act_span.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/regs/adc.h"
#include "hardware/timer.h"
#include "log_frame.h"
#include "mathx.h"
#include "params.h"
#include "rec.h"

#define FB_CH ((uint)(P_PTR_PINS_FB_ADC_GPIO - ADC_BASE_PIN))
_Static_assert(P_PTR_PINS_FB_ADC_GPIO >= ADC_BASE_PIN && P_PTR_PINS_FB_ADC_GPIO < ADC_BASE_PIN + NUM_ADC_CHANNELS - 1,
               "PTR.PINS.fb_adc는 ADC 핀(온도 채널 제외)");
_Static_assert(ADC_RESULT_BITS == (1u << P_PTR_ENC_BITS) - 1u, "PTR.ENC_BITS와 ADC 결과 폭");
_Static_assert(P_PTR_FB_VALID_RAW_MIN < P_PTR_FB_VALID_RAW_MAX && P_PTR_FB_VALID_RAW_MAX <= ADC_RESULT_BITS, "PTR.FB_VALID");
_Static_assert(P_PTR_FB_AVG_N >= 1, "PTR.FB_AVG_N");

/* 단위 정의 */
#define US_PER_S 1000000u
#define DEG_PER_RAD (180.0f / MX_PI)
#define RAD_PER_DEG (MX_PI / 180.0f)

/* 영점·이득 중 하나라도 null이면(규칙 3) 구동하지 않는다(PTR 상태 6) */
#if defined(P_PTR_ENC_ZERO_MISSING) || defined(P_PTR_FB_GAIN_MISSING)
#define ZERO_OK 0
#define ENC_ZERO_CNT 0.0f
#define FB_GAIN_RAD 0.0f
#else
#define ZERO_OK 1
#define ENC_ZERO_CNT ((float)P_PTR_ENC_ZERO)
#define FB_GAIN_RAD ((float)P_PTR_FB_GAIN * RAD_PER_DEG)   /* PTR.FB_GAIN [°/계수] → [rad/계수] */
#endif

static pm_t s_pm;
static as_tab_t s_spans;
static uint s_slice, s_chan;
static uint8_t s_power, s_pulse_on, s_have_enc;
static uint8_t s_allow = 1;         /* out_arb가 서보 전원을 허락한다(I17 보류면 0) */
static uint8_t s_sensing;           /* 전원을 켠 뒤 PTR.FB_SETTLE이 지나 판독을 시작했다 */
static uint8_t s_fresh;             /* 전원을 켠 뒤 판독이 한 번 이상 성공했다(구동 가능) */
static uint8_t s_lost;              /* 영점 없음에서 피드백을 잃었다(고정하지 않는 고장) */
static uint16_t s_pulse_us, s_raw;
static float s_enc;                 /* θ_enc [rad] (영점 없으면 0, 원값은 s_raw) */
static uint64_t s_t_read, s_t_ok;   /* 마지막 판독 시도, 마지막 성공 */
static uint64_t s_t_pwr;            /* 서보 전원을 켠 시각 */
static uint8_t s_log_state = 0xFFu;
static uint64_t s_t_log;
static float s_enc_log;
static ptr_drv_stats_t s_st;

static float absf(float x) { return x < 0.0f ? -x : x; }

/* PTR.FB_AVG_N번 평균(반올림). 범위 밖이면 실패 */
static int fb_read(uint16_t *raw) {
    adc_select_input(FB_CH);
    uint32_t sum = 0;
    for (uint32_t k = 0; k < (uint32_t)P_PTR_FB_AVG_N; k++) sum += adc_read();
    uint16_t r = (uint16_t)((sum + (uint32_t)P_PTR_FB_AVG_N / 2u) / (uint32_t)P_PTR_FB_AVG_N);
    s_st.raw = r;
    if (r < (uint16_t)P_PTR_FB_VALID_RAW_MIN) {
        s_st.why = PTR_WHY_LOW;
        return 0;
    }
    if (r > (uint16_t)P_PTR_FB_VALID_RAW_MAX) {
        s_st.why = PTR_WHY_HIGH;
        return 0;
    }
    *raw = r;
    return 1;
}

static float enc_angle(uint16_t raw) { return ZERO_OK ? pm_enc_angle(raw, ENC_ZERO_CNT, FB_GAIN_RAD) : 0.0f; }

/* 걸림·고장이 아니고 out_arb가 허락하면 서보 전원을 켠다(쉬는 동안도) */
static int want_power(void) { return s_allow && s_pm.state != PM_STALLED && s_pm.state != PM_FAULT; }

/* 켤 때는 전원 먼저, 끌 때는 펄스 먼저. 펄스 폭은 다음 PWM 주기부터, 전원은 바로 */
static void hw_out(uint8_t power, uint8_t pulse_on, uint16_t pulse_us, uint64_t now) {
    if (!power) pulse_on = 0;
    if (power && !s_power) {
        gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 1);
        s_t_pwr = now;
    }
    pwm_set_chan_level(s_slice, s_chan, pulse_on ? pulse_us : 0u);
    if (!power && s_power) {
        gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 0);
        s_sensing = 0;
        s_fresh = 0;
    }
    s_power = power;
    s_pulse_on = pulse_on;
    s_pulse_us = pulse_on ? pulse_us : 0u;
}

int ptr_drv_state(void) {
    if (!ZERO_OK && s_pm.state != PM_FAULT) return s_lost ? PM_FAULT : PTR_ST_NO_ZERO;
    return s_pm.state;
}

/* PTR 레코드의 enc 칸: 영점이 있으면 θ_enc [°], 없으면 피드백 ADC 원값(계수, 영점·이득 측정용) */
static float enc_log_value(void) { return ZERO_OK ? s_enc * DEG_PER_RAD : (float)s_raw; }

static void log_ptr(uint64_t now) {
    uint8_t p[LOG_PTR_PAYLOAD_LEN];
    uint8_t st = (uint8_t)ptr_drv_state();
    size_t n = log_ptr_payload(p, s_pm.cmd * DEG_PER_RAD, s_pulse_us, enc_log_value(), st, s_power);
    rec_put(now, LK_PTR, p, n);
    s_log_state = st;
    s_t_log = now;
    s_enc_log = s_enc;
}

static void maybe_log(uint64_t now) {
    if ((uint8_t)ptr_drv_state() != s_log_state) {
        log_ptr(now);
        return;
    }
    if (!ZERO_OK) {   /* 원값은 각 문턱이 없어 SYS.LOG_STATS_T마다(영점·이득 측정에 충분) */
        if (now - s_t_log >= (uint64_t)P_SYS_LOG_STATS_T_US) log_ptr(now);
        return;
    }
    if (now - s_t_log < (uint64_t)P_SYS_TICK_US) return;
    if (pm_active(&s_pm) || absf(mx_wrap_pi(s_enc - s_enc_log)) >= P_PTR_STALL_MIN_PROGRESS_SI) log_ptr(now);
}

int ptr_drv_init(uint64_t now) {
    gpio_init(P_PWR_PINS_SERVO_EN_GPIO);   /* 서보 전원 끔(pwr_sw가 부팅 때 이미 낮게 둔다) */
    gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 0);
    gpio_set_dir(P_PWR_PINS_SERVO_EN_GPIO, GPIO_OUT);
    s_power = 0;
    s_allow = 1;   /* 부팅 때 Pi는 꺼져 있고 모드는 MEAS가 아니다(I17 보류 아님) */
    gpio_set_function(P_PTR_PINS_PWM_GPIO, GPIO_FUNC_PWM);
    s_slice = pwm_gpio_to_slice_num(P_PTR_PINS_PWM_GPIO);
    s_chan = pwm_gpio_to_channel(P_PTR_PINS_PWM_GPIO);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&c, clock_get_hz(clk_sys) / US_PER_S);         /* 1 계수 = 1 µs */
    pwm_config_set_wrap(&c, (uint16_t)(US_PER_S / (uint32_t)P_PTR_PULSE_FREQ - 1u));   /* 주기 1/PTR.PULSE.freq */
    pwm_init(s_slice, &c, true);
    adc_init();
    adc_gpio_init(P_PTR_PINS_FB_ADC_GPIO);
    pm_map_t m = {P_PTR_MAP_US_PER_DEG, (float)P_PTR_MAP_US_AT_ZERO};   /* VERIFY: 보정 레코드의 PTR.MAP(세션 4) */
    pm_init(&s_pm, &m);
    as_init(&s_spans);
    memset(&s_st, 0, sizeof s_st);
    hw_out(1, 0, 0, now);   /* 펄스 없이 전원만: 퍼텐쇼미터를 읽으려고 */
    busy_wait_us_32((uint32_t)P_PTR_FB_SETTLE_US);
    s_sensing = 1;
    uint16_t raw = 0;
    uint64_t t0 = time_us_64();
    int ok = 0;
    for (;;) {   /* §13 #53 ⑦과 같은 창: PTR.STALL.window 동안 이어진 실패만 고장 */
        s_st.boot_tries++;
        ok = fb_read(&raw);
        if (ok || time_us_64() - t0 >= (uint64_t)P_PTR_STALL_WINDOW_US) break;
        s_st.enc_err++;
        busy_wait_us_32((uint32_t)P_SYS_TICK_US);   /* 쉬는 동안의 판독 간격(ptr_drv_poll)과 같다 */
    }
    s_st.enc_ok = (uint8_t)ok;
    if (ok) s_st.why = PTR_WHY_NONE;
    s_t_read = now;
    s_t_ok = now;
    if (ok) {
        s_raw = raw;
        s_enc = enc_angle(raw);
        s_have_enc = 1;
        s_fresh = 1;
    } else {   /* 피드백 범위 밖: 구동하지 않는다(§6.4 부팅) */
        if (ZERO_OK) {
            pm_fault(&s_pm);
            hw_out(0, 0, 0, now);
        } else {
            s_lost = 1;   /* 영점 없음: 고정하지 않고 다시 읽는다(전원은 켜 둔다) */
        }
        s_st.enc_fault++;
    }
    log_ptr(now);
    return ptr_drv_usable();
}

int ptr_drv_usable(void) {
    return ZERO_OK && s_have_enc && s_pm.state != PM_STALLED && s_pm.state != PM_FAULT;
}

int ptr_drv_ready(void) {
    if (!ptr_drv_usable()) return 1;   /* 구동할 수 없으면 기다리지 않는다(요청은 out_arb가 거절로 센다) */
    return s_allow && s_power && s_fresh;
}

int ptr_drv_active(void) { return pm_active(&s_pm); }
float ptr_drv_target(void) { return s_pm.target; }
float ptr_drv_angle(void) { return s_enc; }

uint64_t ptr_drv_expect(float theta_rad, uint64_t now) {
    if (!ptr_drv_usable()) return 0;
    return pm_expect_end(now, theta_rad, s_enc);
}

int ptr_drv_move(float theta_rad, uint64_t now) {
    if (!ptr_drv_usable() || !s_allow || !s_fresh) return 0;
    if (!pm_start(&s_pm, now, theta_rad, s_enc)) return 0;
    hw_out(1, 1, pm_pulse_us(&s_pm.map, s_enc, 0.0f), now);   /* 첫 펄스는 지금 피드백각(§6.4): 튀지 않게 */
    s_st.moves++;
    s_t_read = now;
    log_ptr(now);
    return 1;
}

int ptr_drv_stop(uint64_t now) {
    int was = pm_abort(&s_pm, s_enc);
    hw_out((uint8_t)want_power(), 0, 0, now);   /* 펄스를 끊는다. 전원은 ptr_drv_power가 정한다 */
    if (was) {
        s_st.abort_n++;
        log_ptr(now);
    }
    return was;
}

void ptr_drv_power(int allow, uint64_t now) {
    uint8_t a = (uint8_t)(allow != 0);
    if (a == s_allow) return;
    s_allow = a;
    if (!a && pm_active(&s_pm)) {   /* out_arb가 먼저 ptr_drv_stop을 부르지만, 빠뜨려도 펄스가 남지 않게 */
        (void)pm_abort(&s_pm, s_enc);
        s_st.abort_n++;
    }
    hw_out((uint8_t)want_power(), 0, 0, now);
    log_ptr(now);
}

void ptr_drv_poll(uint64_t now, ptr_ev_t *ev) {
    memset(ev, 0, sizeof *ev);
    if (s_pm.state == PM_FAULT) return;   /* 세션 동안 고장: 읽지도 구동하지도 않는다 */
    if (!s_power) return;                 /* 걸림·I17 보류: 퍼텐쇼미터에 전원이 없다(고장 아님) */
    if (!s_sensing) {
        if (now - s_t_pwr < (uint64_t)P_PTR_FB_SETTLE_US) return;   /* 켠 직후의 판독은 버린다 */
        s_sensing = 1;
        s_t_ok = now;   /* 고장 창은 판독을 시작한 때부터 */
        s_t_read = now - (uint64_t)P_SYS_TICK_US;
    }
    int active = pm_active(&s_pm);
    /* 잃은 동안은 window마다 한 번 */
    uint64_t gap = active ? (uint64_t)P_PTR_ENC_POLL_US : s_lost ? (uint64_t)P_PTR_STALL_WINDOW_US : (uint64_t)P_SYS_TICK_US;
    if (now - s_t_read < gap) return;
    s_t_read = now;
    uint16_t raw = 0;
    int ok = fb_read(&raw);
    s_st.enc_ok = (uint8_t)ok;
    if (!ok) {
        s_st.enc_err++;
        if (!ZERO_OK) {   /* 영점 없음: 구동이 없으니 고정하지 않는다 */
            if (!s_lost && now - s_t_ok >= (uint64_t)P_PTR_STALL_WINDOW_US) {
                s_lost = 1;
                ev->enc_fault = 1;
                s_st.enc_fault++;
                log_ptr(now);
            }
            return;
        }
        if (now - s_t_ok >= (uint64_t)P_PTR_STALL_WINDOW_US) {   /* PTR.STALL.window 동안 이어지면 고장 */
            ev->was_active = (uint8_t)pm_fault(&s_pm);
            hw_out(0, 0, 0, now);
            ev->enc_fault = 1;
            s_st.enc_fault++;
            log_ptr(now);
        }
        return;
    }
    s_st.why = PTR_WHY_NONE;
    s_t_ok = now;
    s_raw = raw;
    s_enc = enc_angle(raw);
    s_have_enc = 1;
    s_fresh = 1;
    if (s_lost) {
        s_lost = 0;
        ev->enc_recover = 1;
    }
    if (!ZERO_OK) {   /* 영점 없음: 원값만 남긴다(규칙 3) */
        maybe_log(now);
        return;
    }
    pm_out_t o;
    pm_step(&s_pm, now, s_enc, &o);
    hw_out((uint8_t)(o.power && s_allow), o.pulse_on, o.pulse_us, now);
    ev->done = o.done;
    ev->stalled = o.stalled;
    ev->resend = o.resend;
    ev->map_bad = o.map_bad;
    s_st.corr += o.corrected;
    s_st.map_bad += o.map_bad;
    s_st.stall += o.stalled;
    s_st.slip += o.resend;
    s_st.arrive = s_pm.n_arrive;
    maybe_log(now);
}

void ptr_drv_span_open(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now) {
    as_open(&s_spans, id, t_on, t_off, now, 2ull * (uint64_t)P_STILL_WIN_US);   /* 코어0 still_det과 같은 보관 */
}

void ptr_drv_span_end(uint16_t id, uint64_t t_off) { (void)as_end(&s_spans, id, t_off); }

int ptr_drv_active_at(uint64_t t) { return as_in(&s_spans, t); }

void ptr_drv_get_stats(ptr_drv_stats_t *out) {
    *out = s_st;
    out->power = s_power;
}
