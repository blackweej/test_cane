/* ptr_drv (명세 §6.4). 설명은 ptr_drv.h. 코어1.
 * pico-sdk 2.3.1 출처: hardware/pwm.h — pwm_gpio_to_slice_num(126행), pwm_gpio_to_channel(138행), pwm_config_set_clkdiv_int(210행),
 *   pwm_config_set_wrap(253행), pwm_init(268행: 비교값을 0으로 되돌린다), pwm_set_chan_level(332행: 다음 주기부터 적용).
 *   hardware/i2c.h — i2c_init(114행), i2c_write_timeout_us(312행), i2c_read_timeout_us(331행: 읽은 바이트 수 또는 음수 오류.
 *   주소 무응답이면 PICO_ERROR_GENERIC, 시간 초과면 PICO_ERROR_TIMEOUT — i2c.h 310·329행, i2c.c 222–228행, pico/error.h 25–26행).
 *   hardware/timer.h — busy_wait_us_32(259행).
 * 부팅 판독은 런타임과 같은 규칙(§13 #53 ⑦: PTR.STALL.window 동안 이어진 판독 실패, 또는 자석 없음)으로 본다. 한 번의 실패로
 *   세션 동안 고장이 되지 않게 window 안에서 틱 간격으로 다시 읽는다(2026-11-29 재생 기록: 부팅 판독 실패 → PTR 상태 5. 그때 엔코더가 꽂혀 있었는지는 기록에 없다).
 * 영점이 없는 동안(PTR 상태 6, 구동하지 않음)은 엔코더 고장을 세션 동안 고정하지 않는다(2026-12-01 사용자 결정, §13 #53 ⑦):
 *   잃으면 상태 5 + FAULT 0x0B, PTR.STALL.window마다 다시 읽어 읽히면 상태 6으로 돌아가고 고장을 푼다. 영점 측정(T2-0.2)이
 *   자석을 한 번 건드린 것으로 버려지지 않게. 영점이 있으면(구동하는 펌웨어) 지금처럼 세션 동안 고장이다.
 * 버스 풀기: I²C 거래 중에 Pico가 리셋되면 엔코더가 SDA를 낮게 붙잡은 채 남을 수 있다. NXP UM10204 "Bus clear":
 *   SDA가 낮으면 SCL을 9번 펄스해 장치가 SDA를 놓게 한 뒤 STOP을 만든다. 펄스 속도는 Standard-mode 100 kHz(UM10204).
 * 판독 시간 상한은 PTR.ENC_POLL(한 판독 간격 안에 끝나지 않으면 실패로 본다).
 * VERIFY: GP8 → AO3401 + AO3400 극성(높음 = 서보 전원 켬)과 부팅 중 게이트 풀다운(§6.4), MG996R이 펄스가 끊기면 힘을
 *   놓는지(§6.4), 엔코더 모듈의 I²C 풀업(내부 풀업만으로는 PTR.ENC_I2C_HZ 400 kHz가 어렵다), clk_sys가 1 MHz의
 *   정수배인지(150 MHz 기본, 1 계수 = 1 µs). */
#include "ptr_drv.h"

#include <string.h>

#include "act_span.h"
#include "as5600_regs.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "log_frame.h"
#include "mathx.h"
#include "params.h"
#include "rec.h"

#if P_PTR_PINS_ENC_BUS_INST == 0
#define ENC_I2C i2c0
#else
#define ENC_I2C i2c1
#endif
_Static_assert(P_PTR_PINS_ENC_BUS_INST != P_TOF_PINS_I2C_INST, "엔코더는 ToF와 다른 I²C에 단독으로(§6.4)");
_Static_assert(AS5600_RAW_MASK == (1u << P_PTR_ENC_BITS) - 1u, "PTR.ENC_BITS와 RAW ANGLE 폭");

/* 단위 정의 */
#define US_PER_S 1000000u
#define DEG_PER_RAD (180.0f / MX_PI)
#define I2C_CLEAR_PULSES 9u      /* UM10204 Bus clear: 8비트 + ACK */
#define I2C_SM_HZ 100000u        /* UM10204 Standard-mode 최대 SCL */

#ifdef P_PTR_ENC_ZERO_MISSING
#define ZERO_OK 0
#define ENC_ZERO_RAD 0.0f
#else
#define ZERO_OK 1
#define ENC_ZERO_RAD P_PTR_ENC_ZERO_SI
#endif

static pm_t s_pm;
static as_tab_t s_spans;
static uint s_slice, s_chan;
static uint8_t s_power, s_pulse_on, s_have_enc;
static uint8_t s_lost;              /* 영점 없음에서 엔코더를 잃었다(고정하지 않는 고장) */
static uint16_t s_pulse_us;
static float s_enc;                 /* θ_enc [rad] (영점 없으면 원값각 0–2π) */
static uint64_t s_t_read, s_t_ok;   /* 마지막 판독 시도, 마지막 성공 */
static uint8_t s_log_state = 0xFFu;
static uint64_t s_t_log;
static float s_enc_log;
static ptr_drv_stats_t s_st;

static float absf(float x) { return x < 0.0f ? -x : x; }

static int enc_read(uint8_t reg, uint8_t *buf, size_t n) {
    int rc = i2c_write_timeout_us(ENC_I2C, P_PTR_ENC_I2C_ADDR, &reg, 1, true, (uint)P_PTR_ENC_POLL_US);
    if (rc != 1) {
        s_st.why = rc == PICO_ERROR_TIMEOUT ? PTR_WHY_TIMEOUT : PTR_WHY_NAK;
        return 0;
    }
    if (i2c_read_timeout_us(ENC_I2C, P_PTR_ENC_I2C_ADDR, buf, n, false, (uint)P_PTR_ENC_POLL_US) != (int)n) {
        s_st.why = PTR_WHY_READ;
        return 0;
    }
    return 1;
}

/* UM10204 Bus clear. I²C 기능을 붙이기 전, 두 핀이 GPIO(입력 + 풀업)일 때. 낮추기 = 출력 0, 놓기 = 입력(열린 드레인 흉내) */
static uint8_t i2c_bus_clear(uint sda, uint scl) {
    const uint32_t half_us = US_PER_S / (2u * I2C_SM_HZ);
    gpio_init(sda);
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    gpio_put(sda, 0);
    gpio_put(scl, 0);
    busy_wait_us_32(half_us);
    uint8_t n = 0;
    while (!gpio_get(sda) && n < I2C_CLEAR_PULSES) {
        gpio_set_dir(scl, GPIO_OUT);   /* SCL 낮음 */
        busy_wait_us_32(half_us);
        gpio_set_dir(scl, GPIO_IN);    /* SCL 놓음 */
        busy_wait_us_32(half_us);
        n++;
    }
    if (n) {   /* STOP: SCL 높은 동안 SDA 낮음 → 높음 */
        gpio_set_dir(sda, GPIO_OUT);
        busy_wait_us_32(half_us);
        gpio_set_dir(sda, GPIO_IN);
        busy_wait_us_32(half_us);
    }
    return n;
}

static int enc_raw(uint16_t *raw) {
    uint8_t b[2];
    if (!enc_read(AS5600_REG_RAW_ANGLE_H, b, sizeof b)) return 0;
    *raw = (uint16_t)((((uint16_t)b[0] << 8) | b[1]) & AS5600_RAW_MASK);
    return 1;
}

/* STATUS(자석 감지) + 원값각. 쉬는 동안과 부팅 때 */
static int enc_read_full(uint8_t *st, uint16_t *raw) {
    if (!enc_read(AS5600_REG_STATUS, st, 1)) return 0;
    s_st.status = *st;
    if (!(*st & AS5600_ST_MD)) {
        s_st.why = PTR_WHY_NO_MAGNET;
        return 0;
    }
    return enc_raw(raw);
}

static float enc_angle(uint16_t raw) { return ZERO_OK ? pm_enc_angle(raw, ENC_ZERO_RAD) : pm_raw_angle(raw); }

/* 켤 때는 전원 먼저, 끌 때는 펄스 먼저. 펄스 폭은 다음 PWM 주기부터, 전원은 바로 */
static void hw_out(uint8_t power, uint8_t pulse_on, uint16_t pulse_us) {
    if (power && !s_power) gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 1);
    pwm_set_chan_level(s_slice, s_chan, pulse_on ? pulse_us : 0u);
    if (!power && s_power) gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 0);
    s_power = power;
    s_pulse_on = pulse_on;
    s_pulse_us = pulse_on ? pulse_us : 0u;
}

int ptr_drv_state(void) {
    if (!ZERO_OK && s_pm.state != PM_FAULT) return s_lost ? PM_FAULT : PTR_ST_NO_ZERO;
    return s_pm.state;
}

static void log_ptr(uint64_t now) {
    uint8_t p[LOG_PTR_PAYLOAD_LEN];
    uint8_t st = (uint8_t)ptr_drv_state();
    size_t n = log_ptr_payload(p, s_pm.cmd * DEG_PER_RAD, s_pulse_us, s_enc * DEG_PER_RAD, st, s_power);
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
    if (now - s_t_log < (uint64_t)P_SYS_TICK_US) return;
    if (pm_active(&s_pm) || absf(mx_wrap_pi(s_enc - s_enc_log)) >= P_PTR_STALL_MIN_PROGRESS_SI) log_ptr(now);
}

int ptr_drv_init(uint64_t now) {
    gpio_init(P_PWR_PINS_SERVO_EN_GPIO);   /* 서보 전원 끔(pwr_sw가 부팅 때 이미 낮게 둔다) */
    gpio_put(P_PWR_PINS_SERVO_EN_GPIO, 0);
    gpio_set_dir(P_PWR_PINS_SERVO_EN_GPIO, GPIO_OUT);
    s_power = 0;
    gpio_set_function(P_PTR_PINS_PWM_GPIO, GPIO_FUNC_PWM);
    s_slice = pwm_gpio_to_slice_num(P_PTR_PINS_PWM_GPIO);
    s_chan = pwm_gpio_to_channel(P_PTR_PINS_PWM_GPIO);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_int(&c, clock_get_hz(clk_sys) / US_PER_S);         /* 1 계수 = 1 µs */
    pwm_config_set_wrap(&c, (uint16_t)(US_PER_S / (uint32_t)P_PTR_PULSE_FREQ - 1u));   /* 주기 1/PTR.PULSE.freq */
    pwm_init(s_slice, &c, true);
    hw_out(0, 0, 0);
    uint8_t cleared = i2c_bus_clear(P_PTR_PINS_ENC_SDA_GPIO, P_PTR_PINS_ENC_SCL_GPIO);
    i2c_init(ENC_I2C, (uint)P_PTR_ENC_I2C_HZ);
    gpio_set_function(P_PTR_PINS_ENC_SDA_GPIO, GPIO_FUNC_I2C);
    gpio_set_function(P_PTR_PINS_ENC_SCL_GPIO, GPIO_FUNC_I2C);
    gpio_pull_up(P_PTR_PINS_ENC_SDA_GPIO);
    gpio_pull_up(P_PTR_PINS_ENC_SCL_GPIO);
    pm_map_t m = {P_PTR_MAP_US_PER_DEG, (float)P_PTR_MAP_US_AT_ZERO};   /* VERIFY: 보정 레코드의 PTR.MAP(세션 4) */
    pm_init(&s_pm, &m);
    as_init(&s_spans);
    memset(&s_st, 0, sizeof s_st);
    s_st.bus_clear = cleared;
    uint8_t st = 0;
    uint16_t raw = 0;
    uint64_t t0 = time_us_64();
    int ok = 0;
    for (;;) {   /* §13 #53 ⑦과 같은 창: PTR.STALL.window 동안 이어진 실패만 고장 */
        s_st.boot_tries++;
        ok = enc_read_full(&st, &raw);
        if (ok || time_us_64() - t0 >= (uint64_t)P_PTR_STALL_WINDOW_US) break;
        s_st.enc_err++;
        busy_wait_us_32((uint32_t)P_SYS_TICK_US);   /* 쉬는 동안의 판독 간격(ptr_drv_poll)과 같다 */
    }
    s_st.enc_ok = (uint8_t)ok;
    if (ok) s_st.why = PTR_WHY_NONE;
    s_t_read = now;
    if (ok) {
        s_enc = enc_angle(raw);
        s_have_enc = 1;
        s_t_ok = now;
    } else {   /* 엔코더 없음·자석 없음: 구동하지 않는다(§6.4 부팅 "자석 감지 상태가 나쁘면 FAULT(PTR)") */
        if (ZERO_OK) pm_fault(&s_pm);
        else s_lost = 1;   /* 영점 없음: 고정하지 않고 다시 읽는다 */
        s_st.enc_fault++;
    }
    log_ptr(now);
    return ptr_drv_usable();
}

int ptr_drv_usable(void) {
    return ZERO_OK && s_have_enc && s_pm.state != PM_STALLED && s_pm.state != PM_FAULT;
}

int ptr_drv_active(void) { return pm_active(&s_pm); }
float ptr_drv_target(void) { return s_pm.target; }
float ptr_drv_angle(void) { return s_enc; }

uint64_t ptr_drv_expect(float theta_rad, uint64_t now) {
    if (!ptr_drv_usable()) return 0;
    return pm_expect_end(now, theta_rad, s_enc);
}

int ptr_drv_move(float theta_rad, uint64_t now) {
    if (!ptr_drv_usable()) return 0;
    if (!pm_start(&s_pm, now, theta_rad, s_enc)) return 0;
    hw_out(1, 1, pm_pulse_us(&s_pm.map, s_enc, 0.0f));   /* 첫 펄스는 지금 엔코더각(§6.4): 튀지 않게 */
    s_st.moves++;
    s_t_read = now;
    log_ptr(now);
    return 1;
}

int ptr_drv_stop(uint64_t now) {
    int was = pm_abort(&s_pm, s_enc);
    hw_out(0, 0, 0);
    if (was) {
        s_st.abort_n++;
        log_ptr(now);
    }
    return was;
}

void ptr_drv_poll(uint64_t now, ptr_ev_t *ev) {
    memset(ev, 0, sizeof *ev);
    if (s_pm.state == PM_FAULT) return;   /* 세션 동안 고장: 읽지도 구동하지도 않는다 */
    int active = pm_active(&s_pm);
    /* 잃은 동안은 window마다 한 번(버스가 붙잡혀 판독마다 PTR.ENC_POLL을 다 쓰는 경우에도 루프를 덜 막게) */
    uint64_t gap = active ? (uint64_t)P_PTR_ENC_POLL_US : s_lost ? (uint64_t)P_PTR_STALL_WINDOW_US : (uint64_t)P_SYS_TICK_US;
    if (now - s_t_read < gap) return;
    s_t_read = now;
    uint8_t st = s_st.status;
    uint16_t raw = 0;
    int ok = active ? enc_raw(&raw) : enc_read_full(&st, &raw);   /* 쉬는 동안만 STATUS(자석 감지)도 */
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
            hw_out(0, 0, 0);
            ev->enc_fault = 1;
            s_st.enc_fault++;
            log_ptr(now);
        }
        return;
    }
    s_t_ok = now;
    s_enc = enc_angle(raw);
    s_have_enc = 1;
    if (s_lost) {
        s_lost = 0;
        ev->enc_recover = 1;
    }
    if (!ZERO_OK) {   /* 영점 없음: 원값각만 남긴다(규칙 3) */
        maybe_log(now);
        return;
    }
    pm_out_t o;
    pm_step(&s_pm, now, s_enc, &o);
    hw_out(o.power, o.pulse_on, o.pulse_us);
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

void ptr_drv_get_stats(ptr_drv_stats_t *out) { *out = s_st; }
