#include "pwr_sw.h"

#include "hardware/gpio.h"
#include "params.h"

static uint64_t s_next_on, s_next_off;
static uint8_t s_on;
static uint64_t s_on_since;
static pwr_sw_stats_t s_st;

static void out_pin(uint pin, int level) {
    gpio_init(pin);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}

void pwr_sw_init(uint64_t now_us) {
    out_pin(P_PWR_PINS_PI_EN_GPIO, 0);      /* Pi 전원 끔(S5까지) */
    out_pin(P_PWR_PINS_SERVO_EN_GPIO, 0);   /* 서보 전원 끔(S4까지) */
    out_pin(P_PWR_PINS_KEEPALIVE_GPIO, 0);
    out_pin(P_PWR_PINS_US_LDO_EN_GPIO, 1);  /* 두 초음파 AP2112K EN 켬 */
    s_next_on = now_us + (uint64_t)P_PWR_KEEPALIVE_PERIOD_US;
    s_on = 0;
}

void pwr_sw_tick(uint64_t now_us) {
    if (!s_on && now_us >= s_next_on) {
        gpio_put(P_PWR_PINS_KEEPALIVE_GPIO, 1);
        s_on = 1;
        s_on_since = now_us;
        s_next_off = now_us + (uint64_t)P_PWR_KEEPALIVE_ON_US;
        s_next_on += (uint64_t)P_PWR_KEEPALIVE_PERIOD_US;
        if (s_next_on <= now_us) s_next_on = now_us + (uint64_t)P_PWR_KEEPALIVE_PERIOD_US;  /* 오래 막혔으면 다시 맞춤 */
        s_st.keepalive_pulses++;
    } else if (s_on && now_us >= s_next_off) {
        gpio_put(P_PWR_PINS_KEEPALIVE_GPIO, 0);
        s_on = 0;
        s_st.keepalive_on_us += now_us - s_on_since;
    }
}

void pwr_sw_get_stats(pwr_sw_stats_t *out) { *out = s_st; }
