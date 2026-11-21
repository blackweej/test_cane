#include "button.h"

#include "hardware/gpio.h"
#include "log_frame.h"
#include "params.h"
#include "rec.h"

#define BUTTON_ID 0

static uint8_t s_stable, s_raw, s_long_sent;
static uint64_t s_raw_since, s_press_at;

static uint8_t pressed_now(void) { return gpio_get(P_SYS_BTN_PIN_GPIO) ? 0u : 1u; }

void button_init(void) {
    gpio_init(P_SYS_BTN_PIN_GPIO);
    gpio_set_dir(P_SYS_BTN_PIN_GPIO, GPIO_IN);
    gpio_pull_up(P_SYS_BTN_PIN_GPIO);
    s_stable = s_raw = 0;
}

int button_poll(uint64_t now_us) {
    uint8_t r = pressed_now();
    if (r != s_raw) {
        s_raw = r;
        s_raw_since = now_us;
        return BTN_EV_NONE;
    }
    if (r == s_stable && r && !s_long_sent && now_us - s_press_at >= (uint64_t)P_SYS_PAIR_HOLD_HOLD_US) {
        s_long_sent = 1;   /* 눌린 채 hold가 찼다: 페어링 창 */
        return BTN_EV_LONG;
    }
    if (r == s_stable || now_us - s_raw_since < (uint64_t)P_SYS_BTN_DEBOUNCE_US) return BTN_EV_NONE;
    s_stable = r;
    uint8_t p[LOG_BTN_PAYLOAD_LEN];
    size_t n = log_btn_payload(p, BUTTON_ID, r);
    rec_put(now_us, LK_BTN, p, n);   /* 받아들인 루프 시각(재생 입력) */
    if (r) {
        s_press_at = now_us;
        s_long_sent = 0;
        return BTN_EV_NONE;
    }
    return now_us - s_press_at < (uint64_t)P_SYS_BTN_SHORT_MAX_US ? BTN_EV_SHORT : BTN_EV_NONE;
}
