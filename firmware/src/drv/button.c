#include "button.h"

#include "hardware/gpio.h"
#include "log_frame.h"
#include "params.h"
#include "rec.h"

#define BUTTON_ID 0

static uint8_t s_stable, s_raw;
static uint64_t s_raw_since;

static uint8_t pressed_now(void) { return gpio_get(P_SYS_BTN_PIN_GPIO) ? 0u : 1u; }

void button_init(void) {
    gpio_init(P_SYS_BTN_PIN_GPIO);
    gpio_set_dir(P_SYS_BTN_PIN_GPIO, GPIO_IN);
    gpio_pull_up(P_SYS_BTN_PIN_GPIO);
    s_stable = s_raw = 0;
}

void button_poll(uint64_t now_us) {
    uint8_t r = pressed_now();
    if (r != s_raw) {
        s_raw = r;
        s_raw_since = now_us;
        return;
    }
    if (r != s_stable && now_us - s_raw_since >= (uint64_t)P_SYS_BTN_DEBOUNCE_US) {
        s_stable = r;
        uint8_t p[LOG_BTN_PAYLOAD_LEN];
        size_t n = log_btn_payload(p, BUTTON_ID, r);
        rec_put(s_raw_since, LK_BTN, p, n);  /* 레코드 시각 = 바뀐 값이 처음 보인 시각 */
    }
}
