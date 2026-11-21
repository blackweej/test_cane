/* vib_gpio (명세 §6.7). 설명은 vib_gpio.h. 코어1에서 만든 알람 풀이라 알람 IRQ가 코어1에 걸린다(us_seq.c와 같은 방식).
 * VERIFY: GP27 → AO3400 게이트 극성(높음 = 켬)과 리셋 중 게이트 풀다운(docs/test1_bench.md §2), 1027 코일 전류. */
#include "vib_gpio.h"

#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "params.h"
#include "pico/time.h"

#define VIB_POOL_TIMERS 2   /* 알람 풀 칸 수(배열 크기 성격): 한 번에 엣지 하나만 걸린다 */

static alarm_pool_t *s_pool;
static uint32_t s_seg[VIB_SEG_MAX];
static int s_n, s_i;
static alarm_id_t s_alarm;

static int64_t edge_cb(alarm_id_t id, void *user) {
    (void)id;
    (void)user;
    s_alarm = 0;
    s_i++;
    if (s_i >= s_n) {
        gpio_put(P_VIB_PIN_GPIO, 0);
        return 0;
    }
    gpio_put(P_VIB_PIN_GPIO, (s_i % 2) == 0);   /* 짝수 번째 구간이 켜짐 */
    return -(int64_t)s_seg[s_i];               /* 음수: 이 콜백이 불린 예정 시각 기준으로 다시(밀림 없음) */
}

int vib_gpio_init(void) {
    gpio_init(P_VIB_PIN_GPIO);
    gpio_put(P_VIB_PIN_GPIO, 0);
    gpio_set_dir(P_VIB_PIN_GPIO, GPIO_OUT);
    s_pool = alarm_pool_create_with_unused_hardware_alarm(VIB_POOL_TIMERS);
    return s_pool != 0;
}

void vib_gpio_stop(void) {
    uint32_t irq = save_and_disable_interrupts();
    if (s_alarm) alarm_pool_cancel_alarm(s_pool, s_alarm);
    s_alarm = 0;
    s_n = 0;
    gpio_put(P_VIB_PIN_GPIO, 0);
    restore_interrupts(irq);
}

void vib_gpio_play(const uint32_t *seg, int n) {
    vib_gpio_stop();
    if (!s_pool || n <= 0) return;
    if (n > VIB_SEG_MAX) n = VIB_SEG_MAX;
    uint32_t irq = save_and_disable_interrupts();
    for (int k = 0; k < n; k++) s_seg[k] = seg[k];
    s_n = n;
    s_i = 0;
    gpio_put(P_VIB_PIN_GPIO, 1);   /* 첫 켜짐은 즉시(F1 300 ms 요구) */
    alarm_id_t a = alarm_pool_add_alarm_in_us(s_pool, s_seg[0], edge_cb, 0, true);
    s_alarm = a > 0 ? a : 0;
    if (a <= 0) gpio_put(P_VIB_PIN_GPIO, 0);   /* 알람을 못 걸면 켜 둔 채로 두지 않는다 */
    restore_interrupts(irq);
}
