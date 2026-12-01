/* dist_tof (명세 §5.6). ULD 2.0.0(firmware/third_party/vl53l8cx_uld, 수정 금지) + 플랫폼 계층(drv/tof_plat).
 * - 해상도 8×8(VL53L8CX_RESOLUTION_8X8), 모드 TOF.RANGING_MODE, 주기 TOF.RATE(Hz), AUTONOMOUS면 적분 시간 TOF.INT_T(ms).
 *   ULD 2.0.0 api.h 58행: "Autonomous mode can be used to set a precise integration time, whereas continuous is always maximum."
 * - INT(GP21)의 내림 엣지 시각을 IRQ에서 찍는다. 열린 드레인이고 47 kΩ 풀업이 필요하다(VL53L8CX 데이터시트 표 3). 약 100 µs 뒤 스스로 풀린다(UM3109).
 *   열린 드레인이라 평소 높고 내림이 사건이다. 내부 풀업으로 충분한지는 VERIFY: 실기.
 *   INT 없이 FLT.TOF_NOFRAME 주기가 지나면 vl53l8cx_check_data_ready로 확인해 읽는다(그 레코드의 레코드 시각 = 판독 시작).
 * - 존 순서는 ULD 결과 배열 순서 그대로(0–31 반 프레임 0, 32–63 반 프레임 1). 존 방향은 S3(TOF.ZONE_DIR).
 * - 상태 코드 원값을 남긴다. ULD 2.0.0 api.h 주석 "5 & 9 means ranging OK"(TOF.VALID_STATUS 임시값의 근거).
 * LPn은 풀업 고정(§13 #38), 대기(IDLE 단발 감시)는 S3 idle_mon. */
#include "dist_tof.h"

#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "log_frame.h"
#include "params.h"
#include "pico/time.h"
#include "rec.h"
#include "vl53l8cx_api.h"

#if P_TOF_PINS_I2C_INST == 0
#define TOF_I2C i2c0
#else
#define TOF_I2C i2c1
#endif
#define US_PER_S 1e6f   /* 단위 정의 */
#define ZONES VL53L8CX_RESOLUTION_8X8

static VL53L8CX_Configuration s_dev;
static VL53L8CX_ResultsData s_res;
static volatile uint64_t s_int_t;
static volatile uint8_t s_int_flag;
static uint64_t s_last_frame_us, s_noframe_us;
static uint16_t s_seq;
static uint8_t s_ok;
static dist_tof_stats_t s_st;

static void tof_irq(uint gpio, uint32_t events) {
    if (gpio == P_TOF_PINS_INT_GPIO && (events & GPIO_IRQ_EDGE_FALL)) {
        s_int_t = time_us_64();
        s_int_flag = 1;
    }
}

int dist_tof_init(void) {
    i2c_init(TOF_I2C, P_TOF_I2C_HZ);
    gpio_set_function(P_TOF_PINS_SDA_GPIO, GPIO_FUNC_I2C);
    gpio_set_function(P_TOF_PINS_SCL_GPIO, GPIO_FUNC_I2C);
    gpio_pull_up(P_TOF_PINS_SDA_GPIO);  /* 약한 내부 풀업. 데이터시트 표 3은 외부 2.2 kΩ을 요구한다(VERIFY: 회로) */
    gpio_pull_up(P_TOF_PINS_SCL_GPIO);

    memset(&s_dev, 0, sizeof s_dev);
    s_dev.platform.address = VL53L8CX_DEFAULT_I2C_ADDRESS;
    uint8_t alive = 0;
    uint8_t st = vl53l8cx_is_alive(&s_dev, &alive);
    if (st || !alive) {
        s_st.init_status = 0x100u | st;
        return 0;
    }
    st = vl53l8cx_init(&s_dev);
    if (!st) st = vl53l8cx_set_resolution(&s_dev, VL53L8CX_RESOLUTION_8X8);
    int autonomous = !strcmp(P_TOF_RANGING_MODE, "AUTONOMOUS");
    if (!st) st = vl53l8cx_set_ranging_mode(&s_dev, autonomous ? VL53L8CX_RANGING_MODE_AUTONOMOUS
                                                               : VL53L8CX_RANGING_MODE_CONTINUOUS);
    if (!st) st = vl53l8cx_set_ranging_frequency_hz(&s_dev, (uint8_t)P_TOF_RATE);
    if (!st && autonomous) st = vl53l8cx_set_integration_time_ms(&s_dev, (uint32_t)P_TOF_INT_T);
    if (!st) st = vl53l8cx_start_ranging(&s_dev);
    s_st.init_status = st;
    if (st) return 0;

    gpio_init(P_TOF_PINS_INT_GPIO);
    gpio_set_dir(P_TOF_PINS_INT_GPIO, GPIO_IN);
    gpio_pull_up(P_TOF_PINS_INT_GPIO);
    gpio_set_irq_enabled_with_callback(P_TOF_PINS_INT_GPIO, GPIO_IRQ_EDGE_FALL, true, tof_irq);  /* 코어1 IRQ */
    s_noframe_us = (uint64_t)((float)P_FLT_TOF_NOFRAME / P_TOF_RATE_SI * US_PER_S);
    s_last_frame_us = time_us_64();
    s_ok = 1;
    return 1;
}

static dist_tof_frame_t s_frame;
static uint8_t s_frame_new;

static void read_frame(uint64_t t_rec) {
    uint64_t t0 = time_us_64();
    uint8_t st = vl53l8cx_get_ranging_data(&s_dev, &s_res);
    uint64_t t1 = time_us_64();
    uint32_t dur = (uint32_t)(t1 - t0);
    if (dur > s_st.read_us_max) s_st.read_us_max = dur;
    s_last_frame_us = t1;
    if (st) {
        s_st.read_errors++;
        return;
    }
    s_st.frames++;
    log_tof_zone_t z[LOG_TOF_ZONES_PER_HALF];
    uint8_t p[LOG_TOF_PAYLOAD_LEN];
    for (int half = 0; half < ZONES / LOG_TOF_ZONES_PER_HALF; half++) {
        for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++) {
            int k = half * LOG_TOF_ZONES_PER_HALF + i;
            int16_t d = s_res.distance_mm[k];
            z[i].dist_mm = d < 0 ? 0u : (uint16_t)d;
            z[i].sigma_mm = s_res.range_sigma_mm[k];
            z[i].status = s_res.target_status[k];
        }
        size_t n = log_tof_payload(p, s_seq, (uint8_t)half, t0, t1, z);
        rec_put(t_rec, LK_TOF, p, n);
        for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++) {   /* 판정 경로로 넘길 스냅샷(로그와 같은 값) */
            int k = half * LOG_TOF_ZONES_PER_HALF + i;
            s_frame.dist_mm[k] = z[i].dist_mm;
            s_frame.sigma_mm[k] = z[i].sigma_mm;
            s_frame.status[k] = z[i].status;
        }
    }
    s_frame.t_int = t_rec;
    s_frame.t_read0 = t0;
    s_frame.t_read1 = t1;
    s_frame.seq = s_seq;
    s_frame_new = 1;
    s_seq++;
}

void dist_tof_poll(uint64_t now_us) {
    if (!s_ok) return;
    if (s_int_flag) {
        uint64_t t = s_int_t;
        s_int_flag = 0;
        /* INT마다 새 프레임인지 먼저 묻는다. 실기(S1 기동, 2026-11-17)에서 내림 엣지가 프레임당 두 번(약 99 µs 간격) 잡혀
         * 같은 프레임을 두 번 읽었다. check_data_ready는 스트림 순번이 앞서 읽은 것과 같으면 준비 안 됨으로 답한다
         * (ULD 2.0.0 vl53l8cx_api.c 713–742행). VERIFY: 둘째 엣지의 원인(레벨 시프터를 거친 INT 풀림 추정, 오실로스코프). */
        uint8_t ready = 0;
        uint8_t st = vl53l8cx_check_data_ready(&s_dev, &ready);
        if (st) {
            s_st.read_errors++;
            s_st.go2_status = st;
        } else if (ready) {
            s_st.int_frames++;
            read_frame(t);
        } else {
            s_st.int_dup++;
        }
        return;
    }
    if (now_us - s_last_frame_us > s_noframe_us) {
        s_st.noframe_events++;
        uint8_t ready = 0;
        uint8_t st = vl53l8cx_check_data_ready(&s_dev, &ready);
        if (st) {   /* 센서가 멈춘 원인 진단(2026-11-29 재생 빌드: INT도 데이터 준비도 끝까지 오지 않았다) */
            s_st.read_errors++;
            s_st.go2_status = st;
        }
        if (!st && ready) {
            s_st.poll_frames++;
            read_frame(time_us_64());
        } else {
            s_last_frame_us = now_us;  /* 다음 확인은 한 주기 뒤 */
        }
    }
}

void dist_tof_get_stats(dist_tof_stats_t *out) { *out = s_st; }

int dist_tof_take_frame(dist_tof_frame_t *out) {
    if (!s_frame_new) return 0;
    *out = s_frame;
    s_frame_new = 0;
    return 1;
}
