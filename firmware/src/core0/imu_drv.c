/* imu_drv (명세 §4.1). 레지스터·비트·열거값은 모두 ST ism330dhcx-pid(커밋 7b99561, firmware/third_party)에서 인용한다.
 *
 * 부팅 설정 (ST 드라이버 함수, 코어0 루프 진입 전):
 *   CTRL3_C sw_reset → CTRL9_XL device_conf = 1(DS13012 Rev 7 CTRL9_XL 설명: "recommended to always set this bit to 1");
 *   bdu = 1, if_inc = 1;  CTRL4_C i2c_disable = 1(SPI 전용)
 *   CTRL1_XL odr = 1666 Hz 코드, fs = IMU.FS_XL;  CTRL2_G odr = 1666 Hz 코드, fs = IMU.FS_G
 *   CTRL10_C timestamp_en = 1;  FIFO_CTRL3 bdr_xl = bdr_gy = 1667 Hz 코드;  FIFO_CTRL4 STREAM, dec_ts_batch = DEC_1
 *   FIFO 워터마크 = IMU.FIFO_WATERMARK_T × IMU.ODR × 3 낱말(자이로·가속도·타임스탬프)
 *   INT1_CTRL int1_fifo_th = 1
 *   DEN: CTRL6_C den_mode = IMU.DEN_MODE, CTRL9_XL den_lh = 1(높음 활성), den_xl_g = STAMP_IN_GY_DATA, den_z = 1, den_x = den_y = 0
 *     DEN 입력은 칩의 INT2 핀이다(AN5398 Rev 3 §4.8). den_mode는 표시 모드여야 한다: EDGE_TRIGGER는 자이로를 DEN 주기로 솎아 낸다(§4.8.1).
 * 판독 (RAM, 레지스터 직접): FIFO_STATUS1·2(0x3A–0x3B)로 낱말 수 → 낱말마다 0x78부터 7 B.
 *
 * 데이터시트 대조 (DS13012 Rev 7, 2026-11-05):
 *   - SPI: 첫 비트(MSB) RW = 1이 읽기, 다음 7비트가 주소. SPC는 CS가 높을 때 높게 멈추고 오름에서 잡는다(21쪽, 모드 3과 맞음). 최대 10 MHz.
 *   - INT1: CTRL3_C H_LACTIVE 기본 0 = 높음 활성, PP_OD 기본 0 = 푸시풀.
 *   - DEC_1: 타임스탬프 쓰기 주기 = max(BDR_XL, BDR_GY)(표 31). 표본마다 하나이고 워터마크 낱말 수 3의 근거다.
 * ODR 열거 이름은 1666 Hz, 레지스트리 IMU.ODR은 1667 Hz(데이터시트 1.66 kHz). 같은 설정으로 본다.
 * VERIFY: 실기에서 DEN 표시가 펄스마다 하나 찍히는지, 오름 뒤인지 내림 뒤인지(S0 M7-0). AN5398 표 22는 Edge라고만 적었다. S1 로그의 DEN 비율과 시계 잔차로 확인한다. */
#include "imu_drv.h"

#include <string.h>

#include "att_prop.h"
#include "still_det.h"
#include "clock_map.h"
#include "core_shared.h"
#include "fw_time.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/spi.h"
#include "imu_fifo.h"
#include "ism330dhcx_reg.h"
#include "params.h"
#include "pico/stdlib.h"

#define SPI_READ_BIT 0x80u          /* DS13012 Rev 7 21쪽: 첫 비트 RW = 1 */
#define SPI_FIFO_DEPTH 8u           /* PL022 FIFO 깊이: pico-sdk 2.3.1 hardware_spi/spi.c 89행 */
#define FIFO_STATUS_LEN 2u
#define FIFO_DIFF_HI_MASK 0x03u     /* FIFO_STATUS2 diff_fifo:2 (ism330dhcx_fifo_status2_t bit1:0) */
#define FIFO_OVR_LATCHED 0x08u      /* FIFO_STATUS2 over_run_latched (bit3) */
#define FIFO_OVR_IA 0x40u           /* FIFO_STATUS2 fifo_ovr_ia (bit6) */
#define WORDS_PER_SAMPLE 3u         /* 자이로·가속도·타임스탬프 (DEC_1, DS13012 표 31) */
#define BOOT_RESET_WAIT_MS 10u      /* sw_reset 비트가 내려가기를 기다리는 간격(상한은 아래 횟수) */
#define BOOT_RESET_TRIES 10

#if P_IMU_PINS_SPI_INST == 0
#define IMU_SPI_HW spi0_hw
#define IMU_SPI_INST spi0
#else
#define IMU_SPI_HW spi1_hw
#define IMU_SPI_INST spi1
#endif

#define CS_MASK (1u << P_IMU_PINS_CS_GPIO)
#define INT1_MASK (1u << P_IMU_PINS_INT1_GPIO)

/* ── 레지스트리 값 → ST 열거 (데이터시트 표의 부호화) ── */
#if P_IMU_ODR == 1667
#define ODR_XL ISM330DHCX_XL_ODR_1666Hz
#define ODR_GY ISM330DHCX_GY_ODR_1666Hz
#define BDR_XL ISM330DHCX_XL_BATCHED_AT_1667Hz
#define BDR_GY ISM330DHCX_GY_BATCHED_AT_1667Hz
#else
#error "IMU.ODR에 대응하는 ST ODR 코드를 이 표에 더하세요(ism330dhcx_odr_xl_t)"
#endif
/* 감도 열은 ST 변환식의 상수(ism330dhcx_reg.c from_fs*_to_mdps, from_fs*_to_mg). IMU.SENS_*가 레인지와 짝이 맞는지 본다 */
#if P_IMU_FS_G == 2000
#define FS_GY ISM330DHCX_2000dps
#define ST_SENS_G 70.0f      /* ism330dhcx_from_fs2000dps_to_mdps */
#elif P_IMU_FS_G == 4000
#define FS_GY ISM330DHCX_4000dps
#define ST_SENS_G 140.0f     /* ism330dhcx_from_fs4000dps_to_mdps */
#elif P_IMU_FS_G == 1000
#define FS_GY ISM330DHCX_1000dps
#define ST_SENS_G 35.0f      /* ism330dhcx_from_fs1000dps_to_mdps */
#else
#error "IMU.FS_G에 대응하는 ST 코드를 이 표에 더하세요(ism330dhcx_fs_g_t)"
#endif
#if P_IMU_FS_XL == 16
#define FS_XL ISM330DHCX_16g
#define ST_SENS_XL 0.488f    /* ism330dhcx_from_fs16g_to_mg */
#elif P_IMU_FS_XL == 8
#define FS_XL ISM330DHCX_8g
#define ST_SENS_XL 0.244f    /* ism330dhcx_from_fs8g_to_mg */
#else
#error "IMU.FS_XL에 대응하는 ST 코드를 이 표에 더하세요(ism330dhcx_fs_xl_t)"
#endif
_Static_assert(P_IMU_SENS_G == ST_SENS_G, "IMU.SENS_G가 IMU.FS_G의 ST 감도와 다르다");
_Static_assert(P_IMU_SENS_XL == ST_SENS_XL, "IMU.SENS_XL이 IMU.FS_XL의 ST 감도와 다르다");

/* ───────────────────────── RAM 판독 경로 (코어0 루프) ───────────────────────── */

static uint64_t s_last_read_us;
static uint8_t s_have_last;
static imu_fifo_state_t s_fifo;
static uint32_t s_ts_hi;           /* 칩 타임스탬프 u32 넘어감 횟수 */
static uint32_t s_ts_prev;
static uint8_t s_den_prev;

/* 같은 순서: pico-sdk 2.3.1 spi.c 84–104행 spi_write_read_blocking(FIFO 깊이를 넘겨 보내지 않음) */
static void __not_in_flash_func(spi_read_reg)(uint8_t reg, uint8_t *dst, uint32_t n) {
    spi_hw_t *const hw = IMU_SPI_HW;
    uint32_t tx = n + 1u, rx = n + 1u;
    sio_hw->gpio_clr = CS_MASK;
    while (rx) {
        if (tx && (hw->sr & SPI_SSPSR_TNF_BITS) && rx < tx + SPI_FIFO_DEPTH) {
            hw->dr = (tx == n + 1u) ? (uint32_t)(reg | SPI_READ_BIT) : 0u;
            tx--;
        }
        if (hw->sr & SPI_SSPSR_RNE_BITS) {
            uint8_t b = (uint8_t)hw->dr;
            if (rx <= n) dst[n - rx] = b;
            rx--;
        }
    }
    sio_hw->gpio_set = CS_MASK;
}

static void __not_in_flash_func(handle_sample)(const imu_raw_t *s, uint64_t t_read) {
    core0_stats_t *st = &g_core0_stats;
    if (!g_core1_ready) {  /* 코어1 초기화 중: FIFO만 비운다(넘침 방지) */
        st->boot_skip++;
        return;
    }
    st->samples++;
    if (s->flags & IMU_FIFO_TS_STALE) st->ts_stale++;
    /* 칩 시각 펼침: u32 × IMU.TS_LSB µs (ST from_lsb_to_nsec = lsb × 25000 ns) */
    if (s->chip_ts < s_ts_prev) s_ts_hi++;
    s_ts_prev = s->chip_ts;
    uint64_t t_imu_us = (((uint64_t)s_ts_hi << 32) | s->chip_ts) * (uint64_t)P_IMU_TS_LSB_US;

    uint8_t den = s->flags & IMU_FIFO_DEN;
    if (den) st->den_marks++;
    if (den && !s_den_prev) clock_map_den_sample(t_imu_us, t_read);
    s_den_prev = den;
    clock_map_count_sample();

    uint64_t t_pico;
    if (!clock_map_time(t_imu_us, &t_pico)) t_pico = t_read;  /* 대응 전: 판독 시각(플래그는 clk_valid 통계) */
    float w[3];
    for (int i = 0; i < 3; i++) w[i] = (float)s->gyro[i] * P_IMU_SENS_G_SI;   /* ST from_fs2000dps_to_mdps의 SI판 */
    att_prop_sample(w, t_pico, clock_map_dt());
    still_det_sample(w, s->accel, t_pico);

    imu_log_entry_t e;
    e.t_read = t_read;
    e.raw = *s;
    if (!imu_log_q_push(&g_imu_log_q, &e)) st->log_q_drops++;
}

void __not_in_flash_func(imu_drv_poll)(uint64_t now_us) {
    core0_stats_t *st = &g_core0_stats;
    const int int1 = (sio_hw->gpio_in & INT1_MASK) != 0u;
    if (!int1 && s_have_last && now_us - s_last_read_us < (uint64_t)P_IMU_FIFO_WATERMARK_T_US) return;
    if (!int1) st->int_miss++;  /* 워터마크 시간이 지나도 INT1이 서지 않음 */
    if (s_have_last) {
        uint64_t gap = now_us - s_last_read_us;
        uint32_t g32 = gap > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)gap;
        if (g32 > st->read_gap_max_us) st->read_gap_max_us = g32;
        if (gap > (uint64_t)P_IMU_FIFO_READ_MAX_US) st->read_gap_violations++;  /* I12 */
    }
    s_last_read_us = now_us;
    s_have_last = 1;
    st->fifo_reads++;

    uint8_t stat[FIFO_STATUS_LEN];
    spi_read_reg(ISM330DHCX_FIFO_STATUS1, stat, FIFO_STATUS_LEN);
    uint32_t words = ((uint32_t)(stat[1] & FIFO_DIFF_HI_MASK) << 8) | stat[0];
    if (stat[1] & (FIFO_OVR_LATCHED | FIFO_OVR_IA)) st->fifo_overrun++;
    for (uint32_t i = 0; i < words; i++) {
        uint8_t w[IMU_FIFO_WORD_LEN];
        spi_read_reg(ISM330DHCX_FIFO_DATA_OUT_TAG, w, IMU_FIFO_WORD_LEN);
        imu_raw_t s;
        if (imu_fifo_push(&s_fifo, w, &s)) handle_sample(&s, now_us);
    }
    if (words && g_core1_ready) still_det_batch(now_us);   /* FIFO 묶음 하나의 끝: 정지 판정(식 4-4) */
    st->fifo_words += words;
    st->orphan_words = s_fifo.n_orphan;
    st->cfg_change = s_fifo.n_cfg_change;
}

/* ───────────────────────── 부팅 설정 (플래시, 루프 진입 전) ───────────────────────── */

static int32_t boot_write(void *h, uint8_t reg, const uint8_t *data, uint16_t len) {
    (void)h;
    uint8_t a = reg;  /* 쓰기: MSB 0 */
    gpio_put(P_IMU_PINS_CS_GPIO, 0);
    spi_write_blocking(IMU_SPI_INST, &a, 1);
    spi_write_blocking(IMU_SPI_INST, data, len);
    gpio_put(P_IMU_PINS_CS_GPIO, 1);
    return 0;
}

static int32_t boot_read(void *h, uint8_t reg, uint8_t *data, uint16_t len) {
    (void)h;
    uint8_t a = (uint8_t)(reg | SPI_READ_BIT);
    gpio_put(P_IMU_PINS_CS_GPIO, 0);
    spi_write_blocking(IMU_SPI_INST, &a, 1);
    spi_read_blocking(IMU_SPI_INST, 0, data, len);
    gpio_put(P_IMU_PINS_CS_GPIO, 1);
    return 0;
}

static void boot_delay(uint32_t ms) { sleep_ms(ms); }

static int den_mode_code(void) {
    /* IMU.DEN_MODE 문자열 → ism330dhcx_den_mode_t */
    if (!strcmp(P_IMU_DEN_MODE, "EDGE_TRIGGER")) return ISM330DHCX_EDGE_TRIGGER;
    if (!strcmp(P_IMU_DEN_MODE, "LEVEL_TRIGGER")) return ISM330DHCX_LEVEL_TRIGGER;
    if (!strcmp(P_IMU_DEN_MODE, "LEVEL_LETCHED")) return ISM330DHCX_LEVEL_LETCHED;
    if (!strcmp(P_IMU_DEN_MODE, "LEVEL_FIFO")) return ISM330DHCX_LEVEL_FIFO;
    return -1;
}

int imu_drv_boot_init(void) {
    imu_fifo_init(&s_fifo);
    spi_init(IMU_SPI_INST, P_IMU_SPI_HZ);
    spi_set_format(IMU_SPI_INST, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);  /* 모드 3 (명세 §4.1 "모드 0 또는 3") */
    gpio_set_function(P_IMU_PINS_SCK_GPIO, GPIO_FUNC_SPI);
    gpio_set_function(P_IMU_PINS_MOSI_GPIO, GPIO_FUNC_SPI);
    gpio_set_function(P_IMU_PINS_MISO_GPIO, GPIO_FUNC_SPI);
    gpio_init(P_IMU_PINS_CS_GPIO);
    gpio_put(P_IMU_PINS_CS_GPIO, 1);
    gpio_set_dir(P_IMU_PINS_CS_GPIO, GPIO_OUT);
    gpio_init(P_IMU_PINS_INT1_GPIO);
    gpio_set_dir(P_IMU_PINS_INT1_GPIO, GPIO_IN);

    stmdev_ctx_t ctx = {.write_reg = boot_write, .read_reg = boot_read, .mdelay = boot_delay, .handle = NULL};
    uint8_t id = 0;
    ism330dhcx_device_id_get(&ctx, &id);
    g_core0_stats.spi_whoami = id;
    if (id != ISM330DHCX_ID) return 0;

    ism330dhcx_reset_set(&ctx, PROPERTY_ENABLE);
    uint8_t rst = 1;
    for (int i = 0; i < BOOT_RESET_TRIES && rst; i++) {
        boot_delay(BOOT_RESET_WAIT_MS);
        ism330dhcx_reset_get(&ctx, &rst);
    }
    if (rst) return 0;
    int den = den_mode_code();
    if (den < 0) return 0;

    ism330dhcx_device_conf_set(&ctx, PROPERTY_ENABLE);
    ism330dhcx_i2c_interface_set(&ctx, ISM330DHCX_I2C_DISABLE);
    ism330dhcx_block_data_update_set(&ctx, PROPERTY_ENABLE);
    ism330dhcx_auto_increment_set(&ctx, PROPERTY_ENABLE);
    ism330dhcx_xl_full_scale_set(&ctx, FS_XL);
    ism330dhcx_gy_full_scale_set(&ctx, FS_GY);
    ism330dhcx_fifo_watermark_set(&ctx, (uint16_t)(P_IMU_FIFO_WATERMARK_T_SI * P_IMU_ODR_SI * (float)WORDS_PER_SAMPLE));
    ism330dhcx_fifo_xl_batch_set(&ctx, BDR_XL);
    ism330dhcx_fifo_gy_batch_set(&ctx, BDR_GY);
    ism330dhcx_fifo_timestamp_decimation_set(&ctx, ISM330DHCX_DEC_1);
    ism330dhcx_fifo_mode_set(&ctx, ISM330DHCX_STREAM_MODE);
    ism330dhcx_timestamp_set(&ctx, PROPERTY_ENABLE);

    ism330dhcx_den_mode_set(&ctx, (ism330dhcx_den_mode_t)den);
    ism330dhcx_den_polarity_set(&ctx, ISM330DHCX_DEN_ACT_HIGH);
    ism330dhcx_den_enable_set(&ctx, ISM330DHCX_STAMP_IN_GY_DATA);
    ism330dhcx_den_mark_axis_x_set(&ctx, PROPERTY_DISABLE);
    ism330dhcx_den_mark_axis_y_set(&ctx, PROPERTY_DISABLE);
    ism330dhcx_den_mark_axis_z_set(&ctx, PROPERTY_ENABLE);

    ism330dhcx_int1_ctrl_t int1 = {0};
    int1.int1_fifo_th = 1;
    ism330dhcx_write_reg(&ctx, ISM330DHCX_INT1_CTRL, (uint8_t *)&int1, 1);

    /* 마지막에 ODR을 켠다(그 전 설정 중에는 FIFO가 차지 않게) */
    ism330dhcx_xl_data_rate_set(&ctx, ODR_XL);
    ism330dhcx_gy_data_rate_set(&ctx, ODR_GY);
    g_core0_stats.imu_ok = 1;
    return 1;
}
