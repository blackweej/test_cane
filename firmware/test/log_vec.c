/* 로그 레코드 C 하네스 (tools/check_log_records.py가 부른다). 호스트 전용.
 * 고정된 입력으로 레코드 프레임을 만들어 "이름 16진" 한 줄씩 낸다. 같은 입력을 check_log_records.py가 Python으로 만든다.
 * 입력 값은 경계(u64 큰 시각, 0xFFFF, 음수, 255 B 조각)를 일부러 넣었다. */
#include <stdio.h>
#include <string.h>

#include "log_frame.h"

static void emit(const char *name, uint64_t t, uint8_t kind, const uint8_t *p, size_t n) {
    uint8_t f[LOG_FRAME_MAX];
    size_t len = log_frame_encode(f, t, kind, p, n);
    printf("%s", name);
    for (size_t i = 0; i < len; i++) printf(" %02X", f[i]);
    printf("\n");
}

int main(void) {
    uint8_t p[LOG_PAYLOAD_MAX];
    size_t n;

    const int16_t w[3] = {-32768, 1, 32767}, a[3] = {-1, 0, 2048};
    n = log_imu_payload(p, w, a, 0xFEDCBA98u, LOG_IMU_FLAG_DEN);
    emit("imu", 0x0123456789ABCDEFull, LK_IMU, p, n);

    n = log_us_payload(p, LOG_US_CH_DOWN, 1000000123ull, 1000006000ull, 1008, 0);
    emit("us_down", 1000000000ull, LK_US, p, n);
    n = log_us_payload(p, LOG_US_CH_UP, 0, 0, LOG_US_R_INVALID, LOG_US_ST_NOECHO | LOG_US_ST_NO_RESPONSE);
    emit("us_up_dead", 0xFFFFFFFFFFFF0000ull, LK_US, p, n);
    n = log_us_payload(p, LOG_US_CH_UP, 77, 38077, LOG_US_R_INVALID, LOG_US_ST_NOECHO | LOG_US_ST_FALL_TIMEOUT);
    emit("us_up_hold", 5, LK_US, p, n);

    log_tof_zone_t z[LOG_TOF_ZONES_PER_HALF];
    for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++) {
        z[i].dist_mm = (uint16_t)(i * 97);
        z[i].sigma_mm = (uint16_t)(i == 31 ? 0xFFFF : i);
        z[i].status = (uint8_t)(i % 13);
    }
    n = log_tof_payload(p, 0xFFFF, 1, 123456789ull, 123470000ull, z);
    emit("tof_half1", 123450000ull, LK_TOF, p, n);

    n = log_act_payload(p, LOG_ACT_SERVO, 513, 10, 20);
    emit("act", 9, LK_ACT, p, n);
    n = log_ptr_payload(p, -90.0f, 2500, 0.125f, 3, 1);
    emit("ptr", 11, LK_PTR, p, n);
    n = log_evt_payload(p, 13, 0, 1, -2);
    emit("evt", 12, LK_EVT, p, n);
    n = log_btn_payload(p, 0, 1);
    emit("btn", 13, LK_BTN, p, n);
    const uint8_t ble[] = {0x01, 0x02, 0xFF};
    n = log_ble_in_payload(p, 0x0002, ble, sizeof ble);
    emit("ble_in", 14, LK_BLE_IN, p, n);

    log_cfg_t c = {9, 0, 0, LOG_BUILD_LOG_USB | LOG_BUILD_CAL_SVC, 1, LOG_REBOOT_BOR, 0x00020000u, 0x78563412u, 0};
    char text[LOG_CFG_TEXT_MAX];
    for (size_t i = 0; i < sizeof text; i++) text[i] = (char)('A' + (char)(i % 26));
    n = log_cfg_payload(p, &c, 0, 2, text, sizeof text);
    emit("cfg_full", 0, LK_CFG, p, n);
    n = log_cfg_payload(p, &c, 1, 2, "IMU.FS.gyro,US.GUARD", 20);
    emit("cfg_part", 0, LK_CFG, p, n);
    printf("cfg_too_long %d\n", (int)log_cfg_payload(p, &c, 0, 1, text, sizeof text + 1));

    emit("text", 1, LK_TEXT, (const uint8_t *)"LOGDROP imu=0", 13);
    return 0;
}
