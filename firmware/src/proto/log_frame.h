/* 로그 레코드 프레임 (명세 §10.1). 호스트 Python host/cane_log/kinds.py와 같은 바이트.
 * 레코드: t u64 | kind u8 | len u8 | payload.  프레임: A5 5A | 레코드 | crc16, CRC는 레코드 전체(t 포함).
 * 페이로드 배치는 명세 §10.2 표. 표가 정하지 않은 세부(상태 비트 3, CFG 뒷부분)는 [제안, S1]로 여기와 kinds.py에 같이 적는다.
 * tools/check_log_records.py가 C와 Python 인코더의 바이트가 같은지 본다. */
#ifndef CANE_PROTO_LOG_FRAME_H
#define CANE_PROTO_LOG_FRAME_H

#include <stddef.h>
#include <stdint.h>

#define LOG_FORMAT_S0 1          /* 예약: S0 형식(CRC가 kind부터) */
#define LOG_FORMAT_CURRENT 2     /* 현행 */

#define LOG_RECORD_HEADER_LEN 10
#define LOG_PAYLOAD_MAX 255
#define LOG_FRAME_MAX (2 + LOG_RECORD_HEADER_LEN + LOG_PAYLOAD_MAX + 2)

enum {
    LK_IMU = 0x01, LK_US = 0x02, LK_TOF = 0x03, LK_ACT = 0x04, LK_TEMP = 0x05, LK_PTR = 0x06,
    LK_EVT = 0x10, LK_CORE = 0x11, LK_LABEL = 0x12, LK_CFG = 0x13,
    LK_BLE_IN = 0x20, LK_BTN = 0x21, LK_UART_IN = 0x22, LK_ALIGN = 0x23, LK_DECISION = 0x24, LK_MEAS = 0x25,
    LK_VIBW = 0x26,
    LK_TEXT = 0x43,
};

/* 반환: 프레임 길이, payload가 255 B를 넘으면 0 */
size_t log_frame_encode(uint8_t out[LOG_FRAME_MAX], uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len);

/* 0x01 IMU: ω raw i16×3, f raw i16×3, chip_ts u32, flags u8 (bit0 DEN). 레코드 t = 그 표본이 든 FIFO 판독을 시작한 Pico 시각 */
#define LOG_IMU_PAYLOAD_LEN 17
#define LOG_IMU_FLAG_DEN 0x01u
size_t log_imu_payload(uint8_t out[LOG_IMU_PAYLOAD_LEN], const int16_t omega_raw[3], const int16_t f_raw[3],
                       uint32_t chip_ts, uint8_t flags);

/* 0x02 US: 채널 u8 (0 아래, 1 위), t_tx u64(에코 상승), t_rx u64(에코 하강), r_mm u16, status u8.
 * 레코드 t = 그 채널 트리거 시각. 에코가 오르지 않았으면 t_tx = t_rx = 0, r_mm = 0xFFFF */
#define LOG_US_PAYLOAD_LEN 20
#define LOG_US_CH_DOWN 0
#define LOG_US_CH_UP 1
#define LOG_US_R_INVALID 0xFFFFu
#define LOG_US_ST_NOECHO 0x01u       /* 무에코 (명세 §10.2) */
#define LOG_US_ST_PTR_ACTIVE 0x02u   /* 포인터 서보 구동 구간 */
#define LOG_US_ST_NO_RESPONSE 0x04u  /* 에코 핀 무응답: 트리거 뒤 USU.ALIVE_T 안에 오르지 않음 */
#define LOG_US_ST_FALL_TIMEOUT 0x08u /* [제안, S1] 듣는 구간 끝까지 에코 핀이 내려오지 않음(t_rx = 구간 끝) */
size_t log_us_payload(uint8_t out[LOG_US_PAYLOAD_LEN], uint8_t ch, uint64_t t_tx, uint64_t t_rx, uint16_t r_mm,
                      uint8_t status);

/* 0x03 TOF 반 프레임: frame_seq u16, half u8, t_int_start u64, t_int_end u64, 32 × (dist_mm u16, sigma_mm u16, status u8).
 * [S1 해석] 레코드 t = INT 엣지 Pico 시각, t_int_start·t_int_end = 그 INT의 판독 시작·끝(명세 §5.6 "판독 시작·끝을 로그").
 * 적분 구간은 레코드 t와 TOF.INT_DELAY·TOF.INT_T로 호스트가 계산한다(원시 로그에 임시값을 굽지 않는다).
 * dist_mm: ULD의 int16 거리. 음수는 0으로 고정한다(ULD 2.0.0 distance_mm는 int16_t). */
#define LOG_TOF_ZONES_PER_HALF 32
#define LOG_TOF_ZONE_LEN 5
#define LOG_TOF_PAYLOAD_LEN (19 + LOG_TOF_ZONES_PER_HALF * LOG_TOF_ZONE_LEN)
typedef struct {
    uint16_t dist_mm, sigma_mm;
    uint8_t status;
} log_tof_zone_t;
size_t log_tof_payload(uint8_t out[LOG_TOF_PAYLOAD_LEN], uint16_t frame_seq, uint8_t half, uint64_t t_int_start,
                       uint64_t t_int_end, const log_tof_zone_t zones[LOG_TOF_ZONES_PER_HALF]);

/* 0x04 ACT: 액추에이터 u8 (1 진동, 2 서보), id u16, t_on u64, t_off u64 */
#define LOG_ACT_PAYLOAD_LEN 19
#define LOG_ACT_VIB 1
#define LOG_ACT_SERVO 2
size_t log_act_payload(uint8_t out[LOG_ACT_PAYLOAD_LEN], uint8_t actuator, uint16_t id, uint64_t t_on, uint64_t t_off);

/* 0x06 PTR: 명령각 f32 (°), 펄스 µs u16, 엔코더각 f32 (°), 상태 u8, 서보 전원 u8 */
#define LOG_PTR_PAYLOAD_LEN 12
size_t log_ptr_payload(uint8_t out[LOG_PTR_PAYLOAD_LEN], float cmd_deg, uint16_t pulse_us, float enc_deg, uint8_t state,
                       uint8_t servo_power);

/* 0x10 EVT: 출처 u8, 이전 상태 u8, 새 상태 u8, 인자 i32 */
#define LOG_EVT_PAYLOAD_LEN 7
size_t log_evt_payload(uint8_t out[LOG_EVT_PAYLOAD_LEN], uint8_t src, uint8_t prev, uint8_t next, int32_t arg);

/* 0x13 CFG [제안, S1: 명세 §10.2 표의 항목을 이 순서로]:
 *   레지스트리 버전 u16, Pi 파라미터 파일 버전 u16, 부호표 버전 u16, 로그 형식 버전 u8   (7 B, 리더가 형식 버전을 본다)
 *   빌드 옵션 비트 u16, 펌웨어 단계 u8, 재부팅 원인 u8, POWMAN CHIP_RESET 원값 u32, 레지스트리 SHA-256 앞 4 B u32(빅 엔디언 아님:
 *   해시 첫 바이트가 최하위 바이트), 보정·설정 요약 u8, 조각 번호 u8, 조각 수 u8, 임시값 키 목록 조각(UTF-8, 쉼표 구분)
 * 임시값 목록(P_PROVISIONAL_LIST)이 255 B를 넘으므로 조각 수만큼 CFG 레코드를 낸다. 모든 조각에 앞부분이 같이 들어간다. */
#define LOG_CFG_FIXED_LEN 22
#define LOG_CFG_TEXT_MAX (LOG_PAYLOAD_MAX - LOG_CFG_FIXED_LEN)
enum {
    LOG_BUILD_LOG_USB = 1u << 0, LOG_BUILD_LOG_DECISION = 1u << 1, LOG_BUILD_BLE_BACKGROUND = 1u << 2,
    LOG_BUILD_FLASH_STOP_IDLE = 1u << 3, LOG_BUILD_CAL_SVC = 1u << 4, LOG_BUILD_VIB_CHECK = 1u << 5,
};
enum {  /* 재부팅 원인: POWMAN CHIP_RESET의 HAD_* 비트에서 (pico-sdk 2.3.1 hardware/regs/powman.h) */
    LOG_REBOOT_UNKNOWN = 0, LOG_REBOOT_POR = 1, LOG_REBOOT_BOR = 2, LOG_REBOOT_RUN_PIN = 3, LOG_REBOOT_WATCHDOG = 4,
    LOG_REBOOT_GLITCH = 5, LOG_REBOOT_OTHER = 6,
};
typedef struct {
    uint16_t registry_version, pi_params_version, codebook_version;
    uint16_t build_opts;
    uint8_t fw_stage, reboot_cause;
    uint32_t chip_reset_raw, registry_sha32;
    uint8_t cal_summary;
} log_cfg_t;
/* 반환: 페이로드 길이, text_len > LOG_CFG_TEXT_MAX면 0 */
size_t log_cfg_payload(uint8_t out[LOG_PAYLOAD_MAX], const log_cfg_t *c, uint8_t part, uint8_t nparts, const char *text,
                       size_t text_len);

/* 0x20 BLE_IN: 특성 xxxx u16, 원 바이트 */
#define LOG_BLE_IN_DATA_MAX (LOG_PAYLOAD_MAX - 2)
size_t log_ble_in_payload(uint8_t out[LOG_PAYLOAD_MAX], uint16_t char_uuid16, const uint8_t *data, size_t len);

/* 0x21 BTN: 버튼 u8, 눌림 1 · 뗌 0 u8 */
#define LOG_BTN_PAYLOAD_LEN 2
size_t log_btn_payload(uint8_t out[LOG_BTN_PAYLOAD_LEN], uint8_t button, uint8_t pressed);

/* 0x22 UART_IN, 0x12 LABEL, 0x43 TEXT는 원 바이트·UTF-8을 그대로 페이로드로 쓴다(≤ 255 B, 넘으면 호출자가 나눈다). */

#endif
