/* BLE GATT 페이로드 (명세 §9.3). 호스트 Python host/cane_log/ble.py와 같은 바이트. */
#ifndef CANE_PROTO_BLE_CODEC_H
#define CANE_PROTO_BLE_CODEC_H

#include <stddef.h>
#include <stdint.h>

#include "contract.h"
#include "params.h"   /* P_F2_STEPS_MAX(reg_candidate 단 수 상한) */

#define BLE_U16_INVALID 0xFFFFu
#define BLE_U8_INVALID 0xFFu
#define BLE_DECI_DEG_MAX 3599     /* 0.1° 방위: 0–3599 */
#define BLE_U8_CAPPED_MAX 254     /* σ_χ, accuracy 상한 */

#define NAV_INPUT_LEN 12
#if CANE_CONTRACT_NAV_STATUS_SEQ_ECHO
#define NAV_STATUS_LEN 5
#else
#define NAV_STATUS_LEN 4
#endif
#define F3_RESULT_LEN 7

/* §9.3 표의 특성 16비트 부분(UUID = CANE_CONTRACT_UUID_BASE의 xxxx). BLE_IN 레코드의 특성 칸에도 이 값을 쓴다 */
enum {
    BLE_CH_NAV_INPUT = 0x0101, BLE_CH_NAV_STATUS = 0x0102, BLE_CH_EVENT = 0x0201, BLE_CH_F3_RESULT = 0x0202,
    BLE_CH_METRICS = 0x0203, BLE_CH_REG_ARM = 0x0301, BLE_CH_REG_CANDIDATE = 0x0302, BLE_CH_REF_SYNC = 0x0303,
    BLE_CH_REF_SELECT = 0x0304, BLE_CH_SYNC_ACK = 0x0305, BLE_CH_CONFIG = 0x0401, BLE_CH_CAL_CTRL = 0x0501,
    BLE_CH_CAL_STATE = 0x0502, BLE_CH_CAL_STAT = 0x0503, BLE_CH_CAL_RECORD = 0x0504,
};
enum { BLE_SVC_NAVIGATION = 0x0100 };   /* 광고에 싣는 서비스 */

/* config TLV 종류(§9.3 [제안, 합의]) */
enum { BLE_CFG_H0 = 0x01, BLE_CFG_POINTER = 0x02, BLE_CFG_CODEBOOK = 0x03, BLE_CFG_OVERRIDE = 0x10 };
/* metrics TLV 종류(§9.3 [제안]). 0x0B–0x0F는 CANE_CONTRACT_METRICS_EXT */
enum {
    BLE_MET_POSE_DROP = 0x01, BLE_MET_CLK_RMS = 0x02, BLE_MET_NORMAL = 0x03, BLE_MET_F1 = 0x04, BLE_MET_F2_UNAVAIL = 0x05,
    BLE_MET_PI_BOOT = 0x06, BLE_MET_SERVO_DUTY = 0x07, BLE_MET_NAV_MISSED = 0x08, BLE_MET_PTR_STALL = 0x09,
    BLE_MET_PTR_SLIP = 0x0A, BLE_MET_USU_ECHO = 0x0B, BLE_MET_F2_STATUS = 0x0C, BLE_MET_RESETS = 0x0D, BLE_MET_PI_POWER = 0x0E,
    BLE_MET_PTR_DEFER = 0x0F,
};
#define BLE_TLV_HEADER_LEN 2   /* type u8, len u8 */

#define F3_LEVEL_NONE (-128)
#define F3_STATUS_OK 0
#define F3_STATUS_MAX 7

/* config 쓰기 검사 결과(ble_svc가 ATT 오류로 옮긴다) */
enum { BLE_CFG_OK = 0, BLE_CFG_ERR_LEN = 1, BLE_CFG_ERR_NOT_ALLOWED = 2 };

/* config read 값(§9.3). h0_mm = 0이면 0x01을 싣지 않는다(앱이 아직 보내지 않음) */
typedef struct {
    uint16_t h0_mm;
    uint8_t pointer_on;
    uint16_t codebook_version;   /* CANE_CONTRACT_CODEBOOK_VERSION이 0이면 싣지 않는다 */
} ble_config_t;
#define BLE_CONFIG_MAX_LEN 16    /* 0x01(4) + 0x02(3) + 0x03(4) = 11 B */

/* metrics(§9.3 [제안]). present의 비트 i = TLV 종류 i를 싣는다(값의 원천이 아직 없는 항목은 싣지 않는다).
 * [제안, 세션 2] 원문에 폭이 없는 칸: 0x05 = 비가용 비율 % u8 · 진입 알림 수 u16, 0x06 = 기동 수 u16 · 헛기동 수 u16,
 *   0x0C = 방향마다 TLV 하나(방향 i8 + 상태 0–7 횟수 u8 × 8, 255에서 멈춤). 0x07은 지난 송신 뒤, 나머지는 부팅 뒤 누적. */
#define BLE_MET_F2_DIRS 3                    /* 방향 −1, 0, +1 */
#define BLE_MET_F2_STATES (F3_STATUS_MAX + 1)
typedef struct {
    uint16_t present;                        /* 1u << BLE_MET_* */
    uint16_t pose_drop_pm, clk_rms_us;       /* 0x01, 0x02 */
    uint8_t normal_us_pct, normal_tof_pct;   /* 0x03 */
    uint16_t f1_count, f1_mean_ms;           /* 0x04 */
    uint8_t f2_unavail_pct;                  /* 0x05 */
    uint16_t f2_unavail_alerts;
    uint16_t pi_boots, pi_false_boots;       /* 0x06 */
    uint16_t servo_duty_pm;                  /* 0x07 */
    uint16_t nav_missed, ptr_stall, ptr_slip;   /* 0x08–0x0A */
    uint8_t usu_echo_pct;                    /* 0x0B */
    uint8_t f2_dir_present;                  /* 0x0C: 비트 d = 방향 d − 1 행을 싣는다 */
    uint8_t f2_status_n[BLE_MET_F2_DIRS][BLE_MET_F2_STATES];
    uint16_t resets;                         /* 0x0D */
    uint8_t pi_power;                        /* 0x0E */
    uint16_t ptr_defer;                      /* 0x0F */
} ble_metrics_t;
#define BLE_METRICS_MAX_LEN 96   /* 모두 실으면 92 B. MTU 247(§9.3 요청)이면 notify 한 번에 간다 */

/* config TLV 쓰기 검사(상태 없음): 0x01 len 2, 0x02 len 1만 받는다. 0x03 읽기 전용, 0x10 재정의는 키 해시 정의가
 * 없어([합의]) 거부, 모르는 종류 거부. 반환 BLE_CFG_* */
int ble_config_check(const uint8_t *b, size_t n);
/* 반환: 쓴 바이트 수 */
size_t ble_config_encode(uint8_t *out, size_t cap, const ble_config_t *c);
/* 반환: 쓴 바이트 수. CANE_CONTRACT_METRICS_EXT가 0이면 0x0B–0x0F를 싣지 않는다 */
size_t ble_metrics_encode(uint8_t *out, size_t cap, const ble_metrics_t *m);

/* TLV 하나를 out[pos]부터 쓴다. 반환: 새 pos. 자리가 없으면 쓰지 않고 pos 그대로 */
size_t ble_tlv_put(uint8_t *out, size_t cap, size_t pos, uint8_t type, const uint8_t *value, uint8_t len);
/* TLV 열에서 type의 첫 값을 찾는다. 반환 1 = 찾음(*value, *len). 형식이 틀리면(길이 넘침) 0 */
int ble_tlv_find(const uint8_t *b, size_t n, uint8_t type, const uint8_t **value, uint8_t *len);

enum { NAV_STATE_IDLE = 0, NAV_STATE_NAV = 1, NAV_STATE_GPS_POOR = 2, NAV_STATE_ARRIVING = 3, NAV_STATE_OFF_ROUTE = 4 };

typedef struct {
    /* 무효 필드는 valid 비트가 0. 정수 원값을 그대로 둔다(SI 변환은 f1_nav가 한다). */
    uint16_t theta_target_x10; uint8_t theta_valid;
    uint16_t remaining_m;      uint8_t remaining_valid;
    uint8_t  nav_state;
    uint16_t chi_x10;          uint8_t chi_valid;
    uint16_t speed_cmps;       uint8_t speed_valid;
    uint8_t  sigma_chi_deg;    uint8_t sigma_valid;
    uint8_t  accuracy_m;       uint8_t accuracy_valid;
    uint8_t  seq;
} nav_input_t;

typedef struct {
    uint8_t req_id, status;
    int8_t direction;
    uint8_t uniformity;
    int8_t level;
    uint8_t n, calib_id;
} f3_result_t;

/* 앱 쪽 인코더(시험용). NaN은 무효 코드. 반환: 쓴 바이트 수 */
size_t nav_input_encode(uint8_t out[NAV_INPUT_LEN], float theta_target_deg, float remaining_m, uint8_t nav_state,
                        float chi_deg, float speed_mps, float sigma_chi_deg, float accuracy_m, uint8_t seq,
                        uint32_t *sat);
/* 펌웨어 규칙(§9.3): 범위 밖은 무효, 모르는 nav_state는 0. 반환 0 성공, <0 길이 오류 */
int nav_input_decode(const uint8_t *in, size_t len, nav_input_t *out);

/* cane_heading_deg가 NaN이면 0xFFFF. 반환: 쓴 바이트 수 */
size_t nav_status_encode(uint8_t out[NAV_STATUS_LEN], float cane_heading_deg, uint8_t offset_valid,
                         uint8_t f3_state, uint8_t last_nav_input_seq, uint32_t *sat);

/* 상태 ≠ OK면 나머지는 0, 비교 단계 −128로 강제한다. 반환: 7, 범위 오류면 0 */
size_t f3_result_encode(uint8_t out[F3_RESULT_LEN], const f3_result_t *r);
/* 반환 0 성공, <0 형식 오류(길이·범위·상태 규칙) */
int f3_result_decode(const uint8_t *in, size_t len, f3_result_t *out);

/* ── Reference 서비스 0300 (§9.3 [합의], §6.6) ── */
#define REG_ARM_LEN 1               /* 대기 시간 s u8 (0이면 F2.REG_WINDOW) */
#define REF_SYNC_HEADER_LEN 6       /* 문서 버전 u16 · 오프셋 u16 · 전체 길이 u16 */
#define REF_ID_MAX 16               /* ref_select·문서 id UTF-8 ≤ 16 B */
#define SYNC_ACK_LEN 3              /* 적용 버전 u16 · 상태 u8 */
#define REG_CAND_N_MAX P_F2_STEPS_MAX
#define REG_CANDIDATE_MAX_LEN (2 + 2 + 1 + 2 * REG_CAND_N_MAX + 1)

/* sync_ack 상태(§9.3 [합의]) */
enum {
    SYNC_ACK_APPLIED = 0, SYNC_ACK_SAVED = 1, SYNC_ACK_MISSING = 2, SYNC_ACK_JSON = 3, SYNC_ACK_TOO_BIG = 4,
    SYNC_ACK_FLASH = 5, SYNC_ACK_SAME = 6,
};
/* reg_candidate 경고 비트(§6.6) */
enum { REG_WARN_SD = 1u << 0, REG_WARN_FIRST_FROM_IMU = 1u << 1, REG_WARN_SEVERE = 1u << 2 };

typedef struct {
    uint16_t median_0p1mm, sd_0p1mm;
    uint8_t n;                               /* 쓸 수 있는 단만, ≤ REG_CAND_N_MAX */
    uint16_t risers_0p1mm[REG_CAND_N_MAX];
    uint8_t warn;                            /* REG_WARN_* */
} reg_candidate_t;

typedef struct {
    uint16_t version, offset, total;
    const uint8_t *data;                     /* 입력 버퍼 안(복사하지 않음) */
    size_t len;
} ref_sync_chunk_t;

/* 반환: 쓴 바이트 수(5 + 2n + 1), n이 범위 밖이면 0 */
size_t reg_candidate_encode(uint8_t *out, size_t cap, const reg_candidate_t *c);
/* 반환 3. CANE_CONTRACT_SYNC_ACK_PENDING이 0이면 상태 0(적용·저장 대기)은 내지 않는다(반환 0, §9.5 합의표 "끔") */
size_t sync_ack_encode(uint8_t out[SYNC_ACK_LEN], uint16_t version, uint8_t status);
/* 반환 0 성공, <0 머리보다 짧다 */
int ref_sync_decode(const uint8_t *in, size_t len, ref_sync_chunk_t *out);
/* Reference 쓰기 길이 검사(상태 없음, 콜백 문맥): reg_arm 1 B, ref_sync ≥ 6 B, ref_select 1–16 B.
 * 반환 BLE_CFG_OK 또는 BLE_CFG_ERR_LEN. 다른 특성은 BLE_CFG_OK(검사 대상 아님) */
int ble_ref_write_check(uint16_t ch, const uint8_t *b, size_t n);

#endif
