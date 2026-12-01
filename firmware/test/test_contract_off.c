/* 앱 합의 매크로를 모두 끈 빌드의 동작 (CLAUDE.md 합의표 "끔" 열). 이 파일은 -DCANE_CONTRACT_*=0으로 빌드한다. */
#include <stdio.h>
#include <string.h>

#include "ble_codec.h"
#include "events.h"

#if CANE_CONTRACT_F1_CHANNEL_BITS || CANE_CONTRACT_NAV_STATUS_SEQ_ECHO || CANE_CONTRACT_F2_FAIL_CODES || \
    CANE_CONTRACT_FAULT_USU_VIB || CANE_CONTRACT_NAV_OFF_ROUTE || CANE_CONTRACT_HINT ||                    \
    CANE_CONTRACT_CODEBOOK_VERSION || CANE_CONTRACT_METRICS_EXT
#error "이 시험은 합의 매크로를 모두 끈 빌드여야 한다"
#endif

static int fails = 0;
static void check(const char *what, int ok) {
    printf("%-44s %s\n", what, ok ? "통과" : "실패");
    if (!ok) fails++;
}

int main(void) {
    uint8_t b[EVENT_MAX_LEN];
    size_t n = event_encode_f1_on(b, 123456, 1500, 0x02);
    check("F1 시작 사건 len 2 (채널 비트 없음)", n == 8 && b[1] == 2);

    uint8_t st[NAV_STATUS_LEN + 1];
    n = nav_status_encode(st, 87.5f, 1, 1, 183, NULL);
    check("nav_status 4 B (순번 반향 없음)", n == 4);

    n = event_encode_f2_status(b, 1, F2ST_FAIL_AMBIGUOUS);
    check("F2_STATUS 0x87 → 0x82", n == 7 && b[6] == F2ST_FAIL_NO_STAIR);
    n = event_encode_f2_status(b, 1, F2ST_ARM);
    check("F2_STATUS 0x01(멈춰 주세요) 보내지 않음", n == 0);

    n = event_encode_fault(b, 1, FAULT_US_UP);
    check("FAULT 0x0C → 0x02", n == 7 && b[6] == FAULT_US_LOW);
    n = event_encode_fault(b, 1, FAULT_VIB);
    check("FAULT 0x0D 보내지 않음", n == 0);

    uint8_t in[NAV_INPUT_LEN] = {0x2A, 0x06, 0x80, 0x02, NAV_STATE_OFF_ROUTE, 0xE8, 0x05, 0x79, 0x00, 0x09, 0x04, 0xB7};
    nav_input_t v;
    check("nav_state 4 → 0", nav_input_decode(in, sizeof in, &v) == 0 && v.nav_state == NAV_STATE_IDLE);

    check("HINT 0x41 보내지 않음", event_encode_hint(b, 1, HINT_COLD) == 0 && event_encode_hint(b, 1, HINT_PAIR_WINDOW) == 0);

    uint8_t t[BLE_METRICS_MAX_LEN];
    ble_config_t c = {0, 1, 1};
    n = ble_config_encode(t, sizeof t, &c);
    check("config 0x03(부호표 버전) 보내지 않음", n == 3 && t[0] == BLE_CFG_POINTER);

    ble_metrics_t m;
    memset(&m, 0, sizeof m);
    m.present = 0xFFFEu;   /* 0x01–0x0F 모두 */
    m.f2_dir_present = 0x7u;
    n = ble_metrics_encode(t, sizeof t, &m);
    int last = 0;
    for (size_t i = 0; i + 1 < n; i += 2u + t[i + 1]) last = t[i];
    check("metrics 0x0A까지만", n > 0 && last == BLE_MET_PTR_SLIP);

    uint8_t a[SYNC_ACK_LEN];
    check("sync_ack 상태 0(저장 대기) 보내지 않음", sync_ack_encode(a, 7, SYNC_ACK_APPLIED) == 0);
    check("sync_ack 상태 1·6은 보냄", sync_ack_encode(a, 7, SYNC_ACK_SAVED) == SYNC_ACK_LEN &&
                                         sync_ack_encode(a, 7, SYNC_ACK_SAME) == SYNC_ACK_LEN && a[2] == SYNC_ACK_SAME);
    return fails ? 1 : 0;
}
