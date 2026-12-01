/* ble_svc — BLE GATT 주변기기 (명세 §9.3 [합의], 표는 firmware/src/ble/cane.gatt). 바이트 배치는 proto(ble_codec, events). 코어1.
 *
 * 무선 칩: cyw43_arch. CANE_BLE_ARCH=poll이면 ble_svc_poll(메인 루프)이 cyw43_arch_poll을 부르고, background면 코어1의 낮은 우선
 *   IRQ에서 돈다(M2, T1-4.9로 정한다). 어느 쪽이든 쓰기 콜백은 받은 바이트를 링에 넣기만 하고, 메인 루프(ble_svc_poll)가 꺼내
 *   BLE_IN 레코드를 남긴 뒤 f1_nav 등에 넘긴다(background에서 콜백은 IRQ 문맥이다). 메인 루프에서 BTstack을 부를 때는 비동기
 *   문맥 잠금을 잡는다(pico-sdk 2.3.1 pico/async_context.h 206·225행).
 * 초기화는 us_seq_init 뒤: cyw43 드라이버가 빈 PIO 상태기계를 잡으므로(cyw43_bus_pio_spi.c 119행) us_seq의 pio0 SM0–2가 먼저다.
 *
 * 본딩 저장소는 RAM이다(전원을 끄면 사라져 다시 페어링한다). 플래시 쓰기는 정책 대기열로만(I11, 규칙 12):
 *   pico-sdk의 BTstack 기본 저장소는 flash_safe_execute로 플래시 뱅크에 쓴다(pico_btstack/btstack_flash_bank.c 80–82행,
 *   cyw43_arch_init → btstack_cyw43_init이 그것을 단다). store/flash_guard.c가 flash_safe_execute를 막고(쓰지 않음),
 *   cyw43_arch_init 뒤 여기서 RAM 뱅크(BTstack hal_flash_bank_memory)로 바꿔 단다. 세션 4 flash_q가 생기면 그 대기열로 쓰는 TLV.
 * 페어링: Just Works + LE Secure Connections + 본딩(입출력 없음). CANE_CONTRACT_PAIR_WINDOW면 버튼 길게(SYS.PAIR_HOLD.hold)로 연
 *   SYS.PAIR_HOLD.window 동안만 새 페어링을 받는다(그 밖은 거절). 본딩한 폰의 재연결·암호화는 창과 상관없다.
 * 사건(0201, §9.4): 감지 경로(f4_pipe·f2_pipe, I7)는 이 헤더를 포함하지 않는다. F1 시작·해제와 F2 예고·비가용은 그 모듈의 상태를
 *   여기서 읽어 바뀔 때 보낸다. FAULT·MODE·HINT·F2_STATUS는 fault_mgr·mode_mgr가 ble_svc_event로 넣는다. 연결이 없으면 버린다.
 * 주기 송신: nav_status BLE.PERIODS.nav_status, metrics BLE.PERIODS.metrics(ADR-010: 평소 nav_input 1 Hz + nav_status 1 Hz + 사건).
 * BLE_IN 레코드(§10.2): 쓰기마다 (특성 xxxx, 원 바이트). [제안] 특성 0x0000 = 연결 상태 1 B(1 연결, 0 끊김): 재생이 f1_nav의
 *   연결 입력을 같은 순서로 다시 만든다(§12.3).
 * Reference(0300): 쓰기 길이를 콜백에서 검사하고(ble_ref_write_check, 어기면 ATT 0x0D) 메인 루프가 f5_ref로 넘긴다.
 *   reg_candidate·sync_ack notify는 f5_ref가 ble_svc_reg_candidate·ble_svc_sync_ack로 부른다. sync_ack read = 마지막으로 낸 값.
 * 아직 없는 기능(쓰기는 기록하고 받아만 둔다): Calibration(세션 4), Battery(세션 4),
 *   config 0x01 h₀(저장, 세션 4). config 0x10 문턱 재정의는 키 해시 정의가 없어([합의]) 모두 거부한다. */
#ifndef CANE_CORE1_BLE_SVC_H
#define CANE_CORE1_BLE_SVC_H

#include <stddef.h>
#include <stdint.h>

#define BLE_IN_CONN 0x0000u   /* BLE_IN 레코드 특성 [제안]: 연결 상태 */

typedef struct {
    uint32_t connects, disconnects, rx, rx_drop, ev_sent, ev_drop, notify_fail, pair_ok, pair_declined;
    uint8_t connected, encrypted, ready;
    uint16_t mtu;
} ble_svc_stats_t;

/* 무선 칩·BTstack·GATT·광고. 반환 1 = 성공 */
int ble_svc_init(uint64_t now);
/* 메인 루프마다: (poll) 무선 처리, 받은 쓰기 처리, 사건·주기 송신 */
void ble_svc_poll(uint64_t now);
/* 사건 하나(events.c 인코더가 만든 바이트, §9.4). 연결이 없으면 버린다 */
void ble_svc_event(const uint8_t *ev, size_t len);
/* f3_result 7 B(§9.3): read 값으로 두고 notify. f3_coord가 측정마다 부른다 */
void ble_svc_f3_result(const uint8_t *v, size_t len);
/* reg_candidate notify(§9.3, f5_ref가 등록 후보마다). 연결이 없으면 버린다 */
void ble_svc_reg_candidate(const uint8_t *v, size_t len);
/* sync_ack notify(§9.3, f5_ref). read 값은 f5_ref가 보관한다 */
void ble_svc_sync_ack(const uint8_t *v, size_t len);
/* 버튼 길게: 페어링 창을 연다(HINT 2) */
void ble_svc_pair_window(uint64_t now);
int ble_svc_connected(void);
void ble_svc_get_stats(ble_svc_stats_t *out);

#endif
