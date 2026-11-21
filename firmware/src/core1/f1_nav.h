/* f1_nav — F3 길찾기(명세 §6.4)의 코어1 접착층. 판정은 algo/f3_nav.c(재생에서 같은 결정, §12.3). 코어1.
 * 입력
 *   f1_nav_rx      nav_input 쓰기 하나(ble_svc가 BLE_IN 레코드를 남긴 뒤 부른다, 받은 루프 시각)
 *   f1_nav_conn    BLE 연결·끊김(ble_svc가 BLE_IN 레코드 특성 0x0000 [제안]으로 남긴 뒤)
 *   f1_nav_config_ptr  앱 설정 0x02 포인터 사용(config 쓰기, BLE_IN 0x0401)
 *   f1_nav_tick    20 ms 틱(명목 시각): 모드(mode_mgr), 추정기 COLD·θ_center(f4_pipe), 포인터 가능(out_arb)
 * 출력
 *   arb_pointer    포인터 요청(구동은 out_arb만, I9). 요청마다 EVT 출처 16 [제안](새 상태 1 중립 · 0 방향, 인자 = 명령각 0.1°):
 *                  중립을 로그에 NEUTRAL로 남긴다(§6.4 [미결: 기구]), 재생 비교(§12.3)와 듀티 분석(T2-4.5)에 쓴다
 *   EVT 출처 8     내비 상태가 바뀔 때(이전·새 상태, 인자 = 마지막 관측의 게이트 비트 F3N_G_*)
 *   f1_nav_status  nav_status 5 B(§9.3, ble_svc가 BLE.PERIODS.nav_status마다 notify)
 * 포인터 가능(ptr_ok) = 앱이 포인터를 켰다 && out_arb_ptr_usable(영점·엔코더·걸림). 배터리 pointer_off 단계는 세션 4.
 * I7: 감지 경로(f4_pipe·f2_pipe·tof_cols·us_seq·dist_usu)는 이 헤더를 포함하지 않는다(check_includes). */
#ifndef CANE_CORE1_F1_NAV_H
#define CANE_CORE1_F1_NAV_H

#include <stddef.h>
#include <stdint.h>

#include "ble_codec.h"

#define EVT_SRC_F3_NAV 8    /* EVT 출처 8 F3 내비 (§10.2) */
#define EVT_SRC_F3_PTR 16   /* EVT 출처 16 [제안] F3 포인터 요청 */

typedef struct {
    uint32_t rx, rx_bad_len, missed, dup, obs_used, obs_gated, ptr_req;
    uint8_t state;
    float duty;          /* f3_nav 예상 듀티 [0, 1] */
} f1_nav_stats_t;

void f1_nav_init(uint64_t now);
/* nav_input 원 바이트(12 B가 아니면 세고 버린다) */
void f1_nav_rx(const uint8_t *data, size_t len, uint64_t now);
void f1_nav_conn(int connected, uint64_t now);
/* config TLV 0x02 포인터 사용(0 끔, 그 밖 켬). 기본 켬 */
void f1_nav_config_ptr(int on);
int f1_nav_config_ptr_get(void);
/* 20 ms 틱(명목 시각) */
void f1_nav_tick(uint64_t t_tick);
/* nav_status 바이트(지팡이 방위 0.1°, 오프셋 유효, F3 상태, 마지막 nav_input 순번). 반환: 길이 */
size_t f1_nav_status(uint8_t out[NAV_STATUS_LEN]);
void f1_nav_get_stats(f1_nav_stats_t *out);

#endif
