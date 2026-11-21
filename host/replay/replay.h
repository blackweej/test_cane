/* host/replay — 실기 로그를 펌웨어 코어1 판정 코드에 다시 먹이는 C 하네스 (명세 §12.2·§12.3, 시험 3 층 3·4).
 *
 * 펌웨어의 코어1 접착층(f4_pipe, f2_pipe, f1_nav, mode_mgr, fault_mgr, out_arb, haptic_patterns)과 algo를 소스 그대로 호스트에서
 * 빌드하고, 하드웨어 쪽 함수만 대역으로 바꾼다(stubs.c): 로그 기록(rec_put → 출력 파일), 자세 조회(al_pose_at → ALIGN 레코드의
 * 자세), 진동 GPIO(아무것도 안 함), 포인터 구동(ptr_drv: 로그의 PTR·ACT), BLE 송신(없음). 그래서 재생과 실기가 다르면
 * 입력 복원이나 플랫폼(수학·정의되지 않은 동작)의 문제다.
 *
 * 입력 레코드와 그 처리(core1_main.c와 같은 순서):
 *   EVT 출처 1 BOOT → STOP   초기화 표시(그 시각으로 코어1 초기화, 직전 S1INIT의 imu=). 없으면 첫 입력에서 시작(midstream)
 *   CORE  (t = 루프 시각)     코어0 메시지 → f4_pipe_core_msg, mode_mgr(STILL·MOVING)
 *   ALIGN (t = 루프 시각)     사건 id로 US·TOF 레코드를 찾아 f4_pipe에 넣고, 기록된 결과·자세로 처리
 *   BTN   (t = 받아들인 시각)  눌림 길이 < SYS.BTN_SHORT_MAX → MDE_BTN_SHORT
 *   BLE_IN(t = 처리한 루프 시각) 특성 0x0000 연결 → f1_nav_conn, 0x0101 nav_input → f1_nav_rx, 0x0401 config → 포인터 사용
 *   UART_IN(t = 읽은 루프 시각)  그 바이트를 pi_hw 대역에 넣고 uart_link_poll(READY → pi_power, RESULT·FAIL → f3_coord)
 *   GPIO_IN 핀 14(t = 읽은 루프 시각) Pi 살아있음 → pi_power_poll
 *   ALIGN 채널 3(t = 처리한 루프 시각) 촬영 펄스의 자세 조회 결과 → f3_coord_pose_done(펄스 시각 = 레코드 t와 id 하위 30비트)
 *   PTR   (t = 루프 시각)     포인터 상태(걸림·엔코더 고장 → out_arb가 FAULT 0x0B). 초기화 표시 앞의 것은 부팅 상태로만
 *   ACT   서보               서보 구동 구간(ToF 표본 ptr_active). 여는 레코드와 닫는 레코드(같은 id)
 *   US·TOF                   ALIGN이 찾을 원 자료로 보관
 * 입력 레코드 t = N 앞에서 명목 시각 ≤ N인 20 ms 틱을 모두 돈다(core1_main 바퀴 맨 앞의 틱과 같은 규칙).
 * 출력: 재생이 낸 레코드(EVT, DECISION, VIBW, ACT, ALIGN)를 같은 프레임 형식으로. host/compare.py가 실기 로그와 비교한다. */
#ifndef CANE_HOST_REPLAY_H
#define CANE_HOST_REPLAY_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint32_t frames, bad_crc;
    uint32_t align, align_overflow, align_no_src;   /* ALIGN 레코드, 넘침(처리 안 함), 원 자료를 못 찾음 */
    uint32_t core, btn, ble_in, ticks;
    uint32_t uart_in, gpio_in, capture;             /* 세션 3: UART_IN 레코드, Pi 살아있음 GPIO_IN, ALIGN 채널 3(촬영 펄스) */
    int started, midstream;                         /* 초기화 표시에서 시작했는가 */
    uint64_t t_init;
} replay_stats_t;

/* buf: 실기 로그(프레임 열). out: 재생 레코드를 쓸 파일. 반환 0 = 끝까지 읽음 */
int replay_run(const uint8_t *buf, size_t len, FILE *out, replay_stats_t *st);

/* stubs.c: 재생과 자기 시험이 쓰는 대역의 조종 */
void stub_set_out(FILE *f);
/* al_pose_at이 돌려줄 다음 결과 */
void stub_set_pose(int status, const float q[4], uint16_t epoch);
/* 자기 시험의 실기 흉내: al_pose_at이 이 함수를 부른다(NULL이면 stub_set_pose 값). 반환은 al_status_t */
typedef int (*stub_pose_fn)(uint64_t t_s, float q[4], uint16_t *epoch, void *ctx);
void stub_set_pose_fn(stub_pose_fn fn, void *ctx);
/* 포인터 대역: 로그의 PTR 상태(ptr_drv.h PTR_ST_*)와 ACT(서보) 구간 */
void stub_ptr_reset(void);
void stub_ptr_device(int on);
void stub_ptr_state(uint8_t st);
void stub_ptr_span(uint16_t id, uint64_t t_on, uint64_t t_off, uint64_t now);
/* Pi 대역(pi_hw): 다음 pi_hw_uart_read가 돌려줄 바이트, 살아있음 핀 값. 보낸 프레임은 버린다 */
void stub_pi_reset(void);
void stub_uart_feed(const uint8_t *b, size_t n);
void stub_pi_alive(int level);
/* 대역이 보낸 UART 프레임 수(자기 시험) */
uint32_t stub_uart_tx_count(void);
/* 자기 시험의 실기 흉내: 촬영 펄스 하나(pi_hw_pulse_pop이 돌려준다), 마지막으로 보낸 프레임 종류·seq(반환 = 보낸 수) */
void stub_pulse_push(uint64_t t);
uint32_t stub_uart_last_tx(uint8_t *type, uint8_t *seq);

#endif
