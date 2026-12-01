/* f5_ref — F2(f5_ref) 기준 비교·등록, Reference 서비스 0300 (명세 §6.6, §9.3). 코어1. 판정·해석은 algo/f5_refdoc·f5_compare.
 *
 * 받는 것(ble_svc rx_drain이 BLE_IN 레코드를 남긴 뒤 넘긴다. 재생도 같은 레코드로 부른다):
 *   reg_arm 0301   등록 플래그를 세운다: reg_until = now + 받은 초(0이면 F2.REG_WINDOW). 모드가 아니라 플래그다(§5.2).
 *   ref_sync 0303  조각 조립 → 기준 문서 적용 → sync_ack(§9.3 상태). 저장(상태 1)은 세션 4 flash_q가 생긴 뒤다:
 *                  지금은 RAM에만 두고 상태 0을 보낸다. 전원을 끄면 사라져 앱이 연결 때 다시 보낸다(앱 RefSyncer.syncOnConnect).
 *   ref_select 0304 활성 id를 RAM에서 바꾼다(설정 레코드 저장은 세션 4). 다음 ref_sync의 active가 이긴다.
 *   연결 끊김       조립 중인 문서를 버린다 [해석]. 등록 플래그와 적용한 표는 그대로.
 * 내는 것: reg_candidate 0302, sync_ack 0305(notify와 read 값). f3_coord가 RESULT OK마다 등록 또는 비교를 묻는다.
 * 앱이 보낸 값은 입력으로만 다룬다. 수락·거절은 여기서 정한다(CLAUDE.md 이 저장소의 책임).
 *
 * EVT 출처 17 [제안, 명세 §13 #59]: 이전 칸 = 사건 종류
 *   1 등록 플래그 섬(새 상태 1, 인자 대기 s) · 2 등록 플래그 내림(새 상태 1 후보 보냄 · 2 시간 끝, 인자 쓸 수 있는 단 수)
 *   3 sync_ack(새 상태 = sync_ack 상태, 인자 버전) · 4 ref_select(새 상태 1 표에 있음 · 0 없음, 인자 활성 표 번호 또는 −1)
 *   5 등록 단 수 부족(새 상태 0, 인자 쓸 수 있는 단 수) */
#ifndef CANE_CORE1_F5_REF_H
#define CANE_CORE1_F5_REF_H

#include <stddef.h>
#include <stdint.h>

#include "f5_compare.h"

#define EVT_SRC_F5REF 17
enum { F5E_REG_ARM = 1, F5E_REG_OFF = 2, F5E_SYNC = 3, F5E_SELECT = 4, F5E_REG_FEW = 5 };
enum { F5E_OFF_SENT = 1, F5E_OFF_EXPIRED = 2 };

typedef struct {
    uint32_t reg_arms, reg_sent, reg_few, reg_expired;
    uint32_t sync_applied, sync_same, sync_err, selects;
    uint16_t doc_version;
    uint8_t have_doc, n_refs;
    int8_t active;        /* 활성 표 번호, −1 없음 */
} f5_ref_stats_t;

void f5_ref_init(void);
/* Reference 특성 쓰기 하나(ble_ref_write_check를 통과한 것) */
void f5_ref_rx(uint16_t ch, const uint8_t *d, size_t n, uint64_t now);
void f5_ref_conn(uint8_t on, uint64_t now);
/* 등록 플래그가 서 있나. 시간이 끝났으면 여기서 내린다(EVT 2·2) */
int f5_ref_reg_armed(uint64_t now);
/* 등록 후보를 만들어 보낸다(§6.6). 반환 1 = 보냄(플래그 내림), 0 = 단 수 부족(플래그 유지, 호출자가 F2_STATUS 0x86) */
int f5_ref_register(const f5_step_t *steps, int n_steps, const f5_unif_t *u, uint64_t now);
/* 활성 기준(식 6-7 입력). 반환 1 = 있음 */
int f5_ref_active(f5_ref_t *out);
/* sync_ack read 값(마지막으로 낸 것). 아직 없으면 0 */
size_t f5_ref_sync_ack_read(uint8_t *out, size_t cap);
void f5_ref_get_stats(f5_ref_stats_t *out);

#endif
