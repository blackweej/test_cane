/* 앱과 합의되지 않은 항목 (CLAUDE.md "앱과 합의되지 않은 항목", 명세 §9.5).
 * 이 파일 한 곳에만 둔다. 앱이 반대하면 매크로를 0으로 끄고, 끈 경우의 동작은 각 인코더가 따른다.
 * 앱 저장소의 FirmwareContract.kt와 같은 표다. */
#ifndef CANE_PROTO_CONTRACT_H
#define CANE_PROTO_CONTRACT_H

/* UUID 기준 [자리표시]: 0593xxxx-ce51-418b-ab31-b87f0401c57d (§9.3) */
#define CANE_CONTRACT_UUID_BASE "0593xxxx-ce51-418b-ab31-b87f0401c57d"

/* 사건 코드 표(§9.4) 송신. 끄는 경로 없음(표 자체가 합의 대상) */
#ifndef CANE_CONTRACT_EVENT_CODES
#define CANE_CONTRACT_EVENT_CODES 1
#endif

/* nav_state 4 OFF_ROUTE 해석. 끄면 4를 0(IDLE)으로 본다 */
#ifndef CANE_CONTRACT_NAV_OFF_ROUTE
#define CANE_CONTRACT_NAV_OFF_ROUTE 1
#endif

/* nav_status 바이트 4 순번 반향. 끄면 4 B로 보낸다 */
#ifndef CANE_CONTRACT_NAV_STATUS_SEQ_ECHO
#define CANE_CONTRACT_NAV_STATUS_SEQ_ECHO 1
#endif

/* f3_result v3 7 B: 옛 배치는 없앴다. 끄는 경로 없음 */
#define CANE_CONTRACT_F3_RESULT_V3 1

/* 사건 0x01 채널 비트(len 3). 끄면 len 2 */
#ifndef CANE_CONTRACT_F1_CHANNEL_BITS
#define CANE_CONTRACT_F1_CHANNEL_BITS 1
#endif

/* F2_STATUS 실패 사유 0x87–0x8B. 끄면 0x82(계단 없음)로 묶는다 */
#ifndef CANE_CONTRACT_F2_FAIL_CODES
#define CANE_CONTRACT_F2_FAIL_CODES 1
#endif

/* FAULT 0x0C 위 초음파, 0x0D 진동. 끄면 0x0C → 0x02, 0x0D는 보내지 않는다 */
#ifndef CANE_CONTRACT_FAULT_USU_VIB
#define CANE_CONTRACT_FAULT_USU_VIB 1
#endif

/* 부호표 버전(config 0x03). 끄면 보내지 않는다 */
#ifndef CANE_CONTRACT_CODEBOOK_VERSION
#define CANE_CONTRACT_CODEBOOK_VERSION 1
#endif

/* sync_ack 상태 0(적용·저장 대기)/1(저장됨) 둘 다. 끄면 저장 뒤에만 */
#ifndef CANE_CONTRACT_SYNC_ACK_PENDING
#define CANE_CONTRACT_SYNC_ACK_PENDING 1
#endif

/* HINT 0x41, F2_STATUS 0x01(멈춰 주세요). 끄면 보내지 않는다 */
#ifndef CANE_CONTRACT_HINT
#define CANE_CONTRACT_HINT 1
#endif

/* metrics 0x0B–0x0F. 끄면 0x0A까지만 */
#ifndef CANE_CONTRACT_METRICS_EXT
#define CANE_CONTRACT_METRICS_EXT 1
#endif

/* Calibration 서비스는 빌드 옵션 CANE_CAL_SVC로 켜고 끈다 */

/* MOUNT_FLAT 통계 δ_B 3성분. 끄면 앱 배치(2각) — 정의가 필요해 막힘 */
#ifndef CANE_CONTRACT_MOUNT_FLAT_3
#define CANE_CONTRACT_MOUNT_FLAT_3 1
#endif

/* 페어링: 버튼 길게 → 창. 끄면 항상 Just Works(시험 전용) */
#ifndef CANE_CONTRACT_PAIR_WINDOW
#define CANE_CONTRACT_PAIR_WINDOW 1
#endif

#endif /* CANE_PROTO_CONTRACT_H */
