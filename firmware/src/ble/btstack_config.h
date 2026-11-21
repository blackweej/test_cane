/* BTstack 설정 (pico_btstack가 사용자에게 요구하는 헤더). BLE 주변기기 하나, LE Secure Connections + 본딩(명세 §9.3).
 * 각 매크로 이름은 pico-sdk 2.3.1 lib/btstack/src에서 쓰이는 것을 확인했다. 크기 값은 배열 크기(연결 하나, 기기 DB 칸)다.
 * 요구(pico-sdk 2.3.1 pico_cyw43_driver/btstack_hci_transport_cyw43.c 20–27행): HCI_OUTGOING_PRE_BUFFER_SIZE ≥ 4,
 *   HCI_ACL_CHUNK_SIZE_ALIGNMENT은 4의 배수. NVM_NUM_DEVICE_DB_ENTRIES는 le_device_db_tlv.c 88–93행이 요구한다.
 * HCI_ACL_PAYLOAD_SIZE = BLE.MTU + L2CAP 머리 4 B(레지스트리 BLE.MTU origin). */
#ifndef CANE_BTSTACK_CONFIG_H
#define CANE_BTSTACK_CONFIG_H

#include "params.h"

#define ENABLE_LE_PERIPHERAL
#define ENABLE_LE_SECURE_CONNECTIONS
#define ENABLE_MICRO_ECC_FOR_LE_SECURE_CONNECTIONS
#define ENABLE_SOFTWARE_AES128
#define ENABLE_LE_DATA_LENGTH_EXTENSION
#define ENABLE_LOG_ERROR
#define ENABLE_PRINTF_HEXDUMP

#define L2CAP_HEADER_LEN_CANE 4   /* L2CAP 기본 머리(길이 2 B + 채널 2 B) */
#define HCI_OUTGOING_PRE_BUFFER_SIZE 4
#define HCI_ACL_CHUNK_SIZE_ALIGNMENT 4
#define HCI_ACL_PAYLOAD_SIZE (P_BLE_MTU + L2CAP_HEADER_LEN_CANE)

/* 배열 크기: 연결 하나(폰), SM 조회 칸, 기기 DB(본딩한 폰) 칸 */
#define MAX_NR_HCI_CONNECTIONS 1
#define MAX_NR_GATT_CLIENTS 0
#define MAX_NR_SM_LOOKUP_ENTRIES 3
#define MAX_NR_WHITELIST_ENTRIES 4
#define MAX_NR_LE_DEVICE_DB_ENTRIES 4
#define NVM_NUM_DEVICE_DB_ENTRIES 4
#define MAX_NR_CONTROLLER_ACL_BUFFERS 3
#define MAX_ATT_DB_SIZE 16   /* att_db_util(동적 표)은 쓰지 않는다. pico_btstack_ble가 컴파일하므로 크기만(att_db_util.c 55–58행) */

#define HAVE_EMBEDDED_TIME_MS
#define HAVE_ASSERT

#endif
