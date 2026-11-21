/* AS5600급 자기 엔코더 레지스터 (포인터 출력축, 명세 §6.4). 제조사 C 헤더가 없어 데이터시트 표를 옮겼다(드라이버 헤더 성격).
 * 출처: ams "AS5600L 12-Bit Programmable On-Axis Magnetic Rotary Position Sensor" 데이터시트 rev 1-12(2020-05-14),
 *   "Register Map" 표: 0x0B STATUS (MD ML MH), 0x0C RAW ANGLE(11:8), 0x0D RAW ANGLE(7:0).
 *   "Automatic Increment of the Address Pointer": RAW ANGLE의 높은 바이트에 주소를 맞추면 읽은 뒤 주소가 늘지 않는다
 *   → 쓰기(0x0C) + 2바이트 읽기로 한 번에 읽는다.
 *   STATUS 그림: MH = AGC 최소 이득 넘침(자석 셈), ML = AGC 최대 이득 넘침(자석 약함), MD = 자석 감지.
 * VERIFY: (1) 무변형 AS5600(DS000365)의 표가 같은지(2차 자료는 같다고 적는다), (2) STATUS 비트 자리.
 *   데이터시트 표의 Bit 7–0 칸에서 MD·ML·MH가 이 순서로 놓였다는 것까지는 확인했지만, 텍스트 추출로 칸 위치를 잃어
 *   bit 5·4·3은 2차 자료(오픈 드라이버)다. 첫 기동(T1-1.22)에서 자석을 떼었다 붙여 MD가 바뀌는지 본다.
 * 7비트 주소는 부품(AS5600 0x36 / AS5600L 0x40)에 따라 달라 레지스트리 PTR.ENC_I2C_ADDR에 둔다. */
#ifndef CANE_DRV_AS5600_REGS_H
#define CANE_DRV_AS5600_REGS_H

#define AS5600_REG_STATUS 0x0Bu
#define AS5600_REG_RAW_ANGLE_H 0x0Cu
#define AS5600_RAW_MASK 0x0FFFu   /* RAW ANGLE(11:0) */

#define AS5600_ST_MH (1u << 3)   /* 자석 셈 */
#define AS5600_ST_ML (1u << 4)   /* 자석 약함 */
#define AS5600_ST_MD (1u << 5)   /* 자석 감지 */

#endif
