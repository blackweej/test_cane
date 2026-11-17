# S1 실기 첫 기동 절차

Pico가 도착해서 `docs/s1_measure.md`의 1시간 기록을 시작하기 전까지의 순서다. 한 번에 다 붙이지 말고 아래 순서대로 하나씩 붙인다. 고장 범위를 좁히기 위해서다.

이 문서는 2026-11-05에 실기 없이 쓴 것이다. 정상 값은 레지스트리와 데이터시트에서 계산했고, 측정값이 아니다.

## 1. 전원을 넣기 전에 볼 것

| 항목 | 확인 | 근거 |
| --- | --- | --- |
| ToF I/O 전압 | VL53L8CX 칩의 IOVDD는 1.2·1.8 V다. 쓰는 보드가 3.3 V 신호를 받게 만들어졌는지 보드 회로도로 확인한다. 칩 직결이면 Pico에 바로 잇지 않는다 | VL53L8CX 데이터시트 특징 절, "All digital signals must be driven to the IOVDD level" |
| ToF I²C 풀업 | SDA·SCL에 2.2 kΩ이 보드에 있는지 본다. 없으면 달아야 한다. Pico 내부 풀업으로는 1 MHz가 안 된다 | 같은 문서 표 3 |
| ToF INT 풀업 | 47 kΩ이 필요하다. 보드에 없으면 펌웨어의 내부 풀업에 맡기게 되고, 이 조합은 확인되지 않았다 | 같은 문서 표 3 |
| ToF LPn, SPI_I2C_N | LPn은 높게(풀업), SPI_I2C_N은 낮게(I²C 선택) 고정되어 있는지 본다 | 같은 문서 표 3, 명세 §5.6 |
| IMU DEN 입력 | DEN은 칩의 **INT2 핀**으로 들어간다. 보드에 INT2가 나와 있는지 본다 | AN5398 Rev 3 §4.8 |
| IMU SPI 모드 | 보드가 I²C 기본 배선이면 CS·SDO 쪽 점퍼를 SPI로 맞춘다 | 보드 회로도 |
| 버튼 극성 | 내부 풀업 + 접지 쪽 스위치(누르면 0)로 가정했다 | `firmware/src/drv/button.h` |
| 스위치 게이트 | GP7·GP8·GP13·GP22·GP27 쪽 게이트 풀다운이 리셋 중 꺼진 상태를 유지하는지 본다 | `firmware/src/core1/pwr_sw.h` |
| 3V3 부하 | Pico 3V3에 물린 부하 합이 300 mA 이하인지 계산한다 | CLAUDE.md "불확실한 세부" |

## 2. S1에서 쓰는 핀

`params/registry.yaml` v12 기준이다. 번호는 최종 설계 문서 v3 §2.2의 핀표와 순서·번호가 맞는다. 다만 그 PDF의 한글 설명은 글자로 뽑히지 않아서 핀별 설명까지 대조한 것은 아니다. 사람이 눈으로 한 번 보아야 한다.

| Pico | 연결 | 비고 |
| --- | --- | --- |
| GP16 | IMU MISO(SDO) | SPI0, 모드 3, 10 MHz |
| GP17 | IMU CS | |
| GP18 | IMU SCK | |
| GP19 | IMU MOSI(SDI) | |
| GP20 | IMU INT1 | 높음 활성, 푸시풀 |
| GP11 | IMU INT2(DEN) | us_seq PIO 소유 |
| GP10 | 아래 초음파 SEN0388 신호선 | 트리거·에코 공용, us_seq PIO 소유 |
| GP28 | 위 초음파 HC-SR04P Trig | us_seq PIO 소유 |
| GP9 | 위 초음파 HC-SR04P Echo | |
| GP22 | AP2112K EN | 두 초음파 전원 |
| GP2 | ToF SDA | I²C1, 1 MHz |
| GP3 | ToF SCL | |
| GP21 | ToF INT | 열린 드레인, 내림 엣지 |
| GP6 | 버튼 | |
| GP7 | 킵얼라이브 AO3400 | 셀 시험(C4)에 필요 |

## 3. 순서

단계마다 짧게 기록해서 분석한다. 기동 기록은 `--dir`로 따로 두어 S1 판정 매니페스트에 섞이지 않게 한다.

```bash
cd host
python -m s1.capture --port COM5 --scene bringup --power usb --vbus connected --minutes 1 --dir ../data/s1_bringup
python -m s1.analyze ../data/s1_bringup/<로그>.bin
```

펌웨어는 켤 때 `S1INIT imu=… whoami=… tof=… tof_st=… us=…` 한 줄을 남긴다. analyze 출력의 `init`에서 본다.

### 0단계: Pico만

1. `build/fw/cane_fw.uf2`를 BOOTSEL로 올린다. CFG의 레지스트리 버전이 12인지 본다.
2. 정상: COM 포트가 보이고, 기록이 CRC 오류 없이 쌓이고, `S1INIT imu=0 … tof=0`이 찍힌다. 센서가 없으니 0이 맞다.
3. 포트가 안 보이면 다른 것을 붙이기 전에 여기서 해결한다. USB 초기화는 ToF 초기화 **뒤**에 돌기 때문에, 나중에 ToF를 붙이고 포트가 사라지면 I²C가 멈췄는지 의심한다.

### 1단계: IMU

| 값 | 정상 | 다르면 |
| --- | --- | --- |
| `whoami` | `0x6b`, `imu=1` | 0x00·0xff면 배선·CS·SPI 모드 |
| `imu.rate_hz` | 약 1667 | 약 12.5면 DEN 모드가 잘못 들어간 것(아래 참고) |
| `imu.ts_stale` | 0 | 타임스탬프 낱말이 표본마다 안 온다. `imu_fifo.h` 짝짓기 |
| `imu.missing_by_chip_ts` | 0 또는 아주 적음 | USB 대역이나 FIFO 판독 간격. S1STAT `fifo_ovr`·`gap_viol` |
| 정지 시 가속도 크기 | 약 1 g | 축 배율 또는 풀스케일 설정 |

초음파를 붙이기 전이라 DEN 펄스는 나가도 표시를 맞춰 볼 수 없다. DEN 판정은 2단계에서 한다.

### 2단계: 초음파 두 개

벽을 앞에 두고 한다.

| 값 | 정상 | 다르면 |
| --- | --- | --- |
| `us` (S1INIT) | 1 | PIO 적재 실패 |
| `us.down.rate_mean_hz`, `us.up.rate_mean_hz` | 10.5 (`US.FRAME` 95 ms) | S1STAT `us_ovr`·`us_rst`. 바퀴가 95 ms를 넘는다 |
| `us.up.fall_timeout` | 앞이 비어도 0에 가까움 | 아두이노 M11에서 유지 46.8 ms + 상승 2.2 ms를 재서 `USU.NOECHO_HOLD`를 50 ms로 정했다. 그래도 많으면 Pico 배선에서 모듈 동작이 다른 것 |
| `us.up.no_response` | 0 | 전원(GP22) 또는 Trig·Echo 배선 |
| 거리 | 줄자와 비슷함 | 음속 고정이라 약간의 배율 오차는 정상 |

**DEN 판정은 여기서 한다. S1에서 가장 불확실한 항목이다.** 80초만 기록해도 펄스 1000번이다.

1. `imu.den_rising` ÷ `us.down.pings`를 계산한다. 약 1.0이어야 한다.
2. `imu.den_marks` ÷ `imu.den_rising`을 본다. 1이면 펄스마다 표본 하나, 2 이상이면 펄스 동안 계속 찍히는 것이다. 래치 동작의 뜻을 이것으로 확정한다.
3. 벽 앞에서 지팡이를 앞뒤로 움직이며 기록하고 `clock.rms_us_max`를 `TIME.CLK_RESID`와 비교한다.

| 결과 | 뜻 | 할 일 |
| --- | --- | --- |
| 비율 약 1.0, 잔차가 문턱 안 | 정상. 표시가 펄스 오름 뒤에 찍힌다 | 다음 단계 |
| 비율 약 1.0, 움직일 때만 잔차가 ms 단위 | 표시가 펄스 **내림** 뒤에 찍혀 폭(듣는 시간)만큼 흔들린다 | **멈추고 보고한다.** 폭을 고정하거나 내림 시각으로 짝지어야 한다 |
| 비율 0 | 펄스가 칩에 안 닿거나 표시가 안 찍힌다 | GP11 → INT2 배선을 오실로스코프로 본다. 그다음 `IMU.DEN_MODE` |

정지 장면만으로는 두 번째 경우를 못 잡는다. 거리가 일정하면 폭도 일정해서 시계 맞춤이 그 차이를 흡수하기 때문이다.

**배경.** 임시값이던 EDGE_TRIGGER는 2026-11-05에 LEVEL_LETCHED로 바꿨다. 에지 모드는 표시가 아니라 데이터 생성이라 자이로가 DEN 주기로 떨어지기 때문이다(AN5398 §4.8.1). LEVEL_LETCHED는 펄스 뒤 첫 표본의 LSB만 1로 만든다(§4.8.3). AN은 DEN 레벨을 표본 갱신 직전에 읽는다고 적어서, 펄스는 트리거와 함께 오르고 잔향 대기 뒤에 내리게 했다(폭 = 아래 듣기 + `US.GUARD`). 표 22는 이 모드의 트리거를 Edge라고만 적어서 오름인지 내림인지는 실기로 본다.

### 3단계: ToF

| 값 | 정상 | 다르면 |
| --- | --- | --- |
| `tof`, `tof_st` (S1INIT) | `tof=1`, `tof_st=0` | 주소·풀업·전원을 먼저 본다. 그다음 ULD 펌웨어 내려받기를 의심한다. `tof_plat.c`의 WrMulti 이어 쓰기는 실기에서 처음 도는 코드다 |
| 포트가 사라짐 | 일어나면 안 됨 | I²C 멈춤(추정). 풀업·전원을 본다 |
| `tof.rate_hz` | 15 (`TOF.RATE`) | S1STAT `tof_poll`이 크면 INT 없이 폴링으로 읽는 중이다. INT 풀업·배선 |
| `tof.read_ms_max` | `TOF.READ_T` 20 ms 이하 | I²C 속도가 안 나오거나 풀업이 약하다 |
| `tof.valid_zone_share` | 평평한 벽 앞에서 높음 | `tof.status_hist`를 보고 `TOF.VALID_STATUS`(임시 5·9)를 재검토한다 |

### 4단계: 전부 붙여 10분

모두 붙이고 10분 기록한다. CRC 오류 0, S1STAT `assert` 0, 각 채널 비율이 위 단계와 같으면 `docs/s1_measure.md`로 넘어간다.

## 4. 이 문서로 확인되지 않은 것

실기로만 풀리는 항목이다. 결과는 해당 코드의 `VERIFY` 주석과 레지스트리에 반영한다.

- DEN 표시가 펄스마다 하나인지, 오름 뒤인지 내림 뒤인지 (`IMU.DEN_MODE`, S0 M7-0)
- `us_seq.pio`의 side-set으로 내리는 DEN이 실기에서 맞게 도는지(오실로스코프로 GP11 폭 확인)
- ToF: ULD 첫 init, 내부 풀업으로 INT가 잡히는지
- SEN0388 단일 핀의 입력 풀 설정
- HC-SR04P 3.3 V 동작·무에코 유지 시간(M11)
- VBUS 없이 USB가 열거되는지(`docs/s1_measure.md` §2)
