# Pi 4 측정 서비스 설치 (명세 §11, 세션 3 벤치)

실기 미검증. 아래는 이 저장소의 파일이 기대하는 배치다.

1. Pi OS Lite(64-bit), Python 3.11. `apt install python3-picamera2 python3-gpiozero python3-serial python3-numpy python3-yaml`,
   opencv는 `pip install opencv-python-headless`(버전은 `pi/requirements.txt`, VERIFY).
2. 저장소를 `/opt/cane`에 둔다(서비스가 `host/cane_log`의 UART 바이트 구현과 레지스트리 `UART.LINK`를 읽는다).
3. 데이터 파티션을 `/data`에 붙이고 `/data/f2meas`를 만든다. 보정 파일은 `pi/bench/calibrate.py`로 만들어 `/data/f2meas/calib.json`
   (`PI.CALIB_PATH`). 없으면 서비스는 READY를 보내지만 측정마다 FAIL(3 내부 오류)이다.
4. `config.txt.cane`의 줄을 `/boot/firmware/config.txt`에 덧붙인다(UART, 블루투스 끔, gpio-poweroff GPIO24).
5. `cane-f2meas.service`를 `/etc/systemd/system/`에 두고 `systemctl enable cane-f2meas`.
6. 읽기 전용 루트는 `raspi-config` → Performance → Overlay File System(VERIFY: 데이터 파티션은 쓰기 가능하게 둔다).

## 배선 (명세 §9.2 GPIO 셋)

| Pi | Pico | 신호 |
| --- | --- | --- |
| GPIO14 TXD | GP1 RX | UART 460800 8N1 |
| GPIO15 RXD | GP0 TX | UART |
| GPIO24 | GP14 | 살아있음(높음 = 커널이 돈다) |
| GPIO23 | GP15 | 촬영 펄스(노출마다) |
| GND | GND | |
| USB-C 전원 | GP13 스위치 뒤 5 V | Pi 전원(AO3401 + AO3400) |

## Pi 없이 Pico를 시험할 때

PC + USB-UART 어댑터를 Pi 자리에 두고 `cd host && python -m pisim --port COMx --mode …`(T1-4.12 타임아웃 경로, docs/test1_bench.md §9).
Pi에서 서비스만 Pico 없이 돌려 보려면 `python -m f2meas.service --no-gpio --port /dev/ttyUSB0`.
