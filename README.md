# test_cane — S1 센서 시험용 추림

스마트 지팡이 저장소에서 **1단계(S1) 센서 시험**에 필요한 부분만 떼어 낸 것이다(2026-11-17, 원본 브랜치 `s2-ref-ahead` 작업 폴더 기준).
펌웨어는 판정 없이 IMU·초음파 두 개·ToF의 원시 값을 USB CDC로 내보내고, `host/s1`이 그 기록을 읽어 분석한다.

## 들어 있는 것

| 경로 | 내용 |
| --- | --- |
| `firmware/` | Pico 2 W 펌웨어 전체와 호스트 C 시험 |
| `params/` | 수치 레지스트리(`registry.yaml` v12). `f2_nosing_params.yaml`은 검사 도구가 읽어서 함께 둔다 |
| `tools/` | 상수 생성기(`gen_params.py`)와 빌드 전 검사 도구 |
| `host/cane_log/`, `host/s1/` | 로그 리더, S1 기록·분석·리포트 |
| `contract/` | 바이트 계약 기준 벡터(호스트 시험이 쓴다) |
| `docs/s1_bringup.md`, `docs/s1_measure.md` | 첫 기동 순서, 측정 절차 |

빠진 것: `host/ref`, `host/f2sim`, `pi/`, `results/`, 명세(`docs/firmware_spec.md`), `CLAUDE.md`. 문서와 주석이 "명세 §…", "CLAUDE.md"를 가리키는 곳은 원본 저장소를 본다.
원본과 다른 파일은 `pytest.ini`, `requirements.txt`(pi 관련 줄 제거)와 이 파일뿐이다.

## 준비

- Python 3.11: `python -m venv .venv && .venv/Scripts/python -m pip install -r requirements.txt`
- 펌웨어: pico-sdk ≥ 2.0, arm-none-eabi-gcc, CMake, Ninja. 환경변수 `PICO_SDK_PATH`, `PICO_TOOLCHAIN_PATH`
- 호스트 C 시험: gcc 또는 clang
- 저장소와 툴체인은 영문 경로에 둔다. 저장소를 `build`라는 이름의 폴더 아래에 두면 검사 도구가 그 경로를 건너뛰어 I7 시험이 실패한다.

## 빌드와 시험

```bash
python tools/gen_params.py
cmake -S firmware -B build/fw -G Ninja -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s \
      -DCANE_LOG=usb -DCANE_BLE_ARCH=poll -DCANE_FLASH_POLICY=idle_only
cmake --build build/fw -j                 # build/fw/cane_fw.uf2
cmake -S firmware -B build/host -G Ninja -DCANE_HOST=ON && cmake --build build/host && ctest --test-dir build/host
python -m pytest
```

## 시험 순서

`docs/s1_bringup.md`대로 센서를 하나씩 붙여 확인한 뒤 `docs/s1_measure.md`의 기록으로 넘어간다.

```bash
cd host
python -m s1.capture --port COM5 --scene bringup --power usb --vbus connected --minutes 1 --dir ../data/s1_bringup
python -m s1.analyze ../data/s1_bringup/<로그>.bin
```
