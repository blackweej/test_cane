# 펌웨어(pico-sdk) 빌드 — 개발 세션 1(상시 계층) + 2(F3 길찾기, 포인터, BLE). firmware/CMakeLists.txt가 project() 뒤에 부른다.
# 빌드 옵션 (CLAUDE.md "빌드 옵션"):
#   CANE_LOG=usb|off, CANE_LOG_DECISION=ON|OFF, CANE_BLE_ARCH=poll|background, CANE_FLASH_POLICY=idle_only|stop_idle,
#   CANE_CAL_SVC=ON|OFF, CANE_VIB_CHECK=ON|OFF, CANE_LOG_WAIT_HOST=ON|OFF(재생 검증: 기록이 초기화부터 시작하게).

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)   # pico-sdk 헤더가 GNU 확장(asm 등)을 쓴다
pico_sdk_init()

set(CANE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(FW ${CMAKE_CURRENT_SOURCE_DIR})

set(CANE_LOG "usb" CACHE STRING "로그 경로 usb|off")
set_property(CACHE CANE_LOG PROPERTY STRINGS usb off)
option(CANE_LOG_DECISION "DECISION 레코드(S3 검증용)" OFF)
set(CANE_BLE_ARCH "poll" CACHE STRING "poll|background (M2)")
set(CANE_FLASH_POLICY "idle_only" CACHE STRING "idle_only|stop_idle (M1)")
option(CANE_CAL_SVC "Calibration 서비스" ON)
option(CANE_VIB_CHECK "FAULT 0x0D 진동 확인 (M15 전까지 OFF)" OFF)
option(CANE_LOG_WAIT_HOST "판정 시작 전에 기록 포트를 기다림(재생 비트 일치 검증용, 시험 3 층 4. 현장 빌드는 OFF)" OFF)
foreach(pair "CANE_LOG;usb;off" "CANE_BLE_ARCH;poll;background" "CANE_FLASH_POLICY;idle_only;stop_idle")
  list(GET pair 0 var)
  list(GET pair 1 a)
  list(GET pair 2 b)
  if(NOT ${var} STREQUAL a AND NOT ${var} STREQUAL b)
    message(FATAL_ERROR "${var}=${${var}}: ${a} 또는 ${b}")
  endif()
endforeach()

# 가상환경 Python 찾기와 빌드 전 검사 목록은 cmake/precheck.cmake 한곳에 있다(호스트·펌웨어 공통).
include(${FW}/cmake/precheck.cmake)


# algo 전부(호스트 cane_algo와 같은 목록, check_src_lists). 코어0에서 부르는 함수만 ALGO_RAM이고 ram_required.txt에 있다
set(ALGO_SRC ${FW}/algo/mathx.c ${FW}/algo/quat.c ${FW}/algo/clockfit.c ${FW}/algo/us_decode.c ${FW}/algo/imu_fifo.c
             ${FW}/algo/classify.c ${FW}/algo/ground_est.c ${FW}/algo/f1_alarm.c
             ${FW}/algo/still.c ${FW}/algo/stopinit.c ${FW}/algo/sweep.c ${FW}/algo/tof_cols.c ${FW}/algo/f2_detect.c
             ${FW}/algo/arb_rules.c ${FW}/algo/mode_rules.c ${FW}/algo/theta_ctr.c ${FW}/algo/dist_pipe.c
             ${FW}/algo/act_span.c ${FW}/algo/f3_nav.c ${FW}/algo/ptr_map.c
             ${FW}/algo/f5_compare.c ${FW}/algo/pi_pwr.c ${FW}/algo/f3_meas.c ${FW}/algo/f5_refdoc.c)
set(PROTO_SRC ${FW}/src/proto/crc16.c ${FW}/src/proto/log_frame.c ${FW}/src/proto/proto_conv.c ${FW}/src/proto/ble_codec.c
              ${FW}/src/proto/events.c ${FW}/src/proto/uart_frame.c)
# BTstack의 RAM 플래시 뱅크(본딩 저장소를 RAM에, 규칙 12. pico_btstack 라이브러리에 들어 있지 않아 직접 넣는다, 고치지 않음)
set(TP_SRC ${FW}/third_party/ism330dhcx-pid/ism330dhcx_reg.c ${FW}/third_party/vl53l8cx_uld/modules/vl53l8cx_api.c
           ${PICO_BTSTACK_PATH}/platform/embedded/hal_flash_bank_memory.c)
set(FW_SRC
  ${FW}/src/main.c
  ${FW}/src/shared/core_shared.c ${FW}/src/shared/fw_assert.c
  ${FW}/src/core0/core0_main.c ${FW}/src/core0/imu_drv.c ${FW}/src/core0/clock_map.c ${FW}/src/core0/att_prop.c
  ${FW}/src/core0/still_det.c
  ${FW}/src/core1/core1_main.c ${FW}/src/core1/us_seq.c ${FW}/src/core1/dist_us.c ${FW}/src/core1/dist_usu.c
  ${FW}/src/core1/dist_tof.c ${FW}/src/core1/pwr_sw.c ${FW}/src/core1/uart_link.c ${FW}/src/core1/cfg_stat.c
  ${FW}/src/core1/align.c ${FW}/src/core1/f4_pipe.c ${FW}/src/core1/f2_pipe.c ${FW}/src/core1/out_arb.c
  ${FW}/src/core1/fault_mgr.c ${FW}/src/core1/mode_mgr.c ${FW}/src/core1/f1_nav.c ${FW}/src/core1/ble_svc.c
  ${FW}/src/core1/pi_power.c ${FW}/src/core1/f3_coord.c ${FW}/src/core1/f5_ref.c
  ${FW}/src/haptic/haptic_patterns.c ${FW}/src/haptic/haptic_table.c
  ${FW}/src/drv/button.c ${FW}/src/drv/vib_gpio.c ${FW}/src/drv/ptr_drv.c ${FW}/src/drv/pi_hw.c ${FW}/src/drv/tof_plat/tof_plat.c
  ${FW}/src/store/flash_guard.c
  ${FW}/src/log/rec.c)
if(CANE_LOG STREQUAL "usb")
  list(APPEND FW_SRC ${FW}/src/log/usb_desc.c)
endif()

add_executable(cane_fw ${FW_SRC} ${ALGO_SRC} ${PROTO_SRC} ${TP_SRC})
add_dependencies(cane_fw precheck)
pico_generate_pio_header(cane_fw ${FW}/src/drv/us_seq.pio)
# GATT 표(명세 §9.3) → cane.h (pico-sdk 2.3.1 pico_btstack/CMakeLists.txt 316–345행)
pico_btstack_make_gatt_header(cane_fw PRIVATE ${FW}/src/ble/cane.gatt)

target_include_directories(cane_fw PRIVATE
  ${FW}/algo ${FW}/src/gen ${FW}/src/proto ${FW}/src/shared ${FW}/src/core0 ${FW}/src/core1 ${FW}/src/drv ${FW}/src/haptic
  ${FW}/src/drv/tof_plat ${FW}/src/log ${FW}/src/ble
  ${FW}/third_party/ism330dhcx-pid ${FW}/third_party/vl53l8cx_uld/modules ${FW}/third_party/jsmn)

target_compile_definitions(cane_fw PRIVATE
  CANE_FW=1
  # 기본 알람 풀은 코어0(runtime init)에 IRQ를 건다. 코어0은 IRQ 없이 RAM에서만 돌아야 하므로 끈다(규칙 5).
  # 출처: pico-sdk 2.3.1 common/pico_time/time.c 90–106행 runtime_init_default_alarm_pool
  PICO_TIME_DEFAULT_ALARM_POOL_DISABLED=1
  CANE_LOG_USB=$<STREQUAL:${CANE_LOG},usb>
  CANE_LOG_DECISION=$<BOOL:${CANE_LOG_DECISION}>
  CANE_BLE_BACKGROUND=$<STREQUAL:${CANE_BLE_ARCH},background>
  CANE_FLASH_STOP_IDLE=$<STREQUAL:${CANE_FLASH_POLICY},stop_idle>
  CANE_CAL_SVC=$<BOOL:${CANE_CAL_SVC}>
  CANE_VIB_CHECK=$<BOOL:${CANE_VIB_CHECK}>
  CANE_LOG_WAIT_HOST=$<BOOL:${CANE_LOG_WAIT_HOST}>
  # BLE만(lwIP 없음, pico-sdk 2.3.1 cyw43_configport.h 214–217행: 정하지 않으면 1), cyw43 printf 끔(stdio 없음)
  CYW43_LWIP=0 PICO_CYW43_LOGGING_ENABLED=0)

# 명세 §3.4: algo·펌웨어 모두 FMA 축약·fast-math 금지, 펌웨어는 -fno-math-errno(sqrtf → VSQRT)
target_compile_options(cane_fw PRIVATE -ffp-contract=off -fno-fast-math -fno-math-errno)
set_source_files_properties(${FW_SRC} ${ALGO_SRC} ${PROTO_SRC} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")
# 코어0에서 도는 소스: GCC가 복사·채우기 고리를 memmove·memset 호출(플래시 함수)로 바꾸지 못하게 한다(규칙 5).
# S1 첫 빌드에서 check_ram이 clock_map_den_sample → memmove를 잡아 더했다.
set(CORE0_SRC ${FW}/src/core0/core0_main.c ${FW}/src/core0/imu_drv.c ${FW}/src/core0/clock_map.c
              ${FW}/src/core0/att_prop.c ${FW}/src/core0/still_det.c ${FW}/src/shared/fw_assert.c ${ALGO_SRC})
set_source_files_properties(${CORE0_SRC} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-fno-tree-loop-distribute-patterns")
set_source_files_properties(${TP_SRC} PROPERTIES COMPILE_OPTIONS "-w")   # 서드파티는 고치지 않는다

target_link_libraries(cane_fw PRIVATE
  pico_stdlib pico_multicore pico_bootrom
  hardware_pio hardware_spi hardware_i2c hardware_uart hardware_clocks hardware_watchdog hardware_sync hardware_pwm hardware_adc
  pico_btstack_ble pico_btstack_cyw43)
# 무선 처리 방식(M2, T1-4.9): poll = 메인 루프에서 cyw43_arch_poll, background = 코어1 낮은 우선 IRQ
if(CANE_BLE_ARCH STREQUAL "background")
  target_link_libraries(cane_fw PRIVATE pico_cyw43_arch_threadsafe_background)
else()
  target_link_libraries(cane_fw PRIVATE pico_cyw43_arch_poll)
endif()
if(CANE_LOG STREQUAL "usb")
  target_link_libraries(cane_fw PRIVATE tinyusb_device)
endif()
pico_enable_stdio_usb(cane_fw 0)
pico_enable_stdio_uart(cane_fw 0)
pico_add_extra_outputs(cane_fw)

# ── 빌드 뒤 코어0 RAM 검사 (규칙 5): 맵 + 디스어셈블리 호출 추적. 위반이면 빌드 실패 ──
find_program(CANE_OBJDUMP NAMES arm-none-eabi-objdump HINTS ${PICO_TOOLCHAIN_PATH}/bin $ENV{PICO_TOOLCHAIN_PATH}/bin)
add_custom_command(TARGET cane_fw POST_BUILD
  COMMAND ${PY} tools/check_ram.py $<TARGET_FILE:cane_fw>.map firmware/ram_required.txt
          --elf $<TARGET_FILE:cane_fw> --objdump ${CANE_OBJDUMP}
  WORKING_DIRECTORY ${CANE_ROOT}
  COMMENT "check_ram: 코어0 RAM 검사")
