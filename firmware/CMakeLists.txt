# 지팡이 펌웨어 / 호스트 빌드.
#   호스트:   cmake -S firmware -B build/host -G Ninja -DCANE_HOST=ON && cmake --build build/host && ctest --test-dir build/host
#   펌웨어:   cmake -S firmware -B build/fw -G Ninja -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350-arm-s #               -DCANE_LOG=usb -DCANE_BLE_ARCH=poll -DCANE_FLASH_POLICY=idle_only && cmake --build build/fw
#             (빌드 뒤 check_ram이 자동으로 돈다. 펌웨어 분기는 firmware/cmake/fw.cmake)
cmake_minimum_required(VERSION 3.20)

option(CANE_HOST "algo·proto를 호스트에서 빌드하고 시험한다" OFF)
if(NOT CANE_HOST)
  # pico-sdk는 project() 전에 불러야 한다. project()는 최상위 파일에 직접 있어야 한다(CMake 규칙).
  if(NOT DEFINED ENV{PICO_SDK_PATH} AND NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "PICO_SDK_PATH가 없다(예: C:/pico-sdk/sdk/2.3.1)")
  endif()
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/pico_sdk_import.cmake)
  project(cane_fw C CXX ASM)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/fw.cmake)
  return()
endif()

project(cane_host C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CANE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# 가상환경 Python 찾기와 빌드 전 검사 목록은 cmake/precheck.cmake 한곳에 있다(호스트·펌웨어 공통).
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/precheck.cmake)

# 명세 §3.4: FMA 축약 금지, fast-math 금지. 경고는 켠다.
add_compile_options(-ffp-contract=off -fno-fast-math -fno-math-errno -Wall -Wextra)


# ── algo: 순수 C11, pico-sdk 없음(규칙 13) ──
add_library(cane_algo STATIC algo/mathx.c algo/quat.c algo/clockfit.c algo/us_decode.c algo/imu_fifo.c
                      algo/classify.c algo/ground_est.c algo/f1_alarm.c algo/still.c algo/stopinit.c algo/sweep.c
                      algo/tof_cols.c algo/f2_detect.c algo/arb_rules.c algo/mode_rules.c algo/theta_ctr.c
                      algo/dist_pipe.c algo/act_span.c algo/f3_nav.c algo/ptr_map.c
                      algo/f5_compare.c algo/pi_pwr.c algo/f3_meas.c algo/f5_refdoc.c)
target_include_directories(cane_algo PUBLIC src/gen)
target_include_directories(cane_algo PUBLIC algo)
target_include_directories(cane_algo PRIVATE third_party/jsmn)   # f5_refdoc.c만(헤더 하나, 고치지 않음)
add_dependencies(cane_algo precheck)

# ── proto: 앱·Pi와의 바이트 배치(§9, §10). 호스트에서도 빌드 ──
set(PROTO_SRC src/proto/crc16.c src/proto/proto_conv.c src/proto/ble_codec.c src/proto/events.c
              src/proto/uart_frame.c src/proto/log_frame.c)
add_library(cane_proto STATIC ${PROTO_SRC})
target_include_directories(cane_proto PUBLIC src/proto src/gen)
target_link_libraries(cane_proto PUBLIC m)
add_dependencies(cane_proto precheck)

# 합의 매크로를 모두 끈 proto (CLAUDE.md 합의표 "끔" 열)
add_library(cane_proto_off STATIC ${PROTO_SRC})
target_include_directories(cane_proto_off PUBLIC src/proto src/gen)
target_compile_definitions(cane_proto_off PUBLIC
  CANE_CONTRACT_NAV_OFF_ROUTE=0 CANE_CONTRACT_NAV_STATUS_SEQ_ECHO=0 CANE_CONTRACT_F1_CHANNEL_BITS=0
  CANE_CONTRACT_F2_FAIL_CODES=0 CANE_CONTRACT_FAULT_USU_VIB=0 CANE_CONTRACT_HINT=0
  CANE_CONTRACT_CODEBOOK_VERSION=0 CANE_CONTRACT_METRICS_EXT=0 CANE_CONTRACT_SYNC_ACK_PENDING=0)
target_link_libraries(cane_proto_off PUBLIC m)
add_dependencies(cane_proto_off precheck)

# ── 시험 ──
enable_testing()

add_executable(test_mathx test/test_mathx.c)
target_link_libraries(test_mathx cane_algo m)
add_test(NAME mathx_max_error COMMAND test_mathx)

add_executable(test_mathx_integ test/test_mathx_integ.c)
target_include_directories(test_mathx_integ PRIVATE src/gen)
target_link_libraries(test_mathx_integ cane_algo m)
add_test(NAME mathx_attitude_integration COMMAND test_mathx_integ)

add_executable(test_mathx_domain test/test_mathx_domain.c)
target_include_directories(test_mathx_domain PRIVATE algo)
add_test(NAME mathx_domain_asserts COMMAND test_mathx_domain)

add_executable(contract_vec test/contract_vec.c)
target_link_libraries(contract_vec cane_proto)
add_test(NAME golden_vectors_c_and_python
  COMMAND ${PY} tools/check_contract.py --harness $<TARGET_FILE:contract_vec>
  WORKING_DIRECTORY ${CANE_ROOT})

add_executable(log_vec test/log_vec.c)
target_link_libraries(log_vec cane_proto)
add_test(NAME log_records_c_and_python
  COMMAND ${PY} tools/check_log_records.py --harness $<TARGET_FILE:log_vec>
  WORKING_DIRECTORY ${CANE_ROOT})

add_executable(test_s1_algo test/test_s1_algo.c)
target_link_libraries(test_s1_algo cane_algo m)
add_test(NAME s1_algo COMMAND test_s1_algo)

add_executable(test_ground_est test/test_ground_est.c)
target_include_directories(test_ground_est PRIVATE algo src/gen)
target_link_libraries(test_ground_est cane_algo m)
add_test(NAME ground_est COMMAND test_ground_est)
add_executable(test_f1_alarm test/test_f1_alarm.c)
target_link_libraries(test_f1_alarm cane_algo m)
add_test(NAME f1_alarm COMMAND test_f1_alarm)
add_executable(test_align test/test_align.c src/core1/align.c src/shared/core_shared.c)
target_include_directories(test_align PRIVATE src/core1 src/shared)
target_compile_definitions(test_align PRIVATE CANE_HOST_REPLAY=1)
target_link_libraries(test_align cane_algo m)
add_test(NAME align_i4 COMMAND test_align)
add_executable(test_dist_pipe test/test_dist_pipe.c)
target_link_libraries(test_dist_pipe cane_algo m)
add_test(NAME dist_pipe COMMAND test_dist_pipe)
add_executable(test_core0_algo test/test_core0_algo.c)
target_link_libraries(test_core0_algo cane_algo m)
add_test(NAME core0_algo COMMAND test_core0_algo)
add_executable(test_f2_detect test/test_f2_detect.c)
target_link_libraries(test_f2_detect cane_algo m)
add_test(NAME f2_detect COMMAND test_f2_detect)
add_executable(test_arb_rules test/test_arb_rules.c)
target_link_libraries(test_arb_rules cane_algo m)
add_test(NAME arb_rules COMMAND test_arb_rules)
add_executable(test_haptic_table test/test_haptic_table.c src/haptic/haptic_table.c)
target_include_directories(test_haptic_table PRIVATE src/haptic src/drv)
target_link_libraries(test_haptic_table cane_algo m)
add_test(NAME haptic_table COMMAND test_haptic_table)
add_executable(test_f3_nav test/test_f3_nav.c)
target_link_libraries(test_f3_nav cane_algo m)
add_test(NAME f3_nav COMMAND test_f3_nav)
add_executable(test_ptr_map test/test_ptr_map.c)
target_link_libraries(test_ptr_map cane_algo m)
add_test(NAME ptr_map_act_span COMMAND test_ptr_map)
add_executable(test_f3_meas test/test_f3_meas.c)
target_link_libraries(test_f3_meas cane_algo m)
add_test(NAME f3_meas_pi_pwr_unif COMMAND test_f3_meas)
add_executable(test_f5_ref test/test_f5_ref.c)
target_link_libraries(test_f5_ref cane_algo cane_proto m)
add_test(NAME f5_refdoc_registration COMMAND test_f5_ref)
add_executable(test_mode_rules test/test_mode_rules.c)
target_link_libraries(test_mode_rules cane_algo m)
add_test(NAME mode_rules COMMAND test_mode_rules)
add_executable(ge_vec test/ge_vec.c)
target_link_libraries(ge_vec cane_algo m)
add_test(NAME ground_est_c_and_python
  COMMAND ${PY} tools/check_algo_ref.py --harness $<TARGET_FILE:ge_vec>
  WORKING_DIRECTORY ${CANE_ROOT})

# ── host/replay: 코어1 접착층(f4_pipe·f2_pipe·f1_nav·mode_mgr·fault_mgr·out_arb·haptic·uart_link·pi_power·f3_coord·f5_ref)을 소스 그대로 호스트에서(명세 §12.2) ──
# 하드웨어에 닿는 함수만 host/replay/stubs.c가 바꾼다. fw_time.h는 CANE_HOST_REPLAY에서 레지스터 대신 호스트 판을 쓴다.
set(REPLAY_DIR ${CANE_ROOT}/host/replay)
add_library(cane_c1host STATIC
  src/core1/f4_pipe.c src/core1/f2_pipe.c src/core1/f1_nav.c src/core1/mode_mgr.c src/core1/fault_mgr.c src/core1/out_arb.c
  src/core1/uart_link.c src/core1/pi_power.c src/core1/f3_coord.c src/core1/f5_ref.c
  src/haptic/haptic_patterns.c src/haptic/haptic_table.c src/shared/core_shared.c
  ${REPLAY_DIR}/stubs.c ${REPLAY_DIR}/replay.c)
target_include_directories(cane_c1host PUBLIC ${REPLAY_DIR} src/core1 src/shared src/haptic src/drv src/log)
target_compile_definitions(cane_c1host PUBLIC CANE_HOST_REPLAY=1 CANE_LOG_DECISION=1)
target_link_libraries(cane_c1host PUBLIC cane_algo cane_proto m)
add_executable(cane_replay ${REPLAY_DIR}/replay_main.c)
target_link_libraries(cane_replay cane_c1host)
add_executable(test_replay ${REPLAY_DIR}/test_replay.c)
target_link_libraries(test_replay cane_c1host)
add_test(NAME replay_selftest COMMAND test_replay)

add_executable(test_contract_off test/test_contract_off.c)
target_link_libraries(test_contract_off cane_proto_off)
add_test(NAME contract_macros_off COMMAND test_contract_off)

add_test(NAME gen_params_up_to_date COMMAND ${PY} tools/gen_params.py --check WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i7_includes COMMAND ${PY} tools/check_includes.py --root firmware WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME key_refs COMMAND ${PY} tools/check_key_refs.py WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i13_pins COMMAND ${PY} tools/check_pins.py --root firmware WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME math_usage COMMAND ${PY} tools/check_math_usage.py --root firmware WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME nosing_params COMMAND ${PY} tools/check_nosing_params.py WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME src_lists COMMAND ${PY} tools/check_src_lists.py --root firmware WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i9_i5_owners COMMAND ${PY} tools/check_owners.py --root firmware WORKING_DIRECTORY ${CANE_ROOT})

# 깨뜨리는 시험: 위반 시험 자료에서 검사 도구가 위반을 찾아 종료 코드 1로 끝나야 한다.
# WILL_FAIL은 도구가 예외로 죽어도 통과로 세므로 쓰지 않고 tools/expect_fail.py를 거친다. 메시지 내용은 tools/tests의 pytest가 본다.
set(FIX ${CANE_ROOT}/tools/tests/fixtures)
add_test(NAME i7_breaks_direct COMMAND ${PY} tools/expect_fail.py tools/check_includes.py --root ${FIX}/i7_direct WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i7_breaks_transitive COMMAND ${PY} tools/expect_fail.py tools/check_includes.py --root ${FIX}/i7_transitive WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i7_breaks_extern COMMAND ${PY} tools/expect_fail.py tools/check_includes.py --root ${FIX}/i7_extern WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME src_lists_breaks COMMAND ${PY} tools/expect_fail.py tools/check_src_lists.py --root ${FIX}/srclist_bad WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME math_usage_breaks COMMAND ${PY} tools/expect_fail.py tools/check_math_usage.py --root ${FIX}/math_bad WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i13_breaks_outside_us_seq COMMAND ${PY} tools/expect_fail.py tools/check_pins.py --root ${FIX}/i13_outside WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME key_refs_breaks COMMAND ${PY} tools/expect_fail.py tools/check_key_refs.py --root ${FIX}/keyref_bad WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME pins_layout_breaks COMMAND ${PY} tools/expect_fail.py tools/check_pins.py --root ${FIX}/pins_bad WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i13_owner_allowed COMMAND ${PY} tools/check_pins.py --root ${FIX}/i13_owner WORKING_DIRECTORY ${CANE_ROOT})
add_test(NAME i9_i5_breaks_outside_owner COMMAND ${PY} tools/expect_fail.py tools/check_owners.py --root ${FIX}/owners_bad WORKING_DIRECTORY ${CANE_ROOT})
