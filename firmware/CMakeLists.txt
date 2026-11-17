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
add_library(cane_algo STATIC algo/mathx.c algo/quat.c algo/clockfit.c algo/us_decode.c algo/imu_fifo.c)
target_include_directories(cane_algo PUBLIC src/gen)
target_include_directories(cane_algo PUBLIC algo)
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
  CANE_CONTRACT_F2_FAIL_CODES=0 CANE_CONTRACT_FAULT_USU_VIB=0 CANE_CONTRACT_HINT=0)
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
