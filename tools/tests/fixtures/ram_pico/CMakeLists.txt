# check_ram 실기 빌드 시험 자료: 하드웨어 레지스터를 쓰지 않는 최소 프로그램. tools/tests/test_check_ram_pico.py가 빌드한다.
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(ram_fixture C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()
add_executable(ram_fixture main.c)
target_link_libraries(ram_fixture pico_stdlib)
pico_add_map_output(ram_fixture)
