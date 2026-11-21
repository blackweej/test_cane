# 빌드 전 검사 (호스트·펌웨어 공통). CANE_ROOT를 정한 뒤 include한다. PY(가상환경 Python 실행 명령)도 여기서 정한다.
# 검사를 더하거나 뺄 때는 이 파일과 tools/check_all.py의 CHECKS를 함께 고친다.

# 저장소의 가상환경 Python을 먼저 쓴다(PyYAML 필요).
if(NOT Python3_EXECUTABLE)
  foreach(cand ${CANE_ROOT}/.venv/Scripts/python.exe ${CANE_ROOT}/.venv/bin/python)
    if(EXISTS ${cand})
      set(Python3_EXECUTABLE ${cand})
      break()
    endif()
  endforeach()
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PY ${CMAKE_COMMAND} -E env PYTHONIOENCODING=utf-8 ${Python3_EXECUTABLE})

# 생성 파일 최신(규칙 2), I7(규칙 1), libm·acos 사용(§3.4), I13·핀 배치(규칙 17), 키 참조(규칙 2·3·18),
# 소스 목록 두 곳 일치(규칙 5·13), 노징 파라미터 완전성·Pi 숫자 리터럴(I16, 규칙 18), 구동·모드 쓰기 소유자(I9·I5, 규칙 8·9)
add_custom_target(precheck ALL
  COMMAND ${PY} tools/gen_params.py --check
  COMMAND ${PY} tools/check_includes.py --root firmware
  COMMAND ${PY} tools/check_math_usage.py --root firmware
  COMMAND ${PY} tools/check_pins.py --root firmware
  COMMAND ${PY} tools/check_key_refs.py
  COMMAND ${PY} tools/check_src_lists.py --root firmware
  COMMAND ${PY} tools/check_nosing_params.py
  COMMAND ${PY} tools/check_owners.py --root firmware
  WORKING_DIRECTORY ${CANE_ROOT}
  COMMENT "precheck: gen_params --check, check_includes(I7), check_math_usage, check_pins(I13), check_key_refs, check_src_lists, check_nosing_params(I16), check_owners(I9·I5)")
