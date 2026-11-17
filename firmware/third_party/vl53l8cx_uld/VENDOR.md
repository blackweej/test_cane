# VL53L8CX ULD (수정 금지)

- 출처: https://github.com/STMicroelectronics/x-cube-tof1 의 Drivers/BSP/Components/vl53l8cx/modules
- 커밋: c12709c3ac802d91dd2a215178f53cb94c024709 (2025-04-03), `VL53L8CX_API_REVISION "VL53L8CX_2.0.0"`
- 가져온 파일: modules/vl53l8cx_api.c, vl53l8cx_api.h, vl53l8cx_buffers.h(펌웨어 블롭), LICENSE.md(BSD-3-Clause)
- 가져오지 않은 것: porting/(X-CUBE용 플랫폼 계층), plugin_*(xtalk·motion·threshold, 쓰지 않음), vl53l8cx.c/h(BSP 래퍼)
- 플랫폼 계층 `platform.h`는 ULD 설계상 사용자가 채우는 파일이라 `firmware/src/drv/tof_plat/platform.h`에 따로 둔다.
  출력 끄기 매크로(VL53L8CX_DISABLE_*)도 거기서 정의한다.
- STSW-IMG040(st.com 배포판)과 같은 ULD인지는 확인하지 않았다(VERIFY: st.com 판 2.0.x와 api.c 비교).
