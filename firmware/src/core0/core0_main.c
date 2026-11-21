/* 코어0 (명세 §3.1 "IMU 처리 루프"). 코드·데이터 전부 SRAM, SDK·libm·queue_t·printf·malloc 없음(규칙 5).
 * S1 범위: imu_drv → clock_map → att_prop(자세만). still_det·stop_init·sweep_tp·hb0은 S3·S4.
 * core0_loop만 ram_required.txt에 적는다. check_ram이 여기서 불리는 모든 함수를 따라가 RAM인지 본다.
 * 부팅 설정(imu_drv_boot_init)은 main()이 루프 진입 전에 부른다(플래시 코드, 이때는 플래시 쓰기가 없다). */
#include "core0_main.h"

#include "clock_map.h"
#include "core_shared.h"
#include "fw_time.h"
#include "imu_drv.h"
#include "still_det.h"

void __noinline __not_in_flash_func(core0_loop)(void) {
    still_det_init();
    for (;;) {
        uint64_t t;
        while (den_q_pop(&g_den_q, &t)) clock_map_pulse(t);
        uint64_t now = fw_now_us();
        if (g_core0_stats.imu_ok) imu_drv_poll(now);
        still_det_poll(now);
    }
}
