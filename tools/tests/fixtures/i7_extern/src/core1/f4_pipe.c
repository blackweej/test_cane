/* 위반 자료: 금지 헤더를 포함하지 않고 extern 선언으로 Pi 전원 상태를 읽는다 (I7) */
extern int pi_power_state(void);

int f4_pipe_step(void) {
    return pi_power_state();
}
