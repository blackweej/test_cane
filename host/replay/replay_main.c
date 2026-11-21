/* cane_replay <실기 로그.bin> <재생 출력.bin> — host/replay (명세 §12.2). 비교는 host/compare.py. */
#include <stdio.h>
#include <stdlib.h>

#include "replay.h"

int main(int argc, char **argv) {
    if (argc != 3) {
        fprintf(stderr, "쓰는 법: cane_replay <실기 로그.bin> <재생 출력.bin>\n");
        return 2;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        fprintf(stderr, "열 수 없음: %s\n", argv[1]);
        return 2;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    unsigned char *buf = malloc(n > 0 ? (size_t)n : 1u);
    if (!buf || fread(buf, 1, (size_t)n, f) != (size_t)n) {
        fprintf(stderr, "읽기 실패: %s\n", argv[1]);
        return 2;
    }
    fclose(f);
    FILE *o = fopen(argv[2], "wb");
    if (!o) {
        fprintf(stderr, "쓸 수 없음: %s\n", argv[2]);
        return 2;
    }
    replay_stats_t st;
    replay_run(buf, (size_t)n, o, &st);
    fclose(o);
    free(buf);
    printf("replay: 프레임 %lu (CRC 오류 %lu), ALIGN %lu (넘침 %lu, 원 자료 없음 %lu), CORE %lu, BTN %lu, 틱 %lu, %s\n",
           (unsigned long)st.frames, (unsigned long)st.bad_crc, (unsigned long)st.align, (unsigned long)st.align_overflow,
           (unsigned long)st.align_no_src, (unsigned long)st.core, (unsigned long)st.btn, (unsigned long)st.ticks,
           !st.started ? "입력 없음" : st.midstream ? "중간 시작(초기화 표시 없음: 비트 일치를 기대하지 않음)" : "초기화부터");
    return st.started ? 0 : 1;
}
