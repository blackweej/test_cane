# jsmn (서드파티, 수정 금지)

- 출처: https://github.com/zserge/jsmn 태그 `v1.1.0` (raw.githubusercontent.com/zserge/jsmn/v1.1.0/jsmn.h, LICENSE), 2026-11-26 받음
- SHA-256: jsmn.h `1ed6154dedf009212a08a397e9c4ed50a0ce31d5a8301bb294e137ae3188c13b`, LICENSE `4675b94a50d2afe811c52785463c854f1156056632cce17cc7133939eac8ed55`
- 라이선스: MIT (LICENSE)
- 쓰는 곳: `firmware/algo/f5_refdoc.c` 하나(ref_sync JSON, 명세 §6.6). 그 파일이 `JSMN_STATIC`·`JSMN_STRICT`·`JSMN_PARENT_LINKS`로 포함한다.
  헤더만 있는 라이브러리라 따로 빌드할 소스가 없다. libc·libm을 부르지 않는다(stddef.h만).
