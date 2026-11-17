# ism330dhcx-pid (수정 금지)

- 출처: https://github.com/STMicroelectronics/ism330dhcx-pid
- 커밋: 7b995615517b5a253a9858e64facbce70d71d4ea (2026-10-13)
- 가져온 파일: ism330dhcx_reg.c, ism330dhcx_reg.h, LICENSE(BSD-3-Clause), README.md
- 쓰는 곳: 레지스터 주소·비트필드·열거값·감도 변환식(ism330dhcx_from_fs*_to_*, from_lsb_to_nsec)을 이 헤더에서 인용한다.
  코어0 판독 경로는 이 드라이버의 함수를 부르지 않고 레지스터를 직접 다룬다(CLAUDE.md 규칙 5). 초기화(코어0 부팅, 루프 진입 전)만 이 드라이버를 쓴다.
