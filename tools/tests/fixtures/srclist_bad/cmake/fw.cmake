# 위반 자료: b.c는 펌웨어에만, q.c는 펌웨어 proto에만, x.c(코어0 함수 정의)는 CORE0_SRC에 없음
set(ALGO_SRC ${FW}/algo/a.c ${FW}/algo/b.c)
set(PROTO_SRC ${FW}/src/proto/p.c ${FW}/src/proto/q.c)
set(CORE0_SRC ${ALGO_SRC})
