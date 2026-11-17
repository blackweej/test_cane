"""도구 공통: 파이프로 나갈 때 한글·기호가 콘솔 코드 페이지(cp949)에서 깨져 예외가 나지 않게 한다."""
import sys


def setup_stdio():
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(errors="replace")
        except AttributeError:
            pass
