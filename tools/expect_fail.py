#!/usr/bin/env python3
"""깨뜨리는 시험용 실행기: 검사 도구가 위반을 '찾아서' 실패하는지 본다.

  python tools/expect_fail.py tools/check_includes.py --root tools/tests/fixtures/i7_direct

뒤의 인자를 같은 Python으로 실행해서, 종료 코드가 정확히 1이고 예외(Traceback)가 없을 때만 0을 돌려준다.
ctest의 WILL_FAIL은 종료 코드가 0만 아니면 통과라서, 도구가 예외로 죽거나 자료 폴더가 없어(종료 코드 2)
실패한 것도 통과로 센다. 그래서 이 실행기를 거친다.
"""
import subprocess
import sys


def main(argv=None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if not args:
        print("expect_fail: 실행할 도구가 없다", file=sys.stderr)
        return 2
    r = subprocess.run([sys.executable, *args], capture_output=True, text=True, encoding="utf-8", errors="replace")
    sys.stdout.write(r.stdout)
    sys.stdout.write(r.stderr)
    if r.returncode != 1:
        print(f"expect_fail: 종료 코드 {r.returncode} (위반을 찾았다면 1이어야 한다)", file=sys.stderr)
        return 1
    if "Traceback" in r.stderr:
        print("expect_fail: 도구가 예외로 죽었다(위반을 찾은 것이 아니다)", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
