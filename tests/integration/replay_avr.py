"""저장한 통로 조건으로 펌웨어와 PC를 다시 실행해 명령 순서를 대조한다."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from .avr_link import run_avr
from .simulate import OBSERVATIONS
from ressucue.project_paths import PROJECT_ROOT


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--avr8js", help="별도로 설치한 avr8js 디렉터리")
    args = parser.parse_args(argv)
    directory = PROJECT_ROOT / "tests/fixtures/uno"
    saved = json.loads((PROJECT_ROOT / "evidence/simulation.json").read_bytes())
    for key, file in [
        ("hex_sha256", directory / "ressucue.ino.hex"),
        ("settings_sha256", PROJECT_ROOT / "configs/motion.json"),
    ]:
        if hashlib.sha256(file.read_bytes()).hexdigest() != saved[key]:
            raise ValueError(f"기록과 다른 파일입니다. {file.name}")
    for row in saved["runs"]:
        wall, sides = OBSERVATIONS[row["case"]]
        depth = row["right_wall_mm"] or 1200
        print(f"\n{row['case']} · 오른쪽 끝벽 {row['right_wall_mm'] or '해당 없음'}", flush=True)
        # 시험기만 벽과 통로를 안다. 저장 명령은 실행이 끝난 후 결과 비교에만 쓴다.
        seen = run_avr(sides, args.avr8js, full=True, wall=wall, right_depth=depth)
        if seen != row["commands"]:
            raise AssertionError(f"명령 순서 불일치\n기록 {row['commands']}\n실행 {seen}")
    print(f"\n{len(saved['runs'])}개 모의 조건의 고유 명령 순서와 정지 확인 완료")
    return 0
