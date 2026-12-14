"""제출 소스/최종 HEX를 검증한다. 장비 연결·업로드는 하지 않는다.

파이썬 표준 라이브러리·자바스크립트 실행기·AVR8js0.21.1·아두이노 빌드 도구가 필요하다.
--firmware-only는 이미 만든 HEX·설정만 검사하며 별도 경계 스케치를 컴파일하지 않는다.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
TESTS = Path(__file__).resolve().parent
# 저장소의 uno/에 있는 실제 주행 코드를 사용한다.
UNO = TESTS.parents[1] / "uno"


def run(command: list[str], env: dict | None = None) -> None:
    subprocess.run(command, check=True, env=env)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", default="arduino-cli")
    parser.add_argument("--cli-config")
    parser.add_argument("--node", default="node")
    parser.add_argument("--avr8js", help="별도 설치한 avr8js 모듈 경로(기본: tests/avr/node_modules)")
    parser.add_argument("--firmware-only", action="store_true")
    parser.add_argument("--work-dir", type=Path, help="별도 경계 컴파일 중간물의 상위 폴더")
    args = parser.parse_args()
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    if args.avr8js:
        env["RESSUCUE_AVR8JS"] = str(Path(args.avr8js).resolve())
    run([sys.executable, "-X", "utf8", str(TESTS / "test_settings.py")], env)
    run([args.node, str(TESTS / "firmware_test.cjs")], env)
    if args.firmware_only:
        return
    # 원본 제품파일을 건드리지 않고 임시 스케치에 제출 엔진/설정만 복사한다.
    if args.work_dir:
        args.work_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="ressucue_boundary_", dir=args.work_dir) as temp:
        root = Path(temp)
        sketch = root / "engine_boundary"
        sketch.mkdir()
        for name in ("engine.h", "settings_generated.h"):
            shutil.copyfile(UNO / "ressucue" / name, sketch / name)
        shutil.copyfile(TESTS / "engine_boundary/engine_boundary.ino", sketch / "engine_boundary.ino")
        command = [args.cli, "compile", "--fqbn", "arduino:avr:uno", "--build-path", str(root / "build")]
        if args.cli_config:
            command += ["--config-file", args.cli_config]
        command += [str(sketch)]
        run(command, env)
        run([args.node, str(TESTS / "engine_boundary.cjs"), str(root / "build/engine_boundary.ino.hex")], env)


if __name__ == "__main__":
    main()
