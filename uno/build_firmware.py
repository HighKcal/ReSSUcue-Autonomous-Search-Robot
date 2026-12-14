"""저장소의 코드로 Uno R3 펌웨어를 컴파일한다. 장비 연결·업로드 기능은 없다.

파이썬 표준 라이브러리와 별도로 설치한 아두이노 명령행 도구·AVR보드 코어를 사용한다.
빌드 중간물과 최종 산출물의 위치를 각각 지정해 제품 소스에 시험자료를 섞지 않는다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

UNO = Path(__file__).resolve().parent
SETTINGS = UNO.parent / "configs" / "motion.json"
SKETCH = UNO / "ressucue"
OUTPUT = Path("uno_build")


def settings_text() -> str:
    """공통 JSON을 유일한 원본으로 삼는다. 숫자를 조용히 반올림하지 않는다."""
    motion = json.loads(SETTINGS.read_text(encoding="utf-8"))["motion"]
    required = set()
    for file in SKETCH.iterdir():
        if file.suffix in {".h", ".ino"} and file.name != "settings_generated.h":
            required.update(re.findall(r"cfg::([a-z][a-z0-9_]*)", file.read_text(encoding="utf-8")))
    if "ignore_ultrasonic_motion" in motion:
        raise ValueError("초음파 정지를 우회하는 설정은 제출판에서 허용하지 않습니다.")
    if required - motion.keys():
        raise ValueError(f"motion 설정 누락: {sorted(required - motion.keys())}")
    for key, value in motion.items():
        if not re.fullmatch(r"[a-z][a-z0-9_]*", key) or type(value) is not int:
            raise ValueError(f"motion의 키는 식별자, 값은 정수여야 합니다: {key}")
        if not -(2**31) < value < 2**31:
            raise ValueError(f"int32 범위 밖 설정: {key}")
    # 0으로 나누거나 타이머를 진행하지 못하는 설정을 빌드 전에 찾는다.
    positive = ("track_mm", "um_per_edge", "control_period_ms", "settle_ms",
                "range_age_ms", "recovery_samples", "ramp_pwm_per_second",
                "straight_sample_ms", "forward_straight_sample_ms", "telemetry_ms")
    if any(motion[k] <= 0 for k in positive):
        raise ValueError("거리 환산·주기·회복 횟수는 양수여야 합니다.")
    if not 0 <= motion["turn_coast_mm"] < motion["turn_decel_mm"]:
        raise ValueError("turn_decel_mm은 turn_coast_mm보다 커야 합니다.")
    pwm = ("base_pwm", "reverse_pwm", "align_pwm", "minimum_pwm", "turn_pwm",
           "turn_min_pwm", "forward_align_pwm")
    if any(not 0 <= motion[k] <= 255 for k in pwm):
        raise ValueError("PWM 범위는 0~255입니다.")
    if not 0 < motion["align_max_edges"] <= 255 or motion["align_tolerance_edges"] < 0:
        raise ValueError("후보정 상한은 1~255, 허용 차이는 0 이상이어야 합니다.")
    lines = ["// configs/motion.json의 motion에서 자동 생성. 직접 편집하지 마세요.",
             "#pragma once", "#include <stdint.h>", "namespace cfg {"]
    lines.extend(f"constexpr int32_t {key} = {value}L;" for key, value in motion.items())
    return "\n".join([*lines, "}", ""])


def generate_settings(check: bool = False) -> None:
    """IDE용 헤더도 함께 제공한다. CLI 빌드는 매번 JSON과 동기화한다."""
    expected = settings_text()
    header = SKETCH / "settings_generated.h"
    if check:
        if not header.exists() or header.read_text(encoding="utf-8") != expected:
            raise RuntimeError("settings_generated.h가 JSON과 다릅니다. --settings-only를 실행하세요.")
    else:
        header.write_text(expected, encoding="utf-8", newline="\n")


def run(args: list[str]) -> str:
    result = subprocess.run(args, check=False, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if result.returncode:
        raise RuntimeError(f"명령 실패(exit {result.returncode}):\n{result.stdout}\n{result.stderr}")
    return result.stdout


def find_size(cli: str, cli_config: str | None, explicit: str | None) -> Path:
    """PATH 또는 선택한 CLI 설치의 data 폴더에서 avr-size를 찾는다."""
    if explicit:
        return Path(explicit)
    found = shutil.which("avr-size")
    if found:
        return Path(found)
    args = [cli, "config", "dump", "--format", "json"]
    if cli_config:
        args += ["--config-file", cli_config]
    config = json.loads(run(args))
    config = config.get("config", config)
    data = Path(config["directories"]["data"])
    suffix = ".exe" if os.name == "nt" else ""
    choices = sorted((data / "packages" / "arduino" / "tools" / "avr-gcc").glob(f"*/bin/avr-size{suffix}"))
    if not choices:
        raise FileNotFoundError("avr-size를 찾지 못했습니다. Arduino AVR Boards 설치 또는 --avr-size가 필요합니다.")
    return choices[-1]


def compile_in(args: argparse.Namespace, work: Path) -> dict:
    """별도 작업 폴더에서 컴파일하고 지정한 출력 폴더에 제품 파일만 복사한다."""
    work.mkdir(parents=True, exist_ok=True)
    command = [args.cli, "compile", "--fqbn", "arduino:avr:uno", "--build-path", str(work)]
    if args.cli_config:
        command += ["--config-file", args.cli_config]
    command += [str(SKETCH)]
    build_output = run(command)
    elf = work / "ressucue.ino.elf"
    sections = {}
    for line in run([str(find_size(args.cli, args.cli_config, args.avr_size)), "-A", str(elf)]).splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].startswith("."):
            sections[parts[0]] = int(parts[1])
    flash = sections.get(".text", 0) + sections.get(".data", 0)
    sram = sections.get(".data", 0) + sections.get(".bss", 0)
    if not 0 < flash <= 32256 or not 0 < sram < 2048:
        raise RuntimeError(f"Uno 메모리 예산 초과/잘못된 결과: Flash {flash}, SRAM {sram}")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    hexfile = output / "ressucue.ino.hex"
    shutil.copyfile(work / hexfile.name, hexfile)
    report = {
        "firmware": "UC3M/11", "board": "Arduino Uno R3 / ATmega328P / 16MHz",
        "flash_bytes": flash, "flash_limit": 32256,
        "static_sram_bytes": sram, "sram_limit": 2048,
        "hex": "ressucue.ino.hex", "hex_sha256": hashlib.sha256(hexfile.read_bytes()).hexdigest(),
        "settings_sha256": hashlib.sha256(SETTINGS.read_bytes()).hexdigest(),
        "generated_header_sha256": hashlib.sha256((SKETCH / "settings_generated.h").read_bytes()).hexdigest(),
        "hardware_access": False,
    }
    # 절대 경로나 컴파일 캐시를 제출 요약에 섞지 않는다.
    (output / "memory_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(build_output.strip())
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", default="arduino-cli", help="설치한 arduino-cli 실행 파일")
    parser.add_argument("--cli-config", help="선택할 CLI 설정 파일(생략하면 사용자 기본 설정)")
    parser.add_argument("--avr-size", help="avr-size 실행 파일을 명시할 때 사용")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT,
                        help="제품 HEX·메모리 요약 저장 폴더(기본: 현재 위치의 uno_build)")
    parser.add_argument("--work-dir", type=Path, help="중간물을 보관할 선택 경로. 생략하면 임시 폴더 자동 정리")
    parser.add_argument("--settings-only", action="store_true", help="설정 헤더만 갱신(IDE 컴파일 전에도 사용)")
    parser.add_argument("--check-settings", action="store_true", help="헤더와 JSON의 일치만 확인")
    args = parser.parse_args()
    generate_settings(check=args.check_settings)
    if args.settings_only or args.check_settings:
        print("motion.json과 settings_generated.h 일치")
        return
    if args.work_dir:
        report = compile_in(args, args.work_dir.resolve())
    else:
        with tempfile.TemporaryDirectory(prefix="ressucue_uno_") as work:
            report = compile_in(args, Path(work))
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
