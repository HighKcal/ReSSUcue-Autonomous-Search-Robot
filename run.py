"""ReSSUcue 실행 메뉴. 실행 대상을 고르기 전에는 화면과 장비를 열지 않는다."""
from __future__ import annotations

import argparse
import os
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "pc"))


def run_tests(arguments: list[str]) -> int:
    """기본 환경에서도 탐색과 Pi 중계 시험만 골라 실행할 수 있다."""
    parser = argparse.ArgumentParser(prog="python run.py test", description="장비 없는 회귀시험")
    parser.add_argument("-v", "--verbose", action="store_true", help="각 시험 이름 표시")
    parser.add_argument("--suite", choices=("navigation", "console", "pi", "integration", "evidence"))
    parser.add_argument("--headless", action="store_true", help="Tk 창이 필요한 시험만 제외")
    args = parser.parse_args(arguments)
    if args.headless:
        os.environ["RESSUCUE_NO_TK"] = "1"
    folder = ROOT / "tests"
    if args.suite:
        folder /= args.suite
    suite = unittest.defaultTestLoader.discover(str(folder), top_level_dir=str(ROOT))
    if not suite.countTestCases():
        raise RuntimeError("수집한 시험이 없습니다.")
    result = unittest.TextTestRunner(verbosity=2 if args.verbose else 1).run(suite)
    return 0 if result.wasSuccessful() else 1


def main(argv: list[str]) -> int:
    programs = {
        "simulate": "가상 통로에서 실제 PC 탐색기의 판단 보기",
        "replay-avr": "Uno HEX로 9개 가상 통로 조건을 다시 실행하고 명령 순서 대조",
        "evidence": "갈림길 예시와 전후진 보정 통계 재현",
        "preview": "장비 없이 합성 지도로 화면 미리보기",
        "gui": "관제 프로그램 실행 (--demo는 장비 연결과 추론 비활성화)",
        "test": "Python 단위·통합 시험",
        "camera": "로컬 컴퓨터에 합성 영상 보내기",
        "check-yolo": "공개 모델과 CPU 추론 결과 확인",
        "check-video": "로컬 연결로 영상 수신, 분석 결과, 지도 핀 확인",
    }
    if not argv or argv[0] not in programs:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("command", choices=programs, help="실행할 명령")
        if argv and argv[0] not in ("-h", "--help"):
            parser.error("지원하지 않는 명령입니다.")
        parser.print_help()
        for key, label in programs.items():
            print(f"  {key:<14} {label}")
        return 0
    name, args = argv[0], argv[1:]
    if name == "test":
        return run_tests(args)
    if name == "gui":
        from ressucue.mission_control.gui import main as launch

        launch(args)
        return 0
    if name == "preview":
        from ressucue.mission_control.gui import main as launch
        from tests.console.preview import demo_map

        launch(["--demo", *args], preview_map=demo_map())
        return 0
    if name == "simulate":
        from tests.integration.simulate import main as check
    elif name == "replay-avr":
        from tests.integration.replay_avr import main as check
    elif name == "evidence":
        from tools.replay import main as check
    elif name == "check-yolo":
        from tests.integration.check_yolo import main as check
    elif name == "check-video":
        from tests.integration.vision_loopback import main as check
    else:
        from tests.pi.camera_source import main as check
    return check(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
