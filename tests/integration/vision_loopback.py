"""PC 한 대에서 Pi JPEG 송신, 화면의 실제 추론 작업자, 지도 표시를 연결한다.

카메라 대신 사용자가 지정한 사진 한 장을 RAM에서 JPEG로 반복 공급한다.
주행 제어기, 직렬 포트, 외부 호스트에는 접속하지 않는다. 정지와 U턴은
지도 시험용 상태 표본이다. 이 시험에서 YOLO는 회전을 요청할 경로가 없다.
"""

from __future__ import annotations

import argparse
import socket
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np
from pi.pi_stream import LatestJPEG, serve_client
from .check_yolo import _image, checked_weights
from ressucue.mission_control.presentation import select_viewport

from ressucue.mission_control.config import load_config
from ressucue.mission_control.discovery import DiscoveryPins
from ressucue.mission_control.mapping import TelemetryMap
from ressucue.mission_control.vision import VisionController
from tests.console.test_mission_mapping import Clock, status


@contextmanager
def local_camera(jpeg, width, height):
    """루프백 주소 한 곳에서만 동작하며 시험 종료 때 송신·공급 스레드를 회수한다."""
    latest = LatestJPEG()
    stop = threading.Event()
    errors = []
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(5)

        def transmit():
            try:
                peer, _ = server.accept()
                with peer:
                    serve_client(peer, latest, stop, width, height)
            except Exception as exc:
                if not stop.is_set():
                    errors.append(exc)

        def publish():
            while not stop.is_set():
                latest.write(jpeg)
                stop.wait(0.1)

        threads = [threading.Thread(target=fn, daemon=True) for fn in (publish, transmit)]
        for thread in threads:
            thread.start()
        try:
            yield server.getsockname(), errors
        finally:
            stop.set()
            for thread in threads:
                thread.join(6)
            if any(thread.is_alive() for thread in threads):
                raise RuntimeError("로컬 영상 송신 종료 지연")


def check_view(cfg, jpeg, width, height):
    clock = Clock()
    mapper = TelemetryMap(cfg, clock=clock)
    pins = DiscoveryPins(cfg)

    def update(**fields):
        clock.value += 0.1
        mapper.feed_status(status(**fields))
        return mapper.snapshot()

    update(ms=100, id=0, mode="I", phase=0)
    update(ms=200, id=0, mode="I", phase=0)
    update(ms=300, mode="W", target=0, start_left=0, start_right=0)
    straight = dict(mode="W", target=0, left=10, right=10, net_left=10, net_right=10)
    moving = update(ms=400, **straight)
    vision = VisionController(cfg)
    try:
        with local_camera(jpeg, width, height) as (endpoint, errors):
            vision.connect(*endpoint)
            vision.set_yolo(True)
            deadline = time.monotonic() + 100
            while True:
                visual = vision.poll()
                yolo = visual["yolo"]
                if errors:
                    raise RuntimeError("로컬 영상 송신 실패") from errors[0]
                if yolo["error"]:
                    raise RuntimeError(yolo["error"])
                pending = pins.update(moving, visual)
                view = select_viewport(visual, cfg["ui"]["analysis_max_age_seconds"])
                if view.kind == "analysis":
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError(f"표시 가능한 원본·분석 쌍을 받지 못했습니다. {visual['state']}")
                time.sleep(0.02)
            target = any(
                item["class_name"] in cfg["discovery"]["target_classes"]
                for item in view.result["detections"]
            )
            if target and np.array_equal(view.image, view.result["raw"]):
                raise RuntimeError("목표를 검출했지만 표시용 상자가 없습니다.")
            if pending["pins"] or pending["pending_count"] != int(target):
                raise RuntimeError(f"직진 때 핀 예약이 맞지 않습니다. {pending['reason']}")
            update(ms=500, phase=4, reason=1, pwm_left=0, pwm_right=0, **straight)
            turning = update(
                ms=600,
                id=2,
                mode="T",
                target=-18000,
                angle=-316,
                left=11,
                right=11,
                start_left=10,
                start_right=10,
            )
            marked = pins.update(turning, visual)
            repeated = pins.update(turning, visual)
            if len(marked["pins"]) != int(target) or marked["pins"] != repeated["pins"]:
                raise RuntimeError("회전 위치 핀이 누락되거나 중복됐습니다.")
            if target and abs(marked["pins"][0]["x_mm"] - 10 * cfg["navigation"]["mm_per_edge"]) > 0.01:
                raise RuntimeError("차량의 회전 위치와 핀 위치가 다릅니다.")
            info = yolo["model_info"]
            print(f"로컬 JPEG 수신과 분석 화면 확인    {width}×{height}    {info['actual_device']}")
            print(
                f"직진 중 목표 후보 {len(view.result['detections'])}개    회전 전 핀 0개    회전 후 핀 {len(marked['pins'])}개"
            )
            if target:
                print(f"차량의 회전 위치    {marked['pins'][0]['x_mm']:.2f} mm (합성 엔코더)")
            return target
    finally:
        vision.close()
        if not vision.wait_closed(7):
            raise RuntimeError("카메라나 분석 작업자가 종료되지 않았습니다.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("photo", type=Path, nargs="?", help="검사할 본인 사진 한 장. 생략 시 검은 화면")
    parser.add_argument(
        "--expect-target", action="store_true", help="목표를 검출하고 회전 위치에 핀이 생겨야 통과"
    )
    args = parser.parse_args(argv)
    cfg = load_config()
    checked_weights(cfg["yolo"])
    image = _image(args.photo)
    height, width = image.shape[:2]
    if width * height > 1920 * 1080:
        parser.error("사진 크기를 카메라 프로토콜 제한인 1920×1080 픽셀 수 이내로 맞추세요.")
    ok, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if not ok:
        raise ValueError("JPEG 변환 실패")
    target = check_view(cfg, buffer.tobytes(), width, height)
    if args.expect_target and not target:
        raise RuntimeError("지정한 사진에서 목표가 검출되지 않았습니다.")
    if not args.photo and target:
        raise RuntimeError("검은 화면에서 목표로 오인한 결과가 나왔습니다.")
    return 0
