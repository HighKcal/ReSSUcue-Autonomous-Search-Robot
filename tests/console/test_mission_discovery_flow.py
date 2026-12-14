"""목표를 확인해도 주행을 계속하고 원래 예정된 180도 회전이 시작될 때 핀을 찍는다.

실제 탐색기, 기록 저장소와 지도에 모의 영상과 탐지 결과를 전달한다.
좌표는 가상의 엔코더 값으로 추정한다.
"""

import json
import time
import unittest
from copy import deepcopy
from dataclasses import astuple, replace
from unittest.mock import patch

from ressucue.project_paths import PROJECT_ROOT as ROOT


from ressucue.mission_control.core.protocol import RangeSample, Status, body_of, encode
from ressucue.mission_control.core.runner import Runner
from ressucue.mission_control.core.storage import Store
from ressucue.mission_control.discovery import DiscoveryPins
from ressucue.mission_control.mapping import TelemetryMap
from ressucue.mission_control.vision import VisionController

from .test_mission_vision import FakeStream, FakeYolo, wait_for

SETTINGS = json.loads((ROOT / "configs/motion.json").read_text(encoding="utf-8"))


def wire(message):
    return encode(
        ("R" if isinstance(message, Status) else "G")
        + ","
        + ",".join(map(str, tuple(x for x in astuple(message) if x is not None)))
    )


class Clock:
    def __init__(self):
        self.value = time.monotonic()

    def __call__(self):
        return self.value


class DiscoveryFlowTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.store = Store(":memory:")
        self.addCleanup(self.store.close)
        self.runner = Runner(self.store, deepcopy(SETTINGS))
        self.last = Status(
            7, 0, "I", 0, 0, 0, 0, 0, 0, 0, 0, 0, 1000, 0, 0, 0, balance_stage=0, balance_outcome=0
        )
        self.sent = []
        self.starts = {}
        self.mapper = None
        self.pins = None
        self.visual = None
        self.pin_state = None
        self.runner.client.connected_to_transport()
        self.runner.client.drain_output()  # 소켓을 열지 않고 상태 조회만 처리한다.
        self.runner.receive(encode("B,7,UC3M,11"))
        self.deliver(self.last)
        self.runner.start()
        self.collect()
        self.assertEqual(self.sent, ["C,7,1,W,0"])
        self.first_branch()

        FakeStream.instances = []
        FakeYolo.instances = []
        FakeYolo.close_gate = None
        self.patches = [
            patch("ressucue.mission_control.vision.StreamClient", FakeStream),
            patch("ressucue.mission_control.vision.LiveYoloManager", FakeYolo),
            patch(
                "ressucue.mission_control.vision.socket.getaddrinfo",
                return_value=[(2, 1, 6, "", ("192.0.2.5", 8765))],
            ),
        ]
        for item in self.patches:
            item.start()
        self.controller = VisionController(
            {"vision": {"stale": 100}, "yolo": {"model_path": "synthetic-local.pt"}}
        )
        self.addCleanup(self.close_vision)
        self.controller.connect("synthetic.invalid")
        wait_for(lambda: FakeStream.instances and FakeStream.instances[-1].started)
        self.stream = FakeStream.instances[-1]
        # 탐색기는 실제 설정인 펄스당 9.425mm를 계속 사용한다.
        # 표시 좌표를 정확히 비교하려고 지도에만 새 원점과 펄스당 10mm를 적용한다.
        self.mapper = TelemetryMap(
            {"navigation": {"mm_per_edge": 10}, "motion": {"track_mm": 100}}, clock=self.clock
        )
        self.pins = DiscoveryPins({"discovery": {"target_classes": ["candidate"]}}, clock=self.clock)
        self.progress(0)
        self.progress(20)
        self.progress(40)
        self.progress(44)
        self.assertAlmostEqual(self.mapper.snapshot()["pose"]["x_mm"], 440)

    def close_vision(self):
        self.controller.close()
        self.assertTrue(self.controller.wait_closed(2))
        for item in reversed(self.patches):
            item.stop()

    def collect(self):
        bodies = [body_of(raw) for raw in self.runner.client.drain_output()]
        self.sent.extend(bodies)
        for body in bodies:
            parts = body.split(",")
            if parts[0] == "C":
                self.starts[int(parts[2])] = (self.last.left, self.last.right)
        return bodies

    def deliver(self, message):
        self.clock.value += 0.1
        if isinstance(message, Status):
            self.last = message
        self.runner.receive(wire(message))
        self.collect()
        if self.mapper is not None:
            if isinstance(message, Status):
                self.mapper.feed_status(message)
            else:
                self.mapper.feed_range(message)
            self.refresh()

    def refresh(self):
        with patch("ressucue.mission_control.vision.time.monotonic", self.clock):
            self.visual = self.controller.poll()
        self.pin_state = self.pins.update(self.mapper.snapshot(), self.visual)
        return self.pin_state

    def progress(self, edges, *, phase=1, reason=0, angle=0):
        nav = self.runner.navigator.snapshot()
        action, ident = nav["action"], nav["command_id"]
        start = self.starts[ident]
        linear = action["mode"] in ("W", "D", "A")
        progress = int(edges * SETTINGS["navigation"]["mm_per_edge"])
        if action["value"] < 0:
            progress = -progress
        if not linear:
            progress = angle
        message = replace(
            self.last,
            id=ident,
            mode=action["mode"],
            target=action["value"],
            phase=phase,
            reason=reason,
            ms=self.last.ms + 100,
            progress=progress,
            remaining=action["value"] - progress,
            left=start[0] + edges,
            right=start[1] + edges,
            start_left=start[0],
            start_right=start[1],
            net_left=edges if linear else 0,
            net_right=edges if linear else 0,
            before_left=edges if linear else 0,
            before_right=edges if linear else 0,
            angle=angle,
            residual=action["value"] - angle if not linear else 0,
            pwm_left=190 if phase == 1 else 0,
            pwm_right=190 if phase == 1 else 0,
            balance_stage=3 if phase == 4 and linear else 0,
            balance_outcome=2 if phase == 4 and linear else 0,
        )
        self.deliver(message)

    def first_branch(self):
        # 아래는 합성 측면 관측이다. 주행 명령은 실제 탐색기가 판단해야 한다.
        self.progress(0)
        origin = self.runner.navigator.snapshot()["origin"]
        for seq, (edges, mm) in enumerate(
            ((0, 200), (5, 210), (10, 600), (20, 610), (45, 620), (50, 200), (55, 210)), 1
        ):
            self.deliver(
                RangeSample(
                    7, 2, seq, self.last.ms + seq * 100, mm, origin[0] + edges, origin[1] + edges
                )
            )
        self.assertIn("P,7,1", self.sent)
        self.progress(60, phase=4, reason=6)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "REVERSE_ALIGN")
        count = round(abs(self.runner.navigator.snapshot()["action"]["value"]) / 9.425)
        self.progress(count, phase=4, reason=8)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "TURN")
        self.progress(14, phase=4, reason=3, angle=-9000)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "ENTRY")
        self.progress(34, phase=4, reason=2)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "CRUISE")
        self.assertEqual(
            [row[0] for row in self.store.db.execute("SELECT mode FROM commands ORDER BY id")],
            ["W", "A", "T", "D", "W"],
        )

    def infer(self, frame_id):
        with patch("ressucue.mission_control.vision.time.monotonic", self.clock):
            self.stream.publish(frame_id)
        self.controller.set_yolo(True)
        self.refresh()
        manager = FakeYolo.instances[-1]
        self.assertEqual(manager.pending["kind"], "load")
        manager.complete()
        self.refresh()
        self.assertEqual(manager.pending["kind"], "infer")
        self.assertTrue(manager.busy)
        return manager

    def frame_during_straight(self):
        self.progress(45)
        self.assertAlmostEqual(self.mapper.snapshot()["pose"]["x_mm"], 450)
        manager = self.infer(1)
        source_key = self.visual["inference_source"]["frame_key"]
        return manager, source_key

    def wall_then_automatic_turn(self, manager=None):
        before = len(self.sent)
        self.progress(50, phase=3, reason=1)
        self.assertEqual(self.sent[before:], [])  # 바퀴가 멎을 때까지 현재 명령은 진행 중이다.
        self.assertEqual((self.last.pwm_left, self.last.pwm_right), (0, 0))
        self.assertEqual(self.pin_state["pins"], [])
        self.progress(50, phase=4, reason=1)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "FRONT_OBSERVE")
        for seq in (1, 2):
            for channel, mm in enumerate((142, 203, 201)):
                self.deliver(
                    RangeSample(
                        7,
                        channel,
                        seq,
                        self.last.ms + 80 * seq + channel,
                        mm,
                        self.last.left,
                        self.last.right,
                    )
                )
        self.assertEqual(self.sent[before:], ["C,7,6,T,18000"])
        self.assertEqual(self.pin_state["pins"], [])  # 회전 명령을 전송한 것만으로는 차가 돌기 시작했는지 알 수 없다.
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "RETURN_TURN")
        row = self.store.get_command(6)
        self.assertEqual((row["mode"], row["value"], row["state"]), ("T", 18000, "RESERVED"))
        if manager is not None:
            self.assertTrue(manager.busy)
            self.assertIsNone(manager.ready)  # 이 시점에 탐색기는 추론이 끝나기를 기다리지 않는다.
            self.assertIsNone(self.visual["yolo"]["result"])
        self.progress(0)

    def assert_turn_site_pin(self, source_key):
        self.assertEqual(len(self.pin_state["pins"]), 1, self.pin_state)
        pin = self.pin_state["pins"][0]
        self.assertAlmostEqual(pin["x_mm"], 500)
        self.assertAlmostEqual(pin["y_mm"], 0)
        self.assertAlmostEqual(pin["heading_deg"], 0)
        self.assertEqual(tuple(pin["frame_key"]), tuple(source_key))
        self.assertEqual(pin["meaning"], "vehicle_position_at_confirmed_target_turn")
        self.assertTrue(pin["confirmed_before_turn"])
        self.assertFalse(pin["target_coordinates"])
        self.assertEqual(pin["trigger_turn"]["command_id"], 6)
        self.assertTrue(pin["estimated"])
        self.assertNotEqual(pin["x_mm"], 450)

    def test_confirm_then_drive_then_existing_180_start_pins_500mm(self):
        manager, key = self.frame_during_straight()
        commands_before_result = list(self.sent)
        manager.complete()
        self.refresh()
        self.assertEqual(self.pin_state["pins"], [])
        self.assertEqual(self.sent, commands_before_result)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "CRUISE")
        self.progress(48)
        self.assertAlmostEqual(self.mapper.snapshot()["pose"]["x_mm"], 480)
        self.assertEqual(self.pin_state["pins"], [])
        self.wall_then_automatic_turn()
        self.assert_turn_site_pin(key)
        self.assertEqual(self.sent[-1], "C,7,6,T,18000")
        self.refresh()
        self.assert_turn_site_pin(key)  # 같은 분석 결과와 회전 상태에서는 핀을 추가하지 않는다.
        self.progress(14, angle=9000)
        self.assert_turn_site_pin(key)
        self.progress(28, phase=4, reason=3, angle=18000)
        self.assertAlmostEqual(self.mapper.snapshot()["pose"]["heading_deg"], 180)
        self.assert_turn_site_pin(key)

    def finish_return_to_next_turn(self):
        for _ in range(5):
            nav = self.runner.navigator.snapshot()
            if nav["phase"] not in ("RETURN_DISTANCE", "RETURN_ALIGN"):
                break
            count = round(abs(nav["action"]["value"]) / 9.425)
            # 한 번의 보고에 허용하는 이동량 안에서만 좌표를 바꾼다.
            for edges in range(0, count, 10):
                self.progress(edges)
            self.progress(count, phase=4, reason=2)
        self.assertEqual(self.runner.navigator.snapshot()["phase"], "TURN")
        self.assertEqual(self.runner.navigator.snapshot()["action"]["mode"], "T")
        self.progress(0)

    def test_busy_yolo_turns_immediately_but_late_confirmation_never_rearms_next_turn(self):
        manager, _ = self.frame_during_straight()
        self.wall_then_automatic_turn(manager)
        self.progress(14, angle=9000)
        self.assertTrue(manager.busy)
        commands_before_result = list(self.sent)
        manager.complete()
        self.refresh()
        self.assertEqual(self.pin_state["pins"], [])
        self.assertEqual(self.sent, commands_before_result)
        self.progress(28, phase=4, reason=3, angle=18000)
        self.assertAlmostEqual(self.mapper.snapshot()["pose"]["heading_deg"], 180)
        self.assertEqual(self.pin_state["pins"], [])
        self.finish_return_to_next_turn()
        self.assertEqual(self.pin_state["pins"], [])
        self.assertEqual(self.sent[-1].split(",")[-2:], ["T", "-9000"])

    def test_frame_actually_taken_during_automatic_turn_does_not_pin_previous_straight(self):
        self.wall_then_automatic_turn()
        self.progress(14, angle=9000)
        manager = self.infer(1)
        self.progress(28, phase=4, reason=3, angle=18000)
        manager.complete()
        self.refresh()
        self.assertEqual(self.pin_state["pins"], [], self.pin_state)
        self.finish_return_to_next_turn()
        self.assertEqual(self.pin_state["pins"], [])

    def test_confirmation_after_completed_180_does_not_queue_for_next_turn(self):
        manager, _ = self.frame_during_straight()
        self.wall_then_automatic_turn(manager)
        self.progress(14, angle=9000)
        self.progress(28, phase=4, reason=3, angle=18000)
        self.assertTrue(manager.busy)
        commands_before_result = list(self.sent)
        manager.complete()
        self.refresh()
        self.assertEqual(self.pin_state["pins"], [])
        self.assertEqual(self.sent, commands_before_result)
        self.finish_return_to_next_turn()
        self.assertEqual(self.pin_state["pins"], [])


if __name__ == "__main__":
    unittest.main()
