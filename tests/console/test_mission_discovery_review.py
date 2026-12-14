"""목표 확인, 표시 대기, 회전 시작의 순서가 어긋나는 경우를 장비 없이 검사한다.

지도의 핀은 직진 중 목표를 확인한 뒤 차량이 돌아서기 시작한 곳을 가리킨다.
촬영 시각만으로 이전 주행과 연결하지 않는다.
"""

import unittest

from ressucue.mission_control.discovery import DiscoveryPins

MAP = ("map-a", 1, 7)
STREAM = (1, 1, "camera")


def row(at, x, **extra):
    value = dict(
        received_mono=at,
        device_ms=round(at * 1000),
        boot=7,
        command_id=5,
        mode="W",
        target=0,
        phase=1,
        reason=0,
        angle=0,
        balance_stage=0,
        balance_attempt=0,
        balance_wheel=0,
        encoder_flags=0,
        valid=True,
        epoch=1,
        x_mm=x,
        y_mm=0,
        heading_deg=0,
        net_left=x / 10,
        net_right=x / 10,
        left=round(x / 10),
        right=round(x / 10),
    )
    value.update(extra)
    return value


def model(rows, *, key=MAP):
    last = rows[-1] if rows else {}
    return dict(
        map_key=key,
        epoch_start_mono=0,
        timeline=rows,
        pose={name: last.get(name) for name in ("x_mm", "y_mm", "heading_deg", "valid")},
    )


def source(frame_id=1, stream=STREAM):
    return {"frame_key": (*stream, frame_id)}


def target(frame_id=1, stream=STREAM):
    return {
        **source(frame_id, stream),
        "detections": [{"class_name": "rescue_target", "confidence": 0.9}],
    }


def visual(*, pending=None, result=None, stream=STREAM, frame=None):
    return dict(stream_key=stream, frame_key=frame, inference_source=pending, yolo={"result": result})


class IndependentDiscoveryReviewTests(unittest.TestCase):
    def setUp(self):
        self.pins = DiscoveryPins({"discovery": {"target_classes": ["rescue_target"]}})
        self.rows = [row(1.0, 400), row(1.1, 450)]
        self.state = self.update()

    def update(self, *, pending=None, result=None, frame=None):
        self.state = self.pins.update(
            model(self.rows), visual(pending=pending, result=result, frame=frame)
        )
        return self.state

    def feed(self, item, **visual_args):
        self.rows.append(item)
        self.rows = self.rows[-32:]
        return self.update(**visual_args)

    def reserve(self, frame_id=1):
        self.update(pending=source(frame_id))
        state = self.update(result=target(frame_id))
        self.assertEqual(state["pending_count"], 1, state)
        self.assertEqual(state["pins"], [])
        return state

    def turn(self, *, at=1.4, ident=6, x=500, target_angle=18000):
        return self.feed(row(at, x, command_id=ident, mode="T", target=target_angle, phase=1, angle=0))

    def test_confirmation_then_settling_postbalance_then_turn_pins_500_not_450(self):
        self.reserve()
        self.feed(row(1.2, 510, phase=3, reason=1, balance_stage=1))
        self.assertEqual(self.state["pins"], [])
        self.feed(row(1.3, 500, phase=4, reason=1, balance_stage=3))
        self.assertEqual(self.state["pins"], [])
        state = self.turn()
        self.assertEqual(len(state["pins"]), 1, state)
        pin = state["pins"][0]
        self.assertEqual((pin["x_mm"], pin["y_mm"]), (500.0, 0.0))
        self.assertEqual(pin["meaning"], "vehicle_position_at_confirmed_target_turn")
        self.assertTrue(pin["confirmed_before_turn"])
        self.assertFalse(pin["target_coordinates"])
        self.assertEqual(pin["trigger_turn"]["command_id"], 6)
        self.assertEqual(state["pending_count"], 0)

    def test_stationary_confirmation_survives_multiple_positive_forward_commands(self):
        self.pins = DiscoveryPins({})
        self.rows = [row(1.0, 0, mode="I", command_id=0, phase=0)]
        self.update()
        self.reserve()
        self.feed(row(1.1, 100, mode="D", target=100, command_id=1))
        self.feed(row(1.2, 100, mode="D", target=100, command_id=1, phase=4, reason=2))
        self.feed(row(1.3, 450, command_id=2))
        self.feed(row(1.4, 500, command_id=2, phase=4, reason=1))
        state = self.turn(at=1.5, ident=3)
        self.assertEqual(len(state["pins"]), 1, state)
        self.assertEqual(state["pins"][0]["x_mm"], 500.0)

    def test_unconfirmed_result_during_turn_does_not_arm_a_later_180(self):
        self.update(pending=source())
        self.turn()
        self.assertEqual(self.state["pins"], [])
        self.update(result=target())
        self.assertEqual(self.state["pending_count"], 0)
        self.feed(
            row(
                1.5,
                500,
                command_id=6,
                mode="T",
                target=18000,
                phase=4,
                reason=3,
                angle=18000,
                heading_deg=180,
            )
        )
        self.feed(row(1.6, 550, command_id=7))
        self.turn(at=1.7, ident=8, x=600)
        self.assertEqual(self.state["pins"], [])

    def test_result_in_same_update_as_turn_start_is_late(self):
        self.update(pending=source())
        self.rows.append(row(1.4, 500, command_id=6, mode="T", target=18000))
        state = self.update(result=target())
        self.assertEqual(state["pins"], [])
        self.assertEqual(state["pending_count"], 0)

    def test_frame_observed_during_turn_never_binds_to_next_forward(self):
        self.turn()
        self.update(pending=source())
        self.feed(row(1.5, 500, command_id=6, mode="T", target=18000, phase=4, reason=3, angle=18000))
        self.feed(row(1.6, 550, command_id=7), result=target())
        self.turn(at=1.7, ident=8, x=600)
        self.assertEqual(self.state["pins"], [])

    def test_ninety_degree_turn_or_reverse_discards_reservation(self):
        for motion in (
            dict(mode="T", target=9000),
            dict(mode="T", target=-9000),
            dict(mode="D", target=-100),
            dict(mode="A", target=-100),
        ):
            with self.subTest(motion=motion):
                self.setUp()
                self.reserve()
                self.feed(row(1.2, 450, command_id=6, **motion))
                self.feed(row(1.3, 500, command_id=7))
                self.turn(at=1.4, ident=8, x=600)
                self.assertEqual(self.state["pins"], [])

    def test_explicit_cancel_discards_pending_and_same_result_cannot_rearm(self):
        self.reserve()
        self.pins.cancel()
        self.feed(row(1.2, 450, phase=2), result=target())
        self.feed(row(1.3, 450, phase=1), result=target())
        self.turn()
        self.assertEqual(self.state["pins"], [])

    def test_external_stop_reason_discards_pending(self):
        self.reserve()
        self.feed(row(1.2, 450, phase=4, reason=5), result=target())
        self.feed(row(1.3, 460, command_id=7), result=target())
        self.turn(ident=8)
        self.assertEqual(self.state["pins"], [])

    def test_pause_and_resume_preserve_single_reservation(self):
        self.reserve()
        self.feed(row(1.2, 450, phase=2))
        self.assertEqual(self.state["pending_count"], 1)
        self.feed(row(1.3, 480, phase=1))
        self.turn()
        self.assertEqual(len(self.state["pins"]), 1)

    def test_multiple_confirmations_and_duplicate_turn_yield_one_detached_pin(self):
        self.reserve()
        self.update(pending=source(2))
        self.update(result=target(2))
        self.assertEqual(self.state["pending_count"], 1)
        state = self.turn()
        self.assertEqual(len(state["pins"]), 1)
        state["pins"][0]["x_mm"] = -1
        state["pins"][0]["frame_key"][0] = 999
        state = self.update(result=target(2))
        self.assertEqual(len(state["pins"]), 1)
        self.assertEqual(state["pins"][0]["x_mm"], 500.0)
        self.assertEqual(state["pins"][0]["frame_key"], [1, 1, "camera", 1])

    def test_reboot_with_same_camera_retained_result_does_not_rearm(self):
        self.reserve()
        new_rows = [row(1.3, 0, boot=8, epoch=2, command_id=0, mode="I", phase=0)]
        new_key = ("map-a", 2, 8)
        retained = visual(pending=source(), result=target(), frame=source()["frame_key"])
        state = self.pins.update(model(new_rows, key=new_key), retained)
        self.assertEqual(state["pending_count"], 0, state)
        new_rows.append(row(1.4, 100, boot=8, epoch=2, command_id=1))
        self.pins.update(model(new_rows, key=new_key), retained)
        new_rows.append(row(1.5, 200, boot=8, epoch=2, command_id=2, mode="T", target=18000))
        state = self.pins.update(model(new_rows, key=new_key), retained)
        self.assertEqual(state["pins"], [], state)

    def test_camera_reconnect_cannot_reuse_old_reservation(self):
        self.reserve()
        stream = (2, 2, "new-camera")
        self.pins.update(model(self.rows), visual(result=target(), stream=stream))
        self.rows.append(row(1.4, 500, command_id=6, mode="T", target=18000))
        state = self.pins.update(model(self.rows), visual(stream=stream))
        self.assertEqual(state["pins"], [])


if __name__ == "__main__":
    unittest.main()
