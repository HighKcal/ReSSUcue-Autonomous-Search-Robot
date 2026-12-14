"""화면의 목표 표시만 검사한다. 모델, 네트워크, 실제 차량과 이동 권한은 사용하지 않는다."""

import json
import unittest
from copy import deepcopy



from ressucue.mission_control.discovery import DiscoveryPins

MAP = ("map-instance", 1, 466)
STREAM = (1, 1, "camera-a")
FRAME = (*STREAM, 10)


def row(at=10.0, x=450, **changes):
    value = dict(
        received_mono=at,
        device_ms=round(at * 1000),
        boot=466,
        epoch=1,
        command_id=1,
        mode="W",
        target=0,
        phase=1,
        reason=0,
        angle=0,
        encoder_flags=0,
        valid=True,
        x_mm=x,
        y_mm=0,
        heading_deg=0,
    )
    value.update(changes)
    return value


def model(rows=None, key=MAP):
    return {
        "map_key": key,
        "timeline": [row()] if rows is None else rows,
        "pose": {"x_mm": 9999, "y_mm": 8888, "heading_deg": 270},
    }


def result(key=FRAME, detections=None):
    # 표시 사건을 연결할 때 영상 내용과 시각에 의존하지 않는지 확인한다.
    return {
        "frame_key": key,
        "stale": True,
        "age_seconds": 999,
        "raw": object(),
        "source_timing": {"available": False},
        "detections": (
            [{"class_name": "rescue_target", "confidence": 0.8}] if detections is None else detections
        ),
    }


def visual(*, frame=None, pending=None, done=None, stream=STREAM):
    return {
        "stream_key": stream,
        "frame_key": frame,
        "inference_source": {"frame_key": pending} if pending else None,
        "yolo": {"result": done},
    }


def turn(at=10.2, x=500, **changes):
    value = dict(mode="T", command_id=2, target=18000, angle=500, heading_deg=5)
    value.update(changes)
    return row(at, x, **value)


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.pins = DiscoveryPins({})

    def reserve(self, pins=None, observation=None, key=FRAME):
        pins = pins or self.pins
        snapshot = pins.update(model([observation or row()]), visual(pending=key, done=result(key)))
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 1)
        self.assertEqual(snapshot["reason"], "reserved")
        return snapshot

    def check_pin(self, snapshot, x=500):
        self.assertEqual(len(snapshot["pins"]), 1)
        pin = snapshot["pins"][0]
        self.assertEqual(pin["x_mm"], x)
        self.assertEqual(pin["y_mm"], 0)
        self.assertTrue(pin["estimated"])
        self.assertFalse(pin["target_coordinates"])
        self.assertTrue(pin["confirmed_before_turn"])
        self.assertEqual(pin["meaning"], "vehicle_position_at_confirmed_target_turn")
        self.assertEqual(snapshot["pending_count"], 0)
        json.dumps(snapshot, ensure_ascii=False, allow_nan=False)
        return pin

    def test_confirmation_at_450_reserves_then_existing_180_at_500_pins_500(self):
        self.reserve()
        snapshot = self.pins.update(model([row(10.1, 490)]), visual())
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 1)
        pin = self.check_pin(self.pins.update(model([turn()]), visual()))
        self.assertEqual(pin["frame_key"], list(FRAME))
        self.assertEqual(pin["approach_command_id"], 1)
        self.assertEqual(
            pin["trigger_turn"],
            {
                "boot": 466,
                "command_id": 2,
                "target_centideg": 18000,
                "requested_angle_deg": 180.0,
                "reported_angle_centideg": 500,
            },
        )
        self.assertNotIn("capture_interval_mono", pin)

    def test_stationary_confirmation_does_not_move_then_forward_and_turn_pin(self):
        self.reserve(observation=row(mode="I", command_id=0, phase=0, x=0))
        self.assertEqual(self.pins.update(model(), visual())["pins"], [])
        self.check_pin(self.pins.update(model([turn()]), visual()))

    def test_multiple_positive_forward_commands_keep_one_corridor_reservation(self):
        self.reserve()
        self.pins.update(model([row(10.1, 470, mode="D", target=100, command_id=2)]), visual())
        self.pins.update(model([row(10.2, 490, command_id=3)]), visual())
        self.check_pin(self.pins.update(model([turn(10.3, command_id=4)]), visual()))

    def test_normal_forward_terminal_can_confirm_before_existing_turn(self):
        self.reserve(observation=row(phase=4, reason=1))
        self.check_pin(self.pins.update(model([turn()]), visual()))

    def test_pause_settle_and_post_balance_do_not_consume_reservation(self):
        self.reserve()
        rows = [
            row(10.1, 470, phase=2),
            row(10.2, 480, phase=1),
            row(10.3, 500, phase=3),
            row(10.4, 495, phase=3),
            row(10.5, 495, phase=4, reason=1),
        ]
        snapshot = self.pins.update(model(rows), visual())
        self.assertEqual(snapshot["pending_count"], 1)
        self.assertEqual(snapshot["pins"], [])
        self.check_pin(self.pins.update(model([turn(10.6, 495)]), visual()), 495)

    def test_paused_180_waits_for_first_valid_running_turn_observation(self):
        self.reserve()
        paused = self.pins.update(model([turn(phase=2)]), visual())
        self.assertEqual(paused["pins"], [])
        self.assertEqual(paused["pending_count"], 1)
        self.assertEqual(paused["reason"], "waiting_turn_start")
        self.check_pin(self.pins.update(model([turn(10.3)]), visual()))

    def test_missing_turn_start_or_invalid_position_never_uses_current_map_pose(self):
        for changes in ({"phase": 4}, {"valid": False}, {"x_mm": float("nan")}):
            with self.subTest(changes=changes):
                pins = DiscoveryPins({})
                self.reserve(pins)
                snapshot = pins.update(model([turn(**changes)]), visual())
                self.assertEqual(snapshot["pins"], [])

    def test_negative_180_is_also_an_existing_half_turn(self):
        self.reserve()
        pin = self.check_pin(self.pins.update(model([turn(target=-18000)]), visual()))
        self.assertEqual(pin["trigger_turn"]["requested_angle_deg"], -180)

    def test_late_unconfirmed_result_during_turn_never_reserves_next_turn(self):
        self.pins.update(model(), visual(pending=FRAME))
        snapshot = self.pins.update(model([turn()]), visual(done=result()))
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 0)
        self.assertEqual(snapshot["reason"], "late_result")
        self.pins.update(model([row(10.3, 400, command_id=3)]), visual(done=result()))
        snapshot = self.pins.update(model([turn(10.4, 300, command_id=4)]), visual())
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 0)

    def test_late_unconfirmed_result_after_turn_cannot_attach_to_new_approach(self):
        self.pins.update(model(), visual(pending=FRAME))
        self.pins.update(model([turn(), turn(10.3, phase=4)]), visual())
        snapshot = self.pins.update(model([row(10.4, 400, command_id=3)]), visual(done=result()))
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 0)
        self.assertEqual(snapshot["reason"], "late_result")
        self.assertEqual(self.pins.update(model([turn(10.5, command_id=4)]), visual())["pins"], [])

    def test_frame_first_submitted_during_actual_turn_and_turn_done_is_rejected(self):
        for phase in (1, 4):
            with self.subTest(phase=phase):
                pins = DiscoveryPins({})
                snapshot = pins.update(model([turn(phase=phase)]), visual(pending=FRAME, done=result()))
                self.assertEqual(snapshot["pending_count"], 0)
                self.assertEqual(snapshot["pins"], [])
                self.assertEqual(snapshot["reason"], "late_result")

    def test_same_tick_telemetry_turn_is_processed_before_new_confirmation(self):
        self.pins.update(model(), visual(pending=FRAME))
        history = [row(10.1, 500, phase=4), turn()]
        snapshot = self.pins.update(model(history), visual(done=result()))
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 0)

    def test_unknown_or_unassociated_result_is_not_a_confirmation(self):
        snapshot = self.pins.update(model(), visual(done=result()))
        self.assertEqual(snapshot["reason"], "unassociated_frame")
        self.assertEqual(snapshot["pending_count"], 0)
        unknown = result(detections=[{"class_name": "person", "confidence": 0.99}])
        snapshot = DiscoveryPins({}).update(model(), visual(pending=FRAME, done=unknown))
        self.assertEqual(snapshot["reason"], "no_target")
        self.assertEqual(snapshot["pins"], [])

    def test_multiple_boxes_frames_and_duplicates_produce_one_pin_at_turn(self):
        pins = DiscoveryPins({"discovery": {"source_limit": 2}})
        detections = [
            {"class_name": "rescue_target", "confidence": 0.8},
            {"class_name": "rescue_target", "confidence": 0.9},
            {"class_name": "person", "confidence": 0.99},
        ]
        for identity in (10, 11, 12):
            frame_key = (*STREAM, identity)
            snapshot = pins.update(
                model(), visual(pending=frame_key, done=result(frame_key, detections))
            )
            self.assertEqual(snapshot["pins"], [])
        pins.update(model(), visual(pending=FRAME, done=result(FRAME, detections)))
        pin = self.check_pin(pins.update(model([turn()]), visual()))
        self.assertEqual(pin["detection_count"], 6)
        self.assertEqual(pin["confirming_frame_count"], 3)
        self.assertEqual(pin["confirming_frame_keys"], [[*STREAM, 10], [*STREAM, 11]])
        self.assertTrue(pin["confirming_frame_keys_truncated"])
        self.assertEqual(pin["confidence"], 0.9)
        snapshot = pins.update(model([turn(), turn(10.3, phase=4)]), visual())
        self.check_pin(snapshot)

    def test_stop_immediately_discards_pending_and_blocks_same_command_sources(self):
        self.reserve()
        self.pins.cancel()
        frame11 = (*STREAM, 11)
        snapshot = self.pins.update(model([row(10.1)]), visual(pending=frame11, done=result(frame11)))
        self.assertEqual(snapshot["pending_count"], 0)
        self.assertEqual(self.pins.update(model([turn()]), visual())["pins"], [])
        frame12 = (*STREAM, 12)
        snapshot = self.pins.update(
            model([row(10.3, command_id=3)]), visual(pending=frame12, done=result(frame12))
        )
        self.assertEqual(snapshot["pending_count"], 1)
        self.check_pin(self.pins.update(model([turn(10.4, command_id=4)]), visual()))

    def test_external_stop_reason5_is_a_cancel_without_gui_hook(self):
        self.reserve()
        snapshot = self.pins.update(model([row(10.1, phase=3, reason=5)]), visual())
        self.assertEqual(snapshot["reason"], "cancelled")
        self.assertEqual(snapshot["pending_count"], 0)
        self.assertEqual(self.pins.update(model([turn()]), visual())["pins"], [])

    def test_cancel_preserves_already_committed_pins(self):
        self.reserve()
        self.check_pin(self.pins.update(model([turn()]), visual()))
        self.pins.cancel()
        snapshot = self.pins.update(model([turn(10.3)]), visual(done=result()))
        self.check_pin(snapshot)
        self.assertEqual(snapshot["pending_count"], 0)

    def test_90_degree_and_reverse_discard_reservation_and_old_inflight_sources(self):
        movements = [
            turn(target=9000),
            row(10.2, mode="D", target=-100, command_id=2),
            row(10.2, mode="A", target=-100, command_id=2),
        ]
        for movement in movements:
            with self.subTest(movement=movement):
                pins = DiscoveryPins({})
                self.reserve(pins)
                frame11 = (*STREAM, 11)
                pins.update(model(), visual(pending=frame11))
                self.assertEqual(pins.update(model([movement]), visual())["pending_count"], 0)
                snapshot = pins.update(model([row(10.3, command_id=3)]), visual(done=result(frame11)))
                self.assertEqual(snapshot["pending_count"], 0)
                self.assertEqual(pins.update(model([turn(10.4, command_id=4)]), visual())["pins"], [])

    def test_camera_change_clears_pins_and_old_result_but_new_stream_id_reuse_is_legal(self):
        self.reserve()
        self.check_pin(self.pins.update(model([turn()]), visual()))
        stream = (2, 1, "camera-b")
        snapshot = self.pins.update(
            model([row(10.3, command_id=3)]), visual(stream=stream, done=result())
        )
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["reason"], "old_stream")
        key = (*stream, 10)
        snapshot = self.pins.update(
            model([row(10.4, command_id=3)]), visual(stream=stream, pending=key, done=result(key))
        )
        self.assertEqual(snapshot["pending_count"], 1)

    def test_camera_none_then_same_stream_does_not_reuse_frozen_old_frame_result(self):
        self.reserve()
        self.pins.update(model(), visual(stream=None))
        snapshot = self.pins.update(model(), visual(frame=FRAME, done=result()))
        self.assertEqual(snapshot["pins"], [])
        self.assertEqual(snapshot["pending_count"], 0)

    def test_new_map_boot_or_worker_origin_never_rebinds_old_still_visible_result(self):
        for key in (("map-instance", 2, 467), ("new-worker", 1, 466)):
            with self.subTest(key=key):
                pins = DiscoveryPins({})
                self.reserve(pins)
                new_row = row(10.1, 0, boot=key[2], epoch=key[1])
                snapshot = pins.update(
                    model([new_row], key), visual(frame=FRAME, pending=FRAME, done=result())
                )
                self.assertEqual(snapshot["pins"], [])
                self.assertEqual(snapshot["pending_count"], 0)
                frame11 = (*STREAM, 11)
                snapshot = pins.update(
                    model([new_row], key), visual(pending=frame11, done=result(frame11))
                )
                self.assertEqual(snapshot["pending_count"], 1)

    def test_first_observed_live_frame_association_survives_later_submission(self):
        self.pins.update(model(), visual(frame=FRAME))
        snapshot = self.pins.update(model([row(10.1, 470)]), visual(pending=FRAME, done=result()))
        self.assertEqual(snapshot["pending_count"], 1)

    def test_output_detached_and_inputs_unchanged_without_retaining_image_arrays(self):
        map_data, source_data = model(), visual(pending=FRAME)
        original_map, original_source = deepcopy(map_data), deepcopy(source_data)
        self.pins.update(map_data, source_data)
        self.assertEqual(map_data, original_map)
        self.assertEqual(source_data, original_source)
        self.pins.update(map_data, visual(done=result()))
        snapshot = self.pins.update(model([turn()]), visual())
        snapshot["pins"][0]["x_mm"] = -1
        snapshot["pins"][0]["classes"].clear()
        pin = self.check_pin(self.pins.update(model([turn()]), visual()))
        self.assertEqual(pin["classes"], ["rescue_target"])
        self.assertTrue(
            all(value is None or isinstance(value, tuple) for value in self.pins._sources.values())
        )

    def test_bad_gui_metadata_does_not_raise(self):
        for map_data, vision in (
            (None, None),
            ({}, {}),
            (model(), {"stream_key": []}),
            (model([{"received_mono": []}]), visual()),
            (model(), visual(done={"frame_key": [1, 2, 3, []]})),
            (model(), visual(pending=FRAME, done=result(detections=[None]))),
        ):
            with self.subTest(map_data=map_data, vision=vision):
                snapshot = DiscoveryPins({}).update(map_data, vision)
                self.assertEqual(snapshot["pins"], [])
                self.assertIsInstance(snapshot["discovery_status"], str)


if __name__ == "__main__":
    unittest.main()
