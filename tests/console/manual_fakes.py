import copy

from .preview import demo_map


class FakeVision:
    def __init__(self, settings):
        self.calls, self.enabled, self.poll_count = [], False, 0

    def connect(self, host, port):
        self.calls.append(("connect", host, port))

    def disconnect(self):
        self.calls.append(("disconnect",))

    def set_yolo(self, enabled, **kwargs):
        self.enabled = enabled
        self.calls.append(("yolo", enabled, kwargs))

    def poll(self):
        self.poll_count += 1
        return {
            "state": "connected",
            "frame": None,
            "frame_key": None,
            "received_fps": 10,
            "yolo": {"enabled": self.enabled, "result": None},
        }

    def close(self):
        self.calls.append(("close",))

    def wait_closed(self, timeout):
        return True


class FakeWorker:
    def __init__(self, *args, **kwargs):
        self.calls, self.renewals, self.next_token = [], [], 0
        self.state = dict(
            ready=True,
            connected=True,
            stale=False,
            control_mode="auto",
            requested_mode="auto",
            mode_transition=False,
            manual_token=None,
            manual_active=False,
            manual_capable=True,
            stopped=False,
            status=None,
            map=demo_map(),
            navigation={},
            detail="ready",
            events=[],
        )

    def start(self):
        self.calls.append(("connect", {}))

    def submit(self, action, **kwargs):
        if action in ("jog", "manual_turn") and (
            not self.state["ready"] or self.state["control_mode"] != "manual"
        ):
            return False
        self.calls.append((action, kwargs))
        if action in ("jog", "manual_turn"):
            self.next_token += 1
            self.state.update(manual_token=self.next_token, manual_active=True, ready=False)
        if action == "stop":
            self.complete()
            self.state.update(requested_mode=self.state["control_mode"], mode_transition=False)
        if action == "mode":
            self.state.update(requested_mode=kwargs["mode"], mode_transition=True, ready=False)
        return True

    def complete(self):
        self.state.update(manual_token=None, manual_active=False, ready=True)

    def settle_mode(self):
        self.state.update(control_mode=self.state["requested_mode"], mode_transition=False, ready=True)

    def renew_manual_input(self, token):
        if token is None or self.state["manual_token"] != token:
            return False
        self.renewals.append(token)
        return True

    def manual_input_state(self):
        return {
            k: v for k, v in self.state.items() if k not in ("map", "events", "navigation", "status")
        }

    def snapshot(self):
        return copy.deepcopy(self.state)

    def close(self):
        self.calls.append(("close", {}))
        self.state["stopped"] = True

    def join(self, timeout):
        pass
