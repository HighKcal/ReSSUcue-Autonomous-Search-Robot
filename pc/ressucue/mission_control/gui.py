"""관제창. 화면 입력과 주행 요청을 연결하고 비동기 상태를 받아 그린다.

주행 명령은 ControlWorker를 통해서만 보낸다. 영상 지연이 STOP 처리에 영향을 주지 않게 한다."""

from __future__ import annotations

import argparse
import copy
import json
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, ttk

import cv2

from ..project_paths import PROJECT_ROOT
from .config import load_config
from .discovery import DiscoveryPins
from .interface import GraphiteInterface
from .manual_input import KEYS, ManualInput, WindowsKeyProbe
from .theme import BG, CARD, INK, MUTED, ON_PRIMARY, SOFT, TEAL
from .vision import VisionController
from .worker import ControlWorker

PHASES = {0: "대기", 1: "이동", 2: "일시 정지", 3: "정착·보정", 4: "완료"}
REASONS = {
    0: "",
    1: "앞벽 도착",
    2: "거리 도달",
    3: "회전 완료",
    4: "회전 보정 미개선",
    5: "STOP·취소",
    6: "계획 정지",
    7: "재부팅",
    8: "정렬 완료",
    9: "정렬 보정 미개선",
}
BALANCE = {0: "해당 없음", 1: "진행 중", 2: "생략", 3: "완료", 4: "미개선", 5: "취소"}


class MissionApp(GraphiteInterface):
    """관제창의 수명을 관리한다. 화면은 사용자의 의도를 전달하고 실제 명령은 제어 작업자가 보낸다."""
    map_kind = "encoder_ultrasonic_estimate"

    def __init__(
        self,
        root,
        settings,
        *,
        db_path=None,
        demo=False,
        preview_map=None,
        worker_factory=ControlWorker,
        vision_factory=VisionController,
        key_probe=None,
        start_input_monitor=True,
    ):
        self.root, self.settings = root, copy.deepcopy(settings)
        self.ui_scale = max(
            0.75, min(2.5, float(settings["ui"].get("scale", root.winfo_fpixels("1i") / 96)))
        )
        self.worker_factory = worker_factory
        self.vision = vision_factory(settings)
        self.discovery = DiscoveryPins(settings)
        self.worker = None
        self.demo = demo
        self.closed = False
        self.cleanup_thread = None
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        self.session_dir = (
            Path(settings["ui"].get("session_output", PROJECT_ROOT / "outputs/mission-control")) / stamp
        )
        if not self.session_dir.is_absolute():
            self.session_dir = PROJECT_ROOT / self.session_dir
        self.db_path = Path(db_path) if db_path else self.session_dir / "mission.sqlite3"
        self.latest_map = {}
        self._last_event = None
        self._last_status = None
        self._last_detail = ""
        self._last_map_draw = 0
        self.host = tk.StringVar(value=settings["vision"].get("host", ""))
        self.selected_mode = "auto"
        self.fine_direction = 1
        self.mode_status = tk.StringVar(value="자동 선택 · 시작 버튼 대기")
        self._release_ids = {}
        self.model = tk.StringVar(value=settings["yolo"].get("model_path", ""))
        self.control_status = tk.StringVar(value="연결 대기")
        self.camera_status = tk.StringVar(value="카메라 대기")
        self.yolo_status = tk.StringVar(value="YOLO 대기 · 모델을 확인하세요")
        self.loaded_model_path = tk.StringVar(value="미로드")
        self.yolo_runtime_status = tk.StringVar(
            value="YOLO 시작 후 실제 가중치 경로와 실행 장치를 표시합니다"
        )
        self.motion_status = tk.StringVar(value="동작 없음 · 연결만으로 출발하지 않습니다")
        self.map_status = tk.StringVar(
            value="엔코더 추정 지도 · 실제 차체 위치·각도와 다를 수 있습니다"
        )
        self.model_status = tk.StringVar(value=Path(self.model.get()).name)
        self.stat_vars = [tk.StringVar(value="— mm") for _ in range(3)] + [tk.StringVar(value="0.00 m")]
        self.root.title("ReSSUcue  |  자율탐색 관제" + (" [DEMO]" if demo else ""))
        width = min(self.u(settings["ui"].get("width", 1440)), root.winfo_screenwidth() - 40)
        height = min(self.u(settings["ui"].get("height", 900)), root.winfo_screenheight() - 80)
        self.root.geometry(f"{width}x{height}")
        self.root.minsize(min(self.u(900), width), min(self.u(500), height))
        self.root.configure(bg=BG)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<Escape>", lambda _e: self.action("stop"))
        self._build()
        self._compact_layout = None
        self.root.bind("<Configure>", self._layout_size, add="+")
        self.root.update_idletasks()
        try:
            probe = key_probe if key_probe is not None else WindowsKeyProbe(self.root.winfo_id())
        except (OSError, RuntimeError) as exc:
            probe = None
            self.log(str(exc))
        manual = self.settings.get("manual", {})
        self.manual_input = ManualInput(
            lambda: self.worker,
            probe=probe,
            ui_fresh_seconds=manual.get("input_fresh_seconds", 0.2),
            poll_seconds=manual.get("input_poll_seconds", 0.02),
        )
        if start_input_monitor:
            self.manual_input.start()
        self.root.bind("<KeyPress>", self._key_down, add="+")
        self.root.bind("<KeyRelease>", self._key_up, add="+")
        self.root.bind("<FocusOut>", self._focus_out, add="+")
        self.root.bind("<FocusIn>", self._focus_in, add="+")
        self.input_after_id = self.root.after(50, self._input_tick)
        self.log(
            "장비 없는 미리보기입니다. 자동·수동 화면을 전환해 보세요."
            if demo
            else "준비 완료. 연결 후 자율주행 시작 또는 수동 이동을 선택하세요."
        )
        if demo:
            self.control_status.set("DEMO · 실제 장비 연결 없음")
            self.connect_button.configure(state="disabled")
            # 미리보기 자료가 있을 때만 표시한다. 실제 연결에서는 이 지도를 사용하지 않는다.
            self.latest_map = copy.deepcopy(preview_map or {})
        self.after_id = root.after(30, self.tick)
        self._yolo_start_id = root.after_idle(self._auto_start_yolo)

    def log(self, message):
        line = f"{datetime.now():%H:%M:%S}  {message}"
        self.history.append(line)
        self.footer_status.set(str(message).replace("\n", " ")[:55])
        activity = getattr(self, "_activity_text", None)
        if activity is not None and activity.winfo_exists():
            activity.configure(state="normal")
            activity.delete("1.0", "end")
            activity.insert("end", "\n".join(self.history) + "\n")
            activity.see("end")
            activity.configure(state="disabled")
        self.log_box.configure(state="normal")
        self.log_box.insert("end", f"{datetime.now():%H:%M:%S}  {message}\n")
        if int(self.log_box.index("end-1c").split(".")[0]) > 120:
            self.log_box.delete("1.0", "2.0")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def connect(self):
        """연결 버튼은 상태 조회와 영상 수신만 시작한다. 연결 해제 시 기존 동작을 취소한다."""
        if self.demo:
            return
        if self.worker:
            self.action("stop")
            self.worker.close()
            self.vision.disconnect()
            self.connect_button.configure(state="disabled", text="연결 해제 중")
            return
        if not self.host.get().strip():
            self.log("Pi 주소를 입력하세요.")
            return
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        control = self.settings["control"]
        self.worker = self.worker_factory(
            self.settings, self.db_path, host=control["host"], port=int(control["port"])
        )
        self.worker.start()
        if self.selected_mode != "auto":
            self.worker.submit("mode", mode=self.selected_mode)
        self.vision.connect(self.host.get().strip(), int(self.settings["vision"]["port"]))
        self.connect_button.configure(text="연결 해제")
        self.host_entry.configure(state="disabled")
        self.log("연결 시작. 제어·영상은 독립적으로 재연결합니다.")

    def action(self, action, **kwargs):
        """STOP은 수동 키와 대기 중인 목표 후보를 먼저 무효화하고 제어 작업자에 전달한다."""
        if action == "stop":
            self.manual_input.cancel("STOP")
            self._show_keys()
            self.discovery.cancel()
        if self.demo or not self.worker:
            self.log(
                "먼저 장비를 연결하세요."
                if not self.demo
                else "데모 화면은 실제 모터 명령을 보내지 않습니다."
            )
            return False
        accepted = self.worker.submit(action, **kwargs)
        self.log(f"{action} 요청" if accepted else f"{action} 대기: 현재 동작·연결 상태를 확인하세요.")
        return accepted

    @staticmethod
    def _text_input(widget):
        return isinstance(widget, (tk.Entry, tk.Text, tk.Spinbox, ttk.Entry, ttk.Spinbox, ttk.Combobox))

    def _key_down(self, event):
        key = event.keysym.lower()
        if key not in KEYS or self._text_input(self.root.focus_get()):
            return
        pending = self._release_ids.pop(key, None)
        if pending:
            self.root.after_cancel(pending)
        if self.selected_mode == "manual":
            self.manual_input.press(key)
            self._show_keys()
            return "break"

    def _key_up(self, event):
        key = event.keysym.lower()
        if key not in KEYS:
            return
        # 운영체제가 키 반복 때 만들어 내는 해제·누름 쌍은 대기열이 빈 뒤에 구분한다.
        # 실제 전후진 키 해제는 별도 감시가 화면 갱신을 기다리지 않고 확인한다.
        if key in self._release_ids:
            self.root.after_cancel(self._release_ids[key])

        def release():
            self._release_ids.pop(key, None)
            self.manual_input.release(key)
            self._show_keys()

        self._release_ids[key] = self.root.after_idle(release)

    def _focus_in(self, event):
        if self._text_input(event.widget):
            self.manual_input.cancel("텍스트 입력 시작")
            self._show_keys()

    def _focus_out(self, _event):
        def check():
            if not self.closed and self.root.focus_displayof() is None:
                self.manual_input.cancel("창 포커스 이탈")
                self.discovery.cancel()
                self._show_keys()

        self.root.after_idle(check)

    def _show_keys(self):
        keys = self.manual_input.pressed
        self.key_overlay.show_pressed(keys)
        self.r_overlay.show_pressed(keys)

    def _input_tick(self):
        if self.closed:
            return
        self.manual_input.touch()
        self._show_keys()
        for reason in self.manual_input.take_notices():
            self.discovery.cancel()
            self.log("수동 정지 · " + reason)
        period = self.settings.get("manual", {}).get("gui_heartbeat_seconds", 0.05)
        self.input_after_id = self.root.after(max(10, round(period * 1000)), self._input_tick)

    def choose_direction(self, sign):
        self.fine_direction = sign
        self.manual_input.set_direction(sign)
        for button, selected in (
            (self.fine_left_button, sign == 1),
            (self.fine_right_button, sign == -1),
        ):
            button.configure(
                bg=TEAL if selected else SOFT,
                fg=ON_PRIMARY if selected else INK,
                activebackground=TEAL if selected else SOFT,
                activeforeground=ON_PRIMARY if selected else INK,
            )

    def select_mode(self, mode):
        """기존 동작이 있으면 정지 확인을 거친다. 새 모드를 선택해도 차는 출발하지 않는다."""
        if mode == self.selected_mode:
            return
        self.manual_input.cancel("모드 변경")
        self.discovery.cancel()
        if self.worker and not self.worker.submit("mode", mode=mode):
            self.log("모드 전환 대기")
            return
        self.selected_mode = mode
        self._show_mode()
        if not self.worker:
            self.manual_input.set_mode(mode)
        self.root.focus_set()

    def _show_mode(self):
        self._refresh_mode_layout()

    def show_model_info(self):
        """화면에서 선택한 파일과 추론 작업자가 실제로 불러온 모델을 구별해 보여 준다."""
        self.manual_input.cancel("모델 정보 열기")
        window = getattr(self, "_model_info_window", None)
        if window is not None and window.winfo_exists():
            window.lift()
            return
        window = self._model_info_window = tk.Toplevel(self.root)
        window.title("YOLO 모델 정보")
        window.transient(self.root)
        window.configure(bg=CARD, padx=self.u(20), pady=self.u(18))
        self.label(window, "실제로 로드된 가중치", size=18, bold=True).pack(anchor="w")
        tk.Entry(
            window,
            textvariable=self.loaded_model_path,
            state="readonly",
            width=80,
            readonlybackground=SOFT,
            fg=INK,
            font=self.font(12),
            relief="flat",
        ).pack(fill="x", pady=self.u(12))
        self.label(
            window, variable=self.yolo_runtime_status, size=12, wraplength=self.u(650), justify="left"
        ).pack(anchor="w")
        self.label(
            window,
            variable=self.yolo_status,
            size=12,
            color=MUTED,
            wraplength=self.u(650),
            justify="left",
        ).pack(anchor="w", pady=self.u(10))
        self.label(window, "선택한 경로 (로드 전 설정)", size=11, color=MUTED).pack(
            anchor="w", pady=(self.u(10), self.u(4))
        )
        tk.Entry(
            window,
            textvariable=self.model,
            state="readonly",
            readonlybackground=SOFT,
            fg=MUTED,
            font=self.font(11),
            relief="flat",
        ).pack(fill="x")
        self.label(
            window,
            "시작 시 자동으로 모델을 준비합니다. 분석 지연 시 최신 영상을 표시합니다.\n분석 원본 경과 시간은 PC 수신 이후 기준이며, 촬영부터 표시까지의 지연이 아닙니다.",
            size=11,
            color=MUTED,
            wraplength=self.u(650),
            justify="left",
        ).pack(anchor="w", pady=self.u(14))
        actions = tk.Frame(window, bg=CARD)
        actions.pack(fill="x")
        self.button(actions, "모델 선택", self.choose_model).pack(side="left")
        self.yolo_button = self.button(actions, "분석 상태", self.toggle_yolo)
        self.yolo_button.pack(side="left", padx=self.u(8))
        self.button(actions, "다시 로드", self.reload_yolo).pack(side="left")
        self.button(actions, "닫기", window.destroy).pack(side="right")

    def choose_model(self):
        """파일을 고르는 동안 수동 입력을 취소하고 이전 모델의 결과가 남지 않게 한다."""
        self.manual_input.cancel("모델 선택")
        model = filedialog.askopenfilename(
            parent=self.root,
            title="YOLO 모델 선택",
            initialdir=str(Path(self.model.get()).parent if self.model.get() else PROJECT_ROOT),
            filetypes=[("YOLO weights", "*.pt *.onnx"), ("All", "*.*")],
        )
        if model:
            self.vision.set_yolo(False)
            self.model.set(model)
            self.model_status.set(Path(model).name)
            self.settings["yolo"]["model_path"] = model
            if not self.demo:
                self.vision.set_yolo(True, model_path=model)
            self.log("선택한 모델을 로드합니다. 실제 경로와 장치는 모델 정보에서 확인하세요.")

    def reload_yolo(self):
        if self.demo:
            return
        self.vision.set_yolo(False)
        self.vision.set_yolo(True, model_path=self.model.get())
        self.log("YOLO 다시 로드 요청")

    def toggle_yolo(self):
        if self.demo:
            self.log("DEMO: 실제 영상과 YOLO는 장비 연결 화면에서 시작하세요.")
            return
        enabled = not self.vision.poll()["yolo"]["enabled"]
        self.vision.set_yolo(enabled, model_path=self.model.get())
        self.log("YOLO 분석 시작" if enabled else "YOLO 분석 일시정지")

    def open_settings(self):
        self.manual_input.cancel("설정 열기")
        if self.worker:
            self.log(
                "연결 해제 후 접속 설정을 바꿀 수 있습니다. YOLO 모델은 연결 중에도 선택할 수 있습니다."
            )
            return
        dialog = tk.Toplevel(self.root)
        dialog.title("연결 설정")
        dialog.configure(bg=CARD, padx=20, pady=16)
        dialog.transient(self.root)
        fields = {}
        entries = [
            ("제어 호스트", "control", "host"),
            ("제어 로컬 포트", "control", "port"),
            ("카메라 포트", "vision", "port"),
            ("SSH 설정 파일", "tunnel", "config_path"),
            ("Pi 중계 포트", "tunnel", "remote_port"),
        ]
        for index, (label, section, key) in enumerate(entries):
            self.label(dialog, label).grid(row=index, column=0, sticky="w", padx=(0, 12), pady=6)
            var = tk.StringVar(value=str(self.settings[section][key]))
            ttk.Entry(dialog, textvariable=var, width=42).grid(row=index, column=1, pady=6)
            fields[section, key] = var
        tunnel = tk.BooleanVar(value=self.settings["tunnel"]["enabled"])
        tk.Checkbutton(
            dialog,
            text="SSH 터널 자동 연결 (현재 Pi 중계용)",
            variable=tunnel,
            bg=CARD,
            fg=INK,
            selectcolor=SOFT,
            activebackground=CARD,
            activeforeground=INK,
            font=self.font(12),
        ).grid(row=len(entries), columnspan=2, sticky="w")

        def apply():
            try:
                updated = copy.deepcopy(self.settings)
                for (section, key), var in fields.items():
                    value = int(var.get()) if key.endswith("port") else var.get().strip()
                    if key.endswith("port") and not 1 <= value <= 65535:
                        raise ValueError("포트는 1~65535여야 합니다.")
                    updated[section][key] = value
                updated["tunnel"]["enabled"] = tunnel.get()
                self.settings = updated
                self.log("이번 실행의 연결 설정을 적용했습니다.")
                dialog.destroy()
            except ValueError as exc:
                self.log(f"설정 오류: {exc}")

        self.button(dialog, "적용", apply, "primary").grid(
            row=len(entries) + 1, column=1, sticky="e", pady=(14, 0)
        )

    def save_map(self):
        """저장한 지도는 추정 위치 기록이다. 이 파일을 열어 이동 명령을 재실행하지 않는다."""
        if not self.latest_map:
            self.log("저장할 관측 지도 없음")
            return
        self.session_dir.mkdir(parents=True, exist_ok=True)
        path = self.session_dir / f"map-{datetime.now():%H%M%S-%f}.json"
        path.write_text(
            json.dumps(
                {
                    "kind": "demo" if self.demo else self.map_kind,
                    "saved_at": datetime.now().isoformat(),
                    "map": self.latest_map,
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        self.log(f"지도 저장: {path}")

    def tick(self):
        if self.closed:
            return
        try:
            self._tick()
        except Exception as exc:
            # 화면 갱신 오류가 나도 소켓과 제어 작업자는 계속 동작한다.
            self.log(f"화면 갱신 오류: {type(exc).__name__}: {exc}")
        self.after_id = self.root.after(40, self.tick)

    def _tick(self):
        """작업자의 최신 보고를 그린다. 모드 전환이 끝나기 전에는 새 출발을 허용하지 않는다."""
        snapshot = self.worker.snapshot() if self.worker else {}
        if snapshot.get("stopped") and self.worker:
            self.worker = None
            self.connect_button.configure(text="연결", state="normal")
            self.host_entry.configure(state="normal")
        ready = bool(snapshot.get("ready")) and self.worker is not None and not self.demo
        self.start_button.configure(
            state="normal"
            if ready
            and self.selected_mode == "auto"
            and snapshot.get("control_mode", "auto") == "auto"
            and not snapshot.get("mode_transition")
            else "disabled"
        )
        if snapshot:
            mode = snapshot.get("control_mode", "auto")
            if not snapshot.get("mode_transition") and mode != self.selected_mode:
                self.selected_mode = mode
                self._show_mode()
            self.manual_input.set_mode(mode)
            if snapshot.get("mode_transition"):
                self.mode_status.set("정지 확인 중 · 다음 입력 대기")
            elif mode == "manual" and not snapshot.get("manual_capable"):
                self.mode_status.set("수동 대기 · 입력 만료 정지 펌웨어 확인 필요")
            elif snapshot.get("manual_active"):
                self.mode_status.set("수동 동작 중 · Esc로 정지")
            else:
                self.mode_status.set(
                    "수동 선택 · 새 키 입력 대기" if mode == "manual" else "자동 선택 · 시작 버튼 대기"
                )
        if snapshot:
            self._show_navigation(snapshot)
        self._show_observations(snapshot)

    def _show_navigation(self, snapshot):
        """이동 단계와 후보정 결과, 복귀 잔차를 새 상태가 도착할 때만 기록한다."""
        detail = str(snapshot.get("error") or snapshot.get("detail") or "제어 연결 대기")
        board = snapshot.get("firmware") or "식별 대기"
        link = f"제어 연결 · {board}" if snapshot.get("connected") else "재연결 대기"
        self.control_status.set(f"{link}  {detail[:100]}")
        self.latest_map = snapshot.get("map") or self.latest_map
        if detail != self._last_detail:
            self.log(detail)
            self._last_detail = detail
        navigation = snapshot.get("navigation") or {}
        notice = navigation.get("last_completion_notice")
        if notice:
            notice_key = (notice["boot"], notice["id"], notice["code"])
            if notice_key != getattr(self, "_last_completion_notice", None):
                self.log(f"#{notice['id']} · {notice['message']}")
                self._last_completion_notice = notice_key
        arrival = navigation.get("last_return_arrival")
        if arrival and arrival["identity"] != getattr(self, "_last_return_arrival", None):
            self.log(
                f"분기 복귀 · 엔코더 위치 잔차 {arrival['remaining_mm']:+g} mm · 저장된 다음 길 선택"
            )
            self._last_return_arrival = list(arrival["identity"])
        status = snapshot.get("status")
        if status:
            phase = PHASES.get(status["phase"], str(status["phase"]))
            unit = "°" if status["mode"] == "T" else "mm"
            divisor = 100 if status["mode"] == "T" else 1
            progress = status.get("angle", 0) if status["mode"] == "T" else status["progress"]
            if status["mode"] == "J":
                direction = "전진" if status["target"] > 0 else "후진"
                self.motion_status.set(
                    f"수동 {direction} · {phase} · 이동 {abs(progress):g} mm\n키를 떼면 정지 · PWM {status['pwm_left']}/{status['pwm_right']}"
                )
            else:
                self.motion_status.set(
                    f"#{status['id']} {status['mode']} · {phase} · {progress / divisor:g} / {status['target'] / divisor:g} {unit}\n남은 {status['remaining'] / divisor:g} {unit} · PWM {status['pwm_left']}/{status['pwm_right']} · 후보정 {BALANCE.get(status.get('balance_outcome'), '—')}"
                )
            key = (status["boot"], status["id"], status["phase"], status.get("balance_outcome"))
            if key != self._last_status:
                self.log(
                    f"boot {status['boot']} · #{status['id']} {phase} · {REASONS.get(status['reason'], '')} · 좌/우 순이동 {status.get('net_left', 0)}/{status.get('net_right', 0)} pulse"
                )
                self._last_status = key
        events = snapshot.get("events", [])
        if events and events[-1] != self._last_event:
            self.log(str(events[-1])[:500])
            self._last_event = copy.deepcopy(events[-1])

    def _show_observations(self, snapshot):
        """새 영상이 없더라도 지도 갱신과 제어 상태 표시는 계속한다."""
        visual = self.vision.poll()
        if not self.demo:
            self._annotate_map(visual)
        now = time.monotonic()
        if now - self._last_map_draw >= 0.2:
            self.map_canvas.draw(self.latest_map)
            self._last_map_draw = now
            for i, channel in enumerate(("front", "left", "right")):
                reading = self.latest_map.get("ranges", {}).get(channel, {})
                self.stat_vars[i].set(
                    f"{reading['mm']} mm"
                    if reading.get("valid") and reading.get("mm") is not None
                    else "— mm"
                )
            self.stat_vars[3].set(f"{self.latest_map.get('travelled_mm', 0) / 1000:.2f} m")
            warning = (
                self.latest_map.get("warning")
                or "엔코더 추정 지도 · 미관측 구역은 빈 공간으로 확정하지 않습니다"
            )
            self.map_status.set(warning + "\n" + self.latest_map.get("discovery_status", ""))
        self._refresh_dashboard(snapshot, visual)

    def _annotate_map(self, visual):
        # 화면 표시만 갱신한다. 이 경로에서 주행 작업자에게 명령을 요청하지 않는다.
        discovery = self.discovery.update(self.latest_map, visual)
        self.latest_map = {**self.latest_map, **discovery}

    def close(self):
        """키 감시와 제어권부터 해제한 뒤 카메라와 추론을 별도 스레드에서 정리한다."""
        if self.closed:
            return
        self.closed = True
        self.manual_input.close()
        self.root.after_cancel(self.input_after_id)
        for release_id in self._release_ids.values():
            self.root.after_cancel(release_id)
        self._release_ids.clear()
        self.discovery.cancel()
        self.root.after_cancel(self.after_id)
        if self._yolo_start_id is not None:
            self.root.after_cancel(self._yolo_start_id)
        if self._layout_after is not None:
            self.root.after_cancel(self._layout_after)
        worker, vision = self.worker, self.vision
        if worker:
            worker.close()
        vision.close()

        def cleanup():
            if worker:
                worker.join(5)
            vision.wait_closed(5)

        self.cleanup_thread = threading.Thread(target=cleanup, name="mission-gui-cleanup", daemon=False)
        self.cleanup_thread.start()
        self.root.destroy()


def main(argv=None, *, preview_map=None):
    """설정 파일을 읽고 명령행에서 지정한 항목만 이번 실행에 반영한 뒤 관제창을 연다."""
    parser = argparse.ArgumentParser(
        description="ReSSUcue 자율탐색 관제창. 연결과 탐색 시작은 각각 직접 선택합니다.",
        epilog="장비 연결 없이 화면을 보려면 --demo를 사용하세요.",
    )
    parser.add_argument("--config", help="관제 설정 파일")
    parser.add_argument("--db", type=Path, help="검토할 SQLite 기록. 기본은 새 세션")
    parser.add_argument("--host", help="Pi 카메라 주소. 제어용 SSH 접속 정보는 별도 설정")
    parser.add_argument("--control-host", help="제어 소켓 IP")
    parser.add_argument("--control-port", type=int, help="제어 소켓 포트")
    parser.add_argument("--no-tunnel", action="store_true", help="이미 준비한 제어 소켓 사용")
    parser.add_argument("--yolo-model", help="신뢰하는 로컬 가중치 경로")
    parser.add_argument(
        "--yolo-python", type=Path, help="추론 전용 Python 경로. 기본은 GUI와 같은 Python"
    )
    parser.add_argument(
        "--no-yolo", action="store_true", help="시작할 때 모델을 자동으로 불러오지 않음"
    )
    parser.add_argument("--ui-scale", type=float, help="화면 배율. 기본은 시스템 배율")
    parser.add_argument("--demo", action="store_true", help="관제 화면만 표시한다. 장비 접속과 추론은 꺼진다.")
    args = parser.parse_args(argv)
    settings = load_config(args.config)
    if args.ui_scale is not None:
        settings["ui"]["scale"] = args.ui_scale
    if args.host:
        settings["vision"]["host"] = args.host
    if args.control_host:
        settings["control"]["host"] = args.control_host
    if args.control_port:
        settings["control"]["port"] = args.control_port
    if args.no_tunnel:
        settings["tunnel"]["enabled"] = False
    if args.yolo_model:
        settings["yolo"]["model_path"] = str(Path(args.yolo_model).resolve())
    if args.yolo_python:
        settings["yolo"]["python_executable"] = str(args.yolo_python.resolve(strict=True))
    if args.no_yolo or args.demo:
        settings["yolo"]["auto_start"] = False
    # 모델 파일이 분리된 배포본도 관제와 수동 조작을 시작할 수 있다.
    # 로컬 가중치가 없으면 자동 추론을 보류하고 사용자가 파일을 고를 때까지 기다린다.
    model = settings["yolo"].get("model_path")
    missing = settings["yolo"].get("auto_start", True) and not (model and Path(model).exists())
    if missing:
        settings["yolo"]["auto_start"] = False
    cv2.setNumThreads(1)
    root = tk.Tk()
    app = MissionApp(root, settings, db_path=args.db, demo=args.demo, preview_map=preview_map)
    if missing:
        app.log("YOLO 자동 시작 보류. models/yolo-final의 모델을 함께 두거나 모델 선택에서 가중치를 지정하세요.")
    root.mainloop()
    if app.cleanup_thread:
        app.cleanup_thread.join(10)


if __name__ == "__main__":
    main()
