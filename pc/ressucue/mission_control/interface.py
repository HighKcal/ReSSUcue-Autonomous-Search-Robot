"""관제 화면의 배치와 표시를 담당한다. 주행 판단은 탐색 모듈이 맡는다."""

import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import ttk

from .key_overlay import KeyOverlay
from .presentation import select_viewport
from .status_text import FIRMWARE, stopped_label
from .theme import (
    BG,
    BORDER,
    CARD,
    FAINT,
    FONT,
    INK,
    MUTED,
    ON_PRIMARY,
    PRIMARY,
    RED,
    SOFT,
)
from .widgets import MapCanvas, VideoPanel


class RoundedPanel(tk.Canvas):
    """자식 위젯의 크기 때문에 영상이 창 밖으로 밀리지 않게 배치한다."""

    def __init__(self, parent, radius=12):
        super().__init__(parent, bg=BG, highlightthickness=0, width=1, height=1)
        self.radius = radius
        self.body = tk.Frame(self, bg=CARD)
        self.body.pack_propagate(False)
        self.body.grid_propagate(False)
        self._shape = self.create_polygon(
            0, 0, 1, 1, fill=CARD, outline=BORDER, smooth=True, splinesteps=20
        )
        self._window = self.create_window(2, 2, window=self.body, anchor="nw")
        self.bind("<Configure>", self._resize)

    def _resize(self, event):
        w, h, r = event.width - 1, event.height - 1, self.radius
        self.coords(
            self._shape,
            r,
            1,
            w - r,
            1,
            w,
            1,
            w,
            r,
            w,
            h - r,
            w,
            h,
            w - r,
            h,
            r,
            h,
            1,
            h,
            1,
            h - r,
            1,
            r,
            1,
            1,
        )
        self.itemconfigure(self._window, width=max(1, w - 3), height=max(1, h - 3))


class GraphiteInterface:
    """자동과 수동 화면이 영상과 지도를 공유하도록 공통 영역과 조작 패널을 구분한다."""
    def u(self, value):
        return max(1, round(value * self.ui_scale))

    def font(self, size=13, bold=False):
        return (FONT, -self.u(size), "bold" if bold else "normal")

    def label(self, parent, text=None, variable=None, size=13, color=INK, bold=False, **kwargs):
        return tk.Label(
            parent,
            text=text,
            textvariable=variable,
            font=self.font(size, bold),
            bg=parent.cget("bg"),
            fg=color,
            anchor="w",
            bd=0,
            **kwargs,
        )

    def button(self, parent, text, command, kind="neutral", **kwargs):
        color = PRIMARY if kind == "primary" else RED if kind == "stop" else SOFT
        foreground = ON_PRIMARY if kind == "primary" else INK
        defaults = dict(
            bg=color,
            fg=foreground,
            activebackground=color,
            activeforeground=foreground,
            disabledforeground=FAINT,
            relief="flat",
            bd=0,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=INK,
            font=self.font(13, True),
            padx=self.u(12),
            pady=self.u(7),
            cursor="hand2",
            takefocus=True,
        )
        defaults.update(kwargs)
        return tk.Button(parent, text=text, command=command, **defaults)

    def _panel(self, parent):
        return RoundedPanel(parent, self.u(12))

    def _build(self):
        self.history = deque(maxlen=120)
        self.control_badge = tk.StringVar(value="제어  미연결")
        self.camera_badge = tk.StringVar(value="영상  대기")
        self.yolo_badge = tk.StringVar(value="YOLO  대기")
        self.motion_summary = tk.StringVar(value="장비 미연결")
        self.motion_hint = tk.StringVar(value="연결 후 탐색을 시작하세요")
        self.input_status = tk.StringVar(value="입력 대기")
        self.source_status = tk.StringVar(value="영상 연결 대기")
        self.frame_status = tk.StringVar(value="수신 — FPS")
        self.detection_status = tk.StringVar(value="분석 대기")
        self.model_summary = tk.StringVar(value="YOLO · 모델 준비 중")
        self.device_summary = tk.StringVar(value="실행 장치 —")
        self.pin_count = tk.StringVar(value="0")
        self.footer_status = tk.StringVar(value="준비 완료")
        self.map_note = tk.StringVar(value="엔코더·초음파 추정 지도")
        self._layout_signature = None
        self._layout_after = None
        self._last_motion_log = None
        self._last_yolo_error = None
        self._viewport = None

        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure(
            "TEntry",
            padding=self.u(7),
            fieldbackground=SOFT,
            foreground=INK,
            bordercolor=BORDER,
            insertcolor=INK,
        )
        style.map("TEntry", fieldbackground=[("disabled", CARD)], foreground=[("disabled", FAINT)])
        self.root.option_add("*TEntry.font", self.font())

        self._outer = tk.Frame(self.root, bg=BG)
        self._outer.pack(fill="both", expand=True)
        self._outer.grid_propagate(False)
        self._outer.columnconfigure(0, weight=1)
        self._outer.rowconfigure(1, weight=1)
        self._header = tk.Frame(self._outer, bg=BG)
        self._header.grid(row=0, column=0, sticky="nsew")
        self._header.columnconfigure(1, weight=1)
        brand = tk.Frame(self._header, bg=BG)
        brand.grid(row=0, column=0, sticky="w")
        self.label(brand, "ReSSUcue", size=24, bold=True).pack(side="left")
        self.brand_subtitle = self.label(brand, "  /  통합 관제", size=12, color=MUTED)
        self.brand_subtitle.pack(side="left")
        badges = tk.Frame(self._header, bg=BG)
        badges.grid(row=0, column=1, sticky="e", padx=self.u(16))
        for variable in (self.control_badge, self.camera_badge, self.yolo_badge):
            self.label(badges, variable=variable, size=11, color=MUTED).pack(
                side="left", padx=self.u(8)
            )
        self.button(self._header, "연결 관리", self.open_connection).grid(row=0, column=2, sticky="e")
        self.button(self._header, "설정", self.open_settings).grid(row=0, column=3, padx=(self.u(8), 0))

        self._content = tk.Frame(self._outer, bg=BG)
        self._content.grid(row=1, column=0, sticky="nsew")
        self._content.grid_propagate(False)
        self._content.columnconfigure(0, weight=1)
        self._content.rowconfigure(0, weight=1)
        self._left = tk.Frame(self._content, bg=BG)
        self._left.grid(row=0, column=0, sticky="nsew")
        self._left.grid_propagate(False)
        self._left.columnconfigure(0, weight=1)
        self._left.rowconfigure(1, weight=1)
        self._right = tk.Frame(self._content, bg=BG)
        self._right.grid(row=0, column=1, sticky="nsew")
        self._right.grid_propagate(False)
        self._right.columnconfigure(0, weight=1)
        self._right.rowconfigure(0, weight=1)

        self.command_card = self._panel(self._left)
        self.command_card.grid(row=0, column=0, sticky="nsew", pady=(0, self.u(12)))
        command = self.command_card.body
        command.columnconfigure(1, weight=1)
        command.rowconfigure(0, weight=1)
        self._mode_group = tk.Frame(command, bg=SOFT, padx=self.u(3), pady=self.u(3))
        self._mode_group.grid(row=0, column=0, padx=self.u(12), pady=self.u(10), sticky="w")
        self.auto_mode_button = self.button(
            self._mode_group, "자동주행", lambda: self.select_mode("auto"), "primary"
        )
        self.auto_mode_button.pack(side="left")
        self.manual_mode_button = self.button(
            self._mode_group, "수동주행", lambda: self.select_mode("manual")
        )
        self.manual_mode_button.pack(side="left")
        self._motion_group = tk.Frame(command, bg=CARD)
        self._motion_group.grid(row=0, column=1, sticky="ew", padx=self.u(8))
        self.label(self._motion_group, variable=self.motion_summary, size=16, bold=True).pack(
            anchor="w"
        )
        self.motion_status_label = self.label(
            self._motion_group, variable=self.motion_hint, size=11, color=MUTED
        )
        self.motion_status_label.pack(anchor="w")
        self._action_group = tk.Frame(command, bg=CARD)
        self._action_group.grid(row=0, column=2, padx=self.u(12), sticky="e")
        self.stop_button = self.button(
            self._action_group, "STOP   Esc", lambda: self.action("stop"), "stop", width=10
        )
        self.stop_button.pack(side="right")
        self.start_button = self.button(
            self._action_group, "탐색 시작", lambda: self.action("start"), "primary", state="disabled"
        )
        self.start_button.pack(side="right", padx=(0, self.u(8)))
        self.move_buttons = [self.start_button]

        self.video_card = self._panel(self._left)
        self.video_card.grid(row=1, column=0, sticky="nsew")
        video = self.video_card.body
        video.columnconfigure(0, weight=1)
        video.rowconfigure(1, weight=1)
        video_top = tk.Frame(video, bg=CARD, padx=self.u(14), pady=self.u(9))
        video_top.grid(row=0, column=0, sticky="ew")
        self.label(video_top, "●  실시간 영상", size=13, bold=True).pack(side="left")
        self.label(video_top, variable=self.detection_status, size=11, color=MUTED).pack(side="right")
        placeholder = (
            "화면 미리보기\n이 모드에서는 카메라와 모터에 연결하지 않습니다.\n"
            "자동주행과 수동주행을 선택해 화면 구성을 확인하세요."
            if self.demo
            else "카메라 연결 대기\n상단 ‘연결 관리’에서 Pi에 연결하세요"
        )
        self.video_panel = VideoPanel(video, placeholder)
        self.video_panel.grid(row=1, column=0, sticky="nsew")
        video_bottom = tk.Frame(video, bg=CARD, padx=self.u(14), pady=self.u(7))
        video_bottom.grid(row=2, column=0, sticky="ew")
        self.label(video_bottom, variable=self.source_status, size=11, color=MUTED).pack(side="left")
        self.label(video_bottom, variable=self.frame_status, size=11, color=MUTED).pack(side="right")

        self.model_card = self._panel(self._left)
        self.model_card.grid(row=2, column=0, sticky="nsew", pady=(self.u(12), 0))
        model = self.model_card.body
        model.columnconfigure(0, weight=1)
        model.rowconfigure(0, weight=1)
        self.label(model, variable=self.model_summary, size=11, color=MUTED).grid(
            row=0, column=0, sticky="w", padx=self.u(14)
        )
        self.label(model, variable=self.device_summary, size=11).grid(row=0, column=1, padx=self.u(10))
        self.button(model, "모델 정보", self.show_model_info, padx=self.u(9), pady=self.u(5)).grid(
            row=0, column=2, padx=self.u(10)
        )

        self.map_card = self._panel(self._right)
        self.map_card.grid(row=0, column=0, sticky="nsew", pady=(0, self.u(12)))
        map_body = self.map_card.body
        map_body.columnconfigure(0, weight=1)
        map_body.rowconfigure(1, weight=1)
        map_top = tk.Frame(map_body, bg=CARD, padx=self.u(12), pady=self.u(8))
        self._map_top = map_top
        map_top.grid(row=0, column=0, sticky="ew")
        self.label(map_top, "탐색 지도", size=14, bold=True).pack(side="left")
        self.button(map_top, "저장", self.save_map, padx=self.u(8), pady=self.u(4)).pack(side="right")
        self.map_canvas = MapCanvas(map_body)
        self.button(map_top, "맞춤", self.map_canvas.fit, padx=self.u(8), pady=self.u(4)).pack(
            side="right", padx=self.u(6)
        )
        self.map_canvas.grid(row=1, column=0, sticky="nsew", padx=self.u(10))
        self._map_legend = self.label(
            map_body, "─ 추정 경로   ◇ 목표 확인 회전 위치", size=10, color=MUTED
        )
        self._map_legend.grid(row=2, column=0, sticky="w", padx=self.u(14), pady=self.u(6))
        self._stats = tk.Frame(map_body, bg=CARD)
        self._stats.grid(row=3, column=0, sticky="ew", padx=self.u(12), pady=(0, self.u(8)))
        self._stat_tiles = []
        for i, title in enumerate(("전방", "왼쪽", "오른쪽")):
            self._stats.columnconfigure(i, weight=1, uniform="range")
            tile = tk.Frame(self._stats, bg=SOFT, padx=self.u(10), pady=self.u(7))
            self._stat_tiles.append(tile)
            tile.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else self.u(5), 0))
            self.label(tile, title, size=10, color=MUTED).pack(anchor="w")
            self.label(tile, variable=self.stat_vars[i], size=17, bold=True).pack(anchor="w")
        self._map_note_label = self.label(map_body, variable=self.map_note, size=10, color=FAINT)
        self._map_note_label.grid(row=4, column=0, sticky="w", padx=self.u(14), pady=(0, self.u(9)))

        self.control_card = self._panel(self._right)
        self.control_card.grid(row=1, column=0, sticky="nsew")
        control = self.control_card.body
        self._control_inner = tk.Frame(control, bg=CARD)
        self._control_inner.pack(fill="both", expand=True, padx=self.u(16), pady=self.u(14))
        control_header = tk.Frame(self._control_inner, bg=CARD)
        self._control_header = control_header
        control_header.pack(fill="x", pady=(0, self.u(12)))
        self.control_title = self.label(control_header, "탐색 현황", size=16, bold=True)
        self.control_title.pack(side="left")
        self._input_label = self.label(control_header, variable=self.input_status, size=10, color=MUTED)
        self._input_label.pack(side="right")
        self.auto_panel = tk.Frame(self._control_inner, bg=CARD)
        self.auto_panel.pack(fill="both", expand=True)
        totals = tk.Frame(self.auto_panel, bg=CARD)
        totals.pack(fill="x", pady=(0, self.u(14)))
        for i, (title, variable) in enumerate(
            (("누적 이동", self.stat_vars[3]), ("확인 회전 위치", self.pin_count))
        ):
            totals.columnconfigure(i, weight=1, uniform="total")
            tile = tk.Frame(totals, bg=SOFT, padx=self.u(12), pady=self.u(9))
            tile.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else self.u(8), 0))
            self.label(tile, title, size=11, color=MUTED).pack(anchor="w")
            self.label(tile, variable=variable, size=23, bold=True).pack(anchor="w")
        self.label(self.auto_panel, "최근 활동", size=12, bold=True).pack(
            anchor="w", pady=(0, self.u(6))
        )
        self.log_box = tk.Text(
            self.auto_panel,
            bg=CARD,
            fg=MUTED,
            relief="flat",
            bd=0,
            height=4,
            width=1,
            font=self.font(11),
            state="disabled",
            wrap="word",
            highlightthickness=0,
            takefocus=True,
            spacing1=self.u(3),
        )
        self.log_box.pack(fill="both", expand=True)

        self.manual_panel = tk.Frame(self._control_inner, bg=CARD)
        keyboard = tk.Frame(self.manual_panel, bg=CARD)
        keyboard.pack(fill="x")
        self.key_overlay = KeyOverlay(keyboard)
        self.key_overlay.pack(side="left", anchor="n")
        fine = tk.Frame(keyboard, bg=CARD)
        fine.pack(side="right", fill="y", expand=True)
        self.label(fine, "미세회전", size=12, bold=True).pack(
            anchor="center", pady=(self.u(3), self.u(6))
        )
        directions = tk.Frame(fine, bg=CARD)
        directions.pack(anchor="center")
        self.fine_left_button = self.button(
            directions,
            "왼쪽",
            lambda: self.choose_direction(1),
            "primary",
            padx=self.u(7),
            pady=self.u(4),
        )
        self.fine_left_button.pack(side="left", padx=(0, self.u(3)))
        self.fine_right_button = self.button(
            directions, "오른쪽", lambda: self.choose_direction(-1), padx=self.u(7), pady=self.u(4)
        )
        self.fine_right_button.pack(side="left")
        self.r_overlay = KeyOverlay(fine, fine=True)
        self.r_overlay.pack(pady=(self.u(7), 0))
        self._manual_help = self.label(
            self.manual_panel,
            "W/S  누르는 동안 이동 · 떼면 정지\nA/D  1회 90° · R  선택 방향으로 1회 10°\n방향 선택은 이동 없음 · 포커스 이탈 시 정지",
            size=11,
            color=MUTED,
            justify="left",
        )
        self._manual_help.pack(anchor="w", pady=(self.u(12), 0))

        footer = tk.Frame(self._outer, bg=BG)
        footer.grid(row=2, column=0, sticky="ew", pady=(self.u(8), 0))
        stop_cm = self.settings["motion"]["front_stop_mm"] / 10
        footer_info = (
            "DEMO · 화면 미리보기" if self.demo else f"전방 정지 {stop_cm:g} cm  /  {FIRMWARE} 전용"
        )
        self.label(footer, footer_info, size=10, color=FAINT).pack(side="left")
        self.button(
            footer, "활동 기록 / 상태", self.show_activity, padx=self.u(8), pady=self.u(2)
        ).pack(side="right")
        self._footer_label = self.label(footer, variable=self.footer_status, size=10, color=MUTED)
        self._footer_label.pack(side="right", padx=self.u(14))

        # 주소 입력칸을 유지해 연결을 끊었다가 다시 열 때도 같은 값을 사용한다.
        self._connection_window = tk.Toplevel(self.root)
        self._connection_window.withdraw()
        window = self._connection_window
        window.title("연결 관리")
        window.transient(self.root)
        window.configure(bg=CARD, padx=self.u(22), pady=self.u(20))
        window.protocol("WM_DELETE_WINDOW", window.withdraw)
        self.label(window, "Pi 연결", size=20, bold=True).pack(anchor="w")
        self.label(window, "카메라 주소", color=MUTED).pack(anchor="w", pady=(self.u(16), self.u(6)))
        self.host_entry = ttk.Entry(window, textvariable=self.host, width=42)
        self.host_entry.pack(fill="x")
        self.label(
            window, variable=self.control_status, color=MUTED, wraplength=self.u(420), justify="left"
        ).pack(anchor="w", pady=(self.u(12), self.u(5)))
        self.label(window, variable=self.camera_status, color=MUTED).pack(anchor="w")
        self.label(
            window,
            "연결은 주행 시작이 아닙니다. 탐색 시작 또는 새 키 입력이 필요합니다.",
            size=11,
            color=MUTED,
            wraplength=self.u(420),
            justify="left",
        ).pack(anchor="w", pady=self.u(12))
        self.connect_button = self.button(window, "연결", self.connect, "primary")
        self.connect_button.pack(side="left")
        self.button(window, "닫기", window.withdraw).pack(side="right")
        self._layout_size()

    def _layout_size(self, event=None):
        if self.closed or (event is not None and event.widget is not self.root):
            return
        if event is None:
            self._apply_layout()
            return
        if self._layout_after is not None:
            self.root.after_cancel(self._layout_after)
        # 창의 실제 크기가 정해진 다음 내부 행과 열의 배치를 조절한다.
        self._layout_after = self.root.after(25, self._apply_layout)

    def _apply_layout(self):
        """화면 크기가 달라져도 정지 버튼과 수동 키 표시가 가려지지 않도록 공간을 다시 나눈다."""
        self._layout_after = None
        if self.closed:
            return
        width = self.root.winfo_width() / self.ui_scale
        height = self.root.winfo_height() / self.ui_scale
        if width < 100 or height < 100:
            width, height = 1440, 900
        severe, tight, compact = height < 560, height < 660, width < 1380 or height < 820
        right = 300 if width < 1100 else 340 if compact else 408
        margin, gap = (12, 12) if compact else (24, 24)
        narrow = width - right - margin * 2 - gap < 700
        signature = (right, margin, gap, severe, tight, compact, narrow)
        if signature == self._layout_signature:
            return
        self._layout_signature = signature
        self._outer.configure(padx=self.u(margin), pady=self.u(10 if compact else 16))
        self._header.grid_configure(pady=(0, self.u(12 if compact else 20)))
        self._right.grid_configure(padx=(self.u(gap), 0))
        self._content.columnconfigure(1, minsize=self.u(right + gap))
        self._left.rowconfigure(0, minsize=self.u(92 if narrow else 72))
        self._left.rowconfigure(2, minsize=self.u(50))
        lower_height = 196 if severe else 254 if tight else 282 if compact else 340
        self._right.rowconfigure(1, minsize=self.u(lower_height))
        factor = self.ui_scale * (
            0.60 if severe else 0.72 if tight or right == 300 else 0.84 if compact else 1
        )
        self.key_overlay.set_scale(factor)
        self.r_overlay.set_scale(factor)
        if tight:
            self._map_legend.grid_remove()
            self._map_note_label.grid_remove()
        else:
            self._map_legend.grid()
            self._map_note_label.grid()
        if narrow:
            self._motion_group.grid_configure(
                row=1, column=0, columnspan=3, sticky="w", padx=self.u(16), pady=(0, self.u(8))
            )
            self.motion_status_label.pack_forget()
            self.brand_subtitle.pack_forget()
        else:
            self._motion_group.grid_configure(
                row=0, column=1, columnspan=1, sticky="ew", padx=self.u(8), pady=0
            )
            self.motion_status_label.pack(anchor="w")
            self.brand_subtitle.pack(side="left")
        self._manual_help.configure(
            font=self.font(10 if compact else 11),
            text="W/S 떼면 정지 · A/D/R 한 번씩"
            if severe
            else "W/S  누르는 동안 이동 · 떼면 정지\nA/D  1회 90° · R  선택 방향으로 1회 10°\n방향 선택은 이동 없음 · 포커스 이탈 시 정지",
        )
        self._manual_help.pack_configure(pady=(self.u(4 if severe else 8 if compact else 12), 0))
        self._control_inner.pack_configure(
            padx=self.u(12 if compact else 16), pady=self.u(8 if severe else 10 if compact else 14)
        )
        self._control_header.pack_configure(pady=(0, self.u(6 if severe else 12)))
        self._map_top.configure(pady=self.u(4 if severe else 8))
        for tile in self._stat_tiles:
            tile.configure(pady=self.u(4 if severe else 7))
        self._footer_label.configure(wraplength=self.u(260 if narrow else 600))

    def _refresh_mode_layout(self):
        """제어 모드에 맞춰 조작 영역만 교체한다. 영상 수신과 지도 기록은 계속 유지한다."""
        manual = self.selected_mode == "manual"
        self.auto_panel.pack_forget()
        self.manual_panel.pack_forget()
        (self.manual_panel if manual else self.auto_panel).pack(fill="both", expand=True)
        self.control_title.configure(text="수동 조작" if manual else "탐색 현황")
        self.start_button.pack_forget()
        if not manual:
            self.start_button.pack(side="right", padx=(0, self.u(8)))
        for button, selected in (
            (self.auto_mode_button, not manual),
            (self.manual_mode_button, manual),
        ):
            button.configure(
                bg=PRIMARY if selected else SOFT,
                fg=ON_PRIMARY if selected else MUTED,
                activebackground=PRIMARY if selected else SOFT,
                activeforeground=ON_PRIMARY if selected else INK,
            )
        self.mode_status.set("수동 선택 · 새 키 입력 대기" if manual else "자동 선택 · 시작 버튼 대기")

    def open_connection(self):
        self.manual_input.cancel("연결 관리 열기")
        self._show_keys()
        self._connection_window.deiconify()
        self._connection_window.lift()
        self.host_entry.focus_set()

    def _auto_start_yolo(self):
        self._yolo_start_id = None
        if not self.closed and not self.demo and self.settings["yolo"].get("auto_start", True):
            self.vision.set_yolo(True, model_path=self.model.get())
            self.log("YOLO 자동 준비 · 영상 연결 후 같은 입력을 분석합니다.")

    def show_activity(self):
        self.manual_input.cancel("활동 기록 열기")
        window = getattr(self, "_activity_window", None)
        if window is not None and window.winfo_exists():
            window.lift()
            return
        window = self._activity_window = tk.Toplevel(self.root)
        window.title("활동 기록 · 상세 상태")
        window.configure(bg=CARD, padx=self.u(18), pady=self.u(16))
        window.transient(self.root)
        for variable in (
            self.control_status,
            self.camera_status,
            self.mode_status,
            self.motion_status,
            self.yolo_status,
            self.map_status,
        ):
            self.label(
                window, variable=variable, size=12, color=MUTED, wraplength=self.u(650), justify="left"
            ).pack(anchor="w", pady=self.u(4))
        self._activity_text = tk.Text(
            window, width=75, height=15, bg=BG, fg=INK, relief="flat", font=self.font(12), wrap="word"
        )
        self._activity_text.pack(fill="both", expand=True, pady=self.u(12))
        self._activity_text.insert("end", "\n".join(self.history) + "\n")
        self._activity_text.configure(state="disabled")
        self.button(window, "닫기", window.destroy).pack(anchor="e")

    def _refresh_dashboard(self, snapshot, visual):
        """Uno의 상태와 PC의 관측 단계를 함께 표시한다. 응답이 오래되면 동작 상태는 미확인이다."""
        connected = (
            snapshot.get("connected") and not snapshot.get("stale") and not snapshot.get("stopped")
        )
        self.control_badge.set(
            "제어  연결됨" if connected else "제어  확인 중" if self.worker else "제어  미연결"
        )
        status = snapshot.get("status") or {}
        if self.demo:
            motion, hint = "DEMO", "미리보기 · 장비 연결 없음"
        elif not self.worker:
            motion, hint = "장비 미연결", "연결 후 탐색을 시작하세요"
        elif not connected or not status:
            motion, hint = "동작 상태 미확인", "제어 수신 상태를 확인하세요"
        elif snapshot.get("mode_transition"):
            motion, hint = "정지 확인 중", "모드 전환 · 새 입력 대기"
        elif status.get("phase") in (0, 4) and not (status.get("pwm_left") or status.get("pwm_right")):
            motion, hint = stopped_label(snapshot, self.selected_mode == "manual")
        elif status.get("mid_balance"):
            motion, hint = "중간 정착·보정 중", "현재 명령의 남은 주행 처리 중"
        elif status.get("phase") == 2:
            motion, hint = "일시 정지", "차량 상태 수신 중"
        elif status.get("phase") == 3:
            motion, hint = "정착·보정 중", "차량 상태 수신 중"
        else:
            mode, target = status.get("mode"), status.get("target", 0)
            if mode == "W":
                motion = "전진 중"  # 앞벽까지 전진하는 W의 목표값 0은 거리 0으로 이동을 끝내라는 뜻이 아니다.
            elif mode == "T":
                motion = "좌회전 중" if target > 0 else "우회전 중"
            elif mode in ("J", "D"):
                motion = "전진 중" if target > 0 else "후진 중"
            elif mode == "A":
                motion = "분기 정렬 중"
            else:
                motion = "동작 중"
            hint = "수동 입력 · Esc 정지" if self.selected_mode == "manual" else "자동 탐색 진행 중"
        self.motion_summary.set(motion)
        self.motion_hint.set(hint)
        self.input_status.set(
            "입력 중"
            if self.manual_input.pressed
            else "입력 대기"
            if self.selected_mode == "manual"
            else "자동 탐색"
        )
        self.pin_count.set(str(len(self.latest_map.get("pins", []))))
        flags = self.latest_map.get("encoder_diagnostics", {}).get("flags", 0)
        self.map_note.set(
            "DEMO · 지도 미리보기"
            if self.demo
            else f"엔코더 진단 이력 {flags} · 지도 정확도 미확인"
            if flags
            else "추정 위치 · 핀은 180° 회전 시작 위치"
        )
        self._refresh_video(visual)

    def _refresh_video(self, visual):
        """화면에 표시할 한 장을 선택하고 실제 작업자가 반환한 모델 정보만 보여 준다."""
        yolo = visual.get("yolo", {})
        info = yolo.get("model_info") if yolo.get("loaded") else None
        selection = select_viewport(visual, self.settings["ui"].get("analysis_max_age_seconds", 0.75))
        self._viewport = selection
        self.video_panel.show(selection.image, selection.key)
        streaming = visual.get("connected") is True and visual.get("state") == "streaming"
        self.camera_badge.set("영상  수신 중" if streaming else "영상  대기")
        self.camera_status.set(
            f"카메라 {visual.get('state', '대기')} · {visual.get('detail', '')} · 수신 {visual.get('received_fps', 0):.1f} FPS"
        )
        self.frame_status.set(f"수신 {visual.get('received_fps', 0):.1f} FPS")
        if self.demo:
            self.source_status.set("DEMO · 카메라 미연결")
        elif selection.kind == "analysis":
            self.source_status.set(f"분석 원본 · {selection.age_seconds:.2f}초 경과")
        elif selection.kind == "live":
            self.source_status.set(
                "최신 영상 · 분석 일시정지" if not yolo.get("enabled") else "최신 영상 · 분석 대기/지연"
            )
        else:
            self.source_status.set("영상 연결 대기 · 연결 관리에서 확인")
        if info:
            self.loaded_model_path.set(info.get("model_path", "경로 미확인"))
            cfg = info.get("config", {})
            classes = ", ".join(f"{key}: {value}" for key, value in info.get("classes", {}).items())
            self.yolo_runtime_status.set(
                f"실제 장치 {str(info.get('actual_device', '미확인')).upper()} · 입력 {cfg.get('input_size', '—')} · conf {cfg.get('conf', '—')} · IoU {cfg.get('iou', '—')}"
                + (f" · {classes}" if classes else "")
            )
            self.model_summary.set("로드됨  " + Path(info.get("model_path", "미확인")).name)
            self.device_summary.set("실제 " + str(info.get("actual_device", "미확인")).upper())
        else:
            self.loaded_model_path.set("미로드")
            self.yolo_runtime_status.set(
                str(
                    yolo.get("error")
                    or yolo.get("detail")
                    or "로드 대기 · 실제 경로·장치는 로드 후 표시됩니다"
                )
            )
            self.model_summary.set(
                "YOLO · "
                + (
                    "로드 오류"
                    if yolo.get("error")
                    else "준비 중"
                    if yolo.get("enabled")
                    else "일시정지"
                )
            )
            self.device_summary.set("실행 장치 —")
        if yolo.get("error"):
            badge = "YOLO  오류"
            if self._last_yolo_error != yolo["error"]:
                self.log("YOLO 오류 · " + str(yolo["error"]))
                self._last_yolo_error = yolo["error"]
        else:
            self._last_yolo_error = None
            badge = (
                "YOLO  분석 중"
                if selection.kind == "analysis"
                else "YOLO  준비됨"
                if info
                else "YOLO  로딩"
                if yolo.get("enabled")
                else "YOLO  일시정지"
            )
        self.yolo_badge.set(badge)
        result = selection.result
        if result:
            detections = result.get("detections", [])
            description = (
                ", ".join(f"{d['class_name']} {d['confidence']:.0%}" for d in detections[:4])
                or "검출 없음 · 대상 부재를 뜻하지 않음"
            )
            self.detection_status.set(
                f"후보 {len(detections)} · {result.get('inference_ms', 0):.0f} ms"
            )
            self.yolo_status.set(description + f" · 분석 원본 {selection.age_seconds:.2f}초 경과")
        else:
            self.detection_status.set(
                "분석 오류 · 모델 정보 확인"
                if yolo.get("error")
                else "분석 대기"
                if yolo.get("enabled")
                else "분석 일시정지"
            )
            self.yolo_status.set(
                str(yolo.get("error") or yolo.get("detail") or "현재 영상의 탐지 결과 없음")
            )
        button = getattr(self, "yolo_button", None)
        if button is not None and button.winfo_exists():
            button.configure(text="분석 일시정지" if yolo.get("enabled") else "분석 시작")
