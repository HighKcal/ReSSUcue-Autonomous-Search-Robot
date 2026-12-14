"""통신과 분리된 지도 캔버스와 영상 표시 패널."""

import math
import tkinter as tk

import cv2
from PIL import Image, ImageTk

from .theme import BG, CARD, FONT, GRID, INK, MUTED, PIN, TEAL


class MapCanvas(tk.Canvas):
    """엔코더 기반의 추정 경로, 초음파 반사 지점과 목표 확인 후 회전한 위치를 같은 축에 그린다."""
    def __init__(self, parent):
        super().__init__(parent, bg=BG, highlightthickness=0, width=1, height=1)
        self.model = {}
        self.zoom = 1.0
        self.bind("<MouseWheel>", self._zoom)

    def _zoom(self, event):
        self.zoom = max(0.25, min(8, self.zoom * (1.15 if event.delta > 0 else 1 / 1.15)))
        self.draw(self.model)

    def fit(self):
        self.zoom = 1
        self.draw(self.model)

    def draw(self, model):
        """출발 방향을 x축, 좌측을 양의 y축으로 두고 화면에서만 축을 변환한다."""
        self.model = model or {}
        self.delete("all")
        w, h = max(100, self.winfo_width()), max(100, self.winfo_height())
        path = self.model.get("path", [])
        walls = self.model.get("walls", [])
        segments = self.model.get("wall_segments", [])
        pose = self.model.get("pose", {})
        pins = self.model.get("pins", [])
        pts = [
            [0, 0],
            [pose.get("x_mm", 0), pose.get("y_mm", 0)],
            *path,
            *self.model.get("map_bounds", []),
            *[v[:2] for v in walls],
            *[p for segment in segments for p in segment],
            *[[p["x_mm"], p["y_mm"]] for p in pins],
        ]
        min_x, max_x = min(p[0] for p in pts), max(p[0] for p in pts)
        min_y, max_y = min(p[1] for p in pts), max(p[1] for p in pts)
        cx, cy = (min_x + max_x) / 2, (min_y + max_y) / 2
        scale = (
            min((w - 70) / max(1000, max_y - min_y), (h - 60) / max(1000, max_x - min_x)) * self.zoom
        )

        def xy(x, y):
            return w / 2 - (y - cy) * scale, h / 2 - (x - cx) * scale

        # 출발 방향이 x축이고 왼쪽이 y축의 양의 방향이다. 좌회전할 때 각도가 증가한다.
        step = 100 if scale > 0.22 else 500
        visible_x, visible_y = h / scale / 2, w / scale / 2
        for x in range(
            math.floor((cx - visible_x) / step) * step,
            math.ceil((cx + visible_x) / step) * step + 1,
            step,
        ):
            _, yy = xy(x, 0)
            self.create_line(0, yy, w, yy, fill=GRID)
        for y in range(
            math.floor((cy - visible_y) / step) * step,
            math.ceil((cy + visible_y) / step) * step + 1,
            step,
        ):
            xx, _ = xy(0, y)
            self.create_line(xx, 0, xx, h, fill=GRID)
        for ray in self.model.get("rays", []):
            self.create_line(*xy(*ray["from"]), *xy(*ray["to"]), fill="#62625E", dash=(3, 4))
        for start, end in segments:
            self.create_line(*xy(*start), *xy(*end), fill="#92928B", width=3, tags="map-wall-line")
        if len(path) > 1:
            self.create_line(*[c for p in path for c in xy(*p)], fill=TEAL, width=3, tags="map-path")
        colors = {"front": "#A0A09A", "left": "#888883", "right": "#73736F"}
        for x, y, channel in walls:
            px, py = xy(x, y)
            self.create_oval(
                px - 2,
                py - 2,
                px + 2,
                py + 2,
                fill=colors.get(channel, MUTED),
                outline="",
                tags="map-wall",
            )
        for index, pin in enumerate(pins, 1):
            px, py = xy(pin["x_mm"], pin["y_mm"])
            # 핀의 끝은 차가 돌아서기 시작한 위치를 가리킨다.
            self.create_polygon(
                px, py, px - 6, py - 13, px + 6, py - 13, fill=PIN, outline=CARD, tags="discovery-pin"
            )
            self.create_oval(
                px - 6, py - 21, px + 6, py - 9, fill=PIN, outline=CARD, width=1, tags="discovery-pin"
            )
            self.create_text(
                px + 10,
                py - 17,
                text=pin.get("label", str(index)),
                anchor="w",
                fill=PIN,
                font=(FONT, -11),
                tags="discovery-pin-label",
            )
        ox, oy = xy(0, 0)
        self.create_oval(ox - 4, oy - 4, ox + 4, oy + 4, fill=MUTED, outline="")
        self.create_text(ox + 8, oy + 12, text="원점", anchor="w", fill=MUTED, font=(FONT, -11))
        px, py = xy(pose.get("x_mm", 0), pose.get("y_mm", 0))
        angle = math.radians(pose.get("heading_deg", 0))
        self.create_oval(px - 7, py - 7, px + 7, py + 7, fill=TEAL, outline=CARD, width=2)
        self.create_line(
            px,
            py,
            px - math.sin(angle) * 25,
            py - math.cos(angle) * 25,
            fill=TEAL,
            width=3,
            arrow=tk.LAST,
        )
        self.create_line(18, h - 18, 18 + step * scale, h - 18, fill=MUTED, width=2)
        self.create_text(
            18, h - 32, text=f"{step} mm  ·  휠로 확대", anchor="w", fill=MUTED, font=(FONT, -11)
        )
        if not path:
            self.create_text(
                w / 2,
                h / 2 - 65,
                text="연결 후 주행 경로와 관측점을 그립니다",
                fill=MUTED,
                font=(FONT, 12),
            )
        flags = self.model.get("encoder_diagnostics", {}).get("flags", 0)
        notice = (
            f"엔코더 진단 이력 {flags} · 추정 지도"
            if flags
            else "위치 갱신 보류 · 상태 확인 필요"
            if path and not pose.get("valid")
            else ""
        )
        if notice:
            # 좁은 화면에서 아래 설명이 숨겨지더라도 상태가 바뀐 이유는 표시한다.
            text = self.create_text(
                10,
                7,
                text=notice,
                anchor="nw",
                fill=INK,
                font=(FONT, -11),
                width=max(80, w - 20),
                tags="map-quality-text",
            )
            bounds = self.bbox(text)
            panel = self.create_rectangle(
                bounds[0] - 5,
                bounds[1] - 3,
                bounds[2] + 5,
                bounds[3] + 3,
                fill=CARD,
                outline=GRID,
                tags="map-quality-banner",
            )
            self.tag_lower(panel, text)


class VideoPanel(tk.Canvas):
    """카메라 영상과 분석 결과 중 선택한 한 장을 표시한다. 수신과 추론은 별도 작업자가 맡는다."""
    def __init__(self, parent, placeholder):
        super().__init__(parent, bg="#101010", highlightthickness=0, width=1, height=1)
        self.placeholder = placeholder
        self.source = None
        self.photo = None
        self.last_key = None
        self.render_size = (0, 0)

    def show(self, bgr, key=None):
        """프레임의 가로세로 비율을 유지해 화면에 맞춘다."""
        size = (max(20, self.winfo_width()), max(20, self.winfo_height()))
        render_key = (key, size)
        if render_key == self.last_key:
            return
        self.last_key = render_key
        self.delete("all")
        if bgr is None:
            self.photo = None
            self.render_size = (0, 0)
            self.create_text(
                size[0] / 2,
                size[1] / 2,
                text=self.placeholder,
                fill=MUTED,
                font=(FONT, -14),
                justify="center",
                width=size[0] - 20,
            )
            return
        image = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        factor = min(size[0] / image.width, size[1] / image.height)
        self.render_size = (max(1, round(image.width * factor)), max(1, round(image.height * factor)))
        image = image.resize(self.render_size, Image.Resampling.BILINEAR)
        self.photo = ImageTk.PhotoImage(image)
        self.create_image(size[0] / 2, size[1] / 2, image=self.photo)
