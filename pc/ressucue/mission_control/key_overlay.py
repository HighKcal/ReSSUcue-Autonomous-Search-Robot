"""수동 입력 상태를 시각화한다. 키를 그리는 과정에는 구동 명령이 없다."""

import tkinter as tk

IDLE_FILL, DOWN_FILL = "#242424", "#EAEAE6"
IDLE_BORDER, DOWN_BORDER = "#383838", "#EAEAE6"
IDLE_TEXT, DOWN_TEXT = "#888884", "#1A1A1A"


class KeyOverlay(tk.Canvas):
    """키 입력 상태만 그린다. 선택한 미세회전 방향은 실제 R 키 명령과 별도로 표시한다."""

    def __init__(self, parent, *, fine=False):
        self.fine = fine
        super().__init__(
            parent,
            width=76 if fine else 224,
            height=82 if fine else 162,
            bg=parent.cget("bg"),
            highlightthickness=0,
            takefocus=True,
        )
        self._pressed = frozenset()
        self._compact = False
        self._scale = 1.0
        self._items = {}
        layout = (
            [("r", 4, 4, "미세회전")]
            if fine
            else [
                ("w", 80, 4, "전진"),
                ("a", 4, 84, "좌 90°"),
                ("s", 80, 84, "후진"),
                ("d", 156, 84, "우 90°"),
            ]
        )
        for key, x, y, title in layout:
            width, height, radius = 64, 72, 8
            points = [
                x + radius,
                y,
                x + width - radius,
                y,
                x + width,
                y,
                x + width,
                y + radius,
                x + width,
                y + height - radius,
                x + width,
                y + height,
                x + width - radius,
                y + height,
                x + radius,
                y + height,
                x,
                y + height,
                x,
                y + height - radius,
                x,
                y + radius,
                x,
                y,
            ]
            box = self.create_polygon(
                points,
                smooth=True,
                splinesteps=12,
                width=2,
                fill=IDLE_FILL,
                outline=IDLE_BORDER,
                tags=(key, "keycap"),
            )
            letter = self.create_text(
                x + width / 2,
                y + 29,
                text=key.upper(),
                font=("Noto Sans KR", -32, "bold"),
                fill=IDLE_TEXT,
                tags=(key, "key-letter"),
            )
            caption = self.create_text(
                x + width / 2,
                y + 56,
                text=title,
                font=("Noto Sans KR", -11),
                fill=IDLE_TEXT,
                tags=(key,),
            )
            self._items[key] = box, letter, caption
        # 실제 키 입력만 표시한다. 이 그림을 누르는 동작이 모터 명령으로 이어지지 않는다.
        self.bind("<Button-1>", lambda _e: self.focus_set())

    def set_scale(self, value):
        if abs(value - self._scale) < 0.001:
            return
        factor = value / self._scale
        self.scale("all", 0, 0, factor, factor)
        self._scale = value
        self.configure(
            width=round((76 if self.fine else 224) * value),
            height=round((82 if self.fine else 162) * value),
        )
        for box, letter, caption in self._items.values():
            self.itemconfigure(box, width=max(1, value))
            self.itemconfigure(letter, font=("Noto Sans KR", -round(32 * value), "bold"))
            self.itemconfigure(caption, font=("Noto Sans KR", -round(11 * value)))

    def compact(self, compact):
        self.set_scale(0.85 if compact else 1)

    def show_pressed(self, keys):
        """중복 키 이벤트가 있어도 현재 눌러 둔 키만 강조한다."""
        keys = frozenset(keys)
        if keys == self._pressed:
            return
        self._pressed = keys
        for key, (box, letter, caption) in self._items.items():
            down = key in keys
            self.itemconfigure(
                box, fill=DOWN_FILL if down else IDLE_FILL, outline=DOWN_BORDER if down else IDLE_BORDER
            )
            self.itemconfigure(letter, fill=DOWN_TEXT if down else IDLE_TEXT)
            self.itemconfigure(caption, fill=DOWN_TEXT if down else IDLE_TEXT)
