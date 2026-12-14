"""카메라 없이 PC 안에서 움직이는 무늬를 JPEG로 보내 영상 경로를 시험한다."""

import io
import threading
import time

from pi import pi_stream


class SimulatedSource:
    def __init__(self, output, width, height, fps, quality):
        self.output = output
        self.width, self.height = width, height
        self.fps, self.quality = fps, quality
        self.stop = threading.Event()
        self.thread = None

    def start(self):
        from PIL import Image, ImageDraw

        def produce():
            index = 0
            due = time.monotonic()
            try:
                while not self.stop.is_set():
                    image = Image.new("RGB", (self.width, self.height), (24, 35, 55))
                    draw = ImageDraw.Draw(image)
                    x = (index * 7) % max(1, self.width - 12)
                    draw.rectangle((x, 2, min(x + 10, self.width - 1),
                                    self.height - 3), fill=(240, 170, 35))
                    draw.text((4, 4), "SIMULATED " + str(index), fill="white")
                    buffer = io.BytesIO()
                    image.save(buffer, format="JPEG", quality=self.quality)
                    self.output.write(buffer.getvalue())
                    index += 1
                    due += 1 / self.fps
                    # 느린 인코딩 뒤 밀린 프레임을 몰아서 생성하지 않는다.
                    now = time.monotonic()
                    if due < now:
                        due = now
                    self.stop.wait(max(0, due - now))
            except Exception as exc:
                self.output.fail("synthetic producer failed: " + str(exc))

        self.thread = threading.Thread(target=produce, name="synthetic-jpeg")
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join()


def main(argv=None):
    """실제 송신기의 전송과 종료 처리를 그대로 사용하고 영상 공급원만 바꾼다."""
    return pi_stream.main(["--bind", "127.0.0.1", *(argv or [])],
                          source_class=SimulatedSource, source_name="SIMULATED")
