"""Pi 폴더 복사만으로 도움말·모듈을 실행하며 외부 원본을 읽지 않는지 확인한다."""

import contextlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

# 이 파일만 실행해도 옆 폴더에 있는 제출용 Pi 코드를 읽는다.
CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
from pi import bridge


class StandaloneTests(unittest.TestCase):
    def test_copied_pi_folder_import_and_help_without_device_packages(self):
        submission = CODE
        # 시험 중 생성물도 이 시험 폴더 안에만 만들고 종료 때 제거한다.
        with tempfile.TemporaryDirectory(prefix="standalone-", dir=Path(__file__).parent) as directory:
            copied = Path(directory) / "pi"
            shutil.copytree(submission / "pi", copied, ignore=shutil.ignore_patterns("__pycache__"))
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONPATH="", PYTHONUTF8="1")
            script = ("import sys; import bridge, pi_stream, stream_protocol; "
                      "assert 'serial' not in sys.modules; "
                      "assert 'picamera2' not in sys.modules; "
                      "assert 'PIL' not in sys.modules; "
                      "print('standalone imports: OK')")
            result = subprocess.run([sys.executable, "-B", "-c", script], cwd=copied,
                                    env=env, capture_output=True, text=True, encoding="utf-8", timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("standalone imports: OK", result.stdout)
            for name in ("bridge.py", "pi_stream.py"):
                result = subprocess.run([sys.executable, "-B", name, "--help"], cwd=copied,
                                        env=env, capture_output=True, text=True, encoding="utf-8", timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage:", result.stdout)

    def test_duplicate_listener_failure_does_not_open_usb(self):
        factory = Mock()
        fake_serial = types.SimpleNamespace(Serial=factory, SerialException=OSError)
        with patch.dict(sys.modules, {"serial": fake_serial}), \
             patch.object(bridge, "make_listener", side_effect=OSError("already in use")), \
             patch.object(bridge.signal, "signal"), contextlib.redirect_stdout(io.StringIO()):
            result = bridge.main(["--serial", "/dev/mock"])
        self.assertEqual(result, 1)
        factory.assert_not_called()


if __name__ == "__main__":
    unittest.main()
