"""현재 폴더명이나 실행한 작업 디렉터리에 기대지 않고 자원을 찾는다."""

from pathlib import Path

# pc/ressucue/project_paths.py
PROJECT_ROOT = Path(__file__).resolve().parents[2]
