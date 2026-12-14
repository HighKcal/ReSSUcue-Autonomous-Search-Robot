"""SQLite 명령·탐색 장부. 읽어 온 기록만으로 새 이동을 허가하지 않는다."""

import json
import sqlite3
from dataclasses import asdict


class Store:
    """한 PC 제어 작업자만 소유하는 SQLite 기록이다. 명령, 분기 상태와 통신 복구 정보를 구분한다."""

    def __init__(self, path):
        self.db = sqlite3.connect(str(path))
        self.db.row_factory = sqlite3.Row
        self.db.execute("PRAGMA synchronous=FULL")
        self.db.executescript("""
            CREATE TABLE IF NOT EXISTS commands (
                id INTEGER PRIMARY KEY, boot INTEGER NOT NULL,
                mode TEXT NOT NULL, value INTEGER NOT NULL,
                context TEXT NOT NULL, state TEXT NOT NULL,
                last_status TEXT);
            CREATE TABLE IF NOT EXISTS navigation (
                singleton INTEGER PRIMARY KEY CHECK(singleton=1), state TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS transport (
                singleton INTEGER PRIMARY KEY CHECK(singleton=1), state TEXT NOT NULL);
        """)
        self.db.commit()

    def reserve_command(self, boot, mode, value, context=None, minimum_id=0):
        """장치가 이미 처리한 번호보다 큰 번호를 할당하고 이동 목표와 함께 기록한다."""
        if type(boot) is not int or not 0 < boot <= 0xFFFFFFFF:
            raise ValueError("known uint32 boot required")
        if type(minimum_id) is not int or not 0 <= minimum_id <= 0xFFFFFFFF:
            raise ValueError("invalid minimum command id")
        if mode not in ("W", "D", "T", "A", "J") or type(value) is not int:
            raise ValueError("invalid motion")
        if (
            (mode == "W" and value != 0)
            or (mode == "J" and value not in (-1, 1))
            or (mode == "D" and not 0 < abs(value) <= 1000000)
            or (mode == "A" and not -1000000 <= value <= -1)
            or (mode == "T" and not 0 < abs(value) <= 36000)
        ):
            raise ValueError("invalid motion value")
        encoded = json.dumps(context or {}, sort_keys=True)
        try:
            self.db.execute("BEGIN IMMEDIATE")
            # 명령 번호를 부팅 사이에도 계속 증가시켜 번호만으로 장부를 찾을 수 있게 한다.
            last = max(self.db.execute("SELECT MAX(id) FROM commands").fetchone()[0] or 0, minimum_id)
            if last >= 0xFFFFFFFF:
                raise ValueError("command id space exhausted")
            identity = last + 1
            self.db.execute(
                "INSERT INTO commands VALUES(?,?,?,?,?,?,NULL)",
                (identity, boot, mode, value, encoded, "RESERVED"),
            )
            self.db.commit()
            return identity
        except BaseException:
            self.db.rollback()
            raise

    @staticmethod
    def _row(row):
        if row is None:
            return None
        result = dict(row)
        for name in ("context", "last_status"):
            result[name] = json.loads(result[name]) if result[name] is not None else None
        return result

    def get_command(self, id):
        return self._row(self.db.execute("SELECT * FROM commands WHERE id=?", (id,)).fetchone())

    def last_command(self):
        return self._row(self.db.execute("SELECT * FROM commands ORDER BY id DESC LIMIT 1").fetchone())

    def update_command(self, status):
        """같은 부팅과 명령 번호의 결과만 갱신한다. 완료를 과거 진행 상태로 되돌리지 않는다."""
        row = self.get_command(status.id)
        if row is None or row["boot"] != status.boot:
            return
        # 늦게 도착한 실행 중 상태로 이미 저장한 완료 결과를 되돌리지 않는다.
        if row["state"] == "DONE":
            return
        states = {0: "IDLE", 1: "RUNNING", 2: "PAUSED", 3: "SETTLING", 4: "DONE"}
        with self.db:
            self.db.execute(
                "UPDATE commands SET state=?,last_status=? WHERE id=?",
                (states[status.phase], json.dumps(asdict(status), sort_keys=True), status.id),
            )

    def save_navigation(self, state):
        encoded = json.dumps(state, sort_keys=True, allow_nan=False)
        with self.db:
            self.db.execute(
                "INSERT INTO navigation VALUES(1,?) ON CONFLICT(singleton) "
                "DO UPDATE SET state=excluded.state",
                (encoded,),
            )

    def load_navigation(self):
        row = self.db.execute("SELECT state FROM navigation WHERE singleton=1").fetchone()
        return json.loads(row[0]) if row else None

    def save_transport(self, state):
        with self.db:
            self.db.execute(
                "INSERT INTO transport VALUES(1,?) ON CONFLICT(singleton) "
                "DO UPDATE SET state=excluded.state",
                (json.dumps(state, sort_keys=True, allow_nan=False),),
            )

    def load_transport(self):
        row = self.db.execute("SELECT state FROM transport WHERE singleton=1").fetchone()
        return json.loads(row[0]) if row else None

    def close(self):
        self.db.close()
