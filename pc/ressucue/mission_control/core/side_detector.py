"""측면 초음파의 연속 관측 판정. 경로 선택이나 모터 명령은 하지 않는다."""

from copy import deepcopy


class SideDetector:
    """한쪽 초음파의 벽→열린 구간→벽 순서를 관측한다.

    같은 조회 응답은 새 표본이 아니다. 실제 취득 순번과 Uno 시각이
    연속인 유효 표본만 확인 횟수에 넣는다. 결측은 출구가 아니다.
    """

    def __init__(self, settings, state=None, *, continuity_ms=None):
        self.settings = settings
        # 관측이 연속인지 확인하는 시간이며 모터 동작의 전체 수명을 제한하지 않는다.
        self.continuity_ms = (
            settings.get("range_age_ms", 1000) if continuity_ms is None else continuity_ms
        )
        self.data = (
            deepcopy(state)
            if state
            else dict(
                seq=None,
                fingerprint=None,
                previous=None,
                candidate=None,
                opening=None,
                closing=[],
                gap=False,
            )
        )

    @staticmethod
    def _near(first, second, limit):
        distance = (first - second) & 0xFFFFFFFF
        return min(distance, (-distance) & 0xFFFFFFFF) <= limit

    def _break_continuity(self):
        # 확인한 옆길은 관측 공백이 생겨도 남긴다. 아직 확인하지 못한 관측은
        # 공백 이전의 벽 값을 새 급등의 기준 벽으로 이어 붙이지 않는다.
        self.data.update(candidate=None, previous=None, closing=[], gap=True)

    def feed(self, sample, position, *, current_ms=None):
        """한쪽 벽과의 거리 변화가 연속되는지 보고 입구와 끝을 따로 확정한다."""
        d, cfg = self.data, self.settings
        fingerprint = [sample.ms, sample.mm, sample.left, sample.right]
        if sample.anchor_id is not None:
            fingerprint += [sample.anchor_id, sample.forward_epoch, sample.net_left, sample.net_right]
        if d["seq"] is not None:
            delta = (sample.seq - d["seq"]) & 0xFFFF
            previous_ms = d["fingerprint"][0]
            elapsed = (sample.ms - previous_ms) & 0xFFFFFFFF
            if delta == 0 and elapsed == 0:
                if d["fingerprint"] != fingerprint:
                    self._break_continuity()
                return None
            # 취득 순번만으로는 PC 연결이 오래 끊긴 뒤의 표본 순서를 알 수 없다.
            # 취득 시각으로 순서를 다시 잡고, 장치 시계의 절반 이상이 지난 경우에는
            # 최근 상태 보고의 기준 시각도 함께 사용해 새 관측 흐름을 확인한다.
            current_proves_recovery = (
                current_ms is not None
                and self._near(current_ms, sample.ms, self.continuity_ms)
                and not self._near(current_ms, previous_ms, self.continuity_ms)
            )
            if elapsed == 0:
                self._break_continuity()
                return None
            if elapsed >= 0x80000000 and not current_proves_recovery:
                return None
            if delta != 1 or elapsed > self.continuity_ms:
                self._break_continuity()
        d["seq"], d["fingerprint"] = sample.seq, fingerprint
        if sample.mm <= 0:
            self._break_continuity()
            return None
        row = dict(mm=sample.mm, x=position, seq=sample.seq)
        opening = d["opening"]
        if opening and not opening["closed"]:
            # 반대쪽 벽의 상태를 조건으로 묶지 않고 연속된 유효 감소로 옆길 끝을 확인한다.
            level = min(opening["levels"])
            closing = sample.mm < opening["baseline"] + cfg["opening_rise_mm"] or (
                sample.mm <= level - cfg["opening_rise_mm"]
                and sample.mm <= (level + opening["baseline"]) / 2
            )
            if closing:
                if d["closing"] and abs(sample.mm - d["closing"][0]["mm"]) >= cfg["opening_rise_mm"]:
                    d["closing"] = []
                d["closing"].append(row)
                if len(d["closing"]) >= cfg["closing_samples"]:
                    opening["after"] = d["closing"][0]["x"]
                    opening["closed"] = True
                    d["previous"] = row
                    return "closed"
            else:
                for old in d["closing"]:
                    opening["last"] = old["x"]
                    opening["levels"].append(old["mm"])
                d["closing"] = []
                opening["last"] = position
                opening["levels"].append(sample.mm)
                opening["levels"] = opening["levels"][-3:]
            return None
        if opening and opening["closed"]:
            return None  # 한 번 지나가는 구간에서 한 옆길을 관측하고, 다음 구간은 탐색기가 초기화한다.
        candidate = d["candidate"]
        if candidate:
            if sample.mm >= candidate["baseline"] + cfg["opening_rise_mm"]:
                candidate["rows"].append(row)
                if len(candidate["rows"]) >= cfg["opening_samples"]:
                    d["opening"] = dict(
                        before=candidate["before"],
                        first=candidate["rows"][0]["x"],
                        last=position,
                        after=None,
                        closed=False,
                        baseline=candidate["baseline"],
                        levels=[r["mm"] for r in candidate["rows"]],
                    )
                    d["candidate"] = None
                    return "opened"
                return None
            d["candidate"] = None
        old = d["previous"]
        if old and sample.mm - old["mm"] >= cfg["opening_rise_mm"]:
            d["candidate"] = dict(baseline=old["mm"], before=old["x"], rows=[row])
        d["previous"] = row
        return None
