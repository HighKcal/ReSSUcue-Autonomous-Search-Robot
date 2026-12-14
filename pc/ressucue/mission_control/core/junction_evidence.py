"""좌우 옆길이 같은 분기를 가리키는지 관측 범위를 대조한다."""


def compare_openings(detectors, settings):
    """좌우 센서의 취득 시점 차이를 고려해 두 입구가 하나의 교차로인지 확인한다."""
    openings = {
        ch: detector.data["opening"]
        for ch, detector in detectors.items()
        if detector.data.get("opening")
    }
    if len(openings) < 2:
        return dict(status="SINGLE", channels=list(openings))
    error = settings["distance_error_fraction"]
    quantum = settings["encoder_quantization_mm"]
    offset = settings["sensor_offset_mm"]
    entries, interiors = {}, {}
    for channel, opening in openings.items():
        before, first, last = (opening[key] for key in ("before", "first", "last"))
        entries[channel] = [
            before - abs(before) * error - quantum + offset,
            first + abs(first) * error + quantum + offset,
        ]
        interiors[channel] = [
            first + abs(first) * error + quantum + offset,
            last - abs(last) * error - quantum + offset,
        ]
    # 좌우 센서의 입구 범위가 겹쳐야 같은 전후 위치의 분기로 묶을 수 있다.
    # 동시에 넓은 값이 나왔다는 사실만으로는 하나의 + 교차로가 되지 않는다.
    entry_overlap = [max(row[0] for row in entries.values()), min(row[1] for row in entries.values())]
    shared_open = [max(row[0] for row in interiors.values()), min(row[1] for row in interiors.values())]
    evidence = dict(
        channels=list(openings),
        entry_ranges=entries,
        observed_open_ranges=interiors,
        entry_overlap=entry_overlap,
        shared_open_range=shared_open,
        physical_geometry_verified=False,
    )
    if entry_overlap[0] > entry_overlap[1]:
        return dict(
            status="CONFLICT",
            reason="side entry ranges identify different junction positions",
            **evidence,
        )
    if shared_open[0] <= shared_open[1]:
        return dict(status="PAIRED", **evidence)
    if all(opening["closed"] for opening in openings.values()):
        return dict(
            status="CONFLICT", reason="side openings have no common observed open interval", **evidence
        )
    # 좌우 취득 시점이 교대하므로 아직 짧게 관측한 쪽의 다음 표본을 기다린다.
    return dict(
        status="WAIT",
        reason="waiting for shared open interval from alternating side observations",
        **evidence,
    )
