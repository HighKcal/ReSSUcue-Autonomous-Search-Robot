"""화면 시험의 경로와 초음파 표본이다. 실제 탐색기나 모터로 보내지 않는다."""


def demo_map():
    """--demo 화면만 위한 합성 지도. 실제 탐색기에 순서나 좌표를 전달하지 않는다."""
    path = [[i * 20, 0] for i in range(31)] + [[600 - i * 20, 0] for i in range(1, 15)]
    walls = [[i * 35, side, name] for i in range(18) for side, name in ((180, "left"), (-180, "right"))]
    walls += [[780, -180 + i * 30, "front"] for i in range(13)]
    return {
        "pose": {"x_mm": 320, "y_mm": 0, "heading_deg": 180, "valid": True, "epoch": 0},
        "path": path,
        "walls": walls,
        "rays": [],
        "travelled_mm": 880,
        "pins": [
            {
                "x_mm": 600,
                "y_mm": 0,
                "estimated": True,
                "meaning": "vehicle_position_at_confirmed_target_turn",
                "demo": True,
            }
        ],
        "discovery_status": "DEMO · 목표 확인 후 180° 회전 위치 핀 · 목표물 좌표가 아닙니다",
        "ranges": {
            n: {"valid": True, "mm": v} for n, v in (("front", 450), ("left", 180), ("right", 175))
        },
        "warning": "DEMO · 화면 확인용 합성 지도입니다. 실제 장비 관측이 아닙니다.",
    }
