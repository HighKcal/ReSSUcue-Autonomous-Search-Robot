"""주행 판단과 화면 설명을 분리한다. 아래 함수는 차에 명령을 보내지 않는다."""

from .core.client import REQUIRED_CAPABILITY_VERSION

FIRMWARE = f"UC3M/{REQUIRED_CAPABILITY_VERSION}"

# PC가 길을 어떻게 선택하는지와 Uno에서 바퀴가 움직이는 상태를 구분해 표시한다.
PHASES = {
    "READY": "탐색 시작 대기",
    "CRUISE": "앞으로 이동하며 옆길 확인",
    "MEASURE": "옆길의 입구와 끝 측정",
    "WAIT_PLANNED_STOP": "계획 정지와 바퀴 정착 대기",
    "WAIT_GEOMETRY_STOP": "갈림길 위치가 불확실해 정지·정착 대기",
    "REVERSE_ALIGN": "측면 관측을 바탕으로 후진 정렬",
    "FRONT_OBSERVE": "정지 후 앞면과 양옆 다시 확인",
    "FRONT_ALIGN": "앞벽과 옆길에 맞춰 회전 위치 정렬",
    "TURN": "선택한 출구로 회전",
    "ENTRY": "선택한 통로 진입",
    "RETURN_TURN": "가장 최근 갈림길로 돌아설 차례",
    "RETURN_DISTANCE": "저장된 갈림길로 복귀",
    "RETURN_ALIGN": "복귀한 갈림길에서 위치 정렬",
    "CANCELLED": "취소됨. 새 입력 대기",
    "REBOOT_FROZEN": "Uno 재부팅. 이전 동작 재실행 금지",
    "EXHAUSTED": "기록된 미탐색 출구 소진",
    "UNRESOLVED": "판단 보류. 활동 기록 확인",
}


def firmware_state(client):
    """같은 부팅에서 식별한 펌웨어만 인정한다. 이전 보드의 정보를 이어 쓰지 않는다."""
    board = client.capability
    if not board or board.boot != client.boot or not client.connected:
        return None
    return f"{board.name}/{board.version}"


def navigation_detail(nav, client, stale):
    """정지 상태에서도 대기 이유가 보이도록 한다."""
    if stale:
        return "새 상태 보고 대기"
    if not client.motion_capable:
        current = firmware_state(client) or "식별 대기"
        return f"주행 잠금. {current} 연결 확인 중. {FIRMWARE} 필요"
    phase = nav["phase"]
    label = PHASES.get(phase, phase)
    reason = nav.get("reason") or client.hold_reason
    if reason and phase in {"REBOOT_FROZEN", "UNRESOLVED"}:
        return f"{label}  {reason}"
    return label


def stopped_label(snapshot, manual):
    """정지해 있는 차가 센서를 기다리는지, 사용자 명령을 기다리는지 보여준다."""
    if snapshot.get("motion_capable") is False:
        return "주행 잠금", f"Uno {FIRMWARE} 필요"
    if manual:
        return "정지", "새 키 입력 대기"
    nav = snapshot.get("navigation") or {}
    phase = nav.get("phase", "READY")
    if phase == "FRONT_OBSERVE":
        return "앞벽 도착", "정착 후 세 방향 관측 대기"
    if phase in {"REBOOT_FROZEN", "UNRESOLVED", "EXHAUSTED", "CANCELLED"}:
        return "정지", PHASES[phase]
    return "정지", PHASES.get(phase, "탐색 시작 대기")
