"""명령 → 실행 단계 (ROS 없이 테스트할 수 있게 분리)."""

ACTIVE_STATUS = {1, 2, 3}   # action_msgs/GoalStatus ACCEPTED, EXECUTING, CANCELING

STEPS = {
    "stop": ["move_stop", "cancel_pack"],
    "cancel": ["cancel_pack"],
    "home": ["set_auto", "move_home"],
    "teach": ["move_stop", "wait", "set_manual"],
}


def plan_command(cmd, packing, refuse_home_while_packing=True):
    """(단계 목록, 거부 이유 또는 None)."""
    if cmd not in STEPS:
        return [], f"모르는 명령: {cmd}"
    if cmd == "home" and packing and refuse_home_while_packing:
        return [], "적재 중이라 홈으로 가지 않습니다. 먼저 '멈춰' 라고 말해 주세요."
    if cmd == "teach" and packing:
        return ["move_stop", "cancel_pack", "wait", "set_manual"], None   # 적재를 멈추고 교시로
    return list(STEPS[cmd]), None
