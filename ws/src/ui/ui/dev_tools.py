"""개발자 모드 도우미: 다른 노드의 ROS 파라미터 읽기 · 쓰기, 로봇 멈춤 (웹 UI 에서 씀).

파라미터는 각 노드가 기본으로 여는 서비스(<노드>/list_parameters · get_parameters · set_parameters)를 부른다.
= `ros2 param list / get / set` 과 같은 방법.
"""
import json
import threading

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters

T = ParameterType
TYPE_NAMES = {
    T.PARAMETER_BOOL: "bool", T.PARAMETER_INTEGER: "int", T.PARAMETER_DOUBLE: "double",
    T.PARAMETER_STRING: "string", T.PARAMETER_BYTE_ARRAY: "byte[]", T.PARAMETER_BOOL_ARRAY: "bool[]",
    T.PARAMETER_INTEGER_ARRAY: "int[]", T.PARAMETER_DOUBLE_ARRAY: "double[]",
    T.PARAMETER_STRING_ARRAY: "string[]", T.PARAMETER_NOT_SET: "unset",
}


def value_to_py(v):
    """ParameterValue → (타입 이름, 파이썬 값)."""
    t = v.type
    if t == T.PARAMETER_BOOL:
        return "bool", v.bool_value
    if t == T.PARAMETER_INTEGER:
        return "int", v.integer_value
    if t == T.PARAMETER_DOUBLE:
        return "double", v.double_value
    if t == T.PARAMETER_STRING:
        return "string", v.string_value
    if t == T.PARAMETER_BOOL_ARRAY:
        return "bool[]", list(v.bool_array_value)
    if t == T.PARAMETER_INTEGER_ARRAY:
        return "int[]", list(v.integer_array_value)
    if t == T.PARAMETER_DOUBLE_ARRAY:
        return "double[]", list(v.double_array_value)
    if t == T.PARAMETER_STRING_ARRAY:
        return "string[]", list(v.string_array_value)
    if t == T.PARAMETER_BYTE_ARRAY:
        return "byte[]", [int(b) if not isinstance(b, bytes) else b[0] for b in v.byte_array_value]
    return "unset", None


def text_to_value(type_name, text):
    """화면에서 받은 글자 → ParameterValue (지금 타입 그대로). 배열은 JSON 리스트로 받는다."""
    v = ParameterValue()
    text = text.strip()
    if type_name == "bool":
        low = text.lower()
        if low not in ("true", "false", "1", "0"):
            raise ValueError("bool 은 true / false")
        v.type, v.bool_value = T.PARAMETER_BOOL, low in ("true", "1")
    elif type_name == "int":
        v.type, v.integer_value = T.PARAMETER_INTEGER, int(text)
    elif type_name == "double":
        v.type, v.double_value = T.PARAMETER_DOUBLE, float(text)
    elif type_name == "string":
        v.type, v.string_value = T.PARAMETER_STRING, text
    elif type_name.endswith("[]"):
        arr = json.loads(text)
        if not isinstance(arr, list):
            raise ValueError('배열은 JSON 리스트로: 예 ["a", "b"] 또는 [1, 2]')
        if type_name == "string[]":
            v.type, v.string_array_value = T.PARAMETER_STRING_ARRAY, [str(x) for x in arr]
        elif type_name == "int[]":
            v.type, v.integer_array_value = T.PARAMETER_INTEGER_ARRAY, [int(x) for x in arr]
        elif type_name == "double[]":
            v.type, v.double_array_value = T.PARAMETER_DOUBLE_ARRAY, [float(x) for x in arr]
        elif type_name == "bool[]":
            v.type, v.bool_array_value = T.PARAMETER_BOOL_ARRAY, [bool(x) for x in arr]
        else:
            raise ValueError(f"{type_name} 은 화면에서 바꿀 수 없음")
    else:
        raise ValueError(f"{type_name} 은 화면에서 바꿀 수 없음")
    return v


class ParamClient:
    """노드 파라미터 서비스 호출 (FastAPI 스레드에서 부르고, 응답은 ROS executor 스레드가 받는다)."""

    def __init__(self, node, timeout=3.0):
        self.node = node
        self.timeout = timeout
        self.clients = {}
        self.lock = threading.Lock()

    def _client(self, srv_type, name):
        with self.lock:
            key = (srv_type, name)
            if key not in self.clients:
                self.clients[key] = self.node.create_client(srv_type, name)
            return self.clients[key]

    def _call(self, srv_type, name, req):
        cli = self._client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"서비스 없음: {name} (노드가 꺼졌거나 파라미터 서비스를 끈 노드)")
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(self.timeout):
            raise RuntimeError(f"응답 없음: {name}")
        return fut.result()

    def list(self, node_name):
        node_name = "/" + node_name.lstrip("/")
        names = list(self._call(ListParameters, f"{node_name}/list_parameters", ListParameters.Request()).result.names)
        names.sort()
        req = GetParameters.Request()
        req.names = names
        values = self._call(GetParameters, f"{node_name}/get_parameters", req).values
        out = []
        for n, v in zip(names, values):
            type_name, val = value_to_py(v)
            out.append({"name": n, "type": type_name, "value": val})
        return out

    def set(self, node_name, name, text):
        node_name = "/" + node_name.lstrip("/")
        current = {p["name"]: p for p in self.list(node_name)}
        if name not in current:
            raise ValueError(f"{node_name} 에 {name} 파라미터 없음")
        p = Parameter()
        p.name = name
        p.value = text_to_value(current[name]["type"], text)
        req = SetParameters.Request()
        req.parameters = [p]
        res = self._call(SetParameters, f"{node_name}/set_parameters", req).results[0]
        if not res.successful:
            raise ValueError(f"노드가 거부함: {res.reason or '이유 없음'}")
        return value_to_py(p.value)[1]


def robot_move_stop(node, robot_ns="dsr01", timeout=2.0):
    """두산 move_stop (DR_QSTOP). dsr_msgs2 가 없거나 bringup 이 없으면 (False, 이유)."""
    try:
        from dsr_msgs2.srv import MoveStop
    except ImportError:
        return False, "dsr_msgs2 없음 (~/cobot2_ws source 안 함)"
    name = f"/{robot_ns}/dsr_controller2/motion/move_stop"
    cli = node.create_client(MoveStop, name)
    try:
        if not cli.wait_for_service(timeout_sec=0.5):
            return False, f"{name} 없음 (로봇 bringup 안 됨)"
        req = MoveStop.Request()
        req.stop_mode = 1   # DR_QSTOP
        done = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            return False, "move_stop 응답 없음"
        return bool(fut.result().success), "로봇 멈춤 요청 보냄"
    finally:
        node.destroy_client(cli)
