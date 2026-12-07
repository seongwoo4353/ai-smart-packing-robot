"""시스템 점검 판정 (ROS 없이 테스트할 수 있는 순수 함수 · 상태).

level
  ok    : 정상
  warn  : 동작은 되지만 주의 (느림 등), 또는 필수가 아닌 항목이 실패
  error : 필수 항목 실패 → ready 아님
"""
import os
import threading
import time

LEVELS = ("ok", "warn", "error")


def make_check(key, label, ok, detail="", hint="", required=True, warn=False):
    """점검 결과 1개. 필수가 아닌 항목의 실패는 warn 으로 낮춘다."""
    if ok and not warn:
        level = "ok"
    elif ok and warn:
        level = "warn"
    else:
        level = "error" if required else "warn"
    return {"key": key, "label": label, "level": level, "required": bool(required),
            "detail": detail, "hint": "" if level == "ok" else hint}


def missing_names(found, wanted):
    """wanted 중 found 에 없는 이름 목록 (앞의 '/' 는 맞춰서 비교)."""
    norm = {"/" + n.lstrip("/") for n in found}
    return [w for w in wanted if "/" + w.lstrip("/") not in norm]


def check_names(key, label, found, wanted, what, hint, required=True):
    if not wanted:
        return make_check(key, label, True, f"점검할 {what} 없음 (파라미터 비어 있음)", required=required)
    miss = missing_names(found, wanted)
    if miss:
        return make_check(key, label, False, f"{what} 없음: {', '.join(miss)}", hint, required)
    return make_check(key, label, True, f"{what} {len(wanted)}개 모두 있음", required=required)


def check_rate(key, label, hz, min_hz, topic, hint, required=True, extra=""):
    if hz is None:
        return make_check(key, label, False, f"{topic} 토픽 없음", hint, required)
    if hz <= 0:
        return make_check(key, label, False, f"{topic} 0 Hz (메시지가 안 들어옴)", hint, required)
    detail = f"{hz:.0f} Hz" + (f" · {extra}" if extra else "")
    if hz < min_hz:
        return make_check(key, label, True, f"{detail} (기준 {min_hz:.0f} Hz 미만)",
                          f"{topic} 이 느림: 부하 · USB 연결 확인", required, warn=True)
    return make_check(key, label, True, detail, required=required)


def env_key_present(env_name, env_files=()):
    """API 키가 있는지만 본다. 키 값은 읽어서 돌려주지 않는다."""
    if os.environ.get(env_name):
        return True, "환경변수"
    for path in env_files:
        try:
            with open(path, encoding="utf-8") as f:
                for line in f:
                    k, sep, v = line.strip().partition("=")
                    if sep and k.strip() == env_name and v.strip().strip("\"'"):
                        return True, os.path.basename(os.path.dirname(os.path.dirname(path))) + "/resource/.env"
        except OSError:
            continue
    return False, ""


def compute_ready(checks, confirms):
    """ready = error 없음 + 사람 확인 모두 체크. reasons = 안 되는 이유 (화면 표시용)."""
    reasons = [f"{c['label']}: {c['detail']}" for c in checks if c["level"] == "error"]
    reasons += [f"사람 확인 안 됨: {c['label']}" for c in confirms if not c["checked"]]
    return not reasons, reasons


class ConfirmState:
    """사람 확인 체크 상태. 주문 하나가 끝나거나 error 가 생기면 reset."""

    def __init__(self, keys, labels):
        self.lock = threading.Lock()
        self.set_items(keys, labels)

    def set_items(self, keys, labels):
        labels = list(labels) + list(keys)[len(labels):]
        with self.lock:
            old = getattr(self, "items", {})
            self.items = {k: {"key": k, "label": lab, "checked": old.get(k, {}).get("checked", False),
                              "at": old.get(k, {}).get("at")}
                          for k, lab in zip(keys, labels)}

    def set(self, key, checked):
        with self.lock:
            if key not in self.items:
                return False
            self.items[key]["checked"] = bool(checked)
            self.items[key]["at"] = time.strftime("%H:%M:%S") if checked else None
            return True

    def reset(self):
        with self.lock:
            changed = any(i["checked"] for i in self.items.values())
            for i in self.items.values():
                i["checked"], i["at"] = False, None
            return changed

    def as_list(self):
        with self.lock:
            return [dict(i) for i in self.items.values()]


class RateCounter:
    """토픽 메시지 수 → 주기(Hz)."""

    def __init__(self):
        self.count = 0
        self.t0 = time.monotonic()
        self.lock = threading.Lock()

    def tick(self):
        with self.lock:
            self.count += 1

    def take_hz(self):
        with self.lock:
            now = time.monotonic()
            dt = max(now - self.t0, 1e-3)
            hz = self.count / dt
            self.count, self.t0 = 0, now
            return hz
