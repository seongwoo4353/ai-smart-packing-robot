"""ROS 없이: python3 -m pytest ws/src/system_check/test"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from system_check.checks import (ConfirmState, check_names, check_rate, compute_ready,  # noqa: E402
                                 env_key_present, make_check, missing_names)


def test_required_failure_is_error_optional_is_warn():
    assert make_check("a", "A", False, required=True)["level"] == "error"
    assert make_check("a", "A", False, required=False)["level"] == "warn"
    assert make_check("a", "A", True)["level"] == "ok"
    assert make_check("a", "A", True, hint="h")["hint"] == ""


def test_missing_names_ignores_leading_slash():
    assert missing_names({"/db/box", "planner"}, ["db/box", "/planner", "/x"]) == ["/x"]


def test_check_names():
    c = check_names("db", "DB", {"/db/box"}, ["/db/box", "/db/save_run"], "서비스", "hint")
    assert c["level"] == "error" and "/db/save_run" in c["detail"] and c["hint"] == "hint"
    assert check_names("db", "DB", set(), [], "서비스", "")["level"] == "ok"


def test_check_rate():
    assert check_rate("c", "C", None, 10, "/t", "h")["level"] == "error"
    assert check_rate("c", "C", 0.0, 10, "/t", "h")["level"] == "error"
    assert check_rate("c", "C", 5.0, 10, "/t", "h")["level"] == "warn"
    ok = check_rate("c", "C", 30.0, 10, "/t", "h", extra="1280x720")
    assert ok["level"] == "ok" and "1280x720" in ok["detail"]


def test_ready_needs_no_error_and_all_confirms():
    checks = [make_check("a", "A", True), make_check("b", "B", False, required=False)]
    cs = ConfirmState(["x", "y"], ["X", "Y"])
    ready, reasons = compute_ready(checks, cs.as_list())
    assert not ready and len(reasons) == 2
    cs.set("x", True)
    cs.set("y", True)
    assert compute_ready(checks, cs.as_list())[0]
    checks.append(make_check("c", "C", False))
    assert not compute_ready(checks, cs.as_list())[0]


def test_confirm_reset_and_keep_on_relabel():
    cs = ConfirmState(["x"], ["X"])
    assert not cs.set("nope", True)
    cs.set("x", True)
    cs.set_items(["x", "z"], ["X2"])          # 라벨이 모자라면 key 로
    items = {i["key"]: i for i in cs.as_list()}
    assert items["x"]["checked"] and items["x"]["label"] == "X2" and items["z"]["label"] == "z"
    assert cs.reset() and not cs.reset()


def test_env_key_present_never_returns_value(tmp_path, monkeypatch):
    monkeypatch.delenv("FAKE_KEY", raising=False)
    env = tmp_path / "voice_processing" / "resource" / ".env"
    env.parent.mkdir(parents=True)
    env.write_text('FAKE_KEY="sk-secret"\n')
    ok, where = env_key_present("FAKE_KEY", [str(env)])
    assert ok and "sk-secret" not in where
    env.write_text("FAKE_KEY=\n")
    assert not env_key_present("FAKE_KEY", [str(env)])[0]
