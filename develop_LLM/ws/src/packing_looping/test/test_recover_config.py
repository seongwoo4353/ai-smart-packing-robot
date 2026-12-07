"""LLM 복구 설정 읽기 · 키 찾기 (docs/2026-12-03-LLM복구-설계.md 7장)."""
from packing_looping.llm.recover import load_openai_key, recover_config_from


def test_config_from_yaml_and_unknown_key_warns():
    warns = []
    c = recover_config_from({"timeout_s": 5, "model": "m", "set_aside_xy": [], "bogus": 1}, True, False, warns.append)
    assert c.enabled and not c.llm and c.timeout_s == 5.0 and c.model == "m"
    assert any("bogus" in w for w in warns) and not any("set_aside_xy" in w for w in warns)


def test_config_from_none_is_default():
    c = recover_config_from(None, False, False, lambda w: None)
    assert not c.enabled and c.max_per_item == 2


def test_openai_key_from_package_env(tmp_path, monkeypatch):
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    (tmp_path / "package.xml").write_text("<package/>")
    (tmp_path / "resource").mkdir()
    (tmp_path / "resource" / ".env").write_text("MONGO_URI=x\nOPENAI_API_KEY='k'\n")
    assert load_openai_key(tmp_path) == "k"
    monkeypatch.setenv("OPENAI_API_KEY", "e")
    assert load_openai_key(tmp_path) == "e"
