import json

from windows_client.bridge import DEFAULT_SITE, platform_page
from windows_client.preferences import connection_defaults, preferences_path, save_connection


def test_existing_lan_user_and_new_install_keep_defaults(monkeypatch, tmp_path):
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    config = {"headset": "192.0.2.7"}
    assert connection_defaults(config) == ("lan", "192.0.2.7", DEFAULT_SITE)
    assert connection_defaults(None) == ("platform", "", DEFAULT_SITE)
    assert not preferences_path().exists()


def test_saved_platform_url_never_pins_headset_and_switches_back_to_lan(monkeypatch, tmp_path):
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    config = {"headset": "192.0.2.7"}
    site = "https://test.example/teleoperation"
    save_connection("platform", "192.0.2.18", site)
    assert connection_defaults(config) == ("platform", "", site)
    assert "headset" not in json.loads(preferences_path().read_text())
    preferences_path().write_text(json.dumps({"mode": "platform", "site": site, "headset": "192.0.2.99"}))
    assert connection_defaults(config) == ("platform", "", site)
    save_connection("lan", config["headset"], site)
    assert connection_defaults(config) == ("lan", "192.0.2.7", site)
    assert connection_defaults(None)[0] == "platform"
    assert set(json.loads(preferences_path().read_text())) == {"mode", "headset", "site"}


def test_damaged_preferences_do_not_break_original_lan(monkeypatch, tmp_path):
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    path = preferences_path()
    path.parent.mkdir()
    path.write_text("{")
    assert connection_defaults({"headset": "192.0.2.7"}) == ("lan", "192.0.2.7", DEFAULT_SITE)

def test_platform_url_accepts_origin_or_full_operator_page():
    assert platform_page("https://test.example:8443") == "https://test.example:8443/teleoperation"
    assert platform_page("https://test.example/") == "https://test.example/teleoperation"
    assert platform_page("https://test.example/branch/teleoperation") == "https://test.example/branch/teleoperation"
