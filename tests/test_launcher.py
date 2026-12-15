"""Exercise Windows setup without installing packages, opening X-Plane or copying text."""

import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest


@pytest.fixture
def launcher(tmp_path, monkeypatch):
    script = Path(__file__).resolve().parents[1] / "launcher.py"
    spec = importlib.util.spec_from_file_location("launcher", script)
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    local = tmp_path / "Test Project" / ".local"
    local.mkdir(parents=True)
    for name in ("LOCAL", "ENV", "PYTHON", "STAMP", "CONFIG", "RUNNER"):
        monkeypatch.setattr(app, name, tmp_path / "Test Project" / getattr(app, name).relative_to(app.ROOT))
    folder = tmp_path / "X-Plane 12"
    folder.mkdir()
    (folder / "X-Plane.exe").touch()
    monkeypatch.setenv("XPLANE_PATH", str(folder))
    monkeypatch.setenv("LOCALAPPDATA", str(tmp_path))
    (tmp_path / "x-plane_install_12.txt").write_text(
        f'"{folder}"\n{folder}\n{tmp_path / "missing"}\n', encoding="utf-8-sig"
    )
    monkeypatch.setattr(app, "install", Mock())
    monkeypatch.setattr(app, "run", Mock())
    monkeypatch.setattr(app.subprocess, "run", Mock())
    return app


def test_setup_deduplicates_and_validates_before_writing(launcher, tmp_path):
    folder = tmp_path / "X-Plane 12"
    assert launcher.installations() == [folder]
    assert launcher.defaults()[1] == str(folder)
    with pytest.raises(ValueError):
        launcher.setup(str(tmp_path), "TEST", "09", print)
    launcher.install.assert_not_called()
    launcher.run.side_effect = RuntimeError("missing runway")
    with pytest.raises(RuntimeError, match="missing runway"):
        launcher.setup(str(folder), "TEST", "09", print)
    assert not launcher.CONFIG.exists() and not launcher.RUNNER.exists()


def test_console_copies_both_profiles(launcher, tmp_path, monkeypatch):
    answers = iter(["", " kind ", " 05l ", "1", "2", "q"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
    launcher.console()
    folder = str(tmp_path / "X-Plane 12")
    assert launcher.defaults()[1:] == (folder, "KIND", "05L")
    copies = launcher.subprocess.run.call_args_list
    assert len(copies) == 2
    for call, path, mode in zip(copies, (launcher.CONFIG, launcher.RUNNER),
                                ("--observe-after-actions", "--latest-observations")):
        assert call.args[0] == ["clip.exe"]
        copied = json.loads(call.kwargs["input"].decode("utf-16le"))
        assert copied == json.loads(path.read_text(encoding="utf8"))
        server = copied["mcpServers"]["xplane-pilot"]
        assert server["command"] == str(launcher.PYTHON)
        assert server["args"] == [
            "-I", "-m", "xplane_pilot_mcp", "--xplane", folder, "--navigation-airport", "KIND",
            "--navigation-runway", "05L", "--shared-flight-data", mode,
        ]
