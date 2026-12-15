"""File-only checks with synthetic scenery. Never require a running simulator."""

import importlib
import json
from pathlib import Path
import pkgutil

import pytest

import xplane_pilot_mcp
from xplane_pilot_mcp.aircraft import get_aircraft, normalize_aircraft_path
from xplane_pilot_mcp.check import check_files
from xplane_pilot_mcp.pilot_controls import PilotSession
from xplane_pilot_mcp.pilot_mcp import main


def test_distribution_modules_are_importable():
    for info in pkgutil.iter_modules(xplane_pilot_mcp.__path__):
        importlib.import_module("xplane_pilot_mcp." + info.name)


def test_local_files_and_destination(tmp_path):
    with pytest.raises(ValueError, match="Cessna"):
        check_files(tmp_path, "TEST", "09")
    acf = tmp_path / get_aircraft("c172").relative_path
    acf.parent.mkdir(parents=True)
    acf.touch()
    with pytest.raises(FileNotFoundError, match="apt.dat"):
        check_files(tmp_path, "TEST", "09")
    scene = tmp_path / "Global Scenery/Global Airports/Earth nav data/apt.dat"
    scene.parent.mkdir(parents=True)
    scene.write_text(
        "I\n1200 Version\n1 100 0 0 TEST Example Field\n"
        "100 45 1 0 0.25 1 1 0 09 40.0 -80.0 0 0 0 0 0 0 27 40.0 -79.97 0 0 0 0 0 0\n99\n",
        encoding="utf8",
    )
    check_files(tmp_path, "test", "09")
    with pytest.raises(ValueError, match="Runway"):
        check_files(tmp_path, "TEST", "18")


def test_reject_nonlocal_operator_and_invalid_aircraft(tmp_path):
    with pytest.raises(ValueError, match="loopback"):
        PilotSession(tmp_path, trial_start_url="http://example.invalid/unpause")
    with pytest.raises(ValueError, match="relative"):
        normalize_aircraft_path("../aircraft.acf")


def test_both_client_configs_parse_without_connecting(monkeypatch, tmp_path):
    # Stop at the async boundary, before opening network sockets or a camera.
    from xplane_pilot_mcp import pilot_mcp

    calls = []

    async def no_io(session, **options):
        calls.append((session, options))
        session.close()
        session.activity.close()
        session._archive.close()

    monkeypatch.setattr(pilot_mcp, "serve", no_io)
    for name in ("interactive", "streaming"):
        config = Path(__file__).resolve().parents[1] / "examples" / f"{name}.json"
        server = json.loads(config.read_text(encoding="utf8"))["mcpServers"]["xplane-pilot"]
        args = server["args"]
        assert args[:2] == ["-m", "xplane_pilot_mcp"]
        assert main([*args[2:], "--activity-state", str(tmp_path / "state.json"),
                     "--log-dir", str(tmp_path)]) == 0
    assert calls[0][1]["observe_after_actions"]
    assert calls[1][1]["latest_observations"]
    assert all(s.shared_flight_data for s, _ in calls)
