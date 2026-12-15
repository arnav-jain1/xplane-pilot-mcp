"""Offline boundaries for pilot inputs, cockpit actions, and ownership cleanup."""

import threading
from unittest.mock import patch

import pytest

from xplane_pilot_mcp.aircraft import get_aircraft
from xplane_pilot_mcp.sim_control import DatarefInfo
from xplane_pilot_mcp.autopilot_policy import AUTOMATIC_FLIGHT_STATE_DATAREFS, AUTOTHROTTLE_MODE_DATAREF
from xplane_pilot_mcp.pilot_controls import PilotSession
import xplane_pilot_mcp.pilot_controls as module


class FakePilotAPI:
    def __init__(self):
        self.base_url = "http://127.0.0.1:8086/api/v3"
        self.values = {
            "sim/aircraft/view/acf_relative_path": get_aircraft("c172").relative_path,
            "sim/joystick/yoke_pitch_ratio": 0.,
            "sim/joystick/yoke_roll_ratio": 0.,
            "sim/joystick/yoke_heading_ratio": 0.,
            "sim/cockpit2/engine/actuators/throttle_ratio": [.4] * 16,
            "sim/flightmodel/engine/ENGN_thro_use": [.4] * 16,
            "sim/cockpit2/controls/elevator_trim": 0.,
            "sim/cockpit2/controls/aileron_trim": 0.,
            "sim/cockpit2/controls/rudder_trim": 0.,
            "sim/cockpit2/controls/left_brake_ratio": 0.,
            "sim/cockpit2/controls/right_brake_ratio": 0.,
            "sim/cockpit2/controls/wheel_brake_ratio": 0.,
            "sim/cockpit2/controls/flap_handle_request_ratio": 0.,
            "sim/cockpit2/controls/gear_handle_down": 1,
            "sim/cockpit2/controls/speedbrake_ratio": 0.,
            "sim/cockpit2/controls/parking_brake_ratio": 0.,
            "sim/graphics/view/view_is_external": 0,
            "sim/cockpit2/switches/landing_lights_on": 0,
            "sim/graphics/view/pilots_head_z": 0.,
            "sim/graphics/view/pilots_head_psi": 0.,
            "sim/graphics/view/pilots_head_the": 0.,
        }
        self.values.update({path: 0 for path in AUTOMATIC_FLIGHT_STATE_DATAREFS})
        self.values[AUTOTHROTTLE_MODE_DATAREF] = -1
        self.values.update({"sim/operation/override/" + name: 0 for name in (
            "override_joystick", "override_joystick_pitch", "override_joystick_roll",
            "override_joystick_heading", "override_throttles", "override_flightcontrol",
            "override_artstab", "override_autopilot", "override_toe_brakes", "override_gearbrake",
        )})
        self.values["sim/operation/override/override_planepath"] = [0] * 20
        self.reads = []
        self.writes = []
        self.commands = []
        self.closed_connections = 0
        self.fail_write_path = None

    def discover_datarefs(self, names):
        return {name: DatarefInfo(index + 1, name, True, "float")
                for index, name in enumerate(names)}

    def request(self, path):
        if path == "/commands":
            return {"data": [{"name": name} for name in (
                "sim/lights/landing_lights_toggle", "sim/GPS/g430n1_ent",
                "sim/autopilot/hsi_select_gps", "sim/autopilot/hsi_select_nav_1",
                "sim/radios/obs1_up", "sim/flight_controls/pitch_trim_up", "sim/autopilot/heading")]}
        assert path == "/datarefs"
        return {"data": [{"name": name, "is_writable": True,
                          "value_type": "int" if name.endswith("landing_lights_on") else "float"}
                         for name in self.values]}

    def read(self, path, index=None):
        self.reads.append((path, index))
        value = self.values[path]
        return value[index] if index is not None else list(value) if isinstance(value, list) else value

    def write(self, path, value, index=None):
        if path == self.fail_write_path:
            self.fail_write_path = None
            raise RuntimeError("Injected control write failure")
        self.writes.append((path, value, index))
        if index is None:
            self.values[path] = value
        else:
            self.values[path][index] = value

    def write_batch(self, changes, **kwargs):
        for path, value, index in changes:
            self.write(path, value, index)

    def write_control_batch(self, changes, **kwargs):
        self.write_batch(changes)

    def command(self, name, duration=0.):
        self.commands.append((name, duration))

    def close(self):
        self.closed_connections += 1


@pytest.fixture
def pilot_files(tmp_path):
    directory = tmp_path
    aircraft = directory / get_aircraft("c172").relative_path
    aircraft.parent.mkdir(parents=True)
    aircraft.write_text("I\n1200 Version\nACF\n"
                        "P _obja/0/_v10_att_file_stl ../Cessna_172SP_cockpit.obj\n", encoding="utf-8")
    aircraft.with_name("Cessna_172SP_cockpit.obj").write_text(
        "I\n800\nOBJ\n"
        "ATTR_manip_toggle hand 1 0 sim/cockpit2/switches/landing_lights_on Landing lights\n"
        "ATTR_manip_command hand sim/lights/landing_lights_toggle Landing lights\n"
        "ATTR_manip_command hand sim/GPS/g430n1_ent GPS enter\n"
        "ATTR_manip_command hand sim/autopilot/hsi_select_gps NAV/GPS source for autopilot etc\n"
        "ATTR_manip_command hand sim/autopilot/hsi_select_nav_1 NAV/GPS source for autopilot etc\n"
        "ATTR_manip_command hand sim/radios/obs1_up VOR course\n"
        "ATTR_manip_command hand sim/flight_controls/pitch_trim_up Manual pitch trim\n"
        "ATTR_manip_command hand sim/autopilot/heading Heading mode\n"
        "ATTR_manip_drag_axis hand 0 0 -1 -1 1 sim/cockpit2/controls/elevator_trim Pitch trim\n"
        "ATTR_manip_drag_axis hand 0 0 -1 0 1 sim/cockpit2/controls/flap_handle_request_ratio Flaps\n"
        "ATTR_manip_drag_axis hand 0 0 -1 -0.5 1 sim/cockpit2/controls/speedbrake_ratio Speedbrake\n"
        "ATTR_manip_toggle hand 1 0 sim/time/sim_speed Simulator speed\n"
        "ATTR_manip_command hand sim/operation/pause_toggle Pause simulation\n"
        "ATTR_manip_toggle hand 1 0 sim/cockpit2/gauges/indicators/airspeed_kts_pilot Airspeed\n",
        encoding="utf-8",
    )
    return directory


@pytest.fixture
def pilot(pilot_files):
    api = FakePilotAPI()
    with patch.object(module, "SimAPI", return_value=api):
        session = PilotSession(xplane_path=pilot_files, log_dir=pilot_files / "logs",
                               base_url=f"http://{pilot_files.name}.invalid:8086/api/v3")
        try:
            yield session, api
        finally:
            session.close()


def test_sparse_manual_controls_hold_omitted_axes_without_changing_automatic_flight_state(pilot):
    session, api = pilot
    session.set_flight_controls(pitch=.3)
    session.set_flight_controls(throttle=.7, elevator_trim=.15)
    session.set_flight_controls(roll=-.2)
    assert api.values["sim/joystick/yoke_pitch_ratio"] == .3
    assert api.values["sim/joystick/yoke_roll_ratio"] == -.2
    assert api.values["sim/joystick/yoke_heading_ratio"] == 0.
    assert not any(path == "sim/joystick/yoke_heading_ratio" for path, value, index in api.writes)
    assert api.values["sim/cockpit2/autopilot/flight_director_mode"] == 0
    assert api.values["sim/cockpit2/autopilot/autothrottle_enabled"] == -1


@pytest.mark.parametrize("refresh_fails", [False, True])
def test_post_apply_refresh_starts_after_write_and_does_not_skip_post_guard(pilot, refresh_fails):
    session, api = pilot
    session.early_post_apply_observation = True
    order = []
    original_check = session._post_action_manual_check

    def refresh(applied_ns):
        assert api.values["sim/joystick/yoke_pitch_ratio"] == .3
        order.append(("refresh", applied_ns))
        if refresh_fails:
            raise RuntimeError("Injected read-only refresh failure")

    def post_guard():
        order.append(("post_guard", None))
        return original_check()

    with patch.object(session, "begin_public_update", side_effect=refresh), \
            patch.object(session, "_post_action_manual_check", side_effect=post_guard):
        result = session.set_flight_controls(pitch=.3)
    assert order == [("refresh", result["applied_ns"]), ("post_guard", None)]
    assert result["applied"] is True


def test_native_write_timestamp_is_available_while_full_control_response_is_pending(pilot):
    session, api = pilot
    session.early_post_apply_observation = True
    entered, release = threading.Event(), threading.Event()
    results = []
    original_check = session._post_action_manual_check

    def post_guard():
        entered.set()
        assert release.wait(2)
        return original_check()

    with patch.object(session, "begin_public_update"), \
            patch.object(session, "_post_action_manual_check", side_effect=post_guard):
        worker = threading.Thread(target=lambda: results.append(session.set_flight_controls(pitch=.3)))
        worker.start()
        try:
            assert entered.wait(2)
            assert api.values["sim/joystick/yoke_pitch_ratio"] == .3
            stamp = session._latest_control_applied_ns
            assert isinstance(stamp, int) and stamp > 0 and not results
        finally:
            release.set()
            worker.join(2)
    assert results[0]["applied_ns"] == stamp


def test_disconnect_releases_owned_axes_and_preserves_levers_and_foreign_flags(pilot):
    session, api = pilot
    session.set_flight_controls(pitch=.3, throttle=.7, elevator_trim=.15)
    foreign_flag = "sim/operation/override/override_joystick_heading"
    api.values[foreign_flag] = 1
    session.release_controls()
    assert api.values["sim/joystick/yoke_pitch_ratio"] == 0.
    assert api.values["sim/operation/override/override_joystick_pitch"] == 0
    assert api.values[foreign_flag] == 1
    assert api.values["sim/cockpit2/engine/actuators/throttle_ratio"][0] == .7
    assert api.values["sim/cockpit2/controls/elevator_trim"] == .15
