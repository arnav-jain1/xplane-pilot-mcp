"""Pilot-only aircraft inputs and cockpit images for the landing benchmark."""

from __future__ import annotations

from datetime import datetime, timezone
from datetime import timedelta
from dataclasses import dataclass
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import hashlib
import http.client
import ipaddress
from io import BytesIO
import json
import logging
import math
import os
from pathlib import Path
import tempfile
import threading
import time
from uuid import uuid4
from urllib.parse import urlsplit

from .aircraft import get_aircraft, identify_aircraft, normalize_aircraft_path
from .pilot_archive import PilotArchive
from .autopilot_policy import (
    AUTOMATIC_FLIGHT_STATE_DATAREFS, MANUAL_FLIGHT_ERROR,
    assert_manual_flight_state, is_automatic_flight_control,
)
from .cockpit_controls import build_cockpit_catalog
from .pilot_capture import capture_cockpit_png
from .sim_control import ControlCommand, SimAPI, SimError
from .defaults import DEFAULT_BASE_URL, DEFAULT_LOG_DIR

_AXES = {
    "pitch": ("sim/joystick/yoke_pitch_ratio", "sim/operation/override/override_joystick_pitch"),
    "roll": ("sim/joystick/yoke_roll_ratio", "sim/operation/override/override_joystick_roll"),
    "rudder": ("sim/joystick/yoke_heading_ratio", "sim/operation/override/override_joystick_heading"),
}
_TRIMS = {name: "sim/cockpit2/controls/" + name
          for name in ("elevator_trim", "aileron_trim", "rudder_trim")}
_LEVERS = {
    "flaps": "sim/cockpit2/controls/flap_handle_request_ratio",
    "gear_down": "sim/cockpit2/controls/gear_handle_down",
    "speedbrake": "sim/cockpit2/controls/speedbrake_ratio",
    "left_brake": "sim/cockpit2/controls/left_brake_ratio",
    "right_brake": "sim/cockpit2/controls/right_brake_ratio",
    "wheel_brake": "sim/cockpit2/controls/wheel_brake_ratio",
}
_THROTTLE = "sim/cockpit2/engine/actuators/throttle_ratio"
_THROTTLE_EFFECTIVE = "sim/flightmodel/engine/ENGN_thro_use"
_THROTTLE_OVERRIDE = "sim/operation/override/override_throttles"
_BRAKE_OVERRIDE = "sim/operation/override/override_toe_brakes"
_GEAR_BRAKE_OVERRIDE = "sim/operation/override/override_gearbrake"
_COCKPIT = "sim/view/3d_cockpit_cmnd_look"
_AIRCRAFT_REF = "sim/aircraft/view/acf_relative_path"
_PARKING_BRAKE = "sim/cockpit2/controls/parking_brake_ratio"
_BRAKES = ("left_brake", "right_brake", "wheel_brake")
_MANUAL_GUARD_READ_CONCURRENCY = 16
DEFAULT_TRIAL_START_URL = "http://127.0.0.1:8777/unpause"
logger = logging.getLogger(__name__)


class _NavigationReadAPI:
    """Expose only reads to the navigation renderer."""

    def __init__(self, api):
        self._source = api

    def read(self, path, index=None):
        return self._source.read(path, index)

    def read_many(self, names):
        from .pilot_navigation import _PAUSED, _POSITION, _GROUND_SPEED, _TRACK_TRUE, _TRACK_MAGNETIC
        names = tuple(names)
        allowed = {_PAUSED, *_POSITION, _GROUND_SPEED, _TRACK_TRUE, _TRACK_MAGNETIC}
        if not set(names) <= allowed:
            raise ValueError("That reading is outside the pilot navigation profile")
        return self._source.read_many(names)


class _InstrumentsReadAPI(_NavigationReadAPI):
    """Restrict the instrument provider to its exact cockpit read allowlist."""

    def __init__(self, api, host, rate_hz=20, shared_flight_data=False):
        super().__init__(api)
        self._host = host
        self._rate_hz = rate_hz
        self._shared_flight_data = shared_flight_data
        self._stream = None

    def sample_instruments(self, **options):
        from .pilot_instruments import PilotInstrumentStream
        if self._stream is None:
            self._stream = PilotInstrumentStream(self._host, rate_hz=self._rate_hz,
                                                  shared_flight_data=self._shared_flight_data)
        return self._stream.snapshot(**options)

    def close(self):
        if self._stream is not None:
            self._stream.close()

    def read(self, path, index=None):
        from .pilot_instruments import INSTRUMENT_ALLOWED_READS, SHARED_INSTRUMENT_ALLOWED_READS
        allowed = SHARED_INSTRUMENT_ALLOWED_READS if self._shared_flight_data else INSTRUMENT_ALLOWED_READS
        if (path, index) not in allowed:
            raise ValueError("That reading is outside the pilot instrument profile")
        return super().read(path, index)

    def read_many(self, names):
        from .pilot_instruments import INSTRUMENT_ALLOWED_READS, SHARED_INSTRUMENT_ALLOWED_READS
        names = tuple(names)
        allowed = SHARED_INSTRUMENT_ALLOWED_READS if self._shared_flight_data else INSTRUMENT_ALLOWED_READS
        if any((name, None) not in allowed for name in names):
            raise ValueError("That reading is outside the pilot instrument profile")
        return self._source.read_many(names)


@dataclass
class _TimedInput:
    control: str
    engine_index: int | None
    changes: tuple
    overrides: tuple
    return_value: float | bool
    duration_s: float
    expires_ns: int
    expires_utc: str
    source_sequence: int
    timer: object = None

    def public(self):
        result = {"control": self.control, "duration_s": self.duration_s,
                  "expires_ns": self.expires_ns, "expires_utc": self.expires_utc,
                  "on_expire": "neutral" if self.control in (*_AXES, *_BRAKES) else "restore",
                  "return_value": self.return_value, "source_sequence": self.source_sequence}
        if self.engine_index is not None:
            result["engine_index"] = self.engine_index
        return result


class PilotSession:
    """Apply requested pilot inputs, either indefinitely or for a bounded pulse.

    Automatic flight assistance is unavailable. Unpausing passes through the
    supervisor's recording gate and every flight/control action verifies the
    manual-only state without changing it.
    Only overrides acquired by this session are released on handback.
    """

    def __init__(self, xplane_path, *, base_url=DEFAULT_BASE_URL,
                 log_dir=DEFAULT_LOG_DIR, trial_start_url=None,
                 navigation_airport="KMCI", navigation_runway="01L",
                 fresh_rref_guards=False, instrument_interval_s=.2, instrument_rate_hz=20, navigation_interval_s=1.,
                 early_post_apply_observation=False, fresh_navigation_after_action=False,
                 shared_flight_data=False, stream_navigation=False):
        if type(fresh_rref_guards) is not bool:
            raise ValueError("fresh_rref_guards must be bool")
        if (type(instrument_interval_s) not in (int, float) or not math.isfinite(instrument_interval_s)
                or not .02 <= instrument_interval_s <= 1):
            raise ValueError("Instrument interval must be between .02 and 1 second")
        if type(instrument_rate_hz) is not int or not 1 <= instrument_rate_hz <= 100:
            raise ValueError("Instrument stream rate must be an integer in 1..100 Hz")
        if (type(navigation_interval_s) not in (int, float) or not math.isfinite(navigation_interval_s)
                or not .02 <= navigation_interval_s <= 1):
            raise ValueError("Navigation interval must be between .02 and 1 second")
        if type(early_post_apply_observation) is not bool:
            raise ValueError("early_post_apply_observation must be a boolean")
        if type(fresh_navigation_after_action) is not bool:
            raise ValueError("fresh_navigation_after_action must be a boolean")
        if type(shared_flight_data) is not bool:
            raise ValueError("shared_flight_data must be a boolean")
        if type(stream_navigation) is not bool:
            raise ValueError("stream_navigation must be a boolean")
        self.xplane_path = Path(xplane_path).resolve()
        self.base_url = base_url
        self.fresh_rref_guards = fresh_rref_guards
        self.instrument_interval_s = float(instrument_interval_s)
        self.instrument_rate_hz = instrument_rate_hz
        self.navigation_interval_s = float(navigation_interval_s)
        self.early_post_apply_observation = early_post_apply_observation
        self.fresh_navigation_after_action = fresh_navigation_after_action
        self.shared_flight_data = shared_flight_data
        self.stream_navigation = stream_navigation
        self.navigation_airport, self.navigation_runway = navigation_airport, navigation_runway
        self.trial_start_url = trial_start_url or os.environ.get("AUTOLAND_TRIAL_START_URL") or DEFAULT_TRIAL_START_URL
        self._trial_start_address = self._start_address(self.trial_start_url)
        self.log_dir = Path(log_dir).resolve() / (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid4().hex[:8])
        self._api = None
        self._aircraft_path = None
        self._definition = None
        self._catalog = {}
        self._metadata = {}
        self._commands = set()
        self._owned = {}
        self._held_axes = set()
        self._held_brakes = set()
        self._timed_inputs = {}
        self._timer_factory = threading.Timer
        self._clock_ns = time.perf_counter_ns
        self._lease = None
        self._head_z = None
        self._sequence = 0
        self._closed = False
        self._manual_flight_invalid = False
        self._lock = threading.RLock()
        self._observation_check_lock = threading.RLock()
        self._observation_check_api = None
        self._latest_control_applied_ns = None
        self._log_lock = threading.Lock()
        self._archive = None
        self._navigation_lock = threading.RLock()
        self._navigation_api = None
        self._navigation = None
        self._navigation_stream = None
        self._instruments_lock = threading.RLock()
        self._instruments_api = None
        self._instruments = None
        self._instrument_identity_pool = None
        self._public_buffer_lock = threading.RLock()
        self._public_buffer = None
        self._public_buffer_stopping = False

    @staticmethod
    def _start_address(url):
        if not isinstance(url, str):
            raise ValueError("The unpause service must use a loopback HTTP URL")
        parsed = urlsplit(url)
        host = parsed.hostname
        if host == "localhost":
            host = "127.0.0.1"
        try:
            local = ipaddress.ip_address(host or "").is_loopback
            port = parsed.port if parsed.port is not None else 80
        except ValueError as exc:
            raise ValueError("The unpause service must use a loopback HTTP URL") from exc
        if (parsed.scheme != "http" or not local or not 1 <= port <= 65535
                or parsed.username or parsed.password or parsed.fragment):
            raise ValueError("The unpause service must use a loopback HTTP URL")
        target = parsed.path or "/"
        if parsed.query:
            target += "?" + parsed.query
        return host, port, target

    def enable_background_archive(self):
        if self._archive is None:
            self._archive = PilotArchive(self.log_dir / "archive-receipt.json")
        return self._archive

    def _log(self, event, **details):
        row = {"event": event, "host_monotonic_ns": time.perf_counter_ns(),
               "utc": datetime.now(timezone.utc).isoformat(), **details}
        if self._archive is not None:
            self._archive.submit(self.log_dir / "actions.jsonl", row, append=True)
            return
        with self._log_lock:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            with (self.log_dir / "actions.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")

    def _connect(self, *, require_interior=False):
        if self._closed:
            raise RuntimeError("This pilot session is closed")
        if self._api is None:
            self._api = SimAPI(self.base_url, timeout_s=2, read_concurrency=_MANUAL_GUARD_READ_CONCURRENCY,
                               fresh_rref_guards=self.fresh_rref_guards)
        aircraft_ref = _AIRCRAFT_REF
        view_ref = "sim/graphics/view/view_is_external"
        camera_checks = None
        if require_interior and self._aircraft_path is not None and callable(getattr(self._api, "read_many", None)):
            camera_checks = self._api.read_many((aircraft_ref, view_ref))
        relative = normalize_aircraft_path(camera_checks[aircraft_ref] if camera_checks is not None
                                           else self._api.read(aircraft_ref))
        if self._aircraft_path is not None and relative.casefold() != self._aircraft_path.casefold():
            self.release_controls(center_inputs=False)
            raise RuntimeError("The loaded aircraft changed. Use describe_controls to review its new controls.")
        if self._aircraft_path is None:
            self._definition = identify_aircraft(relative)
            catalog = build_cockpit_catalog(self.xplane_path, relative)
            datarefs = self._api.request("/datarefs")["data"]
            cache_metadata = getattr(self._api, "cache_dataref_metadata", None)
            if callable(cache_metadata):
                cache_metadata(datarefs)
            self._metadata = {item["name"]: item for item in datarefs}
            self._commands = {item["name"] for item in self._api.request("/commands")["data"]}
            self._catalog = {
                name: control for name, control in catalog.items()
                if not self._automatic_control(control, name) and (
                    (control.kind == "button" and control.path in self._commands)
                    or (control.kind == "value" and control.path in self._metadata
                        and self._metadata[control.path].get("is_writable", False)))
            }
            self._aircraft_path = relative
            self._log("connected", aircraft=self._definition.id,
                      discovered_controls=len(catalog), available_controls=len(self._catalog),
                      skipped=getattr(catalog, "skipped", []))
        if require_interior:
            # On cold start, check the view after the potentially slow catalog load.
            external = camera_checks[view_ref] if camera_checks is not None else self._api.read(view_ref)
            if external != 0:
                raise RuntimeError("Select an interior cockpit view with the look tool before observing")

    @staticmethod
    @lru_cache(maxsize=2048)
    def _automatic_control(control, name=""):
        return (is_automatic_flight_control(control.path, control.label, control.name)
                or is_automatic_flight_control("", name=name))

    def _require_manual_flight(self, additional_paths=()):
        """Observe native policy state at an action boundary, never correct it."""
        if self._manual_flight_invalid:
            raise RuntimeError(MANUAL_FLIGHT_ERROR)
        values = None
        try:
            paths = tuple(dict.fromkeys((*AUTOMATIC_FLIGHT_STATE_DATAREFS, *additional_paths)))
            read_many = getattr(self._api, "read_many", None)
            values = (read_many(paths) if callable(read_many)
                      else {path: self._api.read(path) for path in paths})
            assert_manual_flight_state(values)
            return values
        except Exception as exc:
            self._manual_flight_invalid = True
            try:
                self._log("manual_flight_rejected", reason="Automatic flight state is active or could not be verified off")
            except OSError:
                logger.exception("Manual-flight rejection could not be recorded")
            if additional_paths and values is None and self._owned:
                # A failed grouped read may have lost an ownership sensor.
                # Restore only overrides still bearing our mark and avoid
                # centering controls when the manual policy could not be read.
                self.release_controls(center_inputs=False)
            raise RuntimeError(MANUAL_FLIGHT_ERROR) from exc

    def _post_action_manual_check(self):
        """Preserve an applied ACK if subsequent policy verification fails."""
        with self._lock:
            try:
                self._require_manual_flight()
            except Exception:
                logger.exception("Manual-flight state could not be verified after an applied input")
                return {"manual_flight_valid": False, "post_action_warning": (
                    "The action was applied, but manual flight could not be verified. "
                    "Ask the operator to stop the trial; do not repeat the action.")}
        return {}

    def _manual_controls(self):
        paths = {control.path for name, control in self._catalog.items()
                 if control.kind == "value" and not self._automatic_control(control, name)}
        result = {name: {"minimum": -1, "maximum": 1} for name in _AXES}
        result["throttle"] = {"minimum": 0, "maximum": 1,
                              "engine_indices": list(self._definition.engine_indices)}
        for name, path in _TRIMS.items():
            if path in paths:
                result[name] = {"minimum": -1, "maximum": 1}
        if any("flap" in path for path in paths):
            result["flaps"] = {"minimum": 0, "maximum": 1,
                               "detents": list(self._definition.flap_detents)}
        if not self._definition.fixed_gear:
            result["gear_down"] = {"type": "boolean"}
        if any("speedbrake" in path for path in paths):
            result["speedbrake"] = {"minimum": -.5, "maximum": 1,
                                   "armed_value": -.5}
        for name in ("left_brake", "right_brake", "wheel_brake"):
            result[name] = {"minimum": 0, "maximum": 1}
        result["parking_brake"] = {"type": "boolean"}
        return result

    def describe_controls(self):
        with self._lock:
            self._connect()
            return {"aircraft": self._definition.display_name,
                    "flight_controls": self._manual_controls(),
                    "cockpit_controls": [control.public() for name, control in self._catalog.items()
                                         if not self._automatic_control(control, name)],
                    "manual_flight_only": True,
                    "input_behavior": ("Choose duration_s in (0,15] real seconds or unlimited. Timed stick, rudder, "
                                       "and momentary brakes return to zero; timed levers restore their previous positions. "
                                       "Omitted inputs retain their positions and pending durations."),
                    "observation": "Pilot-seat cockpit images"}

    def unpause(self):
        """Unpause a prepared trial whose telemetry recording the operator started."""
        with self._lock:
            self._connect()
            prepare_transport = getattr(self._api, "prepare_control_transport", None)
            if callable(prepare_transport):
                try:
                    prepare_transport()
                except SimError as exc:
                    # No command has been sent. The first real write will
                    # establish its own connection if setup was unavailable.
                    logger.warning("Control transport preparation failed: %s", exc)
            self._require_manual_flight()
            self._claim_session()
        # The independent operator gate may wait for up to eight seconds. Pending
        # flight-input returns must continue while that request is outstanding.
        requested_ns = time.perf_counter_ns()
        host, port, target = self._trial_start_address
        connection = None
        try:
            connection = http.client.HTTPConnection(host, port, timeout=8.)
            connection.request("POST", target, body=json.dumps({"base_url": self.base_url, "protocol_version": 2}),
                               headers={"Content-Type": "application/json", "Accept": "application/json",
                                        "Connection": "close"})
            response = connection.getresponse()
            if response.status == 400:
                raise RuntimeError("Restart the updated setup window, then start telemetry before calling unpause.")
            if response.status != 200:
                raise RuntimeError("Start telemetry in the setup window before calling unpause. The trial must be prepared and recording.")
            payload = response.read(8193)
            if len(payload) > 8192:
                raise ValueError("Invalid trial start response")
            result = json.loads(payload)
            fields = ("unpaused", "telemetry_recording", "already_started")
            if not isinstance(result, dict) or any(field in result and type(result[field]) is not bool for field in fields):
                raise ValueError("Invalid trial start response")
            acknowledgment = {field: result[field] for field in fields if field in result}
            if not acknowledgment.get("already_started", False) and not (
                    acknowledgment.get("unpaused") is True and acknowledgment.get("telemetry_recording") is True):
                raise RuntimeError("Start telemetry in the setup window before calling unpause. The trial must be prepared and recording.")
        except (OSError, http.client.HTTPException, ValueError) as exc:
            raise RuntimeError("The unpause service is unavailable. Start telemetry in the setup window before calling unpause again.") from exc
        finally:
            if connection is not None:
                connection.close()
        acknowledgment.update(self._post_action_manual_check())
        try:
            self._log("unpause", requested_ns=requested_ns,
                      acknowledged_ns=time.perf_counter_ns(), **acknowledgment)
        except OSError:
            logger.exception("Unpause acknowledged but pilot action recording failed")
        return acknowledgment

    def _claim_session(self):
        if self._lease is not None:
            return
        endpoint = hashlib.sha256(self.base_url.rstrip("/").encode()).hexdigest()[:20]
        stream = (Path(tempfile.gettempdir()) / f"autoland-pilot-{endpoint}.lock").open("a+b")
        try:
            stream.seek(0, os.SEEK_END)
            if stream.tell() == 0:
                stream.write(b"0")
                stream.flush()
            stream.seek(0)
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            stream.close()
            raise RuntimeError("Another pilot session is controlling this simulator") from exc
        self._lease = stream

    def _acquire(self, path, checked=None):
        # A first claim must observe the flag immediately before its write,
        # even if a different flag was acquired earlier in this action.
        before = self._api.read(path) if checked is None or path not in checked else checked[path]
        if path in self._owned:
            if type(before) not in (int, float, bool) or before != self._owned[path][1]:
                raise RuntimeError("Aircraft control ownership changed. Release and reconnect.")
            return
        if type(before) not in (int, float, bool) or before != 0:
            raise RuntimeError("An external controller is already using these aircraft inputs")
        self._owned[path] = (before, 1)
        self._api.write(path, 1)

    def _writable(self, changes):
        metadata = self._api.discover_datarefs(path for path, _value, _index in changes)
        if any(not metadata[path].is_writable for path, _value, _index in changes):
            raise RuntimeError("The requested cockpit control is unavailable in this aircraft")

    def _yield_throttle(self):
        if _THROTTLE_OVERRIDE in self._owned:
            before, assigned = self._owned[_THROTTLE_OVERRIDE]
            if self._api.read(_THROTTLE_OVERRIDE) == assigned:
                self._api.write(_THROTTLE_OVERRIDE, before)
            del self._owned[_THROTTLE_OVERRIDE]

    def _write(self, changes, overrides=(), *, automatic_throttle=False, batched=False,
               manual_timing=None, must_own=False):
        if any(is_automatic_flight_control(path) for path, _value, _index in changes):
            raise ValueError("Automatic flight controls are unavailable in this manual-only trial")
        self._writable(changes)
        initial_lease = self._lease
        self._claim_session()
        checked = None
        flags = tuple(dict.fromkeys(overrides))
        if manual_timing is not None or flags:
            brake_paths = (_GEAR_BRAKE_OVERRIDE,) if _BRAKE_OVERRIDE in flags else ()
            # Read every requested ownership mark with the manual-flight
            # guards. Newly claimed marks are verified in the same fresh
            # cohort, then written with the actuators in one native batch.
            # This avoids a read/write round trip for every newly used axis.
            ownership_flags = flags
            if manual_timing is not None:
                manual_timing["pre_guard_start_ns"] = time.perf_counter_ns()
            try:
                checked = self._require_manual_flight((*ownership_flags, *brake_paths, _AIRCRAFT_REF))
                if manual_timing is not None:
                    read_timing = getattr(self._api, "last_read_timing", None)
                    if read_timing:
                        manual_timing["guard_read_timing"] = read_timing
                if normalize_aircraft_path(checked[_AIRCRAFT_REF]).casefold() != self._aircraft_path.casefold():
                    self.release_controls(center_inputs=False)
                    if must_own:
                        raise RuntimeError("The loaded aircraft changed before the timed input expired")
                    raise RuntimeError("The loaded aircraft changed. Use describe_controls to review its new controls.")
                if brake_paths and (type(checked[_GEAR_BRAKE_OVERRIDE]) not in (int, float, bool)
                                    or checked[_GEAR_BRAKE_OVERRIDE] != 0):
                    raise RuntimeError("An external controller is using the brakes")
                for flag in flags:
                    value = checked[flag]
                    if type(value) not in (int, float, bool):
                        raise RuntimeError("Aircraft control ownership could not be verified")
                    if flag in self._owned:
                        if value != self._owned[flag][1]:
                            self.release_controls()
                            raise RuntimeError("Aircraft control ownership changed. Release and reconnect.")
                    elif value != 0:
                        if self._owned:
                            self.release_controls()
                        raise RuntimeError("An external controller is already using these aircraft inputs")
                if must_own and not all(flag in self._owned for flag in flags):
                    raise RuntimeError("Control ownership changed before the timed input expired")
            except Exception:
                if initial_lease is None and self._lease is not None:
                    self._lease.close()
                    self._lease = None
                raise
            finally:
                if manual_timing is not None:
                    manual_timing["pre_guard_end_ns"] = time.perf_counter_ns()
        try:
            self._held_axes.update(name for name, (axis_path, _flag) in _AXES.items()
                                   if any(path == axis_path for path, _value, _index in changes))
            self._held_brakes.update(name for name in _BRAKES
                                     if any(path == _LEVERS[name] for path, _value, _index in changes))
            if automatic_throttle:
                if _THROTTLE_OVERRIDE not in self._owned and self._api.read(_THROTTLE_OVERRIDE) != 0:
                    raise RuntimeError("An external controller is already using the throttles")
                self._yield_throttle()
            claim_changes = []
            for flag in flags:
                if flag not in self._owned:
                    if checked is None:
                        raise RuntimeError("Aircraft control ownership could not be verified")
                    self._owned[flag] = (checked[flag], 1)
                    claim_changes.append((flag, 1, None))
            if manual_timing is not None:
                manual_timing["ownership_end_ns"] = time.perf_counter_ns()
            writer = getattr(self._api, "write_batch", None) if batched else None
            all_changes = [*claim_changes, *changes]
            if len(all_changes) > 1 and callable(writer):
                writer(all_changes)
                transport = getattr(self._api, "control_transport", "legacy_batch")
            else:
                for path, value, index in all_changes:
                    self._api.write(path, value, index)
                transport = "serial"
            if manual_timing is not None:
                manual_timing["native_write_ack_ns"] = time.perf_counter_ns()
            return transport
        except Exception:
            self.release_controls()
            raise

    def _ack(self, tool, requested, *, write_transport=None, manual_timing=None, **details):
        self._sequence += 1
        result = {"applied": True, "sequence": self._sequence, "requested": requested, **details}
        try:
            transport = {"control_write_transport": write_transport} if write_transport is not None else {}
            timing = {"manual_control_timing": manual_timing} if manual_timing is not None else {}
            self._log(tool, **result, **transport, **timing)
        except OSError:
            # A completed input must not be reported as unapplied if its log
            # fails, especially for buttons that would toggle on a retry.
            result["recording_error"] = "The input was applied. Action recording failed."
            logger.exception("Pilot action recording failed after applying input")
        return result

    @staticmethod
    def _duration(value):
        if value == "unlimited" and type(value) is str:
            return value
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 15:
            raise ValueError("duration_s must be a finite number greater than 0 and at most 15, or 'unlimited'")
        return float(value)

    def _expirations(self):
        return [record.public() for record in self._timed_inputs.values()]

    def _publish_control(self, result, event):
        publisher = getattr(self, "activity", None)
        if publisher is not None:
            try:
                publisher.record_control_event(result, event=event)
            except Exception:
                logger.exception("Pilot input activity update failed after applying input")

    def _cancel_timers(self, keys=None):
        for key in tuple(self._timed_inputs) if keys is None else tuple(keys):
            record = self._timed_inputs.pop(key, None)
            if record is not None and record.timer is not None:
                record.timer.cancel()

    def _input_keys(self, requested, engine_index):
        return [(name, index) for name in requested
                for index in (self._definition.engine_indices if name == "throttle" and engine_index is None
                              else (engine_index,) if name == "throttle" else (None,))]

    def _prepare_returns(self, keys, changes, overrides):
        """Read all baselines before mutation, preserving superseded pulses' baselines."""
        prepared = {}
        live_refs = []
        indexed_refs = []
        specs = []
        for name, index in keys:
            previous = self._timed_inputs.get((name, index))
            old = {(path, item_index): value for path, value, item_index in previous.changes} if previous else {}
            if name == "parking_brake":
                paths = [(_PARKING_BRAKE, None)]
            elif name == "throttle":
                paths = [(path, item_index) for path, _value, item_index in changes
                         if path in (_THROTTLE, _THROTTLE_EFFECTIVE) and item_index == index]
            else:
                path = _AXES[name][0] if name in _AXES else _TRIMS.get(name, _LEVERS.get(name))
                paths = [(path, None)]
            neutral = name in (*_AXES, *_BRAKES)
            missing = ([] if neutral else
                       [(path, item_index) for path, item_index in paths if (path, item_index) not in old])
            if (getattr(self._api, "fresh_rref_guards", False) is True
                    and callable(getattr(self._api, "read_indexed_float_arrays", None))):
                indexed_refs.extend((path, item_index) for path, item_index in missing
                                    if item_index is not None)
                live_refs.extend(path for path, item_index in missing if item_index is None)
            else:
                live_refs.extend(path for path, _item_index in missing)
            specs.append((name, index, paths, old, missing))
        live_values = {}
        if indexed_refs:
            indexed_values = self._api.read_indexed_float_arrays(
                indexed_refs, supported_indices=self._definition.engine_indices)
            if indexed_values is None:
                live_refs.extend(path for path, _item_index in indexed_refs)
            else:
                live_values.update(indexed_values)
        if live_refs:
            read_many = getattr(self._api, "read_many", None)
            snapshots = (read_many(tuple(dict.fromkeys(live_refs))) if callable(read_many)
                         else {path: self._api.read(path) for path in dict.fromkeys(live_refs)})
            for _name, _index, _paths, _old, missing in specs:
                for path, item_index in missing:
                    if (path, item_index) in live_values:
                        continue
                    value = snapshots[path]
                    # Datarefs indexed by engine have array values in read_many;
                    # retain the same index-specific baseline as the old GET.
                    if item_index is not None:
                        if not isinstance(value, (list, tuple)) or item_index >= len(value):
                            raise ValueError("Cannot save the previous position of an aircraft control")
                        value = value[item_index]
                    live_values[(path, item_index)] = value
        for name, index, paths, old, _missing in specs:
            neutral = name in (*_AXES, *_BRAKES)
            restored = tuple((path, 0. if neutral else old[(path, item_index)] if (path, item_index) in old
                              else live_values[(path, item_index)], item_index)
                             for path, item_index in paths)
            if any(type(value) not in (int, float, bool) or not math.isfinite(value)
                   for _path, value, _index in restored):
                raise ValueError("Cannot save the previous position of an aircraft control")
            value = restored[0][1]
            if name in ("gear_down", "parking_brake"):
                value = bool(value)
            flags = tuple(flag for flag in overrides
                          if ((name in _AXES and flag == _AXES[name][1])
                              or (name in _BRAKES and flag == _BRAKE_OVERRIDE)
                              or (name == "throttle" and flag == _THROTTLE_OVERRIDE)))
            prepared[(name, index)] = (restored, flags, value)
        return prepared

    def _expire_input(self, key, record, *, reason="duration_elapsed"):
        with self._lock:
            if self._closed or self._api is None or self._timed_inputs.get(key) is not record:
                return
            self._timed_inputs.pop(key)
            requested = {record.control: record.return_value}
            if record.engine_index is not None:
                requested["engine_index"] = record.engine_index
            error = None
            details = {}
            timing = {"validation_start_ns": time.perf_counter_ns()}
            try:
                self._write(record.changes, record.overrides, batched=True, manual_timing=timing, must_own=True)
                timing["post_guard_start_ns"] = time.perf_counter_ns()
                details = self._post_action_manual_check()
                timing["post_guard_end_ns"] = time.perf_counter_ns()
            except Exception as exc:
                error = str(exc)
                logger.exception("Timed pilot input return failed")
            expired_ns = self._clock_ns()
            result = self._ack("flight_controls_expired", requested, applied=error is None,
                               manual_timing=timing,
                               duration_s=record.duration_s, expired_sequence=record.source_sequence,
                               expiration_reason=reason,
                               expires_ns=record.expires_ns, expired_ns=expired_ns,
                               lateness_s=max(0., (expired_ns - record.expires_ns) / 1e9),
                               expirations=self._expirations(), **details, **({"error": error} if error else {}))
            self._publish_control(result, "input_expired")
            return result

    def set_flight_controls(self, *, pitch=None, roll=None, rudder=None, throttle=None,
                           elevator_trim=None, aileron_trim=None, rudder_trim=None,
                           flaps=None, gear_down=None, left_brake=None, right_brake=None,
                           wheel_brake=None, parking_brake=None, speedbrake=None,
                           engine_index=None, duration_s="unlimited"):
        duration_s = self._duration(duration_s)
        requested = {name: value for name, value in locals().copy().items()
                     if name not in ("self", "engine_index", "duration_s") and value is not None}
        if not requested:
            raise ValueError("Supply at least one aircraft control")
        timing = {"validation_start_ns": time.perf_counter_ns()}
        # Reuse the established pilot-input representation for all range/type checks.
        ControlCommand(**requested)
        with self._lock:
            # Once the catalog is ready, verify aircraft identity in the same
            # fresh read as manual-flight state, immediately before mutation.
            if self._closed or self._api is None or self._aircraft_path is None:
                self._connect()
            unsupported = requested.keys() - self._manual_controls().keys()
            if unsupported:
                self._connect()
                raise ValueError("Controls are not fitted in this aircraft: " + ", ".join(sorted(unsupported)))
            if engine_index is not None:
                if type(engine_index) is not int or engine_index not in self._definition.engine_indices or throttle is None:
                    self._connect()
                    raise ValueError("engine_index must select an installed engine and accompany a throttle input")
            changes, overrides = [], []
            for name, value in requested.items():
                if name in _AXES:
                    path, flag = _AXES[name]
                    changes.append((path, value, None))
                    overrides.append(flag)
                elif name in _TRIMS:
                    changes.append((_TRIMS[name], value, None))
                elif name in _LEVERS:
                    changes.append((_LEVERS[name], int(value) if name == "gear_down" else value, None))
                    if name in _BRAKES:
                        overrides.append(_BRAKE_OVERRIDE)
                elif name == "throttle":
                    overrides.append(_THROTTLE_OVERRIDE)
                    indices = self._definition.engine_indices if engine_index is None else (engine_index,)
                    for index in indices:
                        paths = (_THROTTLE, _THROTTLE_EFFECTIVE)
                        changes.extend((path, value, index) for path in paths)
            keys = self._input_keys(requested, engine_index)
            if duration_s != "unlimited":
                if any(name == "throttle" for name, _index in keys) and hasattr(
                        self._api, "last_indexed_read_timing"):
                    self._api.last_indexed_read_timing = {"transport": "preserved_timer_baseline"}
                baseline_started_ns = time.perf_counter_ns()
                returns = self._prepare_returns(keys, changes, overrides)
                baseline_finished_ns = time.perf_counter_ns()
                timing["timed_baseline_capture_start_ns"] = baseline_started_ns
                timing["timed_baseline_capture_end_ns"] = baseline_finished_ns
                timing["timed_baseline_capture_ms"] = (baseline_finished_ns - baseline_started_ns) / 1e6
                if any(name == "throttle" for name, _index in keys):
                    timing["timed_throttle_baseline_read"] = getattr(
                        self._api, "last_indexed_read_timing", {"transport": "rest_fallback"})
            else:
                returns = {}
            write_transport = self._write(changes, overrides, batched=True, manual_timing=timing)
            if parking_brake is not None:
                command = "sim/flight_controls/park_brake_set" if parking_brake else "sim/flight_controls/park_brake_release"
                try:
                    self._api.command(command)
                except Exception:
                    self.release_controls()
                    raise
            self._cancel_timers(keys)
            applied_ns = self._clock_ns()
            timing["all_actuators_acknowledged_ns"] = time.perf_counter_ns()
            # This timestamp is published independently of the later manual
            # check and MCP response. It reports the completed native write;
            # it does not claim that the full control call has succeeded.
            self._latest_control_applied_ns = applied_ns
            if self.early_post_apply_observation:
                # The native write has been acknowledged, but the post-write
                # manual-state check and MCP response are still in progress.
                # This only starts a read-only refresh. The full response and
                # any later manual-check failure are still recorded separately.
                try:
                    self.begin_public_update(applied_ns)
                except Exception:
                    logger.exception("Could not start the post-apply instrument refresh")
            for key, (restored, flags, value) in returns.items():
                self._timed_inputs[key] = _TimedInput(
                    key[0], key[1], restored, flags, value, duration_s,
                    applied_ns + round(duration_s * 1e9),
                    (datetime.now(timezone.utc) + timedelta(seconds=duration_s)).isoformat(), self._sequence + 1)
            if engine_index is not None:
                requested["engine_index"] = engine_index
            timing["post_guard_start_ns"] = time.perf_counter_ns()
            details = self._post_action_manual_check()
            timing["post_guard_end_ns"] = time.perf_counter_ns()
            result = self._ack("flight_controls", requested, duration_s=duration_s,
                               applied_ns=applied_ns, expirations=self._expirations(),
                               write_transport=write_transport, manual_timing=timing, **details)
            self._publish_control(result, "input_applied")
            for key in returns:
                record = self._timed_inputs[key]
                try:
                    timer = self._timer_factory(max(0., (record.expires_ns - self._clock_ns()) / 1e9),
                                                self._expire_input, args=(key, record))
                    timer.daemon = True
                    record.timer = timer
                    timer.start()
                except Exception:
                    logger.exception("Timed pilot input scheduling failed; ending pending timed inputs")
                    pending = tuple(self._timed_inputs.items())
                    for _key, pending_record in pending:
                        if pending_record.timer is not None:
                            pending_record.timer.cancel()
                    unresolved = []
                    for pending_key, pending_record in pending:
                        ended = self._expire_input(pending_key, pending_record, reason="scheduling_failed")
                        if not ended or not ended["applied"]:
                            unresolved.append(pending_record.public())
                    cleanup_error = None
                    try:
                        self.release_controls()
                    except Exception as exc:
                        cleanup_error = str(exc)
                    message = ("Timed input scheduling failed; some inputs could not be restored. Check the supervisor log."
                               if unresolved or cleanup_error else "Timed input scheduling failed; inputs returned and controls released.")
                    result = self._ack("flight_controls_scheduling_failed", requested, applied=False,
                                       duration_s=duration_s, expirations=[], error=message,
                                       expiration_error=message, unresolved_controls=unresolved,
                                       **({"cleanup_error": cleanup_error} if cleanup_error else {}))
                    self._publish_control(result, "input_failed")
                    break
            return result

    def _control(self, name, kind):
        if is_automatic_flight_control("", name=name):
            raise ValueError("Automatic flight controls are unavailable in this manual-only trial")
        if not isinstance(name, str) or name not in self._catalog:
            raise ValueError("Unknown aircraft control. Use describe_controls for available identifiers.")
        control = self._catalog[name]
        if self._automatic_control(control, name):
            raise ValueError("Automatic flight controls are unavailable in this manual-only trial")
        if control.kind != kind:
            raise ValueError("Use the button tool for buttons and the setting tool for knobs, switches, and levers")
        return control

    def set_cockpit_control(self, control: str, value: float):
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError("Cockpit control values must be finite numbers")
        with self._lock:
            self._connect()
            item = self._control(control, "value")
            self._require_manual_flight()
            if not item.minimum <= value <= item.maximum:
                raise ValueError("Value is outside this cockpit control's range")
            if item.choices and not any(math.isclose(value, choice, abs_tol=1e-6, rel_tol=0) for choice in item.choices):
                raise ValueError("Choose one of this cockpit control's listed positions")
            if self._metadata[item.path]["value_type"].startswith("int"):
                if value != int(value):
                    raise ValueError("This cockpit switch requires an integer position")
                value = int(value)
            axes = {path: name for name, (path, _flag) in _AXES.items()}
            axes.update({"sim/cockpit2/controls/yoke_pitch_ratio": "pitch",
                         "sim/cockpit2/controls/yoke_roll_ratio": "roll"})
            if item.path in axes:
                return self.set_flight_controls(**{axes[item.path]: value})
            if item.path == _THROTTLE:
                return self.set_flight_controls(throttle=value, engine_index=item.index)
            if item.path in _TRIMS.values():
                return self.set_flight_controls(**{next(name for name, path in _TRIMS.items() if path == item.path): value})
            for name, path in _LEVERS.items():
                if item.path == path:
                    return self.set_flight_controls(**{name: bool(value) if name == "gear_down" else value})
            # Plugin-specific throttle/reverser levers need their native
            # actuator logic; yield a previous manual throttle override.
            self._write([(item.path, value, item.index)], automatic_throttle="throttle" in item.path)
            if (control in self._manual_controls() and control != "throttle"):
                self._cancel_timers([(control, None)])
            throttle_lever = (control == "throttle" or control.startswith("throttle_")
                              or ("throttle" in item.path and "autothrottle" not in item.path))
            if throttle_lever:
                self._cancel_timers(key for key in self._timed_inputs
                                    if key[0] == "throttle" and (item.index is None or key[1] == item.index))
            if item.path in (_PARKING_BRAKE, "sim/flightmodel/controls/parkbrake"):
                self._cancel_timers([("parking_brake", None)])
            result = self._ack("cockpit_control", {"control": control, "value": value},
                               expirations=self._expirations(), **self._post_action_manual_check())
            self._publish_control(result, "input_applied")
            return result

    def press_cockpit_button(self, control: str, duration_s: float = .1):
        if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not 0 <= duration_s <= 2:
            raise ValueError("Button duration must be between 0 and 2 seconds")
        with self._lock:
            self._connect()
            item = self._control(control, "button")
            self._require_manual_flight()
            self._claim_session()
            self._api.command(item.path, duration=duration_s)
            details = self._post_action_manual_check()
            return self._ack("cockpit_button", {"control": control, "duration_s": duration_s}, **details)

    def read_navigation(self):
        """Read the operator-selected GPS/chart display without control locking."""
        # Airport loading, chart rendering, and file writes must not delay
        # timed input returns, which use the separate aircraft-control lock.
        with self._navigation_lock:
            if self._closed:
                raise RuntimeError("This pilot session is closed")
            if self._navigation is None:
                from .pilot_navigation import PilotNavigation
                api = SimAPI(self.base_url, timeout_s=2, control_transport="rest", read_concurrency=6)
                try:
                    helper = PilotNavigation(_NavigationReadAPI(api), xplane_path=self.xplane_path,
                                             log_dir=self.log_dir / "navigation",
                                             airport=self.navigation_airport, runway=self.navigation_runway,
                                             archive=getattr(self, "_archive", None))
                except Exception:
                    api.close()
                    raise
                self._navigation_api, self._navigation = api, helper
            return self._navigation.read_navigation()

    def navigation_snapshot(self):
        return self.read_navigation()[0]

    def read_fresh_navigation(self, *, not_before_ns):
        with self._navigation_lock:
            if self._closed:
                raise RuntimeError("This pilot session is closed")
            if self._navigation is None:
                self.read_navigation()
            return self._navigation.read_fresh_navigation(not_before_ns=not_before_ns)

    def read_stream_navigation(self, *, not_before_ns=0):
        with self._navigation_lock:
            if self._closed:
                raise RuntimeError("This pilot session is closed")
            if self._navigation is None:
                self.read_navigation()
            if self._navigation_stream is None:
                from .pilot_navigation import PilotNavigationStream
                self._navigation_stream = PilotNavigationStream(
                    urlsplit(self.base_url).hostname, rate_hz=self.instrument_rate_hz)
            return self._navigation.read_stream_navigation(self._navigation_stream, not_before_ns=not_before_ns)

    def _verify_instrument_aircraft(self, api):
        if self.fresh_rref_guards:
            aircraft = api.read_many((_AIRCRAFT_REF,))[_AIRCRAFT_REF]
        else:
            aircraft = api.read(_AIRCRAFT_REF)
        if normalize_aircraft_path(aircraft).casefold() != get_aircraft("c172").relative_path.casefold():
            raise RuntimeError("Numeric instruments currently support the stock C172 SP six-pack; use the cockpit view for other aircraft")

    def read_instruments(self, *, not_before_ns=None):
        """Read cockpit indications and manual positions, independently of controls."""
        with self._instruments_lock:
            if self._closed:
                raise RuntimeError("This pilot session is closed")
            if self._instruments is None:
                from .pilot_instruments import PilotInstruments
                api = SimAPI(self.base_url, timeout_s=.2, control_transport="rest",
                             fresh_rref_guards=self.fresh_rref_guards)
                try:
                    self._verify_instrument_aircraft(api)
                    source = _InstrumentsReadAPI(api, urlsplit(self.base_url).hostname, self.instrument_rate_hz,
                                                 shared_flight_data=self.shared_flight_data)
                    helper = PilotInstruments(source, log_dir=self.log_dir / "instruments",
                                              archive=getattr(self, "_archive", None),
                                              shared_flight_data=self.shared_flight_data)
                except Exception:
                    api.close()
                    raise
                self._instruments_api, self._instruments = api, helper
            elif not_before_ns is not None and self.fresh_rref_guards:
                # These are independent read-only transports. Start the fresh
                # instrument subscription while the exact aircraft identity
                # check runs, but never return a sample until that check passes.
                if self._instrument_identity_pool is None:
                    self._instrument_identity_pool = ThreadPoolExecutor(
                        max_workers=1, thread_name_prefix="pilot-instrument-identity")
                identity = self._instrument_identity_pool.submit(
                    self._verify_instrument_aircraft, self._instruments_api)
                try:
                    sample = self._instruments.read_instruments(not_before_ns=not_before_ns)
                except BaseException:
                    try:
                        identity.result()
                    except Exception:
                        logger.exception("Aircraft identity check also failed during instrument sampling")
                    raise
                identity.result()
                return sample
            else:
                self._verify_instrument_aircraft(self._instruments_api)
            return self._instruments.read_instruments(not_before_ns=not_before_ns)

    def start_public_buffer(self):
        """Start observation-only collectors; they never choose or write inputs."""
        with self._public_buffer_lock:
            if self._closed or self._public_buffer_stopping:
                raise RuntimeError("This pilot session is closed")
            if self._public_buffer is None:
                from .pilot_buffer import PilotObservationBuffer
                # Strict post-action feedback only consumes the navigation
                # data. Rendering and archiving a chart on the periodic read
                # can block that same provider's fresh-read lock for seconds.
                if self.stream_navigation:
                    navigation_reader = lambda: self.read_stream_navigation()
                    navigation_after_reader = lambda boundary: self.read_stream_navigation(not_before_ns=boundary)
                else:
                    navigation_reader = ((lambda: self.read_fresh_navigation(not_before_ns=time.perf_counter_ns()))
                                         if self.fresh_navigation_after_action else (lambda: self.read_navigation()[0]))
                    navigation_after_reader = lambda boundary: self.read_fresh_navigation(not_before_ns=boundary)
                navigation_options = ({"navigation_after_reader": navigation_after_reader}
                                      if self.fresh_navigation_after_action else {})
                self._public_buffer = PilotObservationBuffer(
                    lambda: self.read_instruments(),
                    navigation_reader, log_dir=self.log_dir / "buffer",
                    instrument_after_reader=lambda boundary: self.read_instruments(not_before_ns=boundary),
                    archive=getattr(self, "_archive", None),
                    instrument_interval_s=self.instrument_interval_s, navigation_interval_s=self.navigation_interval_s, max_age_s=1.5,
                    **navigation_options)
                self._public_buffer.start()
                self._log("public_buffer_started", instruments_interval_s=self.instrument_interval_s, navigation_interval_s=self.navigation_interval_s,
                          scope="Read-only public instruments/navigation; no control decisions")

    def begin_public_update(self, require_after_ns):
        self.start_public_buffer()
        with self._public_buffer_lock:
            if self._public_buffer is not None:
                self._public_buffer.begin_instrument_update(require_after_ns)
                if self.fresh_navigation_after_action:
                    self._public_buffer.begin_navigation_update(require_after_ns)

    def public_buffer_snapshot(self, *, require_after_ns=None, timeout_s=.75):
        self.start_public_buffer()
        with self._public_buffer_lock:
            buffer = self._public_buffer
        if buffer is None:
            raise RuntimeError("The pilot observation buffer is closed")
        result = buffer.snapshot(require_after_ns=require_after_ns, timeout_s=timeout_s)
        if self.early_post_apply_observation:
            result["buffer"]["latest_control_applied_ns"] = self._latest_control_applied_ns
        return result

    def _check_observation_without_control_lock(self):
        """Check aircraft and cockpit view on a separate read-only connection."""
        if self._aircraft_path is None:
            with self._lock:
                self._connect(require_interior=True)
            return
        with self._observation_check_lock:
            if self._closed:
                raise RuntimeError("This pilot session is closed")
            view_ref = "sim/graphics/view/view_is_external"
            if self._observation_check_api is None:
                self._observation_check_api = SimAPI(
                    self.base_url, timeout_s=2., control_transport="rest", read_concurrency=2)
                # Reuse discovered IDs, never cached values, on the independent
                # connection so it can check both fields without a cold lookup.
                cache = getattr(self._observation_check_api, "cache_dataref_metadata", None)
                if callable(cache) and all(name in self._metadata for name in (_AIRCRAFT_REF, view_ref)):
                    cache([self._metadata[_AIRCRAFT_REF], self._metadata[view_ref]])
            values = self._observation_check_api.read_many((_AIRCRAFT_REF, view_ref))
            relative = normalize_aircraft_path(values[_AIRCRAFT_REF])
            if relative.casefold() != self._aircraft_path.casefold():
                self.release_controls(center_inputs=False)
                raise RuntimeError("The loaded aircraft changed. Use describe_controls to review its new controls.")
            if values[view_ref] != 0:
                raise RuntimeError("Select an interior cockpit view with the look tool before observing")

    def look(self, yaw_deg=0., pitch_deg=0., zoom=1.):
        for name, value, low, high in (("yaw", yaw_deg, -180, 180), ("pitch", pitch_deg, -90, 90), ("zoom", zoom, .5, 4)):
            if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"Invalid pilot {name} value")
        with self._lock:
            self._connect()
            self._claim_session()
            self._api.command(_COCKPIT)
            if self._head_z is None:
                self._head_z = self._api.read("sim/graphics/view/pilots_head_z")
            # Leaning adjusts the eye position while leaving graphics settings intact.
            self._write([("sim/graphics/view/pilots_head_psi", yaw_deg, None),
                         ("sim/graphics/view/pilots_head_the", pitch_deg, None),
                         ("sim/graphics/view/pilots_head_z", self._head_z - .15 * math.log2(zoom), None)])
            return self._ack("look", {"yaw_deg": yaw_deg, "pitch_deg": pitch_deg, "zoom": zoom})

    def observe_cockpit(self, *, not_before_ns=None, timeout_s=8., with_capture_info=False):
        if not_before_ns is not None and (type(not_before_ns) is not int or not_before_ns <= 0):
            raise ValueError("The capture freshness boundary must be a positive host timestamp")
        if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Capture timeout must be finite and positive")
        if type(with_capture_info) is not bool:
            raise ValueError("with_capture_info must be boolean")
        if self.early_post_apply_observation:
            self._check_observation_without_control_lock()
        else:
            with self._lock:
                self._connect(require_interior=True)
        # Capture may take several seconds. It must not delay timed input returns.
        payload = (capture_cockpit_png() if not_before_ns is None and timeout_s == 8.
                   else capture_cockpit_png(timeout_s, not_before_ns=not_before_ns))
        from .pilot_capture import get_last_capture_info
        capture_info = get_last_capture_info()
        from PIL import Image
        with Image.open(BytesIO(payload)) as frame:
            width, height = frame.size
        name = f"cockpit-{time.perf_counter_ns()}.png"
        if self._archive is None:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            (self.log_dir / name).write_bytes(payload)
        else:
            self._archive.submit(self.log_dir / name, payload)
        self._log("cockpit_observed", file=name, width=width, height=height, capture=capture_info)
        return (payload, capture_info) if with_capture_info else payload

    def release_controls(self, *, center_inputs=True):
        with self._lock:
            had_timers = bool(self._timed_inputs)
            self._cancel_timers()
            errors = []
            had_inputs = bool(self._owned or self._lease or had_timers)
            centered_axes, centered_controls = [], []
            if self._api is not None:
                for name in tuple(self._held_axes) if center_inputs else ():
                    path, flag = _AXES[name]
                    try:
                        if flag in self._owned and self._api.read(flag) == self._owned[flag][1]:
                            self._api.write(path, 0.)
                            centered_axes.append(name)
                            centered_controls.append(name)
                    except Exception as exc:
                        errors.append(str(exc))
                for name in tuple(self._held_brakes) if center_inputs else ():
                    try:
                        if _BRAKE_OVERRIDE in self._owned and self._api.read(_BRAKE_OVERRIDE) == self._owned[_BRAKE_OVERRIDE][1]:
                            self._api.write(_LEVERS[name], 0.)
                            centered_controls.append(name)
                    except Exception as exc:
                        errors.append(str(exc))
                for flag, (before, assigned) in tuple(self._owned.items()):
                    try:
                        if self._api.read(flag) == assigned:
                            self._api.write(flag, before)
                        del self._owned[flag]
                    except Exception as exc:
                        errors.append(str(exc))
            if not self._owned:
                self._held_axes.clear()
                self._held_brakes.clear()
                if self._lease is not None:
                    self._lease.close()
                    self._lease = None
            if errors:
                self._log("release_failed", errors=errors)
                result = self._ack("controls_release_failed", {name: 0. for name in centered_controls},
                                   applied=False, expirations=[], error="Some aircraft controls could not be released.")
                self._publish_control(result, "input_failed")
                raise RuntimeError("Some aircraft controls could not be released. Check the supervisor log.")
            if self._api is not None:
                self._api.close()
                self._api = None
            # Aircraft plugins can register new IDs when the next trial loads.
            self._aircraft_path = self._definition = None
            self._catalog = {}
            self._metadata = {}
            self._commands = set()
            centered_axes.sort()
            centered_controls.sort()
            result = {"released": True, "centered_axes": centered_axes, "centered_controls": centered_controls,
                      "expirations": []}
            if had_inputs:
                result = self._ack("controls_released", {name: 0. for name in centered_controls}, **result)
                self._publish_control(result, "input_released")
            return result

    def close(self):
        with self._public_buffer_lock:
            self._public_buffer_stopping = True
            buffer = self._public_buffer
            self._public_buffer = None
        if buffer is not None:
            try:
                result = buffer.close(timeout_s=1.)
                self._log("public_buffer_stopped", result=result)
            except Exception:
                # Observation-reader shutdown must not prevent control handback.
                logger.exception("Pilot observation buffer shutdown was delayed")
        try:
            with self._lock:
                try:
                    released = self.release_controls()
                    publisher = getattr(self, "activity", None)
                    if publisher is not None:
                        try:
                            publisher.finish_tool("release_controls", result=released)
                        except Exception:
                            logger.exception("Pilot disconnect activity update failed")
                finally:
                    self._closed = True
                    if self._api is not None:
                        self._api.close()
                    from .pilot_capture import shutdown_capture_worker
                    shutdown_capture_worker()
        finally:
            with self._observation_check_lock:
                api = self._observation_check_api
                self._observation_check_api = None
                if api is not None:
                    api.close()
            with self._navigation_lock:
                api = self._navigation_api
                stream = self._navigation_stream
                self._navigation = self._navigation_api = None
                self._navigation_stream = None
                try:
                    if stream is not None:
                        stream.close()
                finally:
                    if api is not None:
                        api.close()
            with self._instruments_lock:
                api = self._instruments_api
                helper = self._instruments
                pool = self._instrument_identity_pool
                self._instruments = self._instruments_api = None
                self._instrument_identity_pool = None
                try:
                    if pool is not None:
                        pool.shutdown(wait=True, cancel_futures=True)
                    if helper is not None and hasattr(helper, "close"):
                        helper.close()
                finally:
                    if api is not None:
                        api.close()
