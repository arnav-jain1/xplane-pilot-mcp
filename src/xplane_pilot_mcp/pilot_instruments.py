"""Read-only, rounded indications and manual control positions for the pilot.

The default profile follows the stock C172 SP's six-pack instruments. An
explicit shared-flight-data profile adds the user's requested simulator height
and ground flag, plus rounded true airspeed; it never substitutes these values
for a failed cockpit indication.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import threading
import time

from .datarefs import DatarefSpec
from .telemetry import TelemetrySnapshot, decode_response, encode_request

_PAUSED = "sim/time/paused"
_CACHE_WINDOW_NS = 200_000_000


@dataclass(frozen=True)
class _Reading:
    section: str
    name: str
    path: str
    resolution: float
    source: str
    index: int | None = None
    minimum: float | None = None
    maximum: float | None = None
    heading: bool = False


_READINGS = (
    _Reading("instruments", "heading_magnetic_deg",
             "sim/cockpit2/gauges/indicators/heading_vacuum_deg_mag_pilot", 1,
             "Pilot directional gyro, magnetic", heading=True),
    _Reading("instruments", "compass_magnetic_deg", "sim/cockpit/misc/compass_indicated", 1,
             "Magnetic compass", heading=True),
    _Reading("instruments", "pitch_deg", "sim/cockpit2/gauges/indicators/pitch_vacuum_deg_pilot", .5,
             "Pilot vacuum attitude indicator"),
    _Reading("instruments", "roll_deg", "sim/cockpit2/gauges/indicators/roll_vacuum_deg_pilot", .5,
             "Pilot vacuum attitude indicator"),
    _Reading("instruments", "indicated_airspeed_kt", "sim/cockpit2/gauges/indicators/airspeed_kts_pilot", 1,
             "Pilot airspeed indicator", minimum=0),
    _Reading("instruments", "indicated_altitude_ft", "sim/cockpit2/gauges/indicators/altitude_ft_pilot", 10,
             "Pilot barometric altimeter; not terrain height"),
    _Reading("instruments", "vertical_speed_fpm", "sim/cockpit2/gauges/indicators/vvi_fpm_pilot", 50,
             "Pilot vertical-speed indicator; positive is climb"),
    _Reading("instruments", "slip_ball_deflection_deg", "sim/cockpit2/gauges/indicators/slip_deg", .5,
             "Slip/skid ball indication; not aerodynamic sideslip angle"),
    _Reading("instruments", "engine_1_rpm", "sim/cockpit2/engine/indicators/engine_speed_rpm", 10,
             "Engine tachometer", index=0, minimum=0),
    _Reading("instruments", "barometer_setting_inhg", "sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot", .01,
             "Pilot altimeter pressure setting", minimum=0),
    _Reading("control_positions", "pitch_yoke_ratio", "sim/joystick/yoke_pitch_ratio", .01,
             "Manual pitch input; positive pulls back", minimum=-1, maximum=1),
    _Reading("control_positions", "roll_yoke_ratio", "sim/joystick/yoke_roll_ratio", .01,
             "Manual roll input; positive commands right", minimum=-1, maximum=1),
    _Reading("control_positions", "rudder_pedal_ratio", "sim/joystick/yoke_heading_ratio", .01,
             "Manual pedal input; positive commands right", minimum=-1, maximum=1),
    _Reading("control_positions", "throttle_1_lever_ratio", "sim/cockpit2/engine/actuators/throttle_ratio", .01,
             "Engine 1 throttle handle; not thrust or effective power", index=0, minimum=0, maximum=1),
    _Reading("control_positions", "flap_handle_ratio", "sim/cockpit2/controls/flap_handle_request_ratio", .01,
             "Flap handle position; zero retracted, one fully extended", minimum=0, maximum=1),
    _Reading("control_positions", "flap_indicator_ratio", "sim/cockpit2/controls/flap_handle_deploy_ratio", .01,
             "Cockpit flap deployment indication; can lag the handle", minimum=0, maximum=1),
    _Reading("control_positions", "elevator_trim_ratio", "sim/cockpit2/controls/elevator_trim", .01,
             "Manual elevator trim; negative nose-down, positive nose-up", minimum=-1, maximum=1),
    _Reading("control_positions", "left_brake_ratio", "sim/cockpit2/controls/left_brake_ratio", .01,
             "Left pedal brake input", minimum=0, maximum=1),
    _Reading("control_positions", "right_brake_ratio", "sim/cockpit2/controls/right_brake_ratio", .01,
             "Right pedal brake input", minimum=0, maximum=1),
    _Reading("control_positions", "parking_brake_ratio", "sim/cockpit2/controls/parking_brake_ratio", .01,
             "Parking-brake control position", minimum=0, maximum=1),
)

# Explicit opt-in: these are additional simulator data, not ordinary six-pack
# readings or a claim about what the analog C172 physically displays.
_SHARED_READINGS = (
    _Reading("instruments", "true_airspeed_kt",
             "sim/cockpit2/gauges/indicators/true_airspeed_kts_pilot", 1,
             "Pilot true airspeed indication in knots", minimum=0),
    _Reading("instruments", "height_agl_m", "sim/flightmodel/position/y_agl", .1,
             "Simulator height above terrain in metres", minimum=0),
    _Reading("instruments", "on_ground", "sim/flightmodel/failures/onground_any", 1,
             "Simulator ground-contact flag: 1 on ground, 0 airborne", minimum=0, maximum=1),
)

# The model and its matched teacher use the same finer cockpit attitude display.
_SHARED_ATTITUDE_FIELDS = {"heading_magnetic_deg", "pitch_deg", "roll_deg"}
_SHARED_PROFILE_READINGS = tuple(
    replace(item, resolution=.1) if item.name in _SHARED_ATTITUDE_FIELDS else item
    for item in _READINGS
) + _SHARED_READINGS

# A caller can enforce this exact boundary on a dedicated read-only transport.
INSTRUMENT_ALLOWED_READS = frozenset({(_PAUSED, None), *((item.path, item.index) for item in _READINGS)})
SHARED_INSTRUMENT_ALLOWED_READS = INSTRUMENT_ALLOWED_READS | frozenset(
    (item.path, item.index) for item in _SHARED_READINGS)
INSTRUMENT_DATAREFS = tuple(dict.fromkeys(path for path, _index in INSTRUMENT_ALLOWED_READS))


def _stream_refs(readings):
    return (DatarefSpec(_PAUSED, _PAUSED, "bool"),
            *(DatarefSpec(item.name, item.path if item.index is None else f"{item.path}[{item.index}]", "")
              for item in readings))


_STREAM_REFS = _stream_refs(_READINGS)


class PilotInstrumentStream:
    """Receive the allowlisted cockpit indications on one native RREF socket."""

    def __init__(self, host, *, port=49000, rate_hz=20, shared_flight_data=False):
        if type(rate_hz) is not int or not 1 <= rate_hz <= 100:
            raise ValueError("Instrument stream rate must be an integer in 1..100 Hz")
        if type(shared_flight_data) is not bool:
            raise ValueError("shared_flight_data must be a boolean")
        self._refs = _stream_refs(_SHARED_PROFILE_READINGS if shared_flight_data else _READINGS)
        self._rate_hz = rate_hz
        self._endpoint = (socket.gethostbyname(host), port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.settimeout(.05)
        self._condition = threading.Condition()
        self._closed = False
        self._failed = False
        self._ids = {}
        self._values = {}
        self._updated = {}
        self._sequence = self._generation = self._registered_ns = 0
        try:
            self._register()
            self._thread = threading.Thread(target=self._receive, name="pilot-instruments-rref", daemon=True)
            self._thread.start()
        except BaseException:
            self._socket.close()
            raise

    def _unsubscribe(self):
        for index, ref in self._ids.items():
            try:
                self._socket.sendto(encode_request(ref.path, index, 0), self._endpoint)
            except OSError:
                pass

    def _register(self):
        self._unsubscribe()
        self._generation += 1
        first = self._generation * len(self._refs)
        self._ids = dict(enumerate(self._refs, first))
        self._values.clear()
        self._updated.clear()
        # Registration provides the post-action lower bound. Old packets carry
        # different IDs even if they were already waiting in the receive queue.
        self._registered_ns = time.perf_counter_ns()
        self._renew()

    def _renew(self):
        for index, ref in self._ids.items():
            self._socket.sendto(encode_request(ref.path, index, self._rate_hz), self._endpoint)
        self._renew_at = time.monotonic() + 2.

    def _receive(self):
        try:
            while True:
                with self._condition:
                    if self._closed:
                        return
                    if time.monotonic() >= self._renew_at:
                        self._renew()
                try:
                    packet, sender = self._socket.recvfrom(65535)
                except TimeoutError:
                    continue
                stamp = time.perf_counter_ns()
                if sender[0] != self._endpoint[0]:
                    continue
                try:
                    pairs = decode_response(packet)
                except ValueError:
                    continue
                if len({index for index, _ in pairs}) != len(pairs):
                    continue
                with self._condition:
                    if self._closed:
                        return
                    accepted = [(self._ids[index].key, value) for index, value in pairs if index in self._ids]
                    if accepted:
                        self._sequence += 1
                        for name, value in accepted:
                            if math.isfinite(value):
                                self._values[name], self._updated[name] = value, stamp
                            else:
                                self._values.pop(name, None)
                                self._updated.pop(name, None)
                        self._condition.notify_all()
        except OSError:
            with self._condition:
                self._failed = True
                self._condition.notify_all()

    def snapshot(self, *, not_before_ns, timeout_s, clock_ns):
        deadline = time.monotonic() + timeout_s
        with self._condition:
            if not_before_ns is not None and self._registered_ns < not_before_ns and not self._closed:
                self._register()
            while not self._closed and not self._failed:
                now = clock_ns()
                floor = max(not_before_ns or 0, now - _CACHE_WINDOW_NS)
                if all(floor <= self._updated.get(ref.key, -1) <= now for ref in self._refs):
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._condition.wait(remaining)
            if not self._updated or self._closed or self._failed:
                return None, self._registered_ns
            sample = TelemetrySnapshot(self._values, self._updated, max(self._updated.values()), self._sequence)
            return sample, self._registered_ns

    def close(self):
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._unsubscribe()
            self._socket.close()
            self._condition.notify_all()
        self._thread.join(.25)
        if self._thread.is_alive():
            raise RuntimeError("Pilot instrument subscription did not stop")


def _numeric(value):
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None


def _quantized(value, reading):
    value = _numeric(value)
    if value is None or (reading.minimum is not None and value < reading.minimum - 1e-6
                         or reading.maximum is not None and value > reading.maximum + 1e-6):
        return None
    if reading.heading:
        value %= 360.
    # Tolerate float32 noise at documented control endpoints, without hiding
    # an actually out-of-range control as a valid endpoint.
    if reading.minimum is not None:
        value = max(value, reading.minimum)
    if reading.maximum is not None:
        value = min(value, reading.maximum)
    result = round(value / reading.resolution) * reading.resolution
    if reading.heading:
        result %= 360.
    return int(result) if reading.resolution >= 1 else round(result, 2)


class PilotInstruments:
    """Provide literal cockpit indications and approximate pilot input positions.

    The live session consumes one shared RREF stream. A read-only injected
    point reader also supports callers without a native subscription.
    Each delivery is archived exactly as returned.
    """

    def __init__(self, api, *, log_dir, clock_ns=None, acquisition_budget_s=.75, archive=None,
                 shared_flight_data=False):
        if (type(acquisition_budget_s) not in (int, float) or not math.isfinite(acquisition_budget_s)
                or not 0 < acquisition_budget_s <= 2):
            raise ValueError("Instrument acquisition budget must be finite and in (0, 2] seconds")
        if type(shared_flight_data) is not bool:
            raise ValueError("shared_flight_data must be a boolean")
        self.shared_flight_data = shared_flight_data
        self._readings = _SHARED_PROFILE_READINGS if shared_flight_data else _READINGS
        self.api = api
        self._archive = archive
        self.log_dir = Path(log_dir).resolve()
        self._clock_ns = clock_ns or time.perf_counter_ns
        self._lock = threading.RLock()
        self._sample = None
        self._sequence = self._deliveries = 0
        self.acquisition_budget_s = float(acquisition_budget_s)
        self._acquisition_budget_ns = round(acquisition_budget_s * 1e9)

    def _sample_instruments(self):
        started_ns = self._clock_ns()
        paused = None
        try:
            value = self.api.read(_PAUSED)
            if type(value) in (bool, int, float) and value in (0, 1):
                paused = bool(value)
        except Exception:
            pass
        output = {"instruments": {}, "control_positions": {}}
        read_at, budget_skipped = {}, []
        for item in self._readings:
            if self._clock_ns() - started_ns >= self._acquisition_budget_ns:
                output[item.section][item.name] = None
                read_at[item.name] = None
                budget_skipped.append(item.name)
                continue
            try:
                raw = self.api.read(item.path, item.index) if item.index is not None else self.api.read(item.path)
                value = _quantized(raw, item)
            except Exception:
                # Source diagnostics can contain private addresses or state.
                value = None
            output[item.section][item.name] = value
            read_at[item.name] = self._clock_ns()
        finished_ns = self._clock_ns()
        return self._format_sample(started_ns, finished_ns, paused, output, read_at, budget_skipped)

    def _sample_stream(self, not_before_ns):
        request_started_ns = self._clock_ns()
        budget = self.acquisition_budget_s if not_before_ns is not None else min(.15, self.acquisition_budget_s)
        sample, registered_ns = self.api.sample_instruments(not_before_ns=not_before_ns, timeout_s=budget,
                                                             clock_ns=self._clock_ns)
        now = self._clock_ns()
        timestamps = sample.updated_ns if sample is not None else {}
        values = sample.values if sample is not None else {}
        floor = max(not_before_ns or 0, now - _CACHE_WINDOW_NS)
        eligible = {key: stamp for key, stamp in timestamps.items() if floor <= stamp <= now}
        output = {"instruments": {}, "control_positions": {}}
        read_at = {}
        for item in self._readings:
            read_at[item.name] = timestamps.get(item.name)
            output[item.section][item.name] = _quantized(values[item.name], item) if item.name in eligible else None
        pause = values.get(_PAUSED) if _PAUSED in eligible else None
        paused = bool(pause) if pause in (0, 1) else None
        stamps = [stamp for name, stamp in eligible.items()
                  if name == _PAUSED or any(output[section].get(name) is not None for section in output)]
        started = min(stamps, default=now)
        finished = max(stamps, default=now)
        public = self._format_sample(started, finished, paused, output, read_at, [])
        public.update({
            "transport": "xplane_udp_rref",
            "transport_consumer_wait_ms": (now - request_started_ns) / 1e6,
            "transport_sequence": sample.sequence if sample is not None else None,
            "stream_registered_monotonic_ns": registered_ns,
            "transport_observed_monotonic_ns": sample.received_ns if sample is not None else None,
            "pause_sampled_monotonic_ns": timestamps.get(_PAUSED),
            "field_max_age_s": .2,
            "withheld_fields": {
                key: ("before_required_time" if not_before_ns is not None and stamp < not_before_ns else "stale")
                for key, stamp in timestamps.items() if key != _PAUSED and key not in eligible
            },
            "acquisition_budget_note": "Waits for eligible RREF receipts within one acquisition budget.",
            "timing_note": ("Per-field timestamps are host UDP receipt times. Partial datagrams may arrive "
                            "separately. Simulator source times and source frame order are unavailable."),
        })
        if not any(value is not None for section in output.values() for value in section.values()):
            public["status"] = "instrument_stream_unavailable"
            public["note"] = "No fresh cockpit indications arrived within the instrument acquisition budget."
        return public

    def _format_sample(self, started_ns, finished_ns, paused, output, read_at, budget_skipped):
        self._sequence += 1
        if paused is True:
            status = "paused_indications_unverified"
            note = ("Literal indicated values read while paused. Instruments are frozen and may retain startup or "
                    "previous-flight readings; initialization and instrument serviceability are unverified. "
                    "Control positions remain readable for paused preparation.")
        elif paused is None:
            status = "pause_state_unavailable"
            note = ("Literal indicated values; pause state, instrument initialization and serviceability are unverified. "
                    "Do not assume these indications establish physical aircraft state.")
        else:
            status = "instrument_indications"
            note = ("Literal cockpit indications and manual control positions, rounded for the pilot. "
                    "Instrument serviceability and startup settling are unverified; no physics-truth fallback is used.")
        if budget_skipped:
            note += (" Partial sample: the acquisition budget was reached. Unread fields are unavailable; "
                     "they are not zero and are not replaced with previous readings.")
        if self.shared_flight_data:
            note += (" The shared profile gives heading, pitch and roll to 0.1 degrees and adds true airspeed, "
                     "simulator AGL height and ground-contact state.")
        return {"schema_version": "pilot_instruments_v1",
                "profile": "stock_c172_sp_shared_flight_data_v1" if self.shared_flight_data else "stock_c172_sp_six_pack",
                "sample_sequence": self._sequence, "sample_started_monotonic_ns": started_ns,
                "sample_finished_monotonic_ns": finished_ns, "sampled_monotonic_ns": finished_ns,
                "sampled_utc": datetime.now(timezone.utc).isoformat(),
                "acquisition_ms": max(0., (finished_ns - started_ns) / 1e6),
                "acquisition_budget_s": self.acquisition_budget_s,
                "budget_exhausted": bool(budget_skipped), "budget_skipped_fields": budget_skipped,
                "acquisition_budget_note": ("Budget is checked between API read attempts, including the initial pause read. "
                                            "An in-progress read may overrun it by that transport's request timeouts."),
                "simulation_paused_at_sample": paused, "status": status, "note": note,
                **output, "field_sampled_monotonic_ns": read_at,
                "unavailable_fields": [item.name for item in self._readings if output[item.section][item.name] is None],
                "resolution": {item.name: item.resolution for item in self._readings},
                "sources": {item.name: item.source for item in self._readings},
                "timing_note": ("Sequential host reads are not an atomic simulator frame. Per-field timestamps mark "
                                "read completion, not simulator source timestamps. Age is time since that read."),
                "reference_note": ("Headings are magnetic. Pitch positive is nose-up; roll positive is right bank. "
                                   "IAS is not GPS ground speed. Altitude is the indicated barometric altitude, not AGL. "
                                   "Input ratios describe positions, not target attitudes or surface deflection.")}

    def read_instruments(self, *, not_before_ns=None) -> dict:
        if not_before_ns is not None and (type(not_before_ns) is not int or not_before_ns < 0):
            raise ValueError("Instrument freshness must be a nonnegative host timestamp")
        with self._lock:
            now = self._clock_ns()
            if not_before_ns is not None and not_before_ns > now:
                raise ValueError("Cannot sample instruments after a future host timestamp")
            streamed = hasattr(self.api, "sample_instruments")
            cached = (not streamed and self._sample is not None
                      and 0 <= now - self._sample["sample_finished_monotonic_ns"] < _CACHE_WINDOW_NS
                      and (not_before_ns is None or self._sample["sample_started_monotonic_ns"] >= not_before_ns))
            if not cached:
                self._sample = (self._sample_stream(not_before_ns) if streamed else self._sample_instruments())
            public = deepcopy(self._sample)
            self._deliveries += 1
            delivered_ns = self._clock_ns()
            public["delivery"] = {"sequence": self._deliveries, "returned_monotonic_ns": delivered_ns,
                                  "returned_utc": datetime.now(timezone.utc).isoformat(), "cached": cached,
                                  "sample_age_s": max(0., (delivered_ns - public["sample_finished_monotonic_ns"]) / 1e9),
                                  "cache_window_s": .2,
                                  "freshness_required_after_ns": not_before_ns}
            public["field_age_s_at_delivery"] = {
                name: None if read_ns is None else max(0., (delivered_ns - read_ns) / 1e9)
                for name, read_ns in public["field_sampled_monotonic_ns"].items()}
            stem = f"instruments-{self._deliveries:06d}-{delivered_ns}.json"
            if self._archive is not None:
                if not self._archive.submit(self.log_dir / stem, public):
                    public["delivery"]["archive_error"] = "Instrument recording is temporarily unavailable."
            else:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                (self.log_dir / stem).write_text(json.dumps(public, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            return public

    def close(self):
        if hasattr(self.api, "sample_instruments"):
            self.api.close()
