"""Publish pilot tool activity and accepted input requests for a local overlay.

These records describe the tool boundary and requested control positions. They
contain no simulator telemetry and make no claim about model activity between
tool calls.
"""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import threading
import time
from typing import Mapping
from uuid import uuid4


from .defaults import DEFAULT_LOG_DIR

DEFAULT_STATE_PATH = DEFAULT_LOG_DIR / "live-pilot/state.json"
_INPUTS = ("pitch", "roll", "rudder", "throttle", "elevator_trim", "aileron_trim",
           "rudder_trim", "flaps", "gear_down", "speedbrake", "left_brake",
           "right_brake", "wheel_brake", "parking_brake")
_BOOLEAN_INPUTS = {"gear_down", "parking_brake"}
# Windows readers can temporarily prevent replacement. The direct path keeps
# its 30 ms budget; the background writer can retry longer without holding a
# flight-input lock or losing an otherwise valid activity snapshot.
_REPLACE_RETRY_DELAYS = (.001, .002, .004, .008, .015)
_ARCHIVE_REPLACE_RETRY_DELAYS = (*_REPLACE_RETRY_DELAYS, .03, .06, .12, .24, .48)
_PHASES = {
    "unpause": "starting_trial",
    "observe_cockpit": "observing", "describe_controls": "observing",
    "look": "looking", "set_flight_controls": "applying_input",
    "set_cockpit_control": "applying_input", "press_cockpit_button": "applying_input",
    "release_controls": "applying_input",
}
_NOTES = {
    "starting_trial": "Unpausing the prepared flight. Recording stays under operator control.",
    "observing": "Reading a cockpit image or the available controls.",
    "looking": "Changing the pilot's cockpit view.",
    "applying_input": "Applying a requested cockpit input.",
    "awaiting_action": "Between tools; model activity is unavailable.",
    "error": "The last pilot tool reported an error.",
    "disconnected": "The pilot activity publisher is disconnected.",
}


def _clock() -> tuple[int, str]:
    return time.perf_counter_ns(), datetime.now(timezone.utc).isoformat()


class PilotActivity:
    """Atomically publish one pilot session's public activity and input state."""

    def __init__(self, path=None, *, heartbeat_s=1., archive=None):
        if not isinstance(heartbeat_s, (int, float)) or not math.isfinite(heartbeat_s) or heartbeat_s <= 0:
            raise ValueError("heartbeat_s must be finite and positive")
        self.path = Path(path or os.environ.get("AUTOLAND_PILOT_STATE") or DEFAULT_STATE_PATH).resolve()
        self.journal_path = self.path.with_suffix(".events.jsonl")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._archive = archive
        self._stop = threading.Event()
        self._heartbeat_s = float(heartbeat_s)
        self._closed = False
        self._active = []
        self._sequence = 0
        self.last_write_error = None
        now, utc = _clock()
        self._state = {
            "schema_version": "pilot_activity_v1", "session_id": uuid4().hex,
            "phase": "awaiting_action", "active_tool": None,
            "phase_started_ns": now, "phase_started_utc": utc,
            "updated_ns": now, "updated_utc": utc,
            "public_note": _NOTES["awaiting_action"],
            "requested_inputs": {name: None for name in _INPUTS},
            "input_timestamps": {}, "throttle_by_engine": {},
            "throttle_engine_timestamps": {}, "last_input_ns": None,
            "last_input_utc": None, "last_cockpit_request": None,
            "control_sequence": 0, "expirations": [],
            "last_automatic_input_ns": None, "last_automatic_input_utc": None,
            "automatic_input_errors": {},
            "error": None, "scope": "accepted_input_requests_only",
            "freshness": {"heartbeat_ns": now, "heartbeat_utc": utc, "stale_after_s": max(3., 3 * self._heartbeat_s)},
        }
        self._commit("connected", None, now, utc)
        self._thread = threading.Thread(target=self._heartbeat, name="pilot-activity", daemon=True)
        self._thread.start()

    def _set_phase(self, phase, tool, now, utc):
        self._state.update(phase=phase, active_tool=tool, phase_started_ns=now,
                           phase_started_utc=utc, public_note=_NOTES[phase])

    def _view(self, now):
        state = deepcopy(self._state)
        state["phase_elapsed_s"] = max(0., (now - state["phase_started_ns"]) / 1e9)
        last_input = state["last_input_ns"]
        state["last_input_age_s"] = None if last_input is None else max(0., (now - last_input) / 1e9)
        state["freshness"]["age_s"] = max(0., (now - state["freshness"]["heartbeat_ns"]) / 1e9)
        state["publisher_error"] = self.last_write_error
        if state["automatic_input_errors"]:
            state["error"] = state["error"] or "; ".join(state["automatic_input_errors"].values())
            if state["phase"] == "awaiting_action":
                state["phase"] = "error"
        return state

    def snapshot(self) -> dict:
        with self._lock:
            return self._view(time.perf_counter_ns())

    def _atomic_write(self, state):
        temporary = self.path.with_name(f".{self.path.name}.{uuid4().hex}.tmp")
        delays = _ARCHIVE_REPLACE_RETRY_DELAYS if self._archive is not None else _REPLACE_RETRY_DELAYS
        try:
            temporary.write_text(json.dumps(state, allow_nan=False, indent=2) + "\n", encoding="utf-8")
            for attempt in range(len(delays) + 1):
                try:
                    temporary.replace(self.path)
                    return
                except PermissionError:
                    if attempt == len(delays):
                        raise
                    time.sleep(delays[attempt])
        finally:
            temporary.unlink(missing_ok=True)

    def _commit(self, event, tool, now, utc, **details):
        self._state["freshness"].update(heartbeat_ns=now, heartbeat_utc=utc)
        if event is not None:
            self._sequence += 1
            self._state.update(updated_ns=now, updated_utc=utc)
            self._state["event"] = {"kind": event, "tool": tool, "sequence": self._sequence,
                                    "monotonic_ns": now, "utc": utc, **details}
        state = self._view(now)
        state["publisher_error"] = None
        if self._archive is not None:
            accepted = self._archive.submit(self.path, state, writer=self._atomic_write)
            if event is not None:
                journaled = self._archive.submit(self.journal_path, state, append=True)
                accepted = accepted and journaled
            self.last_write_error = None if accepted else "Pilot activity archive queue is full or closed"
            return
        errors = []
        try:
            self._atomic_write(state)
        except OSError as exc:
            # Preserve the previous complete file. The next event or heartbeat
            # retries the latest in-memory state; a display fault must not
            # fail an accepted aircraft input or skip its activity journal.
            errors.append(str(exc))
            state["publisher_error"] = errors[-1]
        if event is not None:
            try:
                with self.journal_path.open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(state, allow_nan=False, separators=(",", ":")) + "\n")
            except OSError as exc:
                errors.append(str(exc))
        self.last_write_error = " | ".join(errors) if errors else None

    def _heartbeat(self):
        while not self._stop.wait(self._heartbeat_s):
            with self._lock:
                if self._closed:
                    return
                now, utc = _clock()
                try:
                    self._commit(None, None, now, utc)
                except OSError as exc:
                    self.last_write_error = str(exc)

    def begin_tool(self, name: str) -> dict:
        with self._lock:
            if self._closed:
                raise RuntimeError("Pilot activity publisher is closed")
            name = str(name)
            now, utc = _clock()
            self._active.append((name, now, utc))
            self._state["error"] = None
            self._set_phase(_PHASES.get(name, "observing"), name, now, utc)
            self._commit("tool_started", name, now, utc)
            return self._view(now)

    def _merge_inputs(self, values, now, utc):
        accepted = {}
        inputs = self._state["requested_inputs"]
        for name in _INPUTS:
            value = values.get(name)
            if value is None:
                continue
            if name in _BOOLEAN_INPUTS:
                if type(value) is not bool:
                    continue
            elif type(value) not in (int, float) or not math.isfinite(value):
                continue
            if name == "throttle":
                engine = values.get("engine_index")
                if type(engine) is int and 0 <= engine <= 15:
                    known = self._state["throttle_by_engine"]
                    known[str(engine)] = value
                    self._state["throttle_engine_timestamps"][str(engine)] = {"monotonic_ns": now, "utc": utc}
                    inputs["throttle"] = None
                else:
                    inputs["throttle"] = value
                    for engine in self._state["throttle_by_engine"]:
                        self._state["throttle_by_engine"][engine] = value
                        self._state["throttle_engine_timestamps"][engine] = {"monotonic_ns": now, "utc": utc}
            else:
                inputs[name] = value
            self._state["input_timestamps"][name] = {"monotonic_ns": now, "utc": utc}
            accepted[name] = value
        if accepted:
            self._state.update(last_input_ns=now, last_input_utc=utc)
        return accepted

    def _merge_control_event(self, result, now, utc, *, automatic=False):
        """Merge authoritative control revisions; late tool ACKs cannot undo expiry."""
        sequence = result.get("sequence")
        if type(sequence) is int:
            if sequence <= self._state["control_sequence"]:
                return {}
            self._state["control_sequence"] = sequence
        if isinstance(result.get("expirations"), list):
            self._state["expirations"] = deepcopy(result["expirations"])
        if result.get("applied") is False or result.get("error"):
            self._state["error"] = str(result.get("error") or "Timed input could not end")[:1000]
            if automatic:
                requested = result.get("requested") or {}
                keys = [f"{name}:{requested.get('engine_index')}" if name == "throttle" else name
                        for name in _INPUTS if name in requested]
                for key in keys or ["input"]:
                    self._state["automatic_input_errors"][key] = self._state["error"]
            return {}
        requested = result.get("requested")
        if not isinstance(requested, Mapping):
            return {}
        requested = dict(requested)
        control = requested.get("control")
        if not automatic and isinstance(control, str):
            self._state["last_cockpit_request"] = {"control": control, "value": requested.get("value"), "utc": utc}
            self._state.update(last_input_ns=now, last_input_utc=utc)
            if control in _INPUTS:
                requested[control] = requested.get("value")
            throttle = re.fullmatch(r"throttle_(\d+)", control)
            if throttle is not None:
                requested.update(throttle=requested.get("value"), engine_index=int(throttle[1]) - 1)
        previous_input = self._state["last_input_ns"], self._state["last_input_utc"]
        accepted = self._merge_inputs(requested, now, utc)
        prior_automatic_errors = set(self._state["automatic_input_errors"].values())
        for name in accepted:
            keys = [key for key in self._state["automatic_input_errors"]
                    if key == name or (name == "throttle" and key.startswith("throttle:") and (
                        requested.get("engine_index") is None or key == f"throttle:{requested['engine_index']}"))]
            for key in keys:
                self._state["automatic_input_errors"].pop(key)
        if self._state["error"] in prior_automatic_errors:
            self._state["error"] = None
        if automatic:
            self._state["last_input_ns"], self._state["last_input_utc"] = previous_input
            self._state.update(last_automatic_input_ns=now, last_automatic_input_utc=utc)
        return accepted

    def record_control_event(self, result, event="input_applied") -> dict:
        """Publish a scheduled input change without completing an active pilot tool."""
        with self._lock:
            now, utc = _clock()
            if self._closed:
                return self._view(now)
            result = result if isinstance(result, Mapping) else {}
            sequence = result.get("sequence")
            if type(sequence) is int and sequence <= self._state["control_sequence"]:
                return self._view(now)
            automatic = event != "input_applied"
            accepted = self._merge_control_event(result, now, utc, automatic=automatic)
            failure = result.get("error") or result.get("applied") is False
            if failure and not self._active:
                self._set_phase("error", None, now, utc)
            self._commit(event, "set_flight_controls", now, utc,
                         accepted_inputs=accepted, control_sequence=sequence,
                         automatic=automatic, applied_ns=result.get("applied_ns"),
                         expired_ns=result.get("expired_ns"), error=str(result.get("error")) if failure else None)
            return self._view(now)

    def finish_tool(self, name: str, values=None, result=None, error=None) -> dict:
        with self._lock:
            if self._closed:
                return self._view(time.perf_counter_ns())
            now, utc = _clock()
            name = str(name)
            for index, active in enumerate(self._active):
                if active[0] == name:
                    self._active.pop(index)
                    break
            requested = dict(values) if isinstance(values, Mapping) else {}
            response = result if isinstance(result, Mapping) else {}
            sequence = response.get("sequence")
            sequenced_control = type(sequence) is int and isinstance(response.get("expirations"), list)
            stale_control = sequenced_control and sequence <= self._state["control_sequence"]
            if isinstance(response.get("requested"), Mapping):
                requested.update(response["requested"])
            if error is None and (response.get("error") or response.get("isError")):
                error = response.get("error") or "Pilot tool failed"
            accepted = {}
            if error is None and response.get("applied") is not False:
                if name == "release_controls":
                    if not stale_control or sequence == self._state["control_sequence"]:
                        self._state["expirations"] = []
                        self._state["automatic_input_errors"] = {}
                    centered = response.get("centered_controls", response.get("centered_axes"))
                    if not isinstance(centered, (list, tuple)):
                        centered = [axis for axis in ("pitch", "roll", "rudder")
                                    if self._state["requested_inputs"][axis] is not None]
                    requested = {axis: 0. for axis in centered if axis in (
                        "pitch", "roll", "rudder", "left_brake", "right_brake", "wheel_brake")}
                if name in ("set_cockpit_control", "press_cockpit_button"):
                    control = requested.get("control")
                    cockpit_request = {"control": control, "utc": utc}
                    if name == "set_cockpit_control":
                        cockpit_request["value"] = requested.get("value")
                    else:
                        cockpit_request["duration_s"] = requested.get("duration_s", .1)
                    if not stale_control or sequence == self._state["control_sequence"]:
                        self._state["last_cockpit_request"] = cockpit_request
                    if not sequenced_control:
                        self._state.update(last_input_ns=now, last_input_utc=utc)
                if name == "set_cockpit_control":
                    value = requested.get("value")
                    if control in _INPUTS:
                        requested[control] = value
                    engine_throttle = re.fullmatch(r"throttle_(\d+)", str(control))
                    if engine_throttle is not None:
                        requested.update(throttle=value, engine_index=int(engine_throttle[1]) - 1)
                if name in ("set_flight_controls", "set_cockpit_control", "release_controls"):
                    if sequenced_control:
                        accepted = self._merge_control_event(response, now, utc)
                    else:
                        accepted = self._merge_inputs(requested, now, utc)
            if not stale_control:
                self._state["error"] = str(error)[:1000] if error is not None else None
            if self._active:
                active, started, started_utc = self._active[-1]
                self._set_phase(_PHASES.get(active, "observing"), active, started, started_utc)
            else:
                self._set_phase("error" if self._state["error"] is not None else "awaiting_action", None, now, utc)
            note = requested.get("public_note") or response.get("public_note")
            if isinstance(note, str) and note.strip():
                self._state["public_note"] = " ".join(note.split())[:500]
            self._commit("tool_failed" if error is not None else "tool_finished", name, now, utc,
                         accepted_inputs=accepted)
            return self._view(now)

    def close(self) -> None:
        self._stop.set()
        try:
            with self._lock:
                if self._closed:
                    return
                self._closed = True
                self._active.clear()
                now, utc = _clock()
                self._set_phase("disconnected", None, now, utc)
                self._commit("disconnected", None, now, utc)
        finally:
            if threading.current_thread() is not self._thread:
                self._thread.join(timeout=2.)
