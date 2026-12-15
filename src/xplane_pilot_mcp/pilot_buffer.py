"""Continuously refresh a read-only cache of public pilot observations.

Collectors only call the supplied observation readers. They never choose or
apply flight inputs. Source timestamps, rather than collector completion times,
determine freshness; old or failed readings are explicitly withheld.
"""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import threading
import time


def _seconds(value, name, *, zero=False, maximum=60):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or value < 0 or value > maximum):
        raise ValueError(f"{name} must be finite and within the supported range")
    if not zero and value == 0:
        raise ValueError(f"{name} must be positive")
    return float(value)


class PilotObservationBuffer:
    """Two independent, continuously sampled public-observation channels.

    Call ``start`` explicitly. ``snapshot`` never restarts a stopped collector.
    ``require_after_ns`` constrains the instrument sample's START. When an
    explicit navigation-after reader is configured, it also fences navigation;
    otherwise the slower GPS/map channel retains its independent cadence. A blocked reader
    cannot safely be killed; stop/close return its name after a bounded join.
    Readers must themselves have bounded I/O. A late result after stop is ignored.
    """

    def __init__(self, instrument_reader, navigation_reader=None, *, log_dir=None,
                 clock_ns=None, instrument_interval_s=.2, navigation_interval_s=1.,
                 max_age_s=1.5, instrument_after_reader=None, navigation_after_reader=None, archive=None):
        if not callable(instrument_reader) or (navigation_reader is not None and not callable(navigation_reader)):
            raise ValueError("Observation readers must be callable")
        self._readers = {"instruments": instrument_reader}
        self._instrument_after_reader = instrument_after_reader
        if navigation_after_reader is not None and (not callable(navigation_after_reader) or navigation_reader is None):
            raise ValueError("A fenced navigation reader needs a navigation source")
        self._navigation_after_reader = navigation_after_reader
        self._instrument_fence_ns = None
        self._navigation_fence_ns = None
        self._instrument_wake = threading.Event()
        self._navigation_wake = threading.Event()
        self._archive = archive
        if navigation_reader is not None:
            self._readers["navigation"] = navigation_reader
        self._intervals = {
            "instruments": _seconds(instrument_interval_s, "Instrument interval"),
            "navigation": _seconds(navigation_interval_s, "Navigation interval"),
        }
        self.max_age_s = _seconds(max_age_s, "Maximum observation age")
        self.log_dir = None if log_dir is None else Path(log_dir).resolve()
        self._clock_ns = clock_ns or time.perf_counter_ns
        self._condition = threading.Condition(threading.RLock())
        self._log_lock = threading.Lock()
        self._stop = threading.Event()
        self._threads = {}
        self._sources = {name: self._empty_source() for name in ("instruments", "navigation")}
        self._generation = self._sequence = 0
        self._running = self._closed = False
        self._started_ns = None
        self._archive_error = None

    @staticmethod
    def _empty_source():
        return {"sample": None, "sample_started_ns": None, "sample_finished_ns": None,
                "collected_ns": None, "attempt_count": 0, "refresh_count": 0,
                "error": None, "error_type": None, "sample_sequence": None}

    def _event(self, event, **details):
        if self.log_dir is None:
            return
        row = {"event": event, "host_monotonic_ns": self._clock_ns(),
               "utc": datetime.now(timezone.utc).isoformat(), **details}
        try:
            if self._archive is not None:
                if not self._archive.submit(self.log_dir / "events.jsonl", row, append=True):
                    self._archive_error = "Public buffer recording is temporarily unavailable."
                return
            with self._log_lock:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                with (self.log_dir / "events.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
        except OSError:
            self._archive_error = "Public buffer recording is temporarily unavailable."

    def start(self):
        with self._condition:
            if self._closed:
                raise RuntimeError("This pilot observation buffer is closed")
            if self._running:
                return self
            if any(thread.is_alive() for thread in self._threads.values()):
                raise RuntimeError("A previous observation reader is still stopping")
            self._generation += 1
            generation = self._generation
            self._stop = threading.Event()
            self._instrument_fence_ns = None
            self._navigation_fence_ns = None
            self._instrument_wake.clear()
            self._navigation_wake.clear()
            self._sources = {name: self._empty_source() for name in self._sources}
            self._running = True
            self._started_ns = self._clock_ns()
            self._threads = {name: threading.Thread(
                target=self._collect, args=(name, reader, generation, self._stop),
                name=f"pilot-public-{name}", daemon=True) for name, reader in self._readers.items()}
            self._event("buffer_started", generation=generation, sources=list(self._readers))
            for thread in self._threads.values():
                thread.start()
        return self

    @staticmethod
    def _validate_sample(name, returned, collected_ns):
        # JSON roundtrip both rejects nonfinite/unsupported values and detaches
        # the collector from mutable objects retained by a reader.
        sample = json.loads(json.dumps(returned, allow_nan=False))
        if not isinstance(sample, dict):
            raise ValueError("The observation reader did not return a dictionary")
        if name == "instruments":
            started = sample.get("sample_started_monotonic_ns")
            finished = sample.get("sample_finished_monotonic_ns", sample.get("sampled_monotonic_ns"))
            if type(started) is not int or started < 0:
                raise ValueError("Instrument sample start is unavailable")
        else:
            started = sample.get("sample_started_monotonic_ns")
            finished = sample.get("sampled_monotonic_ns", sample.get("sample_finished_monotonic_ns"))
            if started is not None and (type(started) is not int or started < 0):
                raise ValueError("Navigation sample start is invalid")
        if (type(finished) is not int or finished < 0 or finished > collected_ns
                or started is not None and started > finished):
            raise ValueError("Observation timestamps are invalid")
        sequence = sample.get("sample_sequence")
        return sample, started, finished, sequence if type(sequence) is int else None

    def _collect(self, name, reader, generation, stop):
        while not stop.is_set():
            begun = time.monotonic()
            with self._condition:
                if not self._running or generation != self._generation:
                    return
                self._sources[name]["attempt_count"] += 1
                fence = self._instrument_fence_ns if name == "instruments" else self._navigation_fence_ns
                wake = self._instrument_wake if name == "instruments" else self._navigation_wake
                after_reader = self._instrument_after_reader if name == "instruments" else self._navigation_after_reader
                wake.clear()
            try:
                returned = after_reader(fence) if fence is not None and after_reader else reader()
                collected = self._clock_ns()
                sample, started, finished, sequence = self._validate_sample(name, returned, collected)
                error_type = None
            except Exception as exc:
                collected = self._clock_ns()
                sample = started = finished = sequence = None
                error_type = type(exc).__name__
            with self._condition:
                if stop.is_set() or not self._running or generation != self._generation:
                    return
                source = self._sources[name]
                if (name == "instruments" and fence == self._instrument_fence_ns and error_type is None
                        and sample.get("status") != "instrument_stream_unavailable"):
                    self._instrument_fence_ns = None
                if (name == "navigation" and fence is not None and fence == self._navigation_fence_ns
                        and error_type is None and started is not None and started >= fence):
                    self._navigation_fence_ns = None
                if error_type is None:
                    source.update(sample=sample, sample_started_ns=started, sample_finished_ns=finished,
                                  collected_ns=collected, sample_sequence=sequence, error=None, error_type=None)
                    source["refresh_count"] += 1
                else:
                    # A retained old sample is never presented as a successful
                    # refresh after its reader has failed.
                    source.update(error=f"The pilot {name} collector could not refresh readings.", error_type=error_type)
                refresh_count = source["refresh_count"]
                self._condition.notify_all()
            self._event("sample_accepted" if error_type is None else "sample_error", source=name,
                        generation=generation, sample_sequence=sequence, sample_started_ns=started,
                        sample_finished_ns=finished, collected_ns=collected, refresh_count=refresh_count,
                        **({"error_type": error_type} if error_type else {}))
            # Measure the navigation interval from completion. The map reader
            # may cache for one second; the streaming GPS reader returns the
            # newest received values and normally refreshes much faster.
            delay = (self._intervals[name] if name == "navigation" else
                     max(0., self._intervals[name] - (time.monotonic() - begun)))
            (wake if name == "instruments" or self._navigation_after_reader is not None else stop).wait(delay)

    def begin_instrument_update(self, require_after_ns):
        """Wake the collector to establish a transport fence after an action."""
        with self._condition:
            if not self._running or self._instrument_after_reader is None:
                return
            source = self._sources["instruments"]["sample"] or {}
            if ((source.get("stream_registered_monotonic_ns") or 0) >= require_after_ns
                    and source.get("status") != "instrument_stream_unavailable"):
                return
            if self._instrument_fence_ns is None or require_after_ns > self._instrument_fence_ns:
                self._instrument_fence_ns = require_after_ns
                self._instrument_wake.set()

    def begin_navigation_update(self, require_after_ns):
        """Wake the optional navigation reader for a post-action source read."""
        with self._condition:
            if not self._running or self._navigation_after_reader is None:
                return
            state = self._sources["navigation"]
            source = state["sample"] or {}
            if not state["error"] and (source.get("sample_started_monotonic_ns") or 0) >= require_after_ns:
                return
            if self._navigation_fence_ns is None or require_after_ns > self._navigation_fence_ns:
                self._navigation_fence_ns = require_after_ns
                self._navigation_wake.set()

    def _source_view(self, name, now, require_after_ns):
        source = self._sources[name]
        sample = source["sample"] or {}
        started, finished = source["sample_started_ns"], source["sample_finished_ns"]
        basis = started if name == "instruments" else finished
        age = None if basis is None else max(0., (now - basis) / 1e9)
        if name not in self._readers:
            status = "disabled"
        elif not self._running:
            status = "stopped"
        elif source["error"]:
            status = "error"
        elif source["sample"] is None:
            status = "missing"
        elif sample.get("status") == "instrument_stream_unavailable":
            status = "missing"
        elif age is None or age > min(self.max_age_s, sample.get("field_max_age_s", self.max_age_s)):
            status = "stale"
        elif name == "instruments" and require_after_ns is not None and (
                started < require_after_ns or sample.get("transport") == "xplane_udp_rref"
                and (sample.get("stream_registered_monotonic_ns") or 0) < require_after_ns):
            status = "before_required_time"
        elif (name == "navigation" and self._navigation_after_reader is not None
              and require_after_ns is not None and (started is None or started < require_after_ns)):
            status = "before_required_time"
        else:
            status = "ready"
        metadata = {"status": status, "age_s": age,
                    "age_basis": "sample_start" if name == "instruments" else "sample_finish",
                    "sample_started_ns": started, "sample_finished_ns": finished,
                    "sample_sequence": source["sample_sequence"], "collected_ns": source["collected_ns"],
                    "refresh_count": source["refresh_count"], "attempt_count": source["attempt_count"],
                    "error": source["error"]}
        # Source delivery ages describe collector reads. Preserve those exact
        # source records and expose new ages for the actual response boundary.
        if name == "instruments":
            metadata["field_age_s_at_snapshot"] = {
                field: (max(0., (now - read_ns) / 1e9)
                        if type(read_ns) is int and 0 <= read_ns <= now else None)
                for field, read_ns in sample.get("field_sampled_monotonic_ns", {}).items()
            }
        metadata["sample_finished_age_s_at_snapshot"] = None if finished is None else max(0., (now - finished) / 1e9)
        return deepcopy(source["sample"]) if status == "ready" else None, metadata

    def snapshot(self, *, require_after_ns=None, timeout_s=.75):
        timeout_s = _seconds(timeout_s, "Snapshot wait", zero=True, maximum=5)
        now = self._clock_ns()
        if require_after_ns is not None and (type(require_after_ns) is not int
                                            or not 0 <= require_after_ns <= now):
            raise ValueError("Required observation time must be a nonnegative past host timestamp")
        if require_after_ns is not None:
            self.begin_instrument_update(require_after_ns)
            self.begin_navigation_update(require_after_ns)
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                now = self._clock_ns()
                instruments, instrument_state = self._source_view("instruments", now, require_after_ns)
                navigation, navigation_state = self._source_view("navigation", now, require_after_ns)
                remaining = deadline - time.monotonic()
                navigation_required = self._navigation_after_reader is not None and require_after_ns is not None
                if (instruments is not None and (not navigation_required or navigation is not None)
                        or not self._running or remaining <= 0):
                    break
                self._condition.wait(remaining)
            self._sequence += 1
            sequence = self._sequence
            result = {"instruments": instruments, "navigation": navigation, "snapshot_monotonic_ns": now,
                      "buffer": {"schema_version": "pilot_observation_buffer_v1", "sequence": sequence,
                                 "snapshot_monotonic_ns": now, "returned_utc": datetime.now(timezone.utc).isoformat(),
                                 "started_monotonic_ns": self._started_ns, "running": self._running,
                                 "closed": self._closed, "max_age_s": self.max_age_s,
                                 "collection_intervals_s": dict(self._intervals),
                                 "navigation_interval_basis": "completed_read_to_next_read_start",
                                 "required_instruments_after_ns": require_after_ns,
                                 "required_navigation_after_ns": (require_after_ns if navigation_required else None),
                                 "archive_role": "response_boundary_delivery",
                                 "source_delivery_metadata_role": "collector_read; not proof of model delivery",
                                 "wait_timed_out": (self._running and remaining <= 0 and
                                                    (instruments is None or navigation_required and navigation is None)),
                                 "sources": {"instruments": instrument_state, "navigation": navigation_state},
                                 "archive_error": self._archive_error,
                                 "note": "Latest public samples at this response boundary; this does not update an inference already in progress."}}
        if self.log_dir is not None:
            try:
                path = self.log_dir / f"buffer-{sequence:06d}-{now}.json"
                if self._archive is not None:
                    if not self._archive.submit(path, result):
                        self._archive_error = result["buffer"]["archive_error"] = "Public buffer recording is temporarily unavailable."
                else:
                    with self._log_lock:
                        self.log_dir.mkdir(parents=True, exist_ok=True)
                        path.write_text(json.dumps(result, allow_nan=False, indent=2) + "\n", encoding="utf-8")
            except OSError:
                self._archive_error = result["buffer"]["archive_error"] = "Public buffer recording is temporarily unavailable."
        return result

    def stop(self, *, timeout_s=1.):
        timeout_s = _seconds(timeout_s, "Collector stop wait", zero=True, maximum=10)
        with self._condition:
            self._running = False
            self._stop.set()
            self._instrument_wake.set()
            self._navigation_wake.set()
            threads = dict(self._threads)
            self._condition.notify_all()
        deadline = time.monotonic() + timeout_s
        for thread in threads.values():
            if thread is not threading.current_thread():
                thread.join(max(0., deadline - time.monotonic()))
        pending = [name for name, thread in threads.items() if thread.is_alive()]
        result = {"stopped": not pending, "pending_sources": pending, "closed": self._closed}
        self._event("buffer_stopped", **result)
        return result

    def close(self, *, timeout_s=1.):
        with self._condition:
            self._closed = True
        return self.stop(timeout_s=timeout_s)
