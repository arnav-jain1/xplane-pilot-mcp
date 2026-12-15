"""Read-only, threaded X-Plane UDP RREF receiver with bounded recent history.

Snapshots are latest-known values, NOT atomic simulator frames: X-Plane can split
updates across datagrams. Per-field receive timestamps make that visible. UDP
does not carry simulation frame IDs, source timestamps, sequence numbers, or
double precision, so loss/reordering and exact simulation-to-screen alignment
cannot be recovered from this interface.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import select
import socket
import struct
import threading
import time
from types import MappingProxyType
from typing import Mapping, Sequence

from .datarefs import DatarefSpec, primary_datarefs, derived_datarefs, is_derived_path
from .vertical_reference import EarthUpDeriver

_REQUEST = struct.Struct("<5sii400s")
_PAIR = struct.Struct("<if")


def encode_request(path: str, index: int, rate_hz: int) -> bytes:
    """Encode one subscription; rate 0 unsubscribes, never writes a dataref."""
    if is_derived_path(path):
        raise ValueError("Derived fields are computed locally and cannot be subscribed over RREF")
    raw = path.encode("ascii")
    if not raw or len(raw) >= 400 or b"\0" in raw:
        raise ValueError("Dataref paths must contain 1..399 ASCII bytes without NUL.")
    if not 0 <= index <= 2_147_483_647 or not 0 <= rate_hz <= 1000:
        raise ValueError("Index must be nonnegative int32 and rate must be 0..1000 Hz.")
    return _REQUEST.pack(b"RREF\0", rate_hz, index, raw)


def decode_response(packet: bytes) -> list[tuple[int, float]]:
    """Decode a complete RREF reply; reject truncated or non-RREF datagrams."""
    # X-Plane versions use different fifth/header padding bytes (commonly
    # comma on replies). Only the four-byte command identifies the packet.
    if len(packet) < 13 or packet[:4] != b"RREF" or (len(packet) - 5) % 8:
        raise ValueError("Malformed RREF reply.")
    return list(_PAIR.iter_unpack(memoryview(packet)[5:]))


@dataclass(frozen=True, slots=True)
class TelemetrySnapshot:
    values: Mapping[str, float]
    updated_ns: Mapping[str, int]
    received_ns: int
    sequence: int
    field_keys: tuple[str, ...] = ()
    stale_after_s: float = 0.5
    derived_fields: Mapping[str, Mapping] | None = None
    published_ns: int | None = None

    def __post_init__(self) -> None:
        if self.published_ns is not None and (type(self.published_ns) is not int
                or type(self.received_ns) is not int or not 0 <= self.received_ns <= self.published_ns):
            raise ValueError("Publication time must be integer nanoseconds at or after receipt")
        # Copy once so callers and later receiver updates cannot change history.
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))
        object.__setattr__(self, "updated_ns", MappingProxyType(dict(self.updated_ns)))
        object.__setattr__(self, "derived_fields", MappingProxyType({
            key: MappingProxyType(dict(quality)) for key, quality in (self.derived_fields or {}).items()}))

    def __getitem__(self, key: str) -> float:
        return self.values[key]

    def get(self, key: str, default: float | None = None) -> float | None:
        return self.values.get(key, default)

    def age_s(self, key: str | None = None, *, now_ns: int | None = None) -> float:
        now = time.perf_counter_ns() if now_ns is None else now_ns
        timestamp = self.received_ns if key is None else self.updated_ns.get(key)
        return math.inf if timestamp is None else max(0, now - timestamp) / 1e9

    def to_dict(self, *, now_ns: int | None = None) -> dict:
        now = time.perf_counter_ns() if now_ns is None else now_ns
        keys = self.field_keys or tuple(self.values)
        ages = {key: self.age_s(key, now_ns=now) for key in self.values}
        return {
            "sequence": self.sequence,
            "received_ns": self.received_ns,
            "published_ns": self.published_ns,
            "age_s": self.age_s(now_ns=now),
            "values": dict(self.values),
            "updated_ns": dict(self.updated_ns),
            "field_age_s": ages,
            "stale_fields": [key for key, age in ages.items() if age > self.stale_after_s],
            "missing_fields": [key for key in keys if key not in self.values],
            "derived_fields": {key: dict(quality) for key, quality in self.derived_fields.items()},
        }


class TelemetryClient:
    """Receive numeric datarefs on an ephemeral local UDP port.

    ``rate_hz`` is a requested rate, not a guarantee of independent physics
    samples. No polling or image work runs on this receiver thread. Subscriptions
    are refreshed every two seconds to survive lost requests and simulator
    restart; requests are paced at 1 ms and at most 100 per 100 ms.
    """

    def __init__(
        self,
        datarefs: Sequence[DatarefSpec],
        host: str = "127.0.0.1",
        port: int = 49000,
        rate_hz: int = 400,
        stale_after_s: float = 0.5,
        history_size: int = 512,
    ) -> None:
        if isinstance(rate_hz, bool) or not isinstance(rate_hz, int) or not 1 <= rate_hz <= 1000:
            raise ValueError("rate_hz must be an integer from 1 to 1000.")
        if not 1 <= port <= 65535:
            raise ValueError("port must be 1..65535.")
        if not math.isfinite(stale_after_s) or stale_after_s <= 0 or history_size < 1:
            raise ValueError("stale_after_s and history_size must be positive.")
        self.datarefs = tuple(datarefs)
        self._primary_datarefs = primary_datarefs(self.datarefs)
        aliases = {spec.key: [] for spec in self.datarefs if spec.alias_of is None}
        for spec in self.datarefs:
            if spec.alias_of is not None:
                aliases[spec.alias_of].append(spec.key)
        self._wire_keys = tuple((spec.key, *aliases[spec.key]) for spec in self._primary_datarefs)
        self._derived_roots = derived_datarefs(self.datarefs)
        self._derived_aliases = {spec.key: tuple(aliases[spec.key]) for spec in self._derived_roots}
        self._derivers = {spec.key: EarthUpDeriver(maximum_age_s=min(.05, stale_after_s)) for spec in self._derived_roots}
        self._derived_quality = {}
        self._requests = tuple(encode_request(item.path, i, rate_hz) for i, item in enumerate(self._primary_datarefs))
        self._unsubscribes = tuple(encode_request(item.path, i, 0) for i, item in enumerate(self._primary_datarefs))
        self.host, self.port, self.rate_hz = host, port, rate_hz
        self.stale_after_s = stale_after_s
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._socket: socket.socket | None = None
        self._endpoint: tuple[str, int] | None = None
        self._history: deque[TelemetrySnapshot] = deque(maxlen=history_size)
        self._values: dict[str, float] = {}
        self._updated: dict[str, int] = {}
        self._sequence = 0
        self._packets = self._bytes = self._malformed = self._foreign = 0
        self._unknown = self._nonfinite = self._send_errors = self._receive_errors = 0
        self._packet_times: deque[int] = deque()
        self._field_times: dict[str, deque[int]] = {item.key: deque() for item in self.datarefs}
        self._started_ns = 0
        self._error: str | None = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def local_address(self) -> tuple[str, int] | None:
        return self._socket.getsockname() if self._socket else None

    def start(self) -> TelemetryClient:
        if self.running:
            return self
        endpoint = (socket.gethostbyname(self.host), self.port)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
            # An unconnected UDP socket recovers from a missing Windows simulator
            # without persistent ICMP connection-reset errors.
            if hasattr(socket, "SIO_UDP_CONNRESET"):
                sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            sock.bind(("0.0.0.0", 0))
            sock.setblocking(False)
        except BaseException:
            sock.close()
            raise
        with self._condition:
            self._history.clear()
            self._values.clear()
            self._updated.clear()
            self._derived_quality.clear()
            for deriver in self._derivers.values():
                deriver.reset()
            self._sequence = 0
            self._packets = self._bytes = self._malformed = self._foreign = 0
            self._unknown = self._nonfinite = self._send_errors = self._receive_errors = 0
            self._packet_times.clear()
            for timestamps in self._field_times.values():
                timestamps.clear()
            self._started_ns = time.perf_counter_ns()
            self._error = None
        self._endpoint, self._socket = endpoint, sock
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="xplane-telemetry", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3)
            if thread.is_alive():
                raise RuntimeError("Telemetry receiver did not stop.")
        self._thread = None
        with self._condition:
            self._condition.notify_all()

    def __enter__(self) -> TelemetryClient:
        return self.start()

    def __exit__(self, *_: object) -> None:
        self.stop()

    def snapshot(self) -> TelemetrySnapshot | None:
        with self._condition:
            return self._history[-1] if self._history else None

    def snapshot_at(self, timestamp_ns: int) -> TelemetrySnapshot | None:
        """Nearest retained receive-time sample; no interpolation or extrapolation."""
        with self._condition:
            return min(self._history, key=lambda item: abs(item.received_ns - timestamp_ns), default=None)

    def wait_for_update(self, after_sequence: int = 0, timeout: float | None = None) -> TelemetrySnapshot | None:
        with self._condition:
            self._condition.wait_for(
                lambda: self._sequence > after_sequence or self._stop.is_set(), timeout=timeout
            )
            if self._history and self._sequence > after_sequence:
                return self._history[-1]
            return None

    def history_since(self, after_sequence: int = 0) -> tuple[TelemetrySnapshot, ...]:
        """Return every retained immutable packet snapshot after a sequence.

        Consumers detect overflow from a jump in sequence numbers. Copying the
        deque references is brief; serialization and analysis belong outside
        the receiver lock/thread.
        """
        if type(after_sequence) is not int or after_sequence < 0:
            raise ValueError("after_sequence must be a nonnegative integer")
        with self._condition:
            return tuple(sample for sample in self._history if sample.sequence > after_sequence)

    def stats(self) -> dict:
        now = time.perf_counter_ns()
        cutoff = now - 2_000_000_000
        with self._condition:
            for timestamps in (self._packet_times, *self._field_times.values()):
                while timestamps and timestamps[0] < cutoff:
                    timestamps.popleft()
            window = min(2.0, max(1e-9, (now - self._started_ns) / 1e9)) if self._started_ns else 1.0
            snapshot = self._history[-1] if self._history else None
            missing = [item.key for item in self.datarefs if item.key not in self._values]
            stale = [key for key, timestamp in self._updated.items() if (now - timestamp) / 1e9 > self.stale_after_s]
            return {
                "running": self.running,
                "connected": self.running and not self._stop.is_set() and snapshot is not None and (now - snapshot.received_ns) / 1e9 <= self.stale_after_s,
                "host": self.host,
                "port": self.port,
                "requested_hz": self.rate_hz,
                "named_field_count": len(self.datarefs),
                "unique_subscription_count": len(self._primary_datarefs),
                "raw_named_field_count": sum(not is_derived_path(spec.path) for spec in self.datarefs),
                "derived_field_count": sum(is_derived_path(spec.path) for spec in self.datarefs),
                "derived_fields": {key: dict(quality) for key, quality in self._derived_quality.items()},
                "aliases": {spec.key: spec.alias_of for spec in self.datarefs if spec.alias_of is not None},
                "packet_hz": len(self._packet_times) / window,
                "per_field_hz": {key: len(timestamps) / window for key, timestamps in self._field_times.items()},
                "packets_received": self._packets,
                "bytes_received": self._bytes,
                "malformed_packets": self._malformed,
                "foreign_packets": self._foreign,
                "unknown_indices": self._unknown,
                "nonfinite_values": self._nonfinite,
                "send_errors": self._send_errors,
                "receive_errors": self._receive_errors,
                "sequence": self._sequence,
                "missing_fields": missing,
                "stale_fields": stale,
                "age_s": None if snapshot is None else (now - snapshot.received_ns) / 1e9,
                "last_error": self._error,
            }

    def _send(self, packet: bytes) -> None:
        try:
            assert self._socket is not None and self._endpoint is not None
            self._socket.sendto(packet, self._endpoint)
        except OSError as error:
            with self._condition:
                self._send_errors += 1
                self._error = str(error)

    def _run(self) -> None:
        assert self._socket is not None
        sock = self._socket
        request_index = 0
        next_request_ns = time.perf_counter_ns()
        try:
            while not self._stop.is_set():
                now = time.perf_counter_ns()
                if now >= next_request_ns:
                    self._send(self._requests[request_index])
                    request_index += 1
                    if request_index == len(self._requests):
                        request_index = 0
                        next_request_ns = now + 2_000_000_000
                    else:
                        next_request_ns = now + (100_000_000 if request_index % 100 == 0 else 1_000_000)
                timeout = min(0.05, max(0, (next_request_ns - time.perf_counter_ns()) / 1e9))
                try:
                    readable, _, _ = select.select([sock], [], [], timeout)
                    if not readable:
                        continue
                    # Drain a bounded batch, so subscription refresh and shutdown
                    # still progress under an unexpectedly heavy packet stream.
                    for _ in range(256):
                        try:
                            packet, sender = sock.recvfrom(65535)
                        except BlockingIOError:
                            break
                        self._receive(packet, sender, time.perf_counter_ns())
                except OSError as error:
                    with self._condition:
                        self._receive_errors += 1
                        self._error = str(error)
                    self._stop.wait(0.05)
        finally:
            self._stop.set()
            # Do not renew after cancellation. Unsubscribe from the same source
            # socket/port before closing it; never send DREF or control commands.
            for index, packet in enumerate(self._unsubscribes):
                self._send(packet)
                if index and index % 100 == 0:
                    time.sleep(0.1)
            sock.close()
            self._socket = None
            with self._condition:
                self._condition.notify_all()

    def _receive(self, packet: bytes, sender: tuple[str, int], received_ns: int) -> None:
        with self._condition:
            # Legacy X-Plane uses separate receive/send sockets (normally
            # 49000/49001). Replies must come from the configured host, but
            # their source port need not equal the subscription destination.
            if self._endpoint is None or sender[0] != self._endpoint[0]:
                self._foreign += 1
                return
            try:
                pairs = decode_response(packet)
            except ValueError:
                self._malformed += 1
                return
            self._packets += 1
            self._bytes += len(packet)
            self._packet_times.append(received_ns)
            changed = False
            seen_indices: set[int] = set()
            for index, value in pairs:
                if not 0 <= index < len(self._wire_keys):
                    self._unknown += 1
                    continue
                if not math.isfinite(value):
                    self._nonfinite += 1
                    continue
                for key in self._wire_keys[index]:
                    self._values[key] = value
                    self._updated[key] = received_ns
                    if index not in seen_indices:
                        self._field_times[key].append(received_ns)
                seen_indices.add(index)
                changed = True
            for spec in self._derived_roots:
                value, stamp, quality, published = self._derivers[spec.key].update(self._values, self._updated, received_ns)
                for key in (spec.key, *self._derived_aliases[spec.key]):
                    self._derived_quality[key] = quality
                    if value is None:
                        changed |= key in self._values
                        self._values.pop(key, None)
                        self._updated.pop(key, None)
                    else:
                        self._values[key], self._updated[key] = value, stamp
                        if published:
                            self._field_times[key].append(received_ns)
                            changed = True
            # Prune while receiving as well as when stats are requested, so
            # metrics remain bounded even when no consumer reads them.
            cutoff = received_ns - 2_000_000_000
            for timestamps in (self._packet_times, *self._field_times.values()):
                while timestamps and timestamps[0] < cutoff:
                    timestamps.popleft()
            if changed:
                self._sequence += 1
                snapshot = TelemetrySnapshot(
                    self._values, self._updated, received_ns, self._sequence,
                    tuple(item.key for item in self.datarefs), self.stale_after_s,
                    self._derived_quality,
                )
                # Immutable copies and derivation must finish before this
                # stamp. A publication stall still consumes the age budget.
                # The object is not visible to consumers until append below.
                object.__setattr__(snapshot, "published_ns", time.perf_counter_ns())
                self._history.append(snapshot)
                self._condition.notify_all()
