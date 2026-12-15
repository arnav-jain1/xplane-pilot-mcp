"""X-Plane REST and WebSocket transport and manual command validation."""

from __future__ import annotations

from dataclasses import dataclass, field
from concurrent.futures import ThreadPoolExecutor, wait
import base64
import http.client
import ipaddress
import json
import math
import socket
import threading
import time
from typing import Any, Iterable
from urllib.parse import urlencode, urlsplit

from .autopilot_policy import AUTOMATIC_FLIGHT_STATE_DATAREFS


class SimError(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class DatarefInfo:
    id: int
    name: str
    is_writable: bool
    value_type: str


_AIRCRAFT_PATH_REF = "sim/aircraft/view/acf_relative_path"
_THROTTLE_FLOAT_ARRAYS = frozenset((
    "sim/cockpit2/engine/actuators/throttle_ratio",
    "sim/flightmodel/engine/ENGN_thro_use",
))
_FRESH_RREF_GUARD_PATHS = frozenset((
    *AUTOMATIC_FLIGHT_STATE_DATAREFS,
    "sim/operation/override/override_joystick_pitch",
    "sim/operation/override/override_joystick_roll",
    "sim/operation/override/override_joystick_heading",
    "sim/operation/override/override_throttles",
    "sim/operation/override/override_toe_brakes",
    "sim/operation/override/override_gearbrake",
    "sim/graphics/view/view_is_external",
))
_MAX_AIRCRAFT_PATH_BYTES = 192
_MAX_FRESH_RREF_FIELDS = 256


class SimAPI:
    """Cached, thread-safe REST discovery/read/write/commands transport.

    Numeric IDs are cached only in this object, never persisted across simulator
    sessions. A failed request closes the connection; writes are not retried.
    A GET on an idle reused connection may retry once after a clean disconnect.
    """

    def __init__(self, base_url: str = "http://127.0.0.1:8086/api/v3", *, timeout_s: float = 0.15,
                 control_transport: str = "auto", batch_ack_budget_s: float | None = None,
                 read_concurrency: int = 4, fresh_rref_guards: bool = False):
        parsed = urlsplit(base_url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname or parsed.query or parsed.fragment:
            raise ValueError("base_url must be an HTTP(S) API URL without query or fragment")
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout_s must be finite and positive")
        if control_transport not in ("auto", "websocket", "rest"):
            raise ValueError("control_transport must be auto, websocket, or rest")
        if type(read_concurrency) is not int or not 1 <= read_concurrency <= 16:
            raise ValueError("read_concurrency must be an integer in [1,16]")
        if type(fresh_rref_guards) is not bool:
            raise ValueError("fresh_rref_guards must be bool")
        if fresh_rref_guards:
            resolved_host = socket.gethostbyname(parsed.hostname)
            if (parsed.scheme != "http" or (parsed.port or 80) != 8086
                    or resolved_host != "127.0.0.1"
                    or not ipaddress.ip_address(resolved_host).is_loopback):
                raise ValueError("Fresh RREF guard reads require the standard X-Plane REST endpoint at 127.0.0.1:8086")
        if (batch_ack_budget_s is not None and (isinstance(batch_ack_budget_s, bool)
                or not isinstance(batch_ack_budget_s, (int, float)) or not math.isfinite(batch_ack_budget_s)
                or not 0 < batch_ack_budget_s <= 2)):
            raise ValueError("batch_ack_budget_s must be None or finite in (0,2]")
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self._parsed = parsed
        self._lock = threading.RLock()
        self._connection: http.client.HTTPConnection | None = None
        self._read_group_lock = threading.Lock()
        self._read_concurrency = read_concurrency
        self.fresh_rref_guards = fresh_rref_guards
        self.last_read_timing: dict[str, Any] = {}
        self.last_indexed_read_timing: dict[str, Any] = {}
        self.auto_read_source = "xplane_udp_rref_loopback" if fresh_rref_guards else "xplane_rest"
        self._read_group_pool: ThreadPoolExecutor | None = None
        self._read_group_connections: list[SimAPI] = []
        self._refs: dict[str, DatarefInfo] = {}
        self._aircraft_identity_value: str | None = None
        self._aircraft_identity_raw: bytes | None = None
        self._commands: dict[str, int] = {}
        self._websocket_lock = threading.Lock()
        self._websocket: Any = None
        self._request_id = 0
        self.batch_ack_budget_s = batch_ack_budget_s
        self._late_ack_count = self._ack_timeout_count = 0
        self._last_ack_wait_ms = self._maximum_ack_wait_ms = 0.0
        self._last_ack_request_id: int | None = None
        self._last_ack_used_grace = self._last_ack_succeeded = False
        self._requested_transport = control_transport
        self.control_transport = "rest" if control_transport == "rest" else "not_opened"
        self.transport_warning: str | None = None

    def close(self) -> None:
        with self._read_group_lock:
            if self._read_group_pool is not None:
                self._read_group_pool.shutdown()
                self._read_group_pool = None
            for connection in self._read_group_connections:
                connection.close()
            self._read_group_connections.clear()
        with self._lock:
            if self._connection:
                self._connection.close()
                self._connection = None
        with self._websocket_lock:
            if self._websocket is not None:
                self._websocket.close()
                self._websocket = None

    def request(self, path: str, *, method: str = "GET", body: Any = None) -> Any:
        data = json.dumps(body, allow_nan=False).encode() if body is not None else None
        with self._lock:
            reused = self._connection is not None
            for attempt in range(2):
                if self._connection is None:
                    cls = http.client.HTTPSConnection if self._parsed.scheme == "https" else http.client.HTTPConnection
                    self._connection = cls(self._parsed.hostname, self._parsed.port, timeout=self.timeout_s)
                try:
                    self._connection.request(method, self._parsed.path.rstrip("/") + path, body=data,
                                             headers={"Accept": "application/json", "Content-Type": "application/json"})
                    response = self._connection.getresponse()
                    contents = response.read()
                    if not 200 <= response.status < 300:
                        message = contents.decode(errors="replace")[:1000]
                        raise SimError(f"Simulator {method} {path}: HTTP {response.status}: {message}")
                    return json.loads(contents) if contents else None
                except (OSError, http.client.HTTPException, json.JSONDecodeError, SimError) as exc:
                    # REST and WebSocket have independent locks/connections.
                    # Never acquire the WebSocket lock while holding REST's.
                    if self._connection is not None:
                        self._connection.close()
                        self._connection = None
                    clean_disconnect = isinstance(exc, (http.client.RemoteDisconnected, ConnectionResetError,
                                                       ConnectionAbortedError, BrokenPipeError))
                    # X-Plane can close an idle keep-alive while flight inputs
                    # use WebSocket. Only an idempotent GET on that old socket
                    # can be replayed. Timeouts, server errors and ambiguous
                    # mutations remain explicit failures, without any retry.
                    if attempt == 0 and reused and method == "GET" and clean_disconnect:
                        continue
                    if isinstance(exc, SimError):
                        raise
                    raise SimError(f"Simulator {method} {path}: {exc}") from exc

    def capabilities(self) -> dict:
        # Capabilities are deliberately outside the versioned API prefix.
        parsed = urlsplit(self.base_url)
        host = parsed.hostname
        if ":" in host:
            host = f"[{host}]"
        root = f"{parsed.scheme}://{host}:{parsed.port or (443 if parsed.scheme == 'https' else 80)}/api"
        api = SimAPI(root, timeout_s=self.timeout_s)
        try:
            return api.request("/capabilities")
        finally:
            api.close()

    def discover_datarefs(self, names: Iterable[str]) -> dict[str, DatarefInfo]:
        wanted = tuple(dict.fromkeys(names))
        with self._lock:
            missing = [name for name in wanted if name not in self._refs]
            if missing:
                query = urlencode([("filter[name]", name) for name in missing])
                response = self.request("/datarefs?" + query)
                self.cache_dataref_metadata(response["data"])
                unresolved = set(missing) - self._refs.keys()
                if unresolved:
                    raise SimError("Datarefs unavailable: " + ", ".join(sorted(unresolved)))
            return {name: self._refs[name] for name in wanted}

    def cache_dataref_metadata(self, items):
        """Reuse IDs and types discovered from this simulator connection. Values are always read live."""
        with self._lock:
            for item in items:
                self._refs[item["name"]] = DatarefInfo(int(item["id"]), item["name"],
                                                       bool(item.get("is_writable", False)), item["value_type"])

    def read(self, name: str, index: int | None = None) -> Any:
        info = self.discover_datarefs((name,))[name]
        suffix = "" if index is None else "?" + urlencode({"index": index})
        data = self.request(f"/datarefs/{info.id}/value{suffix}")["data"]
        value = data[0] if index is not None and isinstance(data, list) and len(data) == 1 else data
        if name == _AIRCRAFT_PATH_REF and index is None:
            self._remember_aircraft_identity(value)
        return value

    def _remember_aircraft_identity(self, value: Any) -> None:
        """Cache authoritative raw path bytes only when REST returned valid base64 bytes."""
        self._aircraft_identity_value = value if isinstance(value, str) else None
        self._aircraft_identity_raw = None
        if not isinstance(value, str):
            return
        try:
            raw = base64.b64decode(value, validate=True)
        except (ValueError, TypeError):
            return
        # REST may expose exactly the path bytes, a NUL-terminated string, or
        # a zero-padded character array. Canonicalize at the first terminator
        # and always sample that terminator explicitly over RREF.
        terminator = raw.find(b"\0")
        path_bytes = raw if terminator < 0 else raw[:terminator]
        if path_bytes and b"\0" not in path_bytes:
            self._aircraft_identity_raw = path_bytes + b"\0"

    @staticmethod
    def _is_fresh_rref_timeout(exc: BaseException) -> bool:
        """Only a completed batch timeout is eligible for exact REST recovery."""
        from .fresh_rref import FreshRREFTimeout

        return isinstance(exc, FreshRREFTimeout)

    def _read_rest_recovery(self, metadata: dict[str, DatarefInfo], *, indexed=()):
        """Acquire new exact REST values after RREF timeout; never reuse RREF/cache data."""
        entries = tuple(indexed)
        worker_count = min(self._read_concurrency, len(entries) if entries else len(metadata))
        if worker_count <= 0:
            return {}

        def read_lane(lane_index):
            api = SimAPI(self.base_url, timeout_s=self.timeout_s, control_transport="rest")
            api._refs.update(metadata)
            try:
                if entries:
                    return {entry: api.read(entry[0], entry[1])
                            for entry in entries[lane_index::worker_count]}
                names = tuple(metadata)
                return {name: api.read(name) for name in names[lane_index::worker_count]}
            finally:
                api.close()

        with ThreadPoolExecutor(max_workers=worker_count, thread_name_prefix="xplane-rref-recovery") as pool:
            futures = [pool.submit(read_lane, lane) for lane in range(worker_count)]
            wait(futures)
            return {key: value for future in futures for key, value in future.result().items()}

    def read_many(self, names: Iterable[str]) -> dict[str, Any]:
        """Read fresh values together using concurrent REST or opted-in local RREF.

        X-Plane REST supplies one value per GET. Independent connections allow
        overlap without substituting a cached WebSocket value for a guard read.
        The local guard route requests new RREF samples for supported fields.
        Neither transport promises an atomic simulator snapshot.
        """
        metadata = self.discover_datarefs(names)
        if self.fresh_rref_guards:
            from .fresh_rref import FreshRREFReader

            numeric = {name: info for name, info in metadata.items()
                       if name in _FRESH_RREF_GUARD_PATHS and info.value_type in ("float", "int")}
            identity_raw = (self._aircraft_identity_raw if _AIRCRAFT_PATH_REF in metadata else None)
            can_check_identity = (identity_raw is not None
                                  and len(identity_raw) <= _MAX_AIRCRAFT_PATH_BYTES
                                  and len(identity_raw) + len(numeric) <= _MAX_FRESH_RREF_FIELDS)
            byte_names = ([f"{_AIRCRAFT_PATH_REF}[{index}]" for index in range(len(identity_raw))]
                          if can_check_identity else [])
            rref_metadata = dict(numeric)
            if byte_names:
                identity_info = metadata[_AIRCRAFT_PATH_REF]
                rref_metadata.update({name: DatarefInfo(identity_info.id, name, identity_info.is_writable,
                                                        identity_info.value_type)
                                      for name in byte_names})
            rref_names = (*numeric.keys(), *byte_names)
            optimized_names = set(numeric) | ({_AIRCRAFT_PATH_REF} if byte_names else set())
            exact = {name: info for name, info in metadata.items() if name not in optimized_names}
            if rref_names:
                reader = FreshRREFReader(self._parsed.hostname or "127.0.0.1")
                rest_future = None
                lane = None
                with self._read_group_lock:
                    if self._read_group_pool is None:
                        self._read_group_pool = ThreadPoolExecutor(
                            max_workers=self._read_concurrency, thread_name_prefix="xplane-read")
                    if exact:
                        while len(self._read_group_connections) < 1:
                            self._read_group_connections.append(
                                SimAPI(self.base_url, timeout_s=self.timeout_s, control_transport="rest"))
                        lane = self._read_group_connections[0]
                        def read_exact_lane():
                            started_ns = time.perf_counter_ns()
                            result = {ref.name: lane.request(f"/datarefs/{ref.id}/value")["data"]
                                      for ref in exact.values()}
                            return result, (time.perf_counter_ns() - started_ns) / 1e6
                        rest_future = self._read_group_pool.submit(read_exact_lane)
                    rref_started_ns = time.perf_counter_ns()
                    try:
                        fresh_values = reader.read_many(rref_names, rref_metadata, byte_fields=byte_names)
                        rref_finished_ns = time.perf_counter_ns()
                        exact_values, exact_ms = rest_future.result() if rest_future is not None else ({}, 0.0)
                        identity_source = "rest_exact" if _AIRCRAFT_PATH_REF in exact_values else None
                        if _AIRCRAFT_PATH_REF in exact_values:
                            self._remember_aircraft_identity(exact_values[_AIRCRAFT_PATH_REF])
                        identity_ms = 0.0
                        if byte_names:
                            observed = bytearray()
                            identity_bytes_valid = True
                            for name in byte_names:
                                value = fresh_values.pop(name)
                                rounded = int(round(value))
                                if not math.isfinite(value) or not 0 <= rounded <= 255 or not math.isclose(
                                        value, rounded, rel_tol=0, abs_tol=1e-5):
                                    identity_bytes_valid = False
                                    break
                                observed.append(rounded)
                            if identity_bytes_valid and bytes(observed) == identity_raw:
                                exact_values[_AIRCRAFT_PATH_REF] = self._aircraft_identity_value
                                identity_source = "fresh_rref_bytes_plus_nul"
                            else:
                                # Any length or content change, including the
                                # old terminator becoming a character, forces an
                                # authoritative exact REST read. No prefix match.
                                identity_started_ns = time.perf_counter_ns()
                                if lane is None:
                                    while len(self._read_group_connections) < 1:
                                        self._read_group_connections.append(
                                            SimAPI(self.base_url, timeout_s=self.timeout_s,
                                                   control_transport="rest"))
                                    lane = self._read_group_connections[0]
                                exact_values[_AIRCRAFT_PATH_REF] = lane.request(
                                    f"/datarefs/{metadata[_AIRCRAFT_PATH_REF].id}/value")["data"]
                                identity_ms = (time.perf_counter_ns() - identity_started_ns) / 1e6
                                self._remember_aircraft_identity(exact_values[_AIRCRAFT_PATH_REF])
                                identity_source = ("rest_after_rref_mismatch" if identity_bytes_valid
                                                   else "rest_after_invalid_rref_bytes")
                        self.last_read_timing = {
                            "transport": "rref_fresh_plus_rest_exact" if exact or identity_ms else "rref_fresh",
                            "rref_read_ms": (rref_finished_ns - rref_started_ns) / 1e6,
                            "exact_rest_read_ms": exact_ms,
                            "identity_rest_read_ms": identity_ms,
                            "identity_source": identity_source,
                            "identity_bytes_verified": identity_source == "fresh_rref_bytes_plus_nul",
                            "identity_byte_count": len(byte_names),
                            "rref_field_count": len(rref_names),
                            "rref_evidence": reader.last_evidence,
                        }
                        return {**fresh_values, **exact_values}
                    except Exception as exc:
                        if rest_future is not None:
                            try:
                                rest_future.result()
                            except Exception:
                                pass
                        if not self._is_fresh_rref_timeout(exc):
                            raise
                        recovery_started_ns = time.perf_counter_ns()
                        recovered = self._read_rest_recovery(metadata)
                        if _AIRCRAFT_PATH_REF in recovered:
                            self._remember_aircraft_identity(recovered[_AIRCRAFT_PATH_REF])
                        self.last_read_timing = {
                            "transport": "rest_exact_after_fresh_rref_timeout",
                            "recovery_ms": (time.perf_counter_ns() - recovery_started_ns) / 1e6,
                            "rref_error": str(exc),
                            "field_count": len(recovered),
                            "aircraft_identity_source": ("rest_exact_recovery"
                                                          if _AIRCRAFT_PATH_REF in recovered else None),
                        }
                        return recovered
            # Values outside the exact scalar allowlist and path-byte budget
            # remain fresh REST reads through the existing implementation.
        if len(metadata) < 2:
            self.last_read_timing = {"transport": "rest"}
            return {name: self.read(name) for name in metadata}
        refs = tuple(metadata.values())
        workers = min(self._read_concurrency, len(refs))

        def read_group(lane):
            connection = self._read_group_connections[lane]
            return {ref.name: connection.request(f"/datarefs/{ref.id}/value")["data"]
                    for ref in refs[lane::workers]}

        with self._read_group_lock:
            if self._read_group_pool is None:
                self._read_group_pool = ThreadPoolExecutor(
                    max_workers=self._read_concurrency, thread_name_prefix="xplane-read")
            while len(self._read_group_connections) < workers:
                self._read_group_connections.append(
                    SimAPI(self.base_url, timeout_s=self.timeout_s, control_transport="rest"))
            futures = [self._read_group_pool.submit(read_group, lane) for lane in range(workers)]
            # Drain every lane even if one value failed, before reusing these
            # connections for another read or closing the API.
            wait(futures)
            result = {name: value for future in futures for name, value in future.result().items()}
            if _AIRCRAFT_PATH_REF in result:
                self._remember_aircraft_identity(result[_AIRCRAFT_PATH_REF])
            self.last_read_timing = {"transport": "rest", "field_count": len(result)}
            return result

    def read_indexed_float_arrays(self, entries: Iterable[tuple[str, int]], *,
                                  supported_indices: Iterable[int]) -> dict[tuple[str, int], float] | None:
        """Read explicitly supported indexed float arrays with fresh RREF.

        Return None only when the request is outside the small supported path
        or metadata allowlist, so callers can retain their existing REST path.
        An RREF transport/feedback failure raises and fails closed.
        """
        if not self.fresh_rref_guards:
            self.last_indexed_read_timing = {"transport": "rest_fallback_disabled"}
            return None
        requested = tuple(dict.fromkeys(entries))
        if not requested:
            self.last_indexed_read_timing = {"transport": "not_requested"}
            return {}
        allowed = frozenset(supported_indices)
        if any(type(index) is not int or index < 0 or index not in allowed
               for _name, index in requested):
            raise SimError("Indexed float-array read used an unsupported installed engine index")
        if any(name not in _THROTTLE_FLOAT_ARRAYS for name, _index in requested):
            self.last_indexed_read_timing = {"transport": "rest_fallback_unsupported_path"}
            return None
        refs = self.discover_datarefs(name for name, _index in requested)
        if any(refs[name].value_type != "float_array" for name, _index in requested):
            self.last_indexed_read_timing = {
                "transport": "rest_fallback_unsupported_type",
                "value_types": {name: refs[name].value_type for name, _index in requested},
            }
            return None
        indexed_names = tuple(f"{name}[{index}]" for name, index in requested)
        indexed_metadata = {
            f"{name}[{index}]": DatarefInfo(refs[name].id, f"{name}[{index}]", refs[name].is_writable,
                                            refs[name].value_type)
            for name, index in requested
        }
        from .fresh_rref import FreshRREFReader
        reader = FreshRREFReader(self._parsed.hostname or "127.0.0.1")
        started_ns = time.perf_counter_ns()
        try:
            values = reader.read_many(indexed_names, indexed_metadata, float_array_fields=indexed_names)
        except Exception as exc:
            if not self._is_fresh_rref_timeout(exc):
                raise
            recovery_started_ns = time.perf_counter_ns()
            recovered = self._read_rest_recovery(refs, indexed=requested)
            self.last_indexed_read_timing = {
                "transport": "rest_exact_indexed_after_fresh_rref_timeout",
                "recovery_ms": (time.perf_counter_ns() - recovery_started_ns) / 1e6,
                "rref_error": str(exc),
                "entry_count": len(recovered),
                "entries": [f"{name}[{index}]" for name, index in requested],
            }
            return recovered
        self.last_indexed_read_timing = {
            "transport": "rref_fresh_indexed_float_array",
            "source": "xplane_udp_rref_127.0.0.1:49000_for_rest_api_127.0.0.1:8086",
            "rref_read_ms": (time.perf_counter_ns() - started_ns) / 1e6,
            "entry_count": len(indexed_names),
            "entries": reader.last_evidence,
        }
        return {(name, index): values[f"{name}[{index}]"] for name, index in requested}

    def write(self, name: str, value: Any, index: int | None = None) -> None:
        info = self.discover_datarefs((name,))[name]
        if not info.is_writable:
            raise SimError(f"Dataref is read-only: {name}")
        suffix = "" if index is None else "?" + urlencode({"index": index})
        self.request(f"/datarefs/{info.id}/value{suffix}", method="PATCH", body={"data": value})

    def write_control_batch(self, changes: Iterable[tuple[str, Any, int | None]], *, deadline_ns: int) -> None:
        """Deadline-aware entry point used by the ownership/watchdog interface."""
        self.write_batch(changes, deadline_ns=deadline_ns)

    def prepare_control_transport(self):
        """Open the transport without claiming any axis or sending an aircraft command."""
        with self._websocket_lock:
            self._open_control_socket(self.timeout_s)

    def _open_control_socket(self, open_timeout):
        if self._websocket is not None or self._requested_transport == "rest" or self.control_transport == "rest":
            return
        try:
            from websockets.sync.client import connect
        except ImportError as exc:
            if self._requested_transport == "websocket":
                raise SimError("WebSocket controls need the websockets package") from exc
            self.control_transport = "rest"
            self.transport_warning = "websockets unavailable; using slower sequential REST controls"
            return
        uri = self.base_url.replace("http://", "ws://", 1).replace("https://", "wss://", 1)
        try:
            self._websocket = connect(uri, open_timeout=open_timeout, close_timeout=min(.05, self.timeout_s),
                                      ping_interval=None, compression=None, proxy=None, max_size=1_048_576)
            self.control_transport = "websocket"
        except Exception as exc:
            raise SimError(f"Could not open control WebSocket: {exc}") from exc

    def batch_timing(self) -> dict:
        """Nonblocking diagnostic snapshots; never wait for the WebSocket lock."""
        return {"configured_ack_budget_s": self.batch_ack_budget_s,
                "initial_receive_timeout_s": self.timeout_s,
                "late_ack_count": self._late_ack_count, "timeout_count": self._ack_timeout_count,
                "last_wait_ms": self._last_ack_wait_ms, "maximum_wait_ms": self._maximum_ack_wait_ms,
                "last_request_id": self._last_ack_request_id, "last_used_grace": self._last_ack_used_grace,
                "last_succeeded": self._last_ack_succeeded, "close_budget_s": min(.05, self.timeout_s)}

    def write_batch(self, changes: Iterable[tuple[str, Any, int | None]], *, deadline_ns: int | None = None) -> None:
        """Write one acknowledged WebSocket batch; REST is an explicit fallback.

        A batch is a single transport request, not a simulator transaction: the
        server can report partial failures. The caller must disarm on any error.
        """
        if deadline_ns is not None and (type(deadline_ns) is not int or deadline_ns < 0):
            raise ValueError("deadline_ns must be a nonnegative perf_counter_ns timestamp")
        def remaining_command_s():
            if deadline_ns is None:
                return math.inf
            remaining = (deadline_ns - time.perf_counter_ns()) / 1e9
            if remaining <= 0:
                raise SimError("Control batch command deadline expired before send")
            return remaining
        remaining_command_s()
        changes = tuple(changes)
        metadata = self.discover_datarefs(name for name, _, _ in changes)
        values = []
        for name, value, index in changes:
            info = metadata[name]
            if not info.is_writable:
                raise SimError(f"Dataref is read-only: {name}")
            entry = {"id": info.id, "value": value}
            if index is not None:
                entry["index"] = index
            values.append(entry)
        if self._requested_transport == "rest" or self.control_transport == "rest":
            for name, value, index in changes:
                remaining_command_s()
                self.write(name, value, index)
            return
        with self._websocket_lock:
            self._open_control_socket(min(self.timeout_s, remaining_command_s()))
            if self.control_transport == "rest":
                for name, value, index in changes:
                    remaining_command_s()
                    self.write(name, value, index)
                return
            if self._request_id >= 2_147_483_647:
                raise SimError("WebSocket request IDs exhausted; close and rearm")
            self._request_id += 1
            request_id = self._request_id
            message = {"req_id": request_id, "type": "dataref_set_values", "params": {"datarefs": values}}
            wait_started_ns = None
            wait_finished_ns = None
            used_grace, succeeded = False, False
            try:
                remaining_command_s()
                self._websocket.send(json.dumps(message, allow_nan=False))
                wait_started_ns = time.perf_counter_ns()
                budget_s = self.timeout_s if self.batch_ack_budget_s is None else self.batch_ack_budget_s
                hard_deadline_ns = wait_started_ns + int(budget_s * 1e9)
                if deadline_ns is not None:
                    hard_deadline_ns = min(hard_deadline_ns, deadline_ns)
                initial_deadline_ns = min(hard_deadline_ns, wait_started_ns + int(self.timeout_s * 1e9))
                receive_deadline_ns = initial_deadline_ns
                while True:
                    remaining = (receive_deadline_ns - time.perf_counter_ns()) / 1e9
                    if remaining <= 0:
                        if not used_grace and receive_deadline_ns < hard_deadline_ns:
                            used_grace, receive_deadline_ns = True, hard_deadline_ns
                            continue
                        raise TimeoutError("control batch acknowledgment timed out")
                    try:
                        message_reply = self._websocket.recv(timeout=remaining)
                    except TimeoutError:
                        if not used_grace and receive_deadline_ns < hard_deadline_ns and time.perf_counter_ns() < hard_deadline_ns:
                            # recv timeout leaves this message stream intact.
                            # Wait for the SAME request; never resend mutations.
                            used_grace, receive_deadline_ns = True, hard_deadline_ns
                            continue
                        raise
                    received_ns = time.perf_counter_ns()
                    if received_ns > hard_deadline_ns:
                        raise TimeoutError("Control acknowledgment arrived after its absolute command deadline")
                    used_grace = used_grace or received_ns > initial_deadline_ns
                    reply = json.loads(message_reply)
                    if reply.get("type") != "result" or reply.get("req_id") != request_id:
                        raise SimError(f"Unexpected control WebSocket response: {reply}")
                    if reply.get("success") is not True:
                        raise SimError(f"Control batch rejected: {reply.get('error_code')}: {reply.get('error_message')}")
                    succeeded = True
                    wait_finished_ns = time.perf_counter_ns()
                    if used_grace:
                        self._late_ack_count += 1
                    return
            except Exception as exc:
                wait_finished_ns = time.perf_counter_ns()
                if isinstance(exc, TimeoutError):
                    self._ack_timeout_count += 1
                # A short supported close_timeout keeps a missing ACK from
                # adding another full receive timeout before override cleanup.
                # A close failure must not hide the original transport fault.
                try:
                    self._websocket.close()
                except Exception:
                    pass
                self._websocket = None
                if isinstance(exc, SimError):
                    raise
                raise SimError(f"Control WebSocket batch failed: {exc}") from exc
            finally:
                if wait_started_ns is not None:
                    self._last_ack_wait_ms = ((wait_finished_ns or time.perf_counter_ns()) - wait_started_ns) / 1e6
                    self._maximum_ack_wait_ms = max(self._maximum_ack_wait_ms, self._last_ack_wait_ms)
                    self._last_ack_request_id = request_id
                    self._last_ack_used_grace = used_grace
                    self._last_ack_succeeded = succeeded

    def command(self, name: str, duration: float = 0.0) -> None:
        if not isinstance(duration, (int, float)) or not math.isfinite(duration) or not 0 <= duration <= 10:
            raise ValueError("Command duration must be 0..10 seconds")
        with self._lock:
            self.discover_commands((name,))
            self.request(f"/command/{self._commands[name]}/activate", method="POST", body={"duration": duration})

    def discover_commands(self, names: Iterable[str]) -> dict[str, int]:
        """Resolve commands without activating them, for control preflight."""
        wanted = tuple(dict.fromkeys(names))
        with self._lock:
            for name in wanted:
                if name not in self._commands:
                    response = self.request("/commands?" + urlencode({"filter[name]": name}))
                    matches = [item for item in response["data"] if item["name"] == name and item["id"] != 0]
                    if len(matches) != 1:
                        raise SimError(f"Expected one simulator command named {name}")
                    self._commands[name] = int(matches[0]["id"])
            return {name: self._commands[name] for name in wanted}


def _bounded(value: Any, name: str, low: float, high: float) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be finite and in [{low}, {high}]")


@dataclass(frozen=True, slots=True)
class ControlCommand:
    pitch: float = 0.0
    roll: float = 0.0
    yaw: float = 0.0
    throttle: float | None = None
    elevator_trim: float | None = None
    aileron_trim: float | None = None
    rudder_trim: float | None = None
    flaps: float | None = None
    gear_down: bool | None = None
    issued_ns: int = field(default_factory=time.perf_counter_ns)
    rudder: float | None = None
    left_brake: float | None = None
    right_brake: float | None = None
    wheel_brake: float | None = None
    parking_brake: bool | None = None
    speedbrake: float | None = None

    def __post_init__(self) -> None:
        for name in ("pitch", "roll", "yaw"):
            _bounded(getattr(self, name), name, -1, 1)
        if self.rudder is not None:
            _bounded(self.rudder, "rudder", -1, 1)
            if self.yaw != 0 and self.yaw != self.rudder:
                raise ValueError("rudder and yaw specify conflicting pedal inputs")
            object.__setattr__(self, "yaw", self.rudder)
        for name in ("elevator_trim", "aileron_trim", "rudder_trim"):
            if getattr(self, name) is not None:
                _bounded(getattr(self, name), name, -1, 1)
        for name in ("throttle", "flaps", "left_brake", "right_brake", "wheel_brake"):
            if getattr(self, name) is not None:
                _bounded(getattr(self, name), name, 0, 1)
        if self.gear_down is not None and type(self.gear_down) is not bool:
            raise ValueError("gear_down must be bool or None")
        if self.parking_brake is not None and type(self.parking_brake) is not bool:
            raise ValueError("parking_brake must be bool or None")
        if self.speedbrake is not None:
            _bounded(self.speedbrake, "speedbrake", -.5, 1)
            if self.speedbrake < 0 and self.speedbrake != -.5:
                raise ValueError("speedbrake must be -0.5 (armed) or 0..1")
        if type(self.issued_ns) is not int or self.issued_ns < 0:
            raise ValueError("issued_ns must be nonnegative host perf_counter_ns")
