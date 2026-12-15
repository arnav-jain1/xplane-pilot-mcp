"""Bounded one-shot batch reads over X-Plane's native RREF UDP protocol.

Read numeric guard fields and indexed aircraft identity bytes from the local
simulator. Each sample must arrive after its own subscription request.
Samples in a group can arrive on different physics frames.
"""

from __future__ import annotations

import math
import ipaddress
import secrets
import select
import socket
import time
from typing import Any, Iterable, Mapping

from .telemetry import decode_response, encode_request


class FreshRREFError(RuntimeError):
    pass


class FreshRREFTimeout(FreshRREFError):
    """A fresh batch completed its deadline without every requested sample."""


class FreshRREFReader:
    def __init__(self, host: str = "127.0.0.1", port: int = 49000, *,
                 timeout_s: float = .12, rate_hz: int = 1000):
        if not isinstance(host, str) or not host or type(port) is not int or port != 49000:
            raise ValueError("One-shot RREF is restricted to the local X-Plane UDP port 49000")
        if not math.isfinite(timeout_s) or not 0 < timeout_s <= 1:
            raise ValueError("timeout_s must be finite in (0,1]")
        if type(rate_hz) is not int or not 1 <= rate_hz <= 1000:
            raise ValueError("rate_hz must be an integer in [1,1000]")
        self.host, self.port = host, port
        self.timeout_s, self.rate_hz = timeout_s, rate_hz
        self._endpoint = (socket.gethostbyname(host), port)
        if not ipaddress.ip_address(self._endpoint[0]).is_loopback:
            raise ValueError("One-shot RREF is restricted to a loopback simulator")
        self.last_evidence: dict = {}

    def read_many(self, paths: Iterable[str], metadata: Mapping[str, Any], *,
                  byte_fields: Iterable[str] = (),
                  float_array_fields: Iterable[str] = ()) -> dict[str, float]:
        names = tuple(dict.fromkeys(paths))
        if not names:
            return {}
        if len(names) > 256:
            raise ValueError("One-shot RREF batches are limited to 256 fields")
        byte_names = frozenset(byte_fields)
        float_array_names = frozenset(float_array_fields)
        if not byte_names <= set(names) or not float_array_names <= set(names):
            raise ValueError("Special fields must be members of this one-shot RREF batch")
        if byte_names & float_array_names:
            raise ValueError("RREF fields cannot be both byte and float-array entries")
        for path in names:
            if not isinstance(path, str) or not path or "\0" in path:
                raise ValueError("RREF paths must be nonempty strings without NUL")
            info = metadata.get(path) if hasattr(metadata, "get") else None
            info_name = getattr(info, "name", None) if not isinstance(info, dict) else info.get("name")
            value_type = getattr(info, "value_type", None) if not isinstance(info, dict) else info.get("value_type")
            allowed_type = (("float", "int", "double", "string", "data", "byte", "char",
                             "float[]", "int[]", "double[]") if path in byte_names else
                            ("float_array",) if path in float_array_names else ("float", "int"))
            if info is None or info_name != path or value_type not in allowed_type:
                raise ValueError(f"RREF guard read requires verified numeric/byte metadata: {path}")
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        requested_ns: dict[int, int] = {}
        subscribed: list[tuple[int, str]] = []
        first_index = secrets.randbelow(2_147_483_647 - len(names))
        request_indices = {path: first_index + offset for offset, path in enumerate(names)}
        try:
            sock.bind(("127.0.0.1", 0))
            sock.setblocking(False)
            # Randomized IDs plus a private source port reject delayed packets
            # left over from a prior request after a Windows UDP port reuse.
            for path in names:
                index = request_indices[path]
                request = encode_request(path, index, self.rate_hz)
                sock.sendto(request, self._endpoint)
                requested_ns[index] = time.perf_counter_ns()
                subscribed.append((index, path))
            timeout_ns = int(self.timeout_s * 1e9)
            deadlines_ns = {index: stamp + timeout_ns for index, stamp in requested_ns.items()}
            values: dict[int, float] = {}
            stamps: dict[int, int] = {}
            while len(values) < len(names):
                now_ns = time.perf_counter_ns()
                pending = [index for index in requested_ns if index not in values]
                expired = [index for index in pending if now_ns >= deadlines_ns[index]]
                if expired:
                    expired_paths = [path for path in names if request_indices[path] in expired]
                    raise TimeoutError("Fresh RREF batch timed out: " + ", ".join(expired_paths))
                remaining = min((deadlines_ns[i] - now_ns) for i in pending) / 1e9
                readable, _, _ = select.select([sock], [], [], remaining)
                if not readable:
                    continue
                packet, sender = sock.recvfrom(65535)
                received_ns = time.perf_counter_ns()
                # Standard X-Plane data output is 49001; supported builds may
                # reply from the receive port 49000.
                if sender[0] != self._endpoint[0] or sender[1] not in (49000, 49001):
                    continue
                try:
                    pairs = decode_response(packet)
                except ValueError:
                    continue
                for index, value in pairs:
                    if (index not in requested_ns or received_ns <= requested_ns[index]
                            or received_ns >= deadlines_ns[index]):
                        continue
                    if not math.isfinite(value):
                        continue
                    values[index], stamps[index] = value, received_ns
            finished_ns = time.perf_counter_ns()
            if any(stamps[i] >= deadlines_ns[i] for i in stamps):
                raise TimeoutError("RREF batch completed after a field's absolute deadline")
            self.last_evidence = {path: {"requested_ns": requested_ns[request_indices[path]],
                                  "observed_ns": stamps[request_indices[path]],
                                  "age_at_return_ms": (finished_ns - stamps[request_indices[path]]) / 1e6}
                                  for path in names}
            return {path: values[request_indices[path]] for path in names}
        except (OSError, TimeoutError) as exc:
            if isinstance(exc, TimeoutError):
                raise FreshRREFTimeout(str(exc)) from exc
            raise FreshRREFError(f"RREF read failed: {exc}") from exc
        finally:
            # Unsubscribe every accepted registration from this same endpoint,
            # then close this dedicated socket; other telemetry is untouched.
            for index, path in subscribed:
                try:
                    sock.sendto(encode_request(path, index, 0), self._endpoint)
                except OSError:
                    pass
            sock.close()
