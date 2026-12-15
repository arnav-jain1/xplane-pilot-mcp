"""Capture cockpit images through a local feed or an isolated main-thread worker."""

from __future__ import annotations

import argparse
import atexit
import http.client
from io import BytesIO
import ipaddress
import json
import math
import os
from queue import Empty, Full, Queue
import socket
import struct
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit, urlunsplit

from PIL import Image

_DEFAULT_COCKPIT_URL = "http://127.0.0.1:8776/api/cockpit.png"
_MAX_PNG_BYTES = 32 * 1024 * 1024
_MAX_HEADER_BYTES = 16 * 1024
_HEADER_SIZE = struct.Struct("!I")
_capture_lock = threading.RLock()
_last_capture_info: dict = {}
_thread_capture_info = threading.local()


def _png_dimensions(pixels: bytes) -> tuple[int, int]:
    if not pixels.startswith(b"\x89PNG\r\n\x1a\n"):
        raise RuntimeError("The cockpit capture did not return a valid PNG image")
    try:
        with Image.open(BytesIO(pixels)) as frame:
            if frame.format != "PNG":
                raise ValueError("Expected a PNG image")
            dimensions = frame.size
            frame.verify()
        return dimensions
    except (OSError, ValueError, SyntaxError) as exc:
        raise RuntimeError("The cockpit capture did not return a valid PNG image") from exc


def _read_exact(stream, count: int) -> bytes:
    output = bytearray()
    while len(output) < count:
        chunk = stream.read(count - len(output))
        if not chunk:
            raise RuntimeError("The cockpit capture worker disconnected")
        output.extend(chunk)
    return bytes(output)


def _read_reply(stream) -> tuple[dict, bytes]:
    header_size = _HEADER_SIZE.unpack(_read_exact(stream, _HEADER_SIZE.size))[0]
    if not 0 < header_size <= _MAX_HEADER_BYTES:
        raise RuntimeError("Invalid cockpit capture response header")
    try:
        header = json.loads(_read_exact(stream, header_size))
    except (ValueError, UnicodeError) as exc:
        raise RuntimeError("Invalid cockpit capture response header") from exc
    if not isinstance(header, dict):
        raise RuntimeError("Invalid cockpit capture response header")
    png_size = header.get("png_bytes")
    if type(png_size) is not int or not 0 <= png_size <= _MAX_PNG_BYTES:
        raise RuntimeError("Invalid cockpit capture image length")
    return header, _read_exact(stream, png_size)


def _read_replies(stream, replies: Queue) -> None:
    while True:
        try:
            reply = _read_reply(stream)
        except Exception as exc:
            try:
                replies.put_nowait(exc)
            except Full:
                pass
            return
        try:
            replies.put_nowait(reply)
        except Full:
            return


class _CaptureWorker:
    """Own one capture subprocess and its portable, blocking-pipe reader."""

    def __init__(self):
        self.process = None
        self.replies = None
        self.reader = None
        self.request_id = 0

    def _start(self) -> None:
        flags = subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0
        self.process = subprocess.Popen(
            [sys.executable, "-m", "xplane_pilot_mcp.pilot_capture", "--worker"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            bufsize=0, creationflags=flags)
        self.replies = Queue(maxsize=2)
        self.reader = threading.Thread(target=_read_replies,
                                       args=(self.process.stdout, self.replies),
                                       name="cockpit-capture-reader", daemon=True)
        self.request_id = 0
        self.reader.start()

    def capture(self, deadline: float) -> tuple[bytes, dict]:
        reused = self.process is not None and self.process.poll() is None
        try:
            if not reused:
                self.close()
                self._start()
            self.request_id += 1
            request_id = self.request_id
            request = json.dumps({"request_id": request_id}, separators=(",", ":")).encode() + b"\n"
            if self.process.stdin.write(request) != len(request):
                raise RuntimeError("The cockpit capture request was incomplete")
            self.process.stdin.flush()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise Empty
            reply = self.replies.get(timeout=remaining)
            if isinstance(reply, Exception):
                raise reply
            header, pixels = reply
            if header.get("request_id") != request_id:
                raise RuntimeError("The cockpit capture worker returned an unexpected frame")
            if header.get("error"):
                raise RuntimeError("Cockpit capture failed. Restore the X-Plane window and observe again.")
            width, height = _png_dimensions(pixels)
            info = {**header, "source": "capture_worker", "worker_reused": reused,
                    "worker_pid": self.process.pid, "width": width, "height": height}
            return pixels, info
        except Empty as exc:
            self.close()
            raise RuntimeError("Cockpit capture timed out. Restore the X-Plane window and observe again.") from exc
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        process = self.process
        if process is None:
            return
        try:
            if process.stdin is not None:
                try:
                    process.stdin.close()
                except OSError:
                    pass
            try:
                process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.)
        finally:
            if process.poll() is not None:
                for stream in (process.stdout, process.stderr):
                    if stream is not None:
                        stream.close()
                if self.reader is not None:
                    self.reader.join(timeout=.5)
                self.process = self.replies = self.reader = None


_worker = _CaptureWorker()


def _feed_address(url: str) -> tuple[str, int, str]:
    parsed = urlsplit(url)
    if parsed.scheme != "http" or parsed.username or parsed.password or parsed.fragment:
        raise ValueError("AUTOLAND_COCKPIT_URL must be a loopback HTTP URL")
    hostname = parsed.hostname
    if hostname == "localhost":
        hostname = "127.0.0.1"
    try:
        if not ipaddress.ip_address(hostname or "").is_loopback:
            raise ValueError("Non-loopback address")
        port = parsed.port if parsed.port is not None else 80
        if not 1 <= port <= 65535:
            raise ValueError("Invalid port")
    except ValueError as exc:
        raise ValueError("AUTOLAND_COCKPIT_URL must be a loopback HTTP URL") from exc
    target = parsed.path or "/"
    if parsed.query:
        target += "?" + parsed.query
    if any(ord(character) < 33 or ord(character) > 126 for character in target):
        raise ValueError("AUTOLAND_COCKPIT_URL must use an ASCII-encoded HTTP path")
    return hostname, port, target


class _PushCaptureFeed:
    """Receive a continuous loopback PNG stream, retaining only its newest frame."""

    def __init__(self, url):
        self.url = url
        self.address = _feed_address(url)
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.connected = False
        self.frame = None
        self.error = None
        self.socket = None
        self.thread = threading.Thread(target=self._run, name="cockpit-stream-reader", daemon=True)
        self.thread.start()

    def _run(self):
        host, port, target = self.address
        while not self.stop.is_set():
            connection = response = None
            try:
                connection = socket.create_connection((host, port), timeout=1.)
                connection.settimeout(1.)
                host_header = f"[{host}]" if ":" in host else host
                connection.sendall((f"GET {target} HTTP/1.1\r\nHost: {host_header}:{port}\r\n"
                                    "Accept: application/x-autoland-cockpit-stream\r\n"
                                    "Connection: close\r\n\r\n").encode("ascii"))
                response = http.client.HTTPResponse(connection, method="GET")
                response.begin()
                content_type = response.getheader("Content-Type", "").split(";", 1)[0].lower()
                if response.status != 200 or content_type != "application/x-autoland-cockpit-stream":
                    raise RuntimeError("The cockpit push stream is unavailable")
                with self.condition:
                    self.socket = connection
                    self.connected = True
                    self.frame = None
                    self.error = None
                    self.condition.notify_all()
                previous = 0
                while not self.stop.is_set():
                    header, pixels = _read_reply(response)
                    sequence = header.get("sequence")
                    started = header.get("capture_started_ns")
                    finished = header.get("capture_finished_ns")
                    received = time.perf_counter_ns()
                    if (type(sequence) is not int or sequence <= previous or
                            type(started) is not int or type(finished) is not int or
                            not 0 < started <= finished <= received or not pixels):
                        raise RuntimeError("The cockpit push stream returned invalid frame metadata")
                    width, height = _png_dimensions(pixels)
                    source_width, source_height = header.get("source_width"), header.get("source_height")
                    transform = header.get("image_transform")
                    if (type(source_width) is not int or type(source_height) is not int or
                            not 0 < source_width <= 16384 or not 0 < source_height <= 16384 or
                            transform not in ("none", "bilinear_letterbox_512") or
                            (transform == "none" and (width, height) != (source_width, source_height)) or
                            (transform == "bilinear_letterbox_512" and (width, height) != (512, 512))):
                        raise RuntimeError("The cockpit push stream returned inconsistent image dimensions")
                    info = {"source": "shared_stream", "url": self.url, "width": width, "height": height,
                            "source_width": source_width, "source_height": source_height,
                            "image_transform": transform,
                            "png_bytes": len(pixels), "frame_sequence": sequence,
                            "capture_started_ns": started, "capture_finished_ns": finished,
                            "captured_ns": (started + finished) // 2, "timestamp_basis": "capture_midpoint",
                            "server_png_encode_ms": header.get("png_encode_ms"), "received_ns": received}
                    with self.condition:
                        self.frame = pixels, info
                        self.condition.notify_all()
                    previous = sequence
            except (OSError, ValueError, RuntimeError, http.client.HTTPException) as exc:
                with self.condition:
                    self.connected = False
                    self.frame = None
                    self.error = str(exc)
                    self.condition.notify_all()
            finally:
                with self.condition:
                    self.connected = False
                    self.frame = None
                    self.socket = None
                    self.condition.notify_all()
                if response is not None:
                    response.close()
                if connection is not None:
                    connection.close()
            self.stop.wait(.05)

    def capture(self, deadline, *, not_before_ns=None):
        with self.condition:
            while not self.stop.is_set():
                now = time.perf_counter_ns()
                if self.connected and self.frame is not None:
                    pixels, info = self.frame
                    age_ms = (now - info["capture_finished_ns"]) / 1e6
                    if (0 <= age_ms <= 200 and
                            (not_before_ns is None or info["capture_started_ns"] >= not_before_ns)):
                        return pixels, {**info, "capture_age_ms": age_ms}
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("No fresh cockpit push-stream frame arrived before the deadline")
                self.condition.wait(remaining)
        raise RuntimeError("The cockpit push stream was stopped")

    def close(self):
        self.stop.set()
        with self.condition:
            connection = self.socket
            self.condition.notify_all()
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.thread.join(timeout=2.)
        if self.thread.is_alive():
            raise RuntimeError("Cockpit push-stream reader did not stop")


_push_feed = None


def _stream_feed(url):
    global _push_feed
    if _push_feed is None or _push_feed.url != url:
        if _push_feed is not None:
            _push_feed.close()
        _push_feed = _PushCaptureFeed(url)
    return _push_feed


class _WaitingForFrame(RuntimeError):
    """The feed is healthy but has no frame following the action yet."""


class _FrameBeforeBoundary(_WaitingForFrame):
    """A legacy feed supplied headers for a picture before the action."""


def _capture_feed(url: str, deadline: float, *, not_before_ns=None) -> tuple[bytes, dict]:
    host, port, target = _feed_address(url)
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError("Capture deadline expired")
    feed_socket = socket.create_connection((host, port), timeout=min(.1, remaining))
    response = None
    try:
        feed_socket.settimeout(min(1.5, max(.001, deadline - time.monotonic())))
        host_header = f"[{host}]" if ":" in host else host
        boundary_header = "" if not_before_ns is None else f"X-Capture-Not-Before-Ns: {not_before_ns}\r\n"
        request = (f"GET {target} HTTP/1.1\r\nHost: {host_header}:{port}\r\n{boundary_header}"
                   "Accept: image/png\r\nConnection: close\r\n\r\n")
        feed_socket.sendall(request.encode("ascii"))
        # Own the socket until the image is consumed. HTTPConnection.getresponse
        # closes its socket object immediately for HTTP/1.0 close responses.
        response = http.client.HTTPResponse(feed_socket, method="GET")
        response.begin()
        if response.status == 408 and not_before_ns is not None:
            raise _WaitingForFrame("Waiting for a post-action cockpit frame")
        if response.status != 200 or response.getheader("Content-Type", "").split(";", 1)[0].lower() != "image/png":
            raise RuntimeError("The local cockpit feed is unavailable")
        content_length = response.getheader("Content-Length")
        if content_length is not None and not 0 < int(content_length) <= _MAX_PNG_BYTES:
            raise RuntimeError("The cockpit feed image is too large")
        age = response.getheader("X-Capture-Age-Ms")
        if age is not None and (not math.isfinite(float(age)) or not 0 <= float(age) <= 200):
            raise RuntimeError("The local cockpit feed returned a stale frame")
        timing = {}
        for header, key in (("X-Capture-Started-Ns", "capture_started_ns"),
                            ("X-Capture-Finished-Ns", "capture_finished_ns"),
                            ("X-Frame-Sequence", "frame_sequence")):
            value = response.getheader(header)
            if value is not None:
                timing[key] = int(value)
        frame_started, frame_finished = timing.get("capture_started_ns"), timing.get("capture_finished_ns")
        if not_before_ns is not None:
            if frame_started is None or frame_finished is None:
                raise RuntimeError("The local cockpit feed cannot confirm post-action freshness")
            if not 0 < frame_started <= frame_finished <= time.perf_counter_ns():
                raise RuntimeError("The local cockpit feed returned invalid capture timestamps")
            if frame_started < not_before_ns:
                raise _FrameBeforeBoundary("The local cockpit feed returned a pre-action frame")
        headers_received_ns = time.perf_counter_ns()
        pixels = bytearray()
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Cockpit feed read timed out")
            feed_socket.settimeout(min(1.5, remaining))
            chunk = response.read1(min(65536, _MAX_PNG_BYTES + 1 - len(pixels)))
            if not chunk:
                break
            pixels.extend(chunk)
            if len(pixels) > _MAX_PNG_BYTES:
                raise RuntimeError("The cockpit feed image is too large")
        pixels = bytes(pixels)
        width, height = _png_dimensions(pixels)
        info = {"source": "shared_feed", "url": url, "width": width, "height": height,
                "png_bytes": len(pixels), **timing}
        for header, key in (("X-Capture-Select-Ms", "server_frame_selection_ms"),
                            ("X-Capture-Png-Encode-Ms", "server_png_encode_ms")):
            diagnostic = response.getheader(header)
            if diagnostic is not None:
                try:
                    elapsed = float(diagnostic)
                except ValueError:
                    continue
                if math.isfinite(elapsed) and elapsed >= 0:
                    info[key] = elapsed
        received_ns = time.perf_counter_ns()
        capture_age_ms = None
        if age is not None:
            capture_age_ms = float(age) + (received_ns - headers_received_ns) / 1e6
        if "capture_finished_ns" in info:
            finish_age_ms = (received_ns - info["capture_finished_ns"]) / 1e6
            if finish_age_ms < 0:
                raise RuntimeError("The local cockpit feed returned an invalid capture timestamp")
            capture_age_ms = max(capture_age_ms or 0., finish_age_ms)
            if "capture_started_ns" in info:
                if not 0 < info["capture_started_ns"] <= info["capture_finished_ns"]:
                    raise RuntimeError("The local cockpit feed returned invalid capture timestamps")
                info["captured_ns"] = (info["capture_started_ns"] + info["capture_finished_ns"]) // 2
                info["timestamp_basis"] = "capture_midpoint"
            else:
                info["timestamp_basis"] = "capture_finish"
        if capture_age_ms is not None and capture_age_ms > 200:
            raise RuntimeError("The local cockpit feed returned a stale frame")
        info["capture_age_ms"] = capture_age_ms
        return pixels, info
    finally:
        if response is not None:
            response.close()
        feed_socket.close()


def capture_cockpit_png(timeout_s=8., *, not_before_ns=None) -> bytes:
    """Get a fresh cockpit PNG, isolating Windows capture from tool threads."""
    global _last_capture_info
    if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("Capture timeout must be finite and positive")
    if not_before_ns is not None and (type(not_before_ns) is not int or not_before_ns <= 0):
        raise ValueError("The capture freshness boundary must be a positive host timestamp")
    started_ns = time.perf_counter_ns()
    deadline = time.monotonic() + timeout_s
    if not _capture_lock.acquire(timeout=timeout_s):
        raise RuntimeError("Cockpit capture is busy. Observe again.")
    try:
        feed_url = os.environ.get("AUTOLAND_COCKPIT_URL", _DEFAULT_COCKPIT_URL).strip()
        feed_error = None
        if feed_url:
            _feed_address(feed_url)
            if urlsplit(feed_url).path in ("/api/cockpit-stream", "/api/cockpit-model-stream"):
                try:
                    # A broken persistent socket should not consume the whole
                    # post-action deadline when the recorder is still healthy.
                    stream_deadline = min(deadline, time.monotonic() + .4)
                    pixels, info = _stream_feed(feed_url).capture(stream_deadline, not_before_ns=not_before_ns)
                except RuntimeError as stream_error:
                    parsed = urlsplit(feed_url)
                    raw_url = urlunsplit((parsed.scheme, parsed.netloc, "/api/cockpit.png", "", ""))
                    while True:
                        try:
                            pixels, info = _capture_feed(raw_url, deadline, not_before_ns=not_before_ns)
                            if not_before_ns is not None and info.get("capture_started_ns", 0) < not_before_ns:
                                raise _FrameBeforeBoundary("The fallback frame predates the control")
                            break
                        except _WaitingForFrame:
                            if time.monotonic() >= deadline:
                                raise RuntimeError("No fresh post-action cockpit frame arrived before the deadline") from stream_error
                            time.sleep(.005)
                    info["source"] = "shared_feed_stream_fallback"
                    info["stream_fallback_reason"] = str(stream_error)
                info["roundtrip_ms"] = (time.perf_counter_ns() - started_ns) / 1e6
                _last_capture_info = info
                _thread_capture_info.value = dict(info)
                return pixels
            try:
                feed_deadline = min(deadline, time.monotonic() + 1.5)
                prior_frames = 0
                while True:
                    try:
                        if not_before_ns is None:
                            pixels, info = _capture_feed(feed_url, feed_deadline)
                        else:
                            pixels, info = _capture_feed(feed_url, feed_deadline, not_before_ns=not_before_ns)
                            frame_started = info.get("capture_started_ns")
                            if type(frame_started) is not int:
                                raise RuntimeError("The local cockpit feed cannot confirm post-action freshness")
                            if frame_started < not_before_ns:
                                raise _FrameBeforeBoundary("The local cockpit feed returned a pre-action frame")
                    except _WaitingForFrame as exc:
                        if isinstance(exc, _FrameBeforeBoundary):
                            prior_frames += 1
                    else:
                        break
                    if time.monotonic() + .005 >= feed_deadline:
                        raise TimeoutError("No post-action cockpit frame arrived before the deadline")
                    time.sleep(.005)
            except (OSError, http.client.HTTPException, RuntimeError, ValueError) as exc:
                feed_error = str(exc)
            else:
                info.update(received_ns=time.perf_counter_ns(),
                            roundtrip_ms=(time.perf_counter_ns() - started_ns) / 1e6)
                if not_before_ns is not None:
                    info["pre_action_frames_skipped_at_headers"] = prior_frames
                _last_capture_info = info
                _thread_capture_info.value = dict(info)
                return pixels
        pixels, info = _worker.capture(deadline)
        if not_before_ns is not None:
            frame_started = info.get("capture_started_ns")
            if type(frame_started) is not int or frame_started < not_before_ns:
                raise RuntimeError("The cockpit worker could not confirm a fresh post-action frame")
        if feed_error:
            info["shared_feed_unavailable"] = feed_error
        info.update(received_ns=time.perf_counter_ns(),
                    roundtrip_ms=(time.perf_counter_ns() - started_ns) / 1e6)
        _last_capture_info = info
        _thread_capture_info.value = dict(info)
        return pixels
    finally:
        _capture_lock.release()


def get_last_capture_info() -> dict:
    """Return this thread's last image metadata, avoiding concurrent-image races."""
    info = getattr(_thread_capture_info, "value", None)
    if info is not None:
        return dict(info)
    with _capture_lock:
        return dict(_last_capture_info)


def shutdown_capture_worker() -> None:
    global _push_feed
    with _capture_lock:
        if _push_feed is not None:
            _push_feed.close()
            _push_feed = None
        _worker.close()


def _capture_frame() -> tuple[bytes, dict]:
    from .window_capture import XPlaneWindowBackend

    started_ns = time.perf_counter_ns()
    capture = XPlaneWindowBackend()
    try:
        pixels = capture.grab()
        capture_finished_ns = time.perf_counter_ns()
        if pixels is None:
            raise RuntimeError("The X-Plane window is minimized")
        if not pixels.any():
            raise RuntimeError("The X-Plane window returned an all-black cockpit image")
        output = BytesIO()
        image = Image.fromarray(pixels[:, :, ::-1])
        image.save(output, format="PNG", compress_level=1)
        encoded_ns = time.perf_counter_ns()
        payload = output.getvalue()
        return payload, {
            "capture_started_ns": started_ns, "capture_finished_ns": capture_finished_ns,
            "captured_ns": (started_ns + capture_finished_ns) // 2,
            "timestamp_basis": "capture_midpoint", "encoded_ns": encoded_ns,
            "capture_ms": (capture_finished_ns - started_ns) / 1e6,
            "encode_ms": (encoded_ns - capture_finished_ns) / 1e6,
            "width": image.width, "height": image.height, "png_bytes": len(payload),
        }
    finally:
        capture.close()


def _write_reply(stream, header: dict, pixels: bytes) -> None:
    encoded = json.dumps(header, allow_nan=False, separators=(",", ":")).encode()
    stream.write(_HEADER_SIZE.pack(len(encoded)))
    stream.write(encoded)
    stream.write(pixels)
    stream.flush()


def _serve_worker(read_stream, write_stream) -> None:
    for line in iter(lambda: read_stream.readline(1025), b""):
        try:
            if len(line) > 1024 or not line.endswith(b"\n"):
                raise ValueError("Invalid capture request")
            request = json.loads(line)
            request_id = request["request_id"]
            if type(request_id) is not int or request_id < 1:
                raise ValueError("Invalid capture request")
        except (ValueError, KeyError, TypeError):
            return
        try:
            pixels, info = _capture_frame()
            _write_reply(write_stream, {"request_id": request_id, **info}, pixels)
        except Exception as exc:
            _write_reply(write_stream, {"request_id": request_id, "png_bytes": 0,
                                         "error": type(exc).__name__}, b"")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Internal main-thread cockpit image worker")
    parser.add_argument("--worker", action="store_true")
    args = parser.parse_args(argv)
    if args.worker:
        _serve_worker(sys.stdin.buffer, sys.stdout.buffer)
    else:
        pixels, _info = _capture_frame()
        sys.stdout.buffer.write(pixels)
        sys.stdout.buffer.flush()


atexit.register(shutdown_capture_worker)


if __name__ == "__main__":
    main()
