"""A read-only, deliberately coarse GPS/EFB display for the pilot.

Only position and cockpit ground-motion indications cross this boundary.
Runway geometry is static scenery navigation data, not an evaluation solution.
"""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
from io import BytesIO
import json
import math
from pathlib import Path
import re
import threading
import time

from PIL import Image, ImageDraw, ImageFont

from .airports import SimulatorAirportDatabase
from .geometry import GeoPoint, geodesic_direct, geodesic_inverse


DEFAULT_NAVIGATION_AIRPORT = "KMCI"
DEFAULT_NAVIGATION_RUNWAY = "01L"
_POSITION = ("sim/flightmodel/position/latitude", "sim/flightmodel/position/longitude")
_PAUSED = "sim/time/paused"
_GROUND_SPEED = "sim/cockpit2/gauges/indicators/ground_speed_kt"
_TRACK_TRUE = "sim/cockpit2/gauges/indicators/ground_track_true_pilot"
_TRACK_MAGNETIC = "sim/cockpit2/gauges/indicators/ground_track_mag_pilot"
_NM = 1852.
_COORDINATE_PLACES = 4
_SAMPLE_INTERVAL_NS = 1_000_000_000
_STREAM_MAX_AGE_NS = 200_000_000


class PilotNavigationStream:
    """Continuously receive the same public GPS fields over X-Plane RREF.

    Timestamps are UDP receipt times, not simulator source-frame timestamps.
    RREF transports numeric values as float32, including the position doubles.
    """

    _FIELDS = {
        "paused": _PAUSED,
        "latitude": _POSITION[0],
        "longitude": _POSITION[1],
        "ground_speed": _GROUND_SPEED,
        "track_true": _TRACK_TRUE,
        "track_magnetic": _TRACK_MAGNETIC,
    }

    def __init__(self, host, *, rate_hz=60, client=None, clock_ns=None):
        from .datarefs import DatarefSpec
        from .telemetry import TelemetryClient

        self._clock_ns = clock_ns or time.perf_counter_ns
        refs = tuple(DatarefSpec(key, path, "") for key, path in self._FIELDS.items())
        self._client = client or TelemetryClient(refs, host=host, rate_hz=rate_hz,
                                                 stale_after_s=.2, history_size=32)
        self._client.start()

    def sample(self, *, not_before_ns=0, timeout_s=.3):
        deadline = time.monotonic() + timeout_s
        current = self._client.snapshot()
        while True:
            now = self._clock_ns()
            floor = max(not_before_ns, now - _STREAM_MAX_AGE_NS)
            if (current is not None and all(
                    key in current.values and floor <= current.updated_ns.get(key, -1) <= now
                    for key in self._FIELDS)):
                values = {path: current.values[key] for key, path in self._FIELDS.items()}
                stamps = {path: current.updated_ns[key] for key, path in self._FIELDS.items()}
                return values, stamps, current.sequence
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("The continuous GPS stream did not provide all fresh fields")
            sequence = current.sequence if current is not None else 0
            current = self._client.wait_for_update(sequence, timeout=remaining)

    def close(self):
        self._client.stop()


def canonical_runway(value: str) -> str:
    """Treat native apt.dat's 1L and an operator's 01L as the same designator."""
    if not isinstance(value, str):
        raise ValueError("Select a numeric land runway, such as 01L")
    match = re.fullmatch(r"(?:RWY\s*)?(\d{1,2})([LCR]?)", value.strip().upper())
    if match is None or not 1 <= int(match[1]) <= 36:
        raise ValueError("Select a numeric land runway, such as 01L")
    return f"{int(match[1]):02d}{match[2]}"


def _coordinate(point: GeoPoint) -> GeoPoint:
    return GeoPoint(round(point.latitude_deg, _COORDINATE_PLACES),
                    round(point.longitude_deg, _COORDINATE_PLACES))


def _numeric(value):
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None


def _direction(value):
    return None if value is None else int(round(value % 360)) % 360


def _font(size):
    for name in ("C:/Windows/Fonts/segoeui.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


class PilotNavigation:
    """Fixed-destination GPS-style navigation plus a schematic moving map.

    ``read_navigation`` returns ``(public_dictionary, png_bytes)``. The selected
    destination is an operator briefing parameter, never a pilot tool argument.
    Reads and chart generation are capped at one sample per real second; every
    delivery, including cache hits, has its own exact JSON and PNG archive.
    """

    def __init__(self, api, *, xplane_path=None, log_dir,
                 airport=DEFAULT_NAVIGATION_AIRPORT, runway=DEFAULT_NAVIGATION_RUNWAY,
                 database=None, clock_ns=None, archive=None):
        if not isinstance(airport, str) or re.fullmatch(r"[A-Z0-9]{2,8}", airport.strip().upper()) is None:
            raise ValueError("Select an airport identifier such as KMCI")
        self.airport_id = airport.strip().upper()
        self.runway_id = canonical_runway(runway)
        if database is None:
            if xplane_path is None:
                raise ValueError("The installed airport dataset needs an X-Plane path")
            database = SimulatorAirportDatabase(xplane_path)
        self.api = api
        self._archive = archive
        self.database = database
        self.log_dir = Path(log_dir).resolve()
        self._clock_ns = clock_ns or time.perf_counter_ns
        self._lock = threading.RLock()
        self._airport = self._runway = None
        self._sample = self._png = None
        self._sequence = self._deliveries = 0

    def _destination(self):
        if self._airport is None:
            airport = self.database.get(self.airport_id)
            target = None
            for runway in airport.runways:
                for end in (runway.end1, runway.end2):
                    if canonical_runway(end.name) == self.runway_id:
                        target = runway.direction(end.name)
                        break
                if target is not None:
                    break
            if target is None:
                raise ValueError(f"Runway {self.runway_id} is absent from the selected airport dataset")
            self._airport, self._runway = airport, target

    def _read_number(self, path):
        try:
            return _numeric(self.api.read(path))
        except Exception:
            return None

    def _chart_facts(self):
        airport, runway = self._airport, self._runway
        threshold = _coordinate(runway.threshold)
        return {"airport": airport.icao or airport.ident, "airport_name": airport.name,
                "runway": self.runway_id, "reciprocal_runway": canonical_runway(runway.reciprocal_name),
                "runway_heading_deg": round(runway.heading_true_deg, 1), "heading_reference": "true",
                "magnetic_runway_heading_deg": None,
                "magnetic_heading_note": "The installed scenery does not supply a published magnetic runway course.",
                "field_elevation_ft": round(airport.elevation_m / .3048),
                "elevation_basis": "Approximate airport field elevation from installed scenery",
                "runway_length_ft": round(runway.length_m / .3048),
                "runway_width_ft": round(runway.runway.width_m / .3048),
                "threshold_latitude_deg": threshold.latitude_deg,
                "threshold_longitude_deg": threshold.longitude_deg,
                "source": "Installed active X-Plane apt.dat airport scenery",
                "chart_status": "Synthetic simulator EFB diagram; not a certified chart"}

    def _sample_navigation(self, *, values=None, started_ns=None):
        self._destination()
        started_ns = self._clock_ns() if started_ns is None else started_ns
        def number(path):
            return self._read_number(path) if values is None else _numeric(values.get(path))
        try:
            paused_value = self.api.read(_PAUSED) if values is None else values.get(_PAUSED)
        except Exception:
            paused_value = None
        paused = bool(paused_value) if type(paused_value) in (bool, int, float) and paused_value in (0, 1) else None
        lat, lon = (number(path) for path in _POSITION)
        position = None
        if lat is not None and lon is not None and -90 <= lat <= 90 and -180 <= lon <= 180:
            position = _coordinate(GeoPoint(lat, lon))
        speed = track_true = track_magnetic = None
        if paused is False and position is not None:
            speed = number(_GROUND_SPEED)
            if speed is not None and speed >= 0:
                if speed >= 1:
                    track_true = _direction(number(_TRACK_TRUE))
                    track_magnetic = _direction(number(_TRACK_MAGNETIC))
                speed = int(round(speed))
            else:
                speed = None
        if position is None:
            status = "position_unavailable"
            note = "Position is unavailable. Only the static airport diagram is shown."
        elif paused is True:
            status = "paused_sample"
            note = "Sampled while paused: ground speed and track are withheld because initialized values may be stale."
        elif paused is None:
            status = "pause_state_unavailable"
            note = "Pause state is unavailable; ground speed and track are withheld."
        else:
            status = "navigation_sample"
            note = "GPS-equivalent position and available cockpit ground-motion indications; receiver validity is unverified."
        threshold = _coordinate(self._runway.threshold)
        airport_center = _coordinate(self._airport.center) if self._airport.center is not None else None

        def waypoint(point):
            if position is None or point is None:
                return {"bearing_true_deg": None, "distance_nm": None}
            distance, bearing = geodesic_inverse(position.latitude_deg, position.longitude_deg,
                                                 point.latitude_deg, point.longitude_deg)
            return {"bearing_true_deg": None if distance < 1 else _direction(bearing),
                    "distance_nm": round(distance / _NM, 2)}

        self._sequence += 1
        return {"schema_version": "pilot_navigation_v1", "sample_sequence": self._sequence,
                "sampled_monotonic_ns": self._clock_ns(), "sampled_utc": datetime.now(timezone.utc).isoformat(),
                "acquisition_ms": max(0., (self._clock_ns() - started_ns) / 1e6),
                "status": status, "note": note, "simulation_paused_at_sample": paused,
                "position": None if position is None else {"latitude_deg": position.latitude_deg,
                                                           "longitude_deg": position.longitude_deg},
                "position_basis": "Quantized simulator ground position used as GPS-equivalent; not a fitted receiver solution",
                "coordinate_resolution_deg": .0001,
                "receiver_validity": "unverified; no receiver fix/lock status is supplied",
                "ground_speed_kt": speed, "ground_track_true_deg": track_true,
                "ground_track_magnetic_deg": track_magnetic,
                "selected_runway_threshold": waypoint(threshold),
                "selected_airport": waypoint(airport_center), "chart": self._chart_facts()}

    def _render(self, sample):
        image = Image.new("RGB", (1024, 800), "#f8fafc")
        draw = ImageDraw.Draw(image)
        title, body, small = _font(24), _font(18), _font(14)
        chart = sample["chart"]
        draw.text((24, 15), f"{chart['airport']}  /  RUNWAY {self.runway_id}", fill="#0f172a", font=title)
        draw.text((24, 49), "Synthetic simulator GPS/EFB map - not a certified chart", fill="#475569", font=small)
        draw.text((24, 75), f"Runway {chart['runway_heading_deg']:05.1f} TRUE | {chart['runway_length_ft']:,} x "
                  f"{chart['runway_width_ft']} ft | Field elev {chart['field_elevation_ft']:,} ft", fill="#0f172a", font=body)
        speed = "--" if sample["ground_speed_kt"] is None else str(sample["ground_speed_kt"])
        track = "--" if sample["ground_track_true_deg"] is None else f"{sample['ground_track_true_deg']:03d}T"
        target = sample["selected_runway_threshold"]
        bearing = "--" if target["bearing_true_deg"] is None else f"{target['bearing_true_deg']:03d}T"
        distance = "--" if target["distance_nm"] is None else f"{target['distance_nm']:.2f}"
        draw.text((24, 108), f"GS {speed} kt   TRK {track}   BRG to threshold {bearing}   DIST {distance} NM", fill="#0f172a", font=body)
        if sample["simulation_paused_at_sample"] is not False:
            draw.text((24, 139), "MOTION WITHHELD - paused/initialization status", fill="#9a3412", font=body)
        elif sample["position"] is None:
            draw.text((24, 139), "POSITION UNAVAILABLE", fill="#9a3412", font=body)
        else:
            draw.text((24, 139), "Receiver validity unverified | Track references are labelled T/M", fill="#475569", font=small)
        plot = (24, 180, 1000, 711)
        draw.rectangle(plot, fill="#e7edf2", outline="#94a3b8", width=2)
        overlay = Image.new("RGBA", image.size, (0, 0, 0, 0))
        draw = ImageDraw.Draw(overlay)
        start, end = _coordinate(self._runway.physical_start), _coordinate(self._runway.physical_end)
        length, heading = geodesic_inverse(start.latitude_deg, start.longitude_deg, end.latitude_deg, end.longitude_deg)
        center = _coordinate(geodesic_direct(start.latitude_deg, start.longitude_deg, heading, length / 2))
        ownship = GeoPoint(**sample["position"]) if sample["position"] else None
        own_distance = (geodesic_inverse(center.latitude_deg, center.longitude_deg, ownship.latitude_deg,
                                         ownship.longitude_deg)[0] / _NM if ownship else 0.)
        half_span = next((value for value in (2, 5, 10, 20, 40, 80, 160, 320) if value >= max(2., own_distance * 1.2)),
                         max(640, math.ceil(own_distance * 1.2 / 500) * 500))
        scale = min(plot[2] - plot[0], plot[3] - plot[1]) / (2 * half_span * _NM)
        cx, cy = (plot[0] + plot[2]) / 2, (plot[1] + plot[3]) / 2

        def pixel(point):
            point = _coordinate(point)
            distance_m, bearing_deg = geodesic_inverse(center.latitude_deg, center.longitude_deg,
                                                      point.latitude_deg, point.longitude_deg)
            angle = math.radians(bearing_deg)
            return cx + distance_m * math.sin(angle) * scale, cy - distance_m * math.cos(angle) * scale

        def runway_polygon(runway):
            p1, p2 = pixel(GeoPoint(runway.end1.latitude_deg, runway.end1.longitude_deg)), pixel(GeoPoint(runway.end2.latitude_deg, runway.end2.longitude_deg))
            dx, dy = p2[0] - p1[0], p2[1] - p1[1]
            size = math.hypot(dx, dy)
            half = max(3., runway.width_m * scale / 2)
            if size < 1e-6:
                return [(p1[0] - half, p1[1] - half), (p1[0] + half, p1[1] - half),
                        (p1[0] + half, p1[1] + half), (p1[0] - half, p1[1] + half)]
            nx, ny = -dy / size * half, dx / size * half
            return [(p1[0] + nx, p1[1] + ny), (p1[0] - nx, p1[1] - ny),
                    (p2[0] - nx, p2[1] - ny), (p2[0] + nx, p2[1] + ny)]

        seen = set()
        for runway in self._airport.runways:
            key = tuple(sorted((canonical_runway(runway.end1.name), canonical_runway(runway.end2.name))))
            if key in seen or not runway.is_paved:
                continue
            seen.add(key)
            draw.polygon(runway_polygon(runway), fill="#64748b")
            for runway_end, other_end in ((runway.end1, runway.end2), (runway.end2, runway.end1)):
                label = canonical_runway(runway_end.name)
                if runway is self._runway.runway and label == self.runway_id:
                    continue
                x, y = pixel(GeoPoint(runway_end.latitude_deg, runway_end.longitude_deg))
                ox, oy = pixel(GeoPoint(other_end.latitude_deg, other_end.longitude_deg))
                norm = max(1e-6, math.hypot(x - ox, y - oy))
                x, y = x + (x - ox) / norm * 18, y + (y - oy) / norm * 18
                box = draw.textbbox((0, 0), label, font=small)
                draw.text((x - (box[2] - box[0]) / 2, y - 9), label, fill="#334155", font=small)
        # A fixed chart feature, independent of ownship, speed, or control state.
        threshold = _coordinate(self._runway.threshold)
        extension_start = _coordinate(geodesic_direct(threshold.latitude_deg, threshold.longitude_deg,
                                                     self._runway.heading_true_deg + 180, 5 * _NM))
        extension_end = _coordinate(geodesic_direct(end.latitude_deg, end.longitude_deg,
                                                   self._runway.heading_true_deg, 5 * _NM))
        a, b = pixel(extension_start), pixel(extension_end)
        distance_px = math.hypot(b[0] - a[0], b[1] - a[1])
        for offset in range(0, max(1, int(distance_px)), 13):
            t1, t2 = offset / max(1., distance_px), min(1., (offset + 7) / max(1., distance_px))
            draw.line((a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1,
                       a[0] + (b[0] - a[0]) * t2, a[1] + (b[1] - a[1]) * t2), fill="#2563eb", width=2)
        draw.polygon(runway_polygon(self._runway.runway), fill="#1e40af")
        tx, ty = pixel(threshold)
        draw.ellipse((tx - 5, ty - 5, tx + 5, ty + 5), fill="white", outline="#1e40af", width=2)
        label = self.runway_id + " threshold"
        box = draw.textbbox((0, 0), label, font=small)
        lx, ly = tx - (box[2] - box[0]) - 45, ty - 10
        draw.line((lx + box[2] - box[0] + 7, ty, tx - 8, ty), fill="#1e40af", width=1)
        draw.rectangle((lx - 4, ly - 2, lx + box[2] - box[0] + 4, ly + 20), fill="#f8fafc")
        draw.text((lx, ly), label, fill="#1e3a8a", font=small)
        if ownship:
            x, y = pixel(ownship)
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill="#f59e0b", outline="#78350f", width=2)
            draw.text((x + 10, y - 10), "OWN", fill="#78350f", font=small)
            if sample["ground_track_true_deg"] is not None and sample["ground_speed_kt"] is not None:
                angle = math.radians(sample["ground_track_true_deg"])
                ex, ey = x + 25 * math.sin(angle), y - 25 * math.cos(angle)
                draw.line((x, y, ex, ey), fill="#92400e", width=3)
                for delta in (-145, 145):
                    q = angle + math.radians(delta)
                    draw.line((ex, ey, ex + 9 * math.sin(q), ey - 9 * math.cos(q)), fill="#92400e", width=3)
        draw.text((941, 191), "N", fill="#0f172a", font=title)
        draw.line((950, 250, 950, 223), fill="#0f172a", width=3)
        draw.text((35, 681), f"North-up | Half-height {half_span:g} NM | Runway widths exaggerated", fill="#334155", font=small)
        clipped = overlay.crop(plot)
        image.paste(clipped, (plot[0], plot[1]), clipped)
        draw = ImageDraw.Draw(image)
        draw.text((24, 726), "Dashed line: static runway-axis extension. Orange: GPS-equivalent ownship.", fill="#475569", font=small)
        draw.text((24, 752), f"Sample {sample['sample_sequence']} | {sample['sampled_utc']}", fill="#475569", font=small)
        output = BytesIO()
        image.save(output, format="PNG", compress_level=1)
        return output.getvalue()

    def read_stream_navigation(self, stream, *, not_before_ns=0):
        """Format the latest complete, fresh stream snapshot as public GPS data."""
        if type(not_before_ns) is not int or not 0 <= not_before_ns <= self._clock_ns():
            raise ValueError("Navigation freshness must be a nonnegative past host timestamp")
        values, stamps, stream_sequence = stream.sample(not_before_ns=not_before_ns)
        with self._lock:
            public = self._sample_navigation(values=values, started_ns=self._clock_ns())
            public["sample_started_monotonic_ns"] = min(stamps.values())
            public["sampled_monotonic_ns"] = max(stamps.values())
            public["field_sampled_monotonic_ns"] = stamps
            public["stream_sequence"] = stream_sequence
            public["transport"] = "xplane_udp_rref"
            public["timing_note"] = (
                "Each field timestamp is a UDP receipt time; updates may come from different "
                "simulator frames. RREF transports position as float32 before GPS rounding.")
            self._deliveries += 1
            delivered_ns = self._clock_ns()
            public["delivery"] = {"sequence": self._deliveries, "returned_monotonic_ns": delivered_ns,
                                  "returned_utc": datetime.now(timezone.utc).isoformat(), "cached": True,
                                  "sample_age_s": max(0., (delivered_ns - min(stamps.values())) / 1e9),
                                  "freshness_required_after_ns": not_before_ns,
                                  "source": "continuous_rref"}
            # The public buffer and every delivered model observation already
            # journal the sample. Avoid creating a separate file at 20+ Hz.
            return public

    def read_fresh_navigation(self, *, not_before_ns):
        """Read the same coarse GPS fields after a control, without rendering a map."""
        if type(not_before_ns) is not int or not 0 <= not_before_ns <= self._clock_ns():
            raise ValueError("Navigation freshness must be a nonnegative past host timestamp")
        with self._lock:
            self._destination()
            started_ns = self._clock_ns()
            names = (_PAUSED, *_POSITION, _GROUND_SPEED, _TRACK_TRUE, _TRACK_MAGNETIC)
            values = self.api.read_many(names)
            if not isinstance(values, dict) or set(values) != set(names):
                raise RuntimeError("Fresh navigation read did not return every requested field")
            public = self._sample_navigation(values=values, started_ns=started_ns)
            public["sample_started_monotonic_ns"] = started_ns
            self._deliveries += 1
            delivered_ns = self._clock_ns()
            public["delivery"] = {"sequence": self._deliveries, "returned_monotonic_ns": delivered_ns,
                                  "returned_utc": datetime.now(timezone.utc).isoformat(), "cached": False,
                                  "sample_age_s": max(0., (delivered_ns - public["sampled_monotonic_ns"]) / 1e9),
                                  "freshness_required_after_ns": not_before_ns,
                                  "source": "concurrent_post_action_rest_reads"}
            path = self.log_dir / f"navigation-fresh-{self._deliveries:06d}-{delivered_ns}.json"
            if self._archive is not None:
                if not self._archive.submit(path, public):
                    public["delivery"]["archive_error"] = "Navigation recording is temporarily unavailable."
            else:
                self.log_dir.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(public, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            return public

    def read_navigation(self) -> tuple[dict, bytes]:
        with self._lock:
            now = self._clock_ns()
            cached = self._sample is not None and now - self._sample["sampled_monotonic_ns"] < _SAMPLE_INTERVAL_NS
            if not cached:
                self._sample = self._sample_navigation()
                self._png = self._render(self._sample)
            public = deepcopy(self._sample)
            self._deliveries += 1
            delivered_ns = self._clock_ns()
            public["delivery"] = {"sequence": self._deliveries, "returned_monotonic_ns": delivered_ns,
                                  "returned_utc": datetime.now(timezone.utc).isoformat(), "cached": cached,
                                  "sample_age_s": max(0., (delivered_ns - public["sampled_monotonic_ns"]) / 1e9),
                                  "maximum_update_hz": 1}
            self.log_dir.mkdir(parents=True, exist_ok=True)
            stem = f"navigation-{self._deliveries:06d}-{delivered_ns}"
            (self.log_dir / (stem + ".json")).write_text(json.dumps(public, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            (self.log_dir / (stem + ".png")).write_bytes(self._png)
            return public, self._png
