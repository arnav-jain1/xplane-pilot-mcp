"""Earth-up velocity from X-Plane's documented aircraft attitude frames.

No geographic-origin approximation is used. Each attitude rotates the same
aircraft body into its respective local or earth-level frame. See the official
Screen Coordinates manual's body-to-world formula. These nine scalar RREFs are
not atomic source frames; the receiver separately bounds receipt coherence.
"""
from __future__ import annotations

import math
from typing import Mapping

EARTH_UP_SOURCE = "derived/earth_up_velocity"
DEPENDENCY_SPECS = (
    ("velocity_x_m_s", "sim/flightmodel/position/local_vx", "m/s"),
    ("velocity_y_m_s", "sim/flightmodel/position/local_vy", "m/s"),
    ("velocity_z_m_s", "sim/flightmodel/position/local_vz", "m/s"),
    ("local_pitch_deg", "sim/flightmodel/position/theta", "deg"),
    ("local_roll_deg", "sim/flightmodel/position/phi", "deg"),
    ("local_heading_deg", "sim/flightmodel/position/psi", "deg"),
    ("pitch_deg", "sim/flightmodel/position/true_theta", "deg"),
    ("roll_deg", "sim/flightmodel/position/true_phi", "deg"),
    ("heading_true_deg", "sim/flightmodel/position/true_psi", "deg_true"),
)
DEPENDENCIES = tuple(item[0] for item in DEPENDENCY_SPECS)
FRAME_SHIFT_KEYS = ("local_ref_latitude_deg", "local_ref_longitude_deg")
DOCUMENTATION = "https://developer.x-plane.com/article/screencoordinates/"


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name + " must be finite and numeric")
    return float(value)


def body_to_frame_rotation(pitch_deg, roll_deg, heading_deg):
    """Return R_y(-heading) R_x(pitch) R_z(-roll), as row tuples.

    Body axes are right/up/aft. A heading of90degrees rotates the forward body
    vector(0,0,-1) toward the positive frame X/east direction.
    """
    pitch, roll, heading = (math.radians(_number(value, name)) for value, name in
        ((pitch_deg, "pitch"), (roll_deg, "roll"), (heading_deg, "heading")))
    ct, st = math.cos(pitch), math.sin(pitch)
    cp, sp = math.cos(roll), math.sin(roll)
    ch, sh = math.cos(heading), math.sin(heading)
    return ((ch * cp + sh * st * sp, ch * sp - sh * st * cp, -sh * ct),
            (-ct * sp, ct * cp, -st),
            (sh * cp - ch * st * sp, sh * sp + ch * st * cp, ch * ct))


def earth_up_in_local_frame(values: Mapping[str, float]):
    """Return R_local * transpose(R_true) * earth-up, a unit vector."""
    try:
        local = body_to_frame_rotation(values["local_pitch_deg"], values["local_roll_deg"], values["local_heading_deg"])
        true = body_to_frame_rotation(values["pitch_deg"], values["roll_deg"], values["heading_true_deg"])
    except KeyError as exc:
        raise ValueError("Missing vertical-reference dependency: " + str(exc.args[0])) from exc
    body_up = true[1]  # R_true^T * (0,1,0) is its second row.
    return tuple(sum(row[i] * body_up[i] for i in range(3)) for row in local)


def earth_up_velocity(values: Mapping[str, float]) -> float:
    """Earth-relative upward velocity, m/s; never falls back to local_vy."""
    normal = earth_up_in_local_frame(values)
    try:
        velocity = tuple(_number(values[key], key) for key in DEPENDENCIES[:3])
    except KeyError as exc:
        raise ValueError("Missing vertical-reference dependency: " + str(exc.args[0])) from exc
    return sum(n * v for n, v in zip(normal, velocity))


class EarthUpDeriver:
    """Assemble bounded receive-time cohorts without inventing source frames.

    A previous qualified cohort can remain visible while split packets assemble,
    retaining its original oldest-input timestamp. It expires after50ms. A
    frame-shift marker/reset invalidates it immediately; all nine inputs must
    then update after the reset. This is receive coherence, not source atomicity.
    """
    def __init__(self, *, maximum_age_s=.05, maximum_skew_s=.025):
        self.maximum_age_s = _number(maximum_age_s, "maximum age")
        self.maximum_skew_s = _number(maximum_skew_s, "maximum skew")
        if self.maximum_age_s <= 0 or self.maximum_skew_s <= 0:
            raise ValueError("Derived coherence bounds must be positive")
        self.reset()

    def reset(self):
        self._last_stamps = self._value = self._stamp = self._quality = None
        self._origin = {}
        self._sim_time = None
        self._epoch_ns = -1

    def _invalid_or_hold(self, reason, now_ns):
        if self._value is not None and 0 <= (now_ns - self._stamp) / 1e9 <= self.maximum_age_s:
            quality = {**self._quality, "status": "holding_last_coherent_cohort", "pending_reason": reason,
                "maximum_dependency_age_s": (now_ns - self._stamp) / 1e9}
            return self._value, self._stamp, quality, False
        self._value = self._stamp = self._quality = None
        return None, None, {"source": EARTH_UP_SOURCE, "valid": False, "status": reason,
            "dependencies": DEPENDENCIES, "maximum_age_s": self.maximum_age_s,
            "maximum_receive_skew_s": self.maximum_skew_s}, False

    def update(self, values, updated_ns, received_ns):
        shifted = []
        for key in FRAME_SHIFT_KEYS:
            value = values.get(key)
            if type(value) in (int, float) and math.isfinite(value):
                if key in self._origin and self._origin[key] != value:
                    shifted.append(key)
                self._origin[key] = value
        sim_time = values.get("sim_time_s")
        if type(sim_time) in (int, float) and math.isfinite(sim_time):
            if self._sim_time is not None and sim_time < self._sim_time:
                shifted.append("sim_time_s")
            self._sim_time = sim_time
        if shifted:
            self._value = self._stamp = self._quality = self._last_stamps = None
            self._epoch_ns = received_ns
            return None, None, {"source": EARTH_UP_SOURCE, "valid": False,
                "status": "coordinate_or_time_reset", "reset_fields": tuple(shifted),
                "dependencies": DEPENDENCIES}, False
        stamps = []
        for key in DEPENDENCIES:
            value, stamp = values.get(key), updated_ns.get(key)
            if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                    or type(stamp) is not int or not 0 <= received_ns - stamp <= self.maximum_age_s * 1e9):
                return self._invalid_or_hold("missing_stale_or_invalid_dependencies", received_ns)
            stamps.append(stamp)
        stamps = tuple(stamps)
        if min(stamps) <= self._epoch_ns:
            return self._invalid_or_hold("waiting_for_post_reset_dependencies", received_ns)
        if max(stamps) - min(stamps) > self.maximum_skew_s * 1e9:
            return self._invalid_or_hold("dependency_receive_skew_exceeds_bound", received_ns)
        if self._last_stamps is not None and not all(new > old for new, old in zip(stamps, self._last_stamps)):
            return self._invalid_or_hold("waiting_for_all_nine_new_dependencies", received_ns)
        value = earth_up_velocity(values)
        self._last_stamps, self._value, self._stamp = stamps, value, min(stamps)
        self._quality = {"source": EARTH_UP_SOURCE, "valid": True, "status": "coherent_received_cohort",
            "dependencies": DEPENDENCIES, "dependency_updated_ns": tuple(zip(DEPENDENCIES, stamps)),
            "dependency_values": tuple((key, values[key]) for key in DEPENDENCIES),
            "maximum_dependency_age_s": (received_ns - min(stamps)) / 1e9,
            "receive_skew_s": (max(stamps) - min(stamps)) / 1e9,
            "maximum_age_s": self.maximum_age_s, "maximum_receive_skew_s": self.maximum_skew_s,
            "earth_up_local_unit_vector": earth_up_in_local_frame(values),
            "measurement_limit": "Bounded RREF receipt coherence; no source frame IDs or atomic source snapshot"}
        return value, self._stamp, dict(self._quality), True
