"""Shared manual-flight policy; no simulator access or automatic corrections."""

from __future__ import annotations

import math
import re
import unicodedata


AUTOMATIC_FLIGHT_STATE_DATAREFS = (
    "sim/cockpit2/autopilot/flight_director_mode",
    "sim/cockpit2/autopilot/flight_director2_mode",
    "sim/cockpit2/autopilot/flight_director3_mode",
    "sim/cockpit2/autopilot/servos_on",
    "sim/cockpit2/autopilot/servos2_on",
    "sim/cockpit2/autopilot/servos3_on",
    "sim/cockpit2/autopilot/autopilot_electric_master",
    "sim/cockpit2/autopilot/flight_director_command_bars_pilot",
    "sim/cockpit2/autopilot/flight_director_command_bars_copilot",
    "sim/cockpit2/autopilot/autothrottle_enabled",
    "sim/cockpit2/autopilot/autothrottle_on",
    "sim/cockpit2/autopilot/autothrottle_arm",
    "sim/cockpit2/switches/yaw_damper_on",
)
AUTOTHROTTLE_MODE_DATAREF = "sim/cockpit2/autopilot/autothrottle_enabled"
MANUAL_FLIGHT_ERROR = (
    "Manual flight requires automatic flight assistance to remain off. "
    "Ask the operator to stop and prepare a new trial."
)

# Installed Commands.txt describes these exact commands as "HSI shows NAV 1"
# and "HSI shows GPS". They select instrument sources and do not engage AP/FD.
MANUAL_NAV_SOURCE_COMMANDS = {
    "sim/autopilot/hsi_select_nav_1": ("navigation_source_nav1", "HSI navigation source: NAV1"),
    "sim/autopilot/hsi_select_gps": ("navigation_source_gps", "HSI navigation source: GPS"),
}


def assert_manual_flight_state(values_by_path) -> None:
    """Fail closed unless all native automatic-flight indicators verify off.

    Autothrottle mode -1 is the documented hard-off state; mode 0 is accepted
    only with the separate armed/on indicators also zero. No value is written.
    """
    for path in AUTOMATIC_FLIGHT_STATE_DATAREFS:
        value = values_by_path.get(path)
        if type(value) not in (bool, int, float) or not math.isfinite(value):
            raise RuntimeError(MANUAL_FLIGHT_ERROR)
        allowed = (-1, 0) if path == AUTOTHROTTLE_MODE_DATAREF else (0,)
        if value not in allowed:
            raise RuntimeError(MANUAL_FLIGHT_ERROR)


def _normalized(value):
    value = unicodedata.normalize("NFKC", str(value or ""))
    value = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", value)
    return re.sub(r"[^a-z0-9]+", "_", value.casefold()).strip("_")


def is_automatic_flight_control(path, label="", name="") -> bool:
    """Identify automatic-flight commands/values, including custom aliases.

    A route, approach procedure, radio, or OBS control is not automatic flight
    simply because it is navigation equipment. Only two exact native HSI
    source commands are exempted from the otherwise-blocked AP namespace.
    """
    native = str(path or "").split("[", 1)[0].casefold()
    if native in MANUAL_NAV_SOURCE_COMMANDS:
        return False
    if native.rsplit("/", 1)[-1] in ("at", "a_t"):
        return True
    for value in (path, label, name):
        normalized = _normalized(value)
        if normalized in ("at", "a_t"):
            return True
        compact = normalized.replace("_", "")
        if any(marker in compact for marker in (
                "autopilot", "automaticpilot", "flightdirector", "yawdamp", "autothrottle",
                "automaticthrottle", "autothrust", "automaticthrust", "autoflight", "autoland", "autotrim")):
            return True
        tokens = set(normalized.split("_"))
        if tokens.intersection({"ap", "fd", "fdir", "yd", "athr", "afds", "servos", "servo"}):
            return True
        if any(token.startswith(("servo", "apservo", "fdservo")) for token in tokens):
            return True
        if re.search(r"(?:^|_)(?:a_p|f_d|y_d|a_t|a_thr)(?:_|$)", normalized):
            return True
        if re.search(r"(?:^|_)(?:ap|fd|yd|at|athr)_?[0-9]+(?:_|$)", normalized):
            return True
        if re.search(r"(?:^|_)(?:ap|fd|yd)[0-9]*(?:engage|enable|disconnect|mode|master|cmd|button|toggle|arm|lnav|vnav|heading|altitude|approach|on|off)[0-9]*(?:_|$)", normalized):
            return True
        if re.search(r"(?:^|_)at_?(?:arm|on|off|mode|engage|disconnect|toggle)[0-9]*(?:_|$)", normalized):
            return True
        if re.search(r"(?:^|\W)AT(?:$|\W)", unicodedata.normalize("NFKC", str(value or ""))):
            return True
        if re.search(r"(?:^|_)(?:heading|altitude|pitch|roll|speed)_(?:hold|capture)(?:_|$)|(?:^|_)wing_level(?:er)?(?:_|$)", normalized):
            return True
        if re.search(r"(?:^|\W)(?:A\s*[/.-]\s*P|F\s*[/.-]\s*D|A\s*[/.-]\s*T)(?:$|\W)", str(value or "")):
            return True
    return False
