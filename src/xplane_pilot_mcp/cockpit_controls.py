"""Discover pilot controls from the loaded aircraft's attached OBJ manipulators.

The installed OBJ8 records supply the actions and bounds. Simulator settings,
external views, aircraft properties and non-interactive instrument values are
excluded. This module reads local files and never connects to X-Plane.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import hashlib
import math
from pathlib import Path
import re
from typing import Literal

from .aircraft import identify_aircraft, normalize_aircraft_path
from .autopilot_policy import MANUAL_NAV_SOURCE_COMMANDS, is_automatic_flight_control


_COMMAND_FAMILIES = {
    "autopilot", "radios", "electrical", "engines", "starters", "magnetos",
    "ignition", "flight_controls", "lights", "ice", "fuel", "transponder",
    "instruments", "GPS", "G1000", "FMS", "FMS2", "systems", "audio_panel",
    "audio_panel_copilot", "annunciator", "bleed_air", "oxy",
}
_CUSTOM_PREFIXES = {
    "c172": "laminar/c172/", "sr22": "laminar/sr22/",
    "citation-x": "laminar/CitX/", "b737-800": "laminar/B738/",
}
_ONE_COMMAND = {
    "ATTR_manip_command", "ATTR_manip_command_knob2",
    "ATTR_manip_command_switch_up_down2", "ATTR_manip_command_switch_left_right2",
}
_TWO_COMMANDS = {
    "ATTR_manip_command_knob", "ATTR_manip_command_switch_up_down",
    "ATTR_manip_command_switch_left_right",
}
_AXIS_SWITCHES = {
    "ATTR_manip_axis_knob", "ATTR_manip_axis_switch_up_down",
    "ATTR_manip_axis_switch_left_right",
}
_MODIFIERS = {"ATTR_manip_none", "ATTR_manip_noop", "ATTR_manip_wheel", "ATTR_manip_keyframe"}
_SIMULATOR_CONVENIENCES = re.compile(
    r"(?:^|[/_\s-])(?:settings?|config(?:uration)?|debug|developer|reload|reinitiali[sz]e|"
    r"failures?|teleport|reposition|payload|refuel|mass|weight|camera|view|"
    r"clearsettings|resetaircraft|aircraftreset)(?:$|[/_\s-])|"
    r"(?:hide|show|toggle|remove)[/_\s-]+(?:the[/_\s-]+)?(?:yokes?|pilots?|copilot|tablet)|"
    r"(?:yokes?|pilots?|copilot|tablet)[/_\s-]+(?:hide|show|toggle|remove)",
    re.IGNORECASE,
)
_VALUE_NAMES = {
    "sim/cockpit2/controls/flap_ratio": "flaps",
    "sim/cockpit2/controls/flap_handle_request_ratio": "flaps",
    "sim/cockpit2/controls/elevator_trim": "elevator_trim",
    "sim/cockpit2/controls/aileron_trim": "aileron_trim",
    "sim/cockpit2/controls/rudder_trim": "rudder_trim",
    "sim/cockpit2/controls/yoke_pitch_ratio": "yoke_pitch",
    "sim/cockpit2/controls/yoke_roll_ratio": "yoke_roll",
    "sim/cockpit2/engine/actuators/throttle_ratio": "throttle",
    "sim/cockpit2/engine/actuators/throttle_beta_rev_ratio": "throttle",
    "sim/cockpit2/engine/actuators/mixture_ratio": "mixture",
    "sim/cockpit2/engine/actuators/prop_ratio": "propeller",
}


@dataclass(frozen=True)
class CockpitControl:
    name: str
    label: str
    kind: Literal["value", "button"]
    path: str
    minimum: float | None
    maximum: float | None
    index: int | None = None
    step: float | None = None
    choices: tuple[float, ...] = ()

    def public(self) -> dict:
        """Return the model-facing description without a raw simulator path."""
        result = {"name": self.name, "label": self.label, "kind": self.kind}
        if self.kind == "value":
            result.update(minimum=self.minimum, maximum=self.maximum)
            if self.step is not None:
                result["step"] = self.step
            if self.choices:
                result["choices"] = list(self.choices)
        return result


class CockpitCatalog(dict[str, CockpitControl]):
    """The control mapping with local discovery diagnostics for its supervisor."""
    def __init__(self):
        super().__init__()
        self.sources: list[str] = []
        self.skipped: list[dict] = []


def _pilot_path(path: str, kind: str, custom_prefix: str | None, tooltip: str = "") -> tuple[str, int | None] | None:
    match = re.fullmatch(r"((?:sim|laminar)/[A-Za-z0-9_./-]+)(?:\[(\d+)\])?", path)
    if match is None or any(part in (".", "..") for part in match[1].split("/")):
        return None
    base = match[1]
    if is_automatic_flight_control(base, tooltip):
        return None
    index = int(match[2]) if match[2] is not None else None
    if kind == "button" and index is not None:
        return None
    parts = base.split("/")
    if any(part in ("aircraft_reset", "reset_aircraft", "fix_all_systems", "teleport",
                    "reposition", "load_flight", "set_position") for part in parts):
        return None
    if custom_prefix is not None and base.startswith(custom_prefix):
        if _SIMULATOR_CONVENIENCES.search(base[len(custom_prefix):] + " " + tooltip):
            return None
        if base[len(custom_prefix):] in ("reset", "load", "save", "clear"):
            return None
        return base, index
    if parts[0] != "sim" or len(parts) < 3:
        return None
    if kind == "value":
        if parts[1] not in ("cockpit", "cockpit2") or "indicators" in parts:
            return None
        if any(part.startswith(("acf_", "override_")) for part in parts):
            return None
    elif parts[1] not in _COMMAND_FAMILIES:
        return None
    return base, index


def _control_name(path: str, index: int | None, kind: str) -> str:
    name = _VALUE_NAMES.get(path) if kind == "value" else None
    if name is None:
        parts = path.split("/")[1:]
        if path.startswith("laminar/"):
            parts = parts[1:]
        parts = [part for part in parts if part not in ("cockpit", "cockpit2", "actuators")]
        name = re.sub(r"[^a-z0-9]+", "_", "_".join(parts).lower()).strip("_")
    if index is not None:
        name += f"_{index + 1}"
    if len(name) > 180:
        digest = hashlib.sha256(name.encode("utf-8")).hexdigest()[:8]
        name = name[:171] + "_" + digest
    return name


def _number(value: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("Manipulator bounds must be finite")
    return result


def _manipulator(fields: list[str]) -> list[tuple]:
    """Yield path, kind, limits, step, choices and tooltip from OBJ8 fields."""
    kind = fields[0]
    if kind in _ONE_COMMAND:
        return [(fields[2], "button", None, None, None, (), " ".join(fields[3:]))]
    if kind in _TWO_COMMANDS or kind == "ATTR_manip_command_axis":
        start = 5 if kind == "ATTR_manip_command_axis" else 2
        if len(fields) < start + 2:
            raise ValueError("Manipulator needs both command paths")
        tooltip = " ".join(fields[start + 2:])
        return [(path, "button", None, None, None, (), tooltip)
                for path in fields[start:start + 2]]
    if kind in _AXIS_SWITCHES:
        return [(fields[6], "value", _number(fields[2]), _number(fields[3]),
                 abs(_number(fields[4])) or None, (), " ".join(fields[7:]))]
    if kind in ("ATTR_manip_drag_axis", "ATTR_manip_drag_axis_pix"):
        step = None
        if kind.endswith("_pix"):
            step = abs(_number(fields[3])) or None
        return [(fields[7], "value", _number(fields[5]), _number(fields[6]),
                 step, (), " ".join(fields[8:]))]
    if kind == "ATTR_manip_drag_xy":
        tooltip = " ".join(fields[10:])
        return [(fields[8], "value", _number(fields[4]), _number(fields[5]), None, (), tooltip),
                (fields[9], "value", _number(fields[6]), _number(fields[7]), None, (), tooltip)]
    if kind == "ATTR_manip_drag_rotate":
        tooltip = " ".join(fields[17:])
        return [(fields[15], "value", _number(fields[11]), _number(fields[12]), None, (), tooltip),
                (fields[16], "value", _number(fields[13]), _number(fields[14]), None, (), tooltip)]
    if kind in ("ATTR_manip_push", "ATTR_manip_toggle"):
        choices = tuple(sorted({_number(fields[2]), _number(fields[3])}))
        return [(fields[4], "value", min(choices), max(choices), None, choices, " ".join(fields[5:]))]
    if kind == "ATTR_manip_radio":
        value = _number(fields[2])
        return [(fields[3], "value", value, value, None, (value,), " ".join(fields[4:]))]
    if kind in ("ATTR_manip_delta", "ATTR_manip_wrap"):
        return [(fields[6], "value", _number(fields[4]), _number(fields[5]),
                 abs(_number(fields[2])) or None, (), " ".join(fields[7:]))]
    if kind == "ATTR_axis_detented":
        return [(fields[6], "value", _number(fields[4]), _number(fields[5]), None, (), "")]
    raise ValueError("Unsupported manipulator type")


def _attached_objects(aircraft: Path) -> list[Path]:
    directory = aircraft.parent
    objects = set()
    for line in aircraft.read_text(encoding="utf-8", errors="replace").splitlines():
        match = re.match(r"P\s+_obja/\d+/_v10_att_file_stl\s+(.+)", line.strip())
        if match is None:
            continue
        path = (directory / "objects" / match[1].strip().replace("\\", "/")).resolve()
        if path.is_relative_to(directory) and path.suffix.lower() == ".obj" and path.is_file():
            objects.add(path)
    for suffix in ("_cockpit.obj", "_cockpit_inn.obj"):
        path = aircraft.with_name(aircraft.stem + suffix).resolve()
        if path.is_relative_to(directory) and path.is_file():
            objects.add(path)
    return sorted(objects)


def _dataref_definitions(root: Path) -> dict | None:
    catalog = root / "Resources/plugins/DataRefs.txt"
    if not catalog.is_file():
        return None
    definitions = {}
    for line in catalog.read_text(encoding="utf-8", errors="replace").splitlines():
        fields = line.split()
        if len(fields) >= 3 and fields[0].startswith("sim/"):
            definitions[fields[0]] = (fields[1], fields[2] == "y")
    return definitions


def build_cockpit_catalog(xplane_root: Path, aircraft_relative_path: str) -> dict[str, CockpitControl]:
    """Discover the loaded aircraft's switches, knobs, levers and buttons.

    Attached objects are resolved relative to the aircraft's objects directory,
    including the standard ../ cockpit reference. Other aircraft variants in
    the same folder are never scanned. Catalog diagnostics retain skipped types.
    """
    root = Path(xplane_root).resolve()
    relative = normalize_aircraft_path(aircraft_relative_path)
    aircraft = (root / relative).resolve()
    if not aircraft.is_relative_to(root) or not aircraft.is_file():
        raise FileNotFoundError("Loaded aircraft definition is unavailable in this installation")
    try:
        custom_prefix = _CUSTOM_PREFIXES.get(identify_aircraft(relative).id)
    except ValueError:
        custom_prefix = None
    definitions = _dataref_definitions(root)
    catalog = CockpitCatalog()
    identities = {}
    for source in _attached_objects(aircraft):
        catalog.sources.append(str(source.relative_to(root)))
        for line_number, line in enumerate(source.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
            fields = line.partition("#")[0].split()
            if not fields or fields[0] in _MODIFIERS:
                continue
            if not fields[0].startswith("ATTR_manip_") and fields[0] != "ATTR_axis_detented":
                continue
            try:
                controls = _manipulator(fields)
            except (ValueError, IndexError) as exc:
                catalog.skipped.append({"source": str(source.relative_to(root)), "line": line_number,
                                        "type": fields[0], "reason": str(exc)})
                continue
            for raw_path, kind, low, high, step, choices, tooltip in controls:
                resolved = _pilot_path(raw_path, kind, custom_prefix, tooltip)
                if resolved is None:
                    if raw_path.lower() != "none":
                        catalog.skipped.append({"source": str(source.relative_to(root)), "line": line_number,
                                                "type": fields[0], "reason": (
                                                    "Automatic flight controls are disabled for manual flight"
                                                    if is_automatic_flight_control(raw_path, tooltip)
                                                    else "Outside the pilot control namespaces")})
                    continue
                path, index = resolved
                if kind == "value" and definitions is not None and path.startswith("sim/"):
                    descriptor = definitions.get(path)
                    if descriptor is None or not descriptor[1]:
                        continue
                    array = re.search(r"\[(\d+)\]", descriptor[0])
                    if (array is not None and (index is None or index >= int(array[1]))) or (array is None and index is not None):
                        continue
                    if descriptor[0].startswith("int") and not choices and step is None:
                        step = 1.
                if low is not None:
                    low, high = sorted((low, high))
                identity = (kind, path, index)
                name = identities.get(identity) or _control_name(path, index, kind)
                label = tooltip.replace("\ufffd", "").strip() or path.rsplit("/", 1)[-1].replace("_", " ")
                if kind == "button":
                    action = path.rsplit("/", 1)[-1].replace("_", " ")
                    label = f"{label} ({action})" if tooltip else action
                if path in MANUAL_NAV_SOURCE_COMMANDS:
                    name, label = MANUAL_NAV_SOURCE_COMMANDS[path]
                control = CockpitControl(name, label, kind, path, low, high, index, step, choices)
                if identity in identities:
                    previous = catalog[name]
                    if kind == "value":
                        merged_choices = tuple(sorted(set(previous.choices + choices))) if previous.choices and choices else ()
                        catalog[name] = replace(previous, minimum=min(previous.minimum, low), maximum=max(previous.maximum, high),
                                                choices=merged_choices, step=previous.step if previous.step == step else None)
                    continue
                if name in catalog:
                    digest = hashlib.sha256(repr(identity).encode("utf-8")).hexdigest()[:8]
                    name += "_" + digest
                    control = replace(control, name=name)
                identities[identity] = name
                catalog[name] = control
    return catalog
