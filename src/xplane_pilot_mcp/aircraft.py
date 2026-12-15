"""Stock aircraft identities and manual-control capabilities for X-Plane 12."""

from __future__ import annotations

import base64
from dataclasses import dataclass
from pathlib import PurePosixPath, PureWindowsPath


def normalize_aircraft_path(value) -> str:
    """Decode an X-Plane string and require a relative ACF path without traversal."""
    if isinstance(value, (list, tuple)):
        if any(type(item) is not int or not 0 <= item <= 255 for item in value):
            raise ValueError("Aircraft byte arrays must contain integers in 0..255")
        value = bytes(value)
    if isinstance(value, (bytes, bytearray)):
        try:
            value = bytes(value).decode('utf-8')
        except UnicodeError as exc:
            raise ValueError("Aircraft path is not UTF-8") from exc
    if not isinstance(value, str):
        raise ValueError("Aircraft path must be a string or byte array")
    value = value.split('\0', 1)[0]
    if '.acf' not in value.casefold():
        try:
            value = base64.b64decode(value, validate=True).split(b'\0', 1)[0].decode('utf-8')
        except (ValueError, UnicodeError) as exc:
            raise ValueError("Aircraft path is neither an ACF path nor valid base64") from exc
    value = value.replace('\\', '/').strip()
    if (not value or value.startswith('/') or PureWindowsPath(value).drive
            or any(ord(char) < 32 for char in value) or '..' in value.split('/')):
        raise ValueError("Aircraft path must remain relative to the X-Plane installation")
    while value.startswith('./'):
        value = value[2:]
    parts = PurePosixPath(value).parts
    if not parts or any(part in ('..', '') for part in parts) or not parts[-1].casefold().endswith('.acf'):
        raise ValueError("Aircraft path must name a relative .acf file")
    return '/'.join(parts)


@dataclass(frozen=True)
class AircraftDefinition:
    id: str
    display_name: str
    relative_path: str
    engine_indices: tuple[int, ...]
    fixed_gear: bool
    flap_detents: tuple[float, ...]


_DEFINITIONS = (
    AircraftDefinition('sr22', 'Cirrus SR22',
                       'Aircraft/Laminar Research/Cirrus SR22/Cirrus SR22.acf',
                       (0,), True, (0.0, 0.5, 1.0)),
    AircraftDefinition('c172', 'Cessna 172 SP',
                       'Aircraft/Laminar Research/Cessna 172 SP/Cessna_172SP.acf',
                       (0,), True, (0.0, 0.3333333333333333, 0.6666666666666666, 1.0)),
    AircraftDefinition('citation-x', 'Cessna Citation X',
                       'Aircraft/Laminar Research/Cessna Citation X/Cessna_CitationX.acf',
                       (0, 1), False, (0.0, 0.25, 0.5, 0.75, 1.0)),
    AircraftDefinition('b737-800', 'Boeing 737-800',
                       'Aircraft/Laminar Research/Boeing 737-800/b738.acf',
                       (0, 1), False, (0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0)),
)
_REGISTRY = {item.id: item for item in _DEFINITIONS}


def aircraft_ids() -> tuple[str, ...]:
    return tuple(_REGISTRY)


def get_aircraft(aircraft_id: str) -> AircraftDefinition:
    try:
        return _REGISTRY[aircraft_id.casefold()]
    except (KeyError, AttributeError) as exc:
        raise ValueError("Unknown aircraft adapter: " + str(aircraft_id)) from exc


def identify_aircraft(path) -> AircraftDefinition:
    normalized = normalize_aircraft_path(path)
    for definition in _DEFINITIONS:
        if definition.relative_path.casefold() == normalized.casefold():
            return definition
    raise ValueError("No aircraft adapter for installed variant: " + normalized)
