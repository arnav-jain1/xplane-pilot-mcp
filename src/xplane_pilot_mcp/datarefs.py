"""Named, unit-labelled X-Plane 12 telemetry subscriptions.

Paths were checked against the installed X-Plane 12.4.0 DataRefs.txt catalog.
RREF transmits every value as float32, including integer and double datarefs.
Array elements must be explicitly indexed. Strings require byte-element
subscriptions plus character decoding, which this numeric catalog does not add.
"""

from dataclasses import dataclass
import re
from typing import Sequence
from .vertical_reference import EARTH_UP_SOURCE, DEPENDENCY_SPECS


@dataclass(frozen=True, slots=True)
class DatarefSpec:
    key: str
    path: str
    unit: str
    description: str = ""
    alias_of: str | None = None


def is_derived_path(path):
    return isinstance(path, str) and path.startswith("derived/")


def derived_datarefs(datarefs):
    """Primary computed outputs; these never create UDP subscriptions."""
    return tuple(spec for spec in datarefs if spec.alias_of is None and is_derived_path(spec.path))


def primary_datarefs(datarefs: Sequence[DatarefSpec]) -> tuple[DatarefSpec, ...]:
    """Validate aliases/known derived dependencies; return physical wire refs.

    Aliases name an existing primary, with identical path and units. They cannot
    point to aliases, so cycles and ambiguous network ownership are excluded.
    Ordering is independent: an alias may appear before its primary.
    Computed roots/aliases are validated but never become RREF subscriptions.
    """
    if not datarefs:
        raise ValueError("At least one dataref is required")
    by_key = {}
    for spec in datarefs:
        if not isinstance(spec, DatarefSpec):
            raise ValueError("datarefs must contain DatarefSpec objects")
        if not isinstance(spec.key, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", spec.key):
            raise ValueError("Dataref keys must be Python-style identifiers")
        if spec.key in by_key:
            raise ValueError(f"duplicate dataref key: {spec.key}")
        if not isinstance(spec.unit, str):
            raise ValueError(f"Dataref {spec.key} unit must be a string")
        by_key[spec.key] = spec
    primaries, paths = [], set()
    for spec in datarefs:
        if spec.alias_of is None:
            if not isinstance(spec.path, str) or not spec.path:
                raise ValueError(f"Dataref {spec.key} needs a nonempty path")
            if spec.path in paths:
                raise ValueError(f"duplicate dataref path without an explicit alias: {spec.path}")
            paths.add(spec.path)
            if is_derived_path(spec.path):
                if spec.path != EARTH_UP_SOURCE or spec.unit != "m/s":
                    raise ValueError(f"Unknown derived path or invalid units: {spec.path}")
                for key, path, unit in DEPENDENCY_SPECS:
                    dependency = by_key.get(key)
                    if dependency is None or (dependency.path, dependency.unit) != (path, unit):
                        raise ValueError(f"Derived earth-up velocity requires {key} at {path} with unit {unit}")
            else:
                primaries.append(spec)
        else:
            if not isinstance(spec.alias_of, str) or spec.alias_of not in by_key:
                raise ValueError(f"Dataref alias {spec.key} must name an existing primary key")
            primary = by_key[spec.alias_of]
            if primary.alias_of is not None:
                raise ValueError(f"Dataref alias {spec.key} cannot form an alias chain or cycle")
            if spec.path != primary.path or spec.unit != primary.unit:
                raise ValueError(f"Dataref alias {spec.key} must match its primary path and unit")
    return tuple(primaries)
