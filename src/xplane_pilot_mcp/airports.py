"""Read X-Plane's active airport geometry without editing simulator files.

The first active scenery pack containing an airport replaces the entire airport
from lower-priority packs. This also applies to an airport with no land runways.
Only modern apt.dat row-100 numeric land runways are represented here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator

from .geometry import GeoPoint, geodesic_direct, geodesic_inverse


EXTERNAL_REFERENCE_KIND = "external_airport_reference"
EXTERNAL_REFERENCE_SOURCE = "external_reference"
SIMULATOR_REFERENCE_KIND = "simulator_airport_reference"
SIMULATOR_REFERENCE_SOURCE = "simulator_reference"


@dataclass(frozen=True, slots=True)
class RunwayEnd:
    name: str
    latitude_deg: float
    longitude_deg: float
    displaced_threshold_m: float = 0.0
    blastpad_m: float = 0.0

    def __post_init__(self) -> None:
        GeoPoint(self.latitude_deg, self.longitude_deg)
        if not self.name:
            raise ValueError("Runway end needs a designator")
        if not all(math.isfinite(value) and value >= 0 for value in (self.displaced_threshold_m, self.blastpad_m)):
            raise ValueError("Runway displacement and blast pad must be finite and nonnegative")


@dataclass(frozen=True, slots=True)
class Runway:
    airport_id: str
    end1: RunwayEnd
    end2: RunwayEnd
    width_m: float
    surface: int
    elevation_m: float = 0.0
    source: str = ""

    def __post_init__(self) -> None:
        if not math.isfinite(self.width_m) or self.width_m <= 0:
            raise ValueError("Runway width must be finite and positive")
        if self.length_m < 1:
            raise ValueError("Runway ends must be distinct")
        if max(self.end1.displaced_threshold_m, self.end2.displaced_threshold_m) >= self.length_m:
            raise ValueError("Displaced thresholds must remain inside runway physical ends")

    @property
    def length_m(self) -> float:
        return geodesic_inverse(self.end1.latitude_deg, self.end1.longitude_deg,
                                self.end2.latitude_deg, self.end2.longitude_deg)[0]

    @property
    def is_paved(self) -> bool:
        return self.surface in (1, 2) or 20 <= self.surface <= 38 or 50 <= self.surface <= 57

    def direction(self, end_name: str) -> RunwayDirection:
        wanted = _normalise_runway(end_name)
        if _normalise_runway(self.end1.name) == wanted:
            return RunwayDirection(self, self.end1, self.end2)
        if _normalise_runway(self.end2.name) == wanted:
            return RunwayDirection(self, self.end2, self.end1)
        raise KeyError(f"Runway {end_name!r} is not {self.end1.name}/{self.end2.name}")


def _normalise_runway(name: str) -> str:
    name = name.strip().upper().removeprefix("RWY").strip()
    if name.endswith(("L", "C", "R")) and name[:-1].isdigit():
        return name[:-1].zfill(2) + name[-1]
    return name.zfill(2) if name.isdigit() else name


@dataclass(frozen=True, slots=True)
class RunwayDirection:
    runway: Runway
    approach: RunwayEnd
    opposite: RunwayEnd

    @property
    def name(self) -> str:
        return self.approach.name

    @property
    def reciprocal_name(self) -> str:
        return self.opposite.name

    @property
    def heading_true_deg(self) -> float:
        return geodesic_inverse(self.approach.latitude_deg, self.approach.longitude_deg,
                                self.opposite.latitude_deg, self.opposite.longitude_deg)[1]

    @property
    def length_m(self) -> float:
        return self.runway.length_m

    @property
    def landing_distance_m(self) -> float:
        """Threshold to opposite physical end; not an authoritative declared LDA."""
        return self.length_m - self.approach.displaced_threshold_m

    @property
    def physical_start(self) -> GeoPoint:
        return GeoPoint(self.approach.latitude_deg, self.approach.longitude_deg, self.runway.elevation_m)

    @property
    def physical_end(self) -> GeoPoint:
        return GeoPoint(self.opposite.latitude_deg, self.opposite.longitude_deg, self.runway.elevation_m)

    @property
    def threshold(self) -> GeoPoint:
        return geodesic_direct(self.approach.latitude_deg, self.approach.longitude_deg,
                               self.heading_true_deg, self.approach.displaced_threshold_m, self.runway.elevation_m)

    def _corners(self, start: GeoPoint) -> tuple[GeoPoint, GeoPoint, GeoPoint, GeoPoint]:
        heading, half = self.heading_true_deg, self.runway.width_m / 2
        end = self.physical_end
        return (
            geodesic_direct(start.latitude_deg, start.longitude_deg, heading - 90, half, start.elevation_m),
            geodesic_direct(start.latitude_deg, start.longitude_deg, heading + 90, half, start.elevation_m),
            geodesic_direct(end.latitude_deg, end.longitude_deg, heading + 90, half, end.elevation_m),
            geodesic_direct(end.latitude_deg, end.longitude_deg, heading - 90, half, end.elevation_m),
        )

    @property
    def physical_corners(self) -> tuple[GeoPoint, GeoPoint, GeoPoint, GeoPoint]:
        return self._corners(self.physical_start)

    @property
    def landing_corners(self) -> tuple[GeoPoint, GeoPoint, GeoPoint, GeoPoint]:
        return self._corners(self.threshold)

    def to_dict(self) -> dict:
        return {"airport_id": self.runway.airport_id, "name": self.name,
                "reciprocal_name": self.reciprocal_name, "heading_true_deg": self.heading_true_deg,
                "length_m": self.length_m, "landing_distance_m": self.landing_distance_m,
                "width_m": self.runway.width_m, "threshold": self.threshold.to_dict(),
                "physical_start": self.physical_start.to_dict(), "physical_end": self.physical_end.to_dict(),
                "landing_corners": [p.to_dict() for p in self.landing_corners],
                "source": self.runway.source, "elevation_is_approximate": True,
                "landing_distance_is_declared_lda": False}


@dataclass(frozen=True, slots=True)
class Airport:
    ident: str
    name: str
    elevation_m: float
    runways: tuple[Runway, ...]
    source: str
    icao: str | None = None
    datum: GeoPoint | None = None

    def runway(self, end_name: str) -> RunwayDirection:
        for runway in self.runways:
            try:
                return runway.direction(end_name)
            except KeyError:
                continue
        raise KeyError(f"No runway {end_name!r} at {self.ident}")

    @property
    def center(self) -> GeoPoint | None:
        if self.datum:
            return self.datum
        if not self.runways:
            return None
        runway = max(self.runways, key=lambda item: item.length_m)
        return geodesic_direct(runway.end1.latitude_deg, runway.end1.longitude_deg,
                               runway.direction(runway.end1.name).heading_true_deg,
                               runway.length_m / 2, self.elevation_m)

    def to_dict(self) -> dict:
        return {"ident": self.ident, "icao": self.icao, "name": self.name,
                "elevation_m": self.elevation_m, "source": self.source,
                "runways": [r.direction(r.end1.name).to_dict() for r in self.runways],
                "elevation_is_approximate": True}


def _runway_row(fields: list[str], ident: str, elevation_m: float, source: str) -> Runway:
    if len(fields) < 26:
        raise ValueError("Apt.dat runway row 100 requires at least 26 fields")
    return Runway(
        ident,
        RunwayEnd(fields[8], float(fields[9]), float(fields[10]), float(fields[11]), float(fields[12])),
        RunwayEnd(fields[17], float(fields[18]), float(fields[19]), float(fields[20]), float(fields[21])),
        float(fields[1]), int(fields[2]), elevation_m, source,
    )


def parse_airports(lines: Iterable[str], source: str = "", *, strict: bool = True,
                   issues: list[dict] | None = None) -> Iterator[Airport]:
    """Parse modern land-runway airport blocks, including runway-less shadows.

    Strict parsing raises a source-labelled error. Catalog loading can retain
    invalid runway reports and skip that runway without substituting a lower
    priority airport. Real global catalogs contain occasional invalid entries.
    """
    ident = name = None
    elevation_m = 0.0
    runways: list[Runway] = []
    metadata: dict[str, str] = {}

    def finish() -> Airport | None:
        if ident is None:
            return None
        datum = None
        if "datum_lat" in metadata and "datum_lon" in metadata:
            datum = GeoPoint(float(metadata["datum_lat"]), float(metadata["datum_lon"]), elevation_m)
        return Airport(ident, name or ident, elevation_m, tuple(runways), source,
                       metadata.get("icao_code", "").strip().upper() or None, datum)

    for line_number, line in enumerate(lines, start=1):
        # Most apt.dat lines describe taxiway curves. Avoid allocating token
        # lists for them; this matters for the 377 MB installed global catalog.
        row = line.split(maxsplit=1)
        if not row:
            continue
        code = row[0]
        if code not in ("1", "16", "17", "100", "1302", "99"):
            continue
        fields = line.split()
        try:
            if code in ("1", "16", "17", "99"):
                airport = finish()
                if airport is not None:
                    yield airport
                ident, name, runways, metadata = None, None, [], {}
                if code == "99":
                    return
                if len(fields) < 6:
                    raise ValueError("Invalid airport header")
                elevation_m = float(fields[1]) * 0.3048
                if not math.isfinite(elevation_m):
                    raise ValueError("Airport elevation must be finite")
                ident = fields[4].upper()
                name = " ".join(fields[5:])
            elif ident is not None and code == "100":
                runways.append(_runway_row(fields, ident, elevation_m, source))
            elif ident is not None and code == "1302" and len(fields) >= 3:
                metadata[fields[1]] = " ".join(fields[2:])
        except (ValueError, IndexError) as exc:
            if not strict and code == "100":
                if issues is not None:
                    issues.append({"source": source, "line": line_number, "airport_id": ident, "error": str(exc)})
                continue
            raise ValueError(f"{source or 'apt.dat'}:{line_number}: {exc}") from exc
    airport = finish()
    if airport is not None:
        yield airport


class AirportDatabase:
    """Lazy, in-memory airport catalog in X-Plane scenery priority order."""

    def __init__(self, xplane_path: str | Path):
        self.xplane_path = Path(xplane_path)
        self.sources = self._sources()
        if not self.sources:
            raise FileNotFoundError(f"No active apt.dat catalog found below {self.xplane_path}")
        self._airports: dict[str, Airport] | None = None
        self._aliases: dict[str, Airport] = {}
        self.issues: list[dict] = []

    def _sources(self) -> tuple[Path, ...]:
        root = self.xplane_path
        global_paths = (root / "Global Scenery" / "Global Airports" / "Earth nav data" / "apt.dat",
                        root / "Custom Scenery" / "Global Airports" / "Earth nav data" / "apt.dat")
        global_path = next((p for p in global_paths if p.is_file()), global_paths[0])
        ini = root / "Custom Scenery" / "scenery_packs.ini"
        sources: list[Path] = []
        global_declared = False
        if ini.is_file():
            for raw in ini.read_text(encoding="utf-8-sig", errors="replace").splitlines():
                row = raw.strip().split(maxsplit=1)
                if len(row) != 2 or row[0] not in ("SCENERY_PACK", "SCENERY_PACK_DISABLED"):
                    continue
                pack = row[1].strip()
                is_global = pack == "*GLOBAL_AIRPORTS*" or pack.rstrip("/\\").replace("\\", "/").endswith("/Global Airports")
                if is_global:
                    global_declared = True
                if row[0] == "SCENERY_PACK_DISABLED":
                    continue
                path = global_path if pack == "*GLOBAL_AIRPORTS*" else Path(pack)
                if pack != "*GLOBAL_AIRPORTS*":
                    if not path.is_absolute():
                        path = root / path
                    path = path / "Earth nav data" / "apt.dat"
                if path.is_file() and path not in sources:
                    sources.append(path)
        else:
            # Without an ini, X-Plane generates an alphabetic custom-pack order
            # on its next startup. Report this fallback via source paths.
            custom = root / "Custom Scenery"
            if custom.is_dir():
                for folder in sorted(custom.iterdir(), key=lambda p: p.name.casefold()):
                    path = folder / "Earth nav data" / "apt.dat"
                    if path.is_file() and path not in global_paths:
                        sources.append(path)
        if not global_declared and global_path.is_file() and global_path not in sources:
            sources.append(global_path)
        return tuple(sources)

    def _load(self) -> None:
        if self._airports is not None:
            return
        selected: dict[str, Airport] = {}
        aliases: dict[str, Airport] = {}
        for path in self.sources:
            with path.open("r", encoding="utf-8-sig", errors="replace") as source:
                for airport in parse_airports(source, str(path), strict=False, issues=self.issues):
                    # The local airport identifier is X-Plane's identity. An
                    # ICAO alias also shadows duplicate data from lower packs.
                    identifiers = {airport.ident, airport.icao} - {None}
                    if airport.ident in selected or any(key in aliases for key in identifiers):
                        continue
                    selected[airport.ident] = airport
                    for key in identifiers:
                        aliases[key] = airport
        self._airports, self._aliases = selected, aliases

    def get(self, ident: str) -> Airport:
        self._load()
        try:
            return self._aliases[ident.strip().upper()]
        except KeyError as exc:
            raise KeyError(f"Airport {ident!r} not found in active apt.dat scenery") from exc

    def nearest(self, latitude_deg: float, longitude_deg: float, limit: int = 5,
                max_distance_m: float = 100_000) -> list[Airport]:
        GeoPoint(latitude_deg, longitude_deg)
        if type(limit) is not int or limit < 1 or not math.isfinite(max_distance_m) or max_distance_m <= 0:
            raise ValueError("limit and max_distance_m must be positive")
        self._load()
        candidates: list[tuple[float, Airport]] = []
        assert self._airports is not None
        for airport in self._airports.values():
            if not airport.runways:
                continue
            center = airport.center
            if center is None:
                continue
            # Cheap latitude bound avoids Vincenty on the whole world catalog.
            if abs(center.latitude_deg - latitude_deg) * 110_000 > max_distance_m:
                continue
            distance = geodesic_inverse(latitude_deg, longitude_deg, center.latitude_deg, center.longitude_deg)[0]
            if distance <= max_distance_m:
                candidates.append((distance, airport))
        return [airport for _, airport in sorted(candidates, key=lambda pair: pair[0])[:limit]]


class SimulatorAirportDatabase(AirportDatabase):
    """Explicit simulator-scenery reference with geometric runway distances."""

    def metadata(self, ident: str) -> dict:
        airport = self.get(ident)
        return {
            "kind": SIMULATOR_REFERENCE_KIND,
            "provider": "X-Plane active apt.dat",
            "airport_id": airport.ident,
            "source_path": airport.source,
            "elevation_is_approximate": True,
            "landing_distance_basis": "threshold_to_opposite_physical_end",
            "landing_distance_is_declared_lda": False,
        }
