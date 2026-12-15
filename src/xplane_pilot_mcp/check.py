"""Check the local installation without opening a camera or connecting to X-Plane."""

import argparse
from pathlib import Path

from .aircraft import get_aircraft
from .airports import SimulatorAirportDatabase
from .pilot_navigation import canonical_runway


def check_files(root: Path, airport: str, runway: str) -> None:
    if not root.is_dir():
        raise ValueError("Select the X-Plane 12 installation directory")
    aircraft = get_aircraft("c172")
    if not (root / aircraft.relative_path).is_file():
        raise ValueError("Stock Cessna 172 SP missing. Check the installation directory and aircraft files.")
    field = SimulatorAirportDatabase(root).get(airport.strip().upper())
    target = canonical_runway(runway)
    if not any(canonical_runway(end.name) == target
               for strip in field.runways for end in (strip.end1, strip.end2)):
        raise ValueError(f"Runway {target} is missing from the active scenery for {field.ident}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xplane", type=Path, required=True, help="X-Plane installation directory")
    parser.add_argument("--navigation-airport", default="KMCI")
    parser.add_argument("--navigation-runway", default="01L")
    args = parser.parse_args(argv)
    try:
        check_files(args.xplane, args.navigation_airport, args.navigation_runway)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    print(f"Found the stock Cessna 172 SP and {args.navigation_airport} runway {args.navigation_runway}.")
    print("File check only. Simulator, camera and controls were left untouched.")


if __name__ == "__main__":
    main()
