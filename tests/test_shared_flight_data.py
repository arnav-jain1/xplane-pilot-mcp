"""The optional model feed contains only the requested extra flight data."""

from xplane_pilot_mcp.pilot_instruments import PilotInstruments, SHARED_INSTRUMENT_ALLOWED_READS


class Feed:
    def __init__(self):
        self.reads = []
        self.values = {
            "sim/time/paused": 0,
            "sim/cockpit2/gauges/indicators/airspeed_kts_pilot": 63.7,
            "sim/cockpit2/gauges/indicators/true_airspeed_kts_pilot": 70.6,
            "sim/flightmodel/position/y_agl": 125.6,
            "sim/flightmodel/failures/onground_any": 0,
        }

    def read(self, path, index=None):
        self.reads.append((path, index))
        return self.values.get(path, 0.)


def test_explicit_shared_profile_rounds_tas_and_exposes_agl_and_contact(tmp_path):
    feed = Feed()
    instruments = PilotInstruments(feed, log_dir=tmp_path, shared_flight_data=True).read_instruments()
    values = instruments["instruments"]
    assert values["indicated_airspeed_kt"] == 64
    assert values["true_airspeed_kt"] == 71
    assert values["height_agl_m"] == 125.6
    assert values["on_ground"] == 0
    assert set(feed.reads) == SHARED_INSTRUMENT_ALLOWED_READS
    assert "simulator AGL" in instruments["note"]
    assert not any("pitch_rate" in name or "roll_rate" in name or "angle_of_attack" in name for name in values)
