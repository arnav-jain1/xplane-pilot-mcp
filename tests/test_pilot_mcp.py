import asyncio
import json
import time

import pytest

pytest.importorskip("mcp")
pytest.importorskip("pydantic")

from mcp.shared.memory import create_connected_server_and_client_session

from xplane_pilot_mcp import pilot_mcp


class FakePilot:
    def __init__(self):
        self.calls = []
        self.closed = 0
        self.capture_calls = []
        self.timings = []
        self.camera_failure = None

    def describe_controls(self):
        return {"aircraft": "c172", "controls": ["pitch", "throttle"]}

    def observe_cockpit(self, **options):
        self.capture_calls.append(options)
        if self.camera_failure is not None:
            raise self.camera_failure
        pixels = b"\x89PNG\r\n\x1a\nprotocol-test-image"
        if options.get("with_capture_info"):
            now = time.perf_counter_ns()
            return pixels, {"capture_started_ns": now, "capture_finished_ns": now + 1,
                            "captured_ns": now, "width": 1280, "height": 720,
                            "url": "http://private-capture-address/", "path": "private-path"}
        return pixels

    def _log(self, event, **details):
        self.timings.append({"event": event, **details})

    def unpause(self):
        self.calls.append("unpause")
        return {"unpaused": True, "telemetry_recording": True, "already_started": False}

    def set_flight_controls(self, **values):
        self.calls.append(values)
        return {"applied": values}

    def set_cockpit_control(self, **values):
        self.calls.append(("set_cockpit_control", values))
        return {"applied": True, "requested": values}

    def press_cockpit_button(self, **values):
        self.calls.append(("press_cockpit_button", values))
        return {"applied": True, "requested": values}

    def look(self, **values):
        self.calls.append(("look", values))
        return {"applied": True, "requested": values}

    def release_controls(self):
        self.calls.append("release")
        return {"released": True}

    def close(self):
        self.closed += 1


def test_streaming_server_serializes_concurrent_control_writes_in_arrival_order():
    import threading

    order = []
    guard = threading.Lock()
    active = 0

    class OrderedPilot(FakePilot):
        def set_flight_controls(self, **values):
            nonlocal active
            with guard:
                active += 1
                assert active == 1
                order.append(("start", values["pitch"]))
            time.sleep(.06 if values["pitch"] == .1 else .01)
            with guard:
                order.append(("end", values["pitch"]))
                active -= 1
            return {"applied": True, "requested": values}

    async def run():
        async with create_connected_server_and_client_session(
                pilot_mcp.create_server(OrderedPilot(), latest_observations=True)) as client:
            first = asyncio.create_task(client.call_tool("set_flight_controls", {"pitch": .1, "duration_s": "unlimited"}))
            await asyncio.sleep(.01)
            second = asyncio.create_task(client.call_tool("set_flight_controls", {"pitch": .2, "duration_s": "unlimited"}))
            results = await asyncio.gather(first, second)
            assert not any(result.isError for result in results), [result.model_dump() for result in results]

    asyncio.run(run())
    assert order == [("start", .1), ("end", .1), ("start", .2), ("end", .2)]


def test_streaming_server_does_not_apply_queued_controls_after_a_write_failure():
    calls = []

    class FailedPilot(FakePilot):
        def set_flight_controls(self, **values):
            calls.append(values["pitch"])
            time.sleep(.05)
            raise RuntimeError("simulated write failure")

    async def run():
        async with create_connected_server_and_client_session(
                pilot_mcp.create_server(FailedPilot(), latest_observations=True)) as client:
            first = asyncio.create_task(client.call_tool("set_flight_controls", {"pitch": .1, "duration_s": "unlimited"}))
            await asyncio.sleep(.01)
            second = asyncio.create_task(client.call_tool("set_flight_controls", {"pitch": .2, "duration_s": "unlimited"}))
            results = await asyncio.gather(first, second)
            assert all(result.isError for result in results)
            assert "queued controls were not applied" in results[1].content[0].text

    asyncio.run(run())
    assert calls == [.1]


def test_protocol_exposes_pilot_tools_and_rejects_settings_and_invalid_inputs():
    async def check():
        pilot = FakePilot()
        async with create_connected_server_and_client_session(pilot_mcp.create_server(pilot)) as client:
            tools = (await client.list_tools()).tools
            assert {tool.name for tool in tools} == {
                "describe_controls", "observe_cockpit", "set_flight_controls",
                "set_cockpit_control", "press_cockpit_button", "look", "release_controls", "unpause", "read_navigation",
            }
            assert all(tool.inputSchema["additionalProperties"] is False for tool in tools)

            result = await client.call_tool("set_flight_controls", {"pitch": .2, "throttle": .4, "duration_s": "unlimited"})
            assert not result.isError
            assert json.loads(result.content[0].text) == {"applied": {"pitch": .2, "throttle": .4, "duration_s": "unlimited"}}
            assert pilot.calls == [{"pitch": .2, "throttle": .4, "duration_s": "unlimited"}]
            assert len(result.content) == 1
            assert pilot.capture_calls == []

            for values in ({"pitch": 2}, {"pitch": True}, {"pitch": ".2"},
                           {"pitch": .1, "sim_speed": 2}, {"engine_index": -1}):
                result = await client.call_tool("set_flight_controls", {"duration_s": "unlimited", **values})
                assert result.isError
            result = await client.call_tool("pause_simulator", {})
            assert result.isError
            assert len(pilot.calls) == 1

            result = await client.call_tool("release_controls", {})
            assert not result.isError and pilot.calls[-1] == "release"

    asyncio.run(check())
