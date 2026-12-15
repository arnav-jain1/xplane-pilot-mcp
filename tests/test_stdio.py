"""Exercise the MCP wire protocol with a synthetic cockpit and no simulator."""

import asyncio
import base64
from io import BytesIO
import json
from pathlib import Path
import sys
import time

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from PIL import Image

from xplane_pilot_mcp import pilot_mcp


class OfflineCockpit:
    """No network, capture devices or control methods."""

    def public_buffer_snapshot(self, **kwargs):
        return {"instruments": {"pitch_deg": 1.2}, "navigation": {}, "buffer": {}}

    def observe_cockpit(self, *, with_capture_info, **kwargs):
        assert with_capture_info
        image = BytesIO()
        Image.new("RGB", (2, 2), "navy").save(image, format="PNG")
        now = time.perf_counter_ns()
        return image.getvalue(), {"capture_started_ns": now, "capture_finished_ns": now}

    def close(self):
        pass


async def check_protocol():
    # Use the same distribution as pytest, whether installed or imported from src.
    server = StdioServerParameters(
        command=sys.executable,
        args=["-B", str(Path(__file__).resolve())],
        env={"PYTHONPATH": str(Path(pilot_mcp.__file__).resolve().parents[1])},
    )
    async with stdio_client(server) as streams, ClientSession(*streams) as client:
        info = await client.initialize()
        assert info.serverInfo.name == "xplane-pilot"
        tools = {tool.name: tool for tool in (await client.list_tools()).tools}
        assert set(tools) == {
            "describe_controls", "observe_cockpit", "read_navigation", "unpause",
            "set_flight_controls", "set_cockpit_control", "press_cockpit_button",
            "look", "release_controls",
        }
        assert "duration_s" in tools["set_flight_controls"].inputSchema["required"]
        assert tools["observe_cockpit"].annotations.readOnlyHint

        reply = await client.call_tool("observe_cockpit", {})
        assert not reply.isError
        text, frame = reply.content
        assert json.loads(text.text)["instruments"] == {"pitch_deg": 1.2}
        assert frame.mimeType == "image/png"
        with Image.open(BytesIO(base64.b64decode(frame.data))) as image:
            assert image.size == (2, 2)
            assert image.getpixel((0, 0)) == (0, 0, 128)


def test_offline_stdio():
    asyncio.run(asyncio.wait_for(check_protocol(), timeout=30))


if __name__ == "__main__":
    asyncio.run(pilot_mcp.serve(OfflineCockpit(), latest_observations=True))
