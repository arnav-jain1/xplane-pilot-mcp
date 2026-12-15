"""One observation from the streaming server. Run Start.cmd first. This file never moves controls."""

import asyncio
import base64
from contextlib import asynccontextmanager
import json
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

LOCAL = Path(__file__).resolve().parents[1] / ".local"


def server_parameters():
    """Use the local installation and map selected in Start.cmd."""
    config = LOCAL / "runner.json"
    if not config.is_file():
        raise RuntimeError("Run Start.cmd and choose Set up first.")
    server = json.loads(config.read_text("utf8"))["mcpServers"]["xplane-pilot"]
    exe = LOCAL / "venv/Scripts/python.exe"
    if Path(server["command"]) != exe or not exe.is_file():
        raise RuntimeError("Run Start.cmd again in the current project folder.")
    args = server["args"]
    if args[:3] != ["-I", "-m", "xplane_pilot_mcp"] or "--latest-observations" not in args:
        raise ValueError("Use the generated local runner settings")
    return StdioServerParameters(command=str(exe), args=args, env={"AUTOLAND_COCKPIT_URL": ""})


@asynccontextmanager
async def connect():
    """Keep this context open across decisions. It starts a single local server."""
    async with stdio_client(server_parameters()) as streams, ClientSession(*streams) as session:
        await session.initialize()
        yield session


async def observe(session):
    """Return pilot-visible data and the original cockpit PNG, without a control policy."""
    reply = await session.call_tool("observe_cockpit", {})
    if reply.isError:
        raise RuntimeError(next((p.text for p in reply.content if p.type == "text"), "Observation failed"))
    fields = [json.loads(p.text) for p in reply.content if p.type == "text"]
    public = next((v for v in fields if isinstance(v, dict) and "snapshot_monotonic_ns" in v), None)
    frame = next((p for p in reply.content if p.type == "image" and p.mimeType == "image/png"), None)
    if public is None or frame is None:
        raise RuntimeError("Missing cockpit image or instrument buffer. Wait for the simulator and try again.")
    return public, base64.b64decode(frame.data, validate=True)


async def main():
    async with connect() as pilot:
        print(f"Connected to {len((await pilot.list_tools()).tools)} pilot tools.")
        panel, image = await observe(pilot)
        gauges = (panel.get("instruments") or {}).get("instruments") or {}
        if not gauges:
            raise RuntimeError("No instruments received. Check the stock C172 SP and the simulator Web API.")
        print(f"Received {len(image):,} bytes of cockpit PNG and {len(gauges)} readings. No flight commands sent.")


if __name__ == "__main__":
    asyncio.run(main())
