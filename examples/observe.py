"""Verify the local MCP transport and request one cockpit observation while paused."""

import argparse
import asyncio
import base64
from io import BytesIO
import sys

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from PIL import Image


async def observe(root, airport, runway):
    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "xplane_pilot_mcp", "--xplane", root,
              "--navigation-airport", airport, "--navigation-runway", runway,
              "--shared-flight-data", "--observe-after-actions"],
        env={"AUTOLAND_COCKPIT_URL": ""},
    )
    async with stdio_client(server) as streams, ClientSession(*streams) as session:
        info = await session.initialize()
        tools = (await session.list_tools()).tools
        print(f"Connected to {info.serverInfo.name} with {len(tools)} tools")
        for name in ("describe_controls", "observe_cockpit"):
            reply = await session.call_tool(name, {})
            if reply.isError:
                error = next((p.text for p in reply.content if p.type == "text"), "No details")
                raise RuntimeError(f"{name} failed. {error}")
        frame = next((p for p in reply.content if p.type == "image"), None)
        if frame is None:
            raise RuntimeError("The server returned no cockpit image")
        with Image.open(BytesIO(base64.b64decode(frame.data, validate=True))) as image:
            image.verify()
            print(f"Received a {image.width} by {image.height} cockpit image.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xplane", required=True)
    parser.add_argument("--navigation-airport", default="KMCI")
    parser.add_argument("--navigation-runway", default="01L")
    args = parser.parse_args()
    asyncio.run(observe(args.xplane, args.navigation_airport, args.navigation_runway))
