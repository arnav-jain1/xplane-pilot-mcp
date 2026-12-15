# X-Plane Pilot MCP
The MCP is currently in a WIP state. It currently simulates what a pilot would see/know when flying a C172. It gives images from the cockpit and information that pilot would have access to such as TAS, rounded altitude, heading, pitch, roll, etc. It does not give sim specific information like distance from centerline, roll/pitch rate, etc. The only plane that is currently supported is C172, though I have plans to change that.

Getting it set up is also a bit annoying and finnicky, so I would reccoment just point your agent at it.

Connect an AI app or your own model to X-Plane 12. Ask it to look out of the cockpit, read the gauges, check the runway map or use the manual controls.

## Start here on Windows

You need X-Plane 12, the stock Cessna 172 SP with conventional instruments, and [Python for Windows](https://www.python.org/downloads/windows/) with pip. Python 3.12 is a good starting point. The minimum version is 3.11.

1. Download and extract the ZIP or clone this repository. Leave the folder where you plan to keep it.
2. Double-click **Start.cmd**. Confirm the folder containing `X-Plane.exe`. Leave **KMCI** and **01L** for a first test, or enter another airport and runway.
3. Click **Set up**. The first run downloads Python packages, checks your aircraft and runway files and creates both settings files. X-Plane can be closed for this step.
4. Load the stock Cessna in X-Plane, pause in the cockpit and keep the window visible. On that same Windows desktop, click **Test camera**. Look for a message with the image dimensions. This test sends no flight commands.
5. Choose **one** connection below. You can close the setup window. The client starts the server when needed.

If a text menu opens, press Enter to accept each of the three defaults if they are correct. Choose **3** for the camera test, **1** for app settings or **2** for runner settings. **4** opens the settings folder and **Q** exits. You can also start this menu with `.\Start.cmd --console`.

The airport and runway select the map. Choose the aircraft position and weather yourself in X-Plane. Run setup and copy the new settings again if you change runways or move the project.

### Connect an AI app

1. Choose **Copy AI app settings**. Open your app's local MCP configuration. It must support starting a local process over standard input and output (stdio), tool calls and images.
2. If the app takes `mcpServers` JSON, paste the settings into an empty configuration. If you already have servers, merge just the `xplane-pilot` entry into the existing `mcpServers` object. For a form-based client, use the command, arguments and environment from **Open folder** then `pilot.json`.
3. Save and restart the app. Select a model that accepts images and try this prompt while paused.

> Use describe_controls, observe_cockpit and read_navigation. Tell me the aircraft, destination runway and indicated airspeed. Leave the controls and view untouched.

### Connect a local model runner

Choose **Copy runner settings** for a client that requests fresh observations in a loop. The included [Python example](examples/local_runner.py) already reads the generated `.local/runner.json`. To try it, close other clients, keep X-Plane paused and click **Test runner** or choose **5** in the text menu. You can also run it in PowerShell from the project folder.

```powershell
.\.local\venv\Scripts\python.exe -I examples\local_runner.py
```

Expect nine tools, a cockpit PNG byte count and an instrument count. The example reads one observation and exits. It needs no model or API key. For your own loop, keep `async with connect() as pilot` open and call `panel, png = await observe(pilot)` each time. Pass the public readings and PNG to your model. Use `await pilot.list_tools()` to discover the action schemas.

### Before you fly

- Turn off automatic flight controls and unpause manually. The `unpause` tool requires a separate supervised recording service. Finish with `release_controls` and verify normal inputs work again.
- The server logs observations locally. An AI app can forward cockpit images and instrument readings to its provider. Check the app's settings before connecting. Keep your generated `.local` folder private.
- If the camera test fails, restore the X-Plane window and run setup on the same desktop. Check the local Web API on port 8086 and RREF telemetry on UDP port 49000. See [troubleshooting](docs/interface.md#privacy-and-troubleshooting).

## Nine tools

| Tool | Purpose |
|---|---|
| `describe_controls` | Discover the loaded aircraft's supported axes, switches and buttons. |
| `observe_cockpit` | Get a PNG from the pilot seat and numeric cockpit readings. |
| `read_navigation` | Get a moving map, rounded GPS data and the selected runway chart. |
| `set_flight_controls` | Apply manual axes, trim, power, flaps or brakes for a chosen duration. |
| `set_cockpit_control` | Set an available switch, lever or knob by identifier. |
| `press_cockpit_button` | Press a supported cockpit button. |
| `look` | Change the pilot's view and zoom. |
| `release_controls` | Hand back inputs owned by this pilot session. |
| `unpause` | Request a one-time start from an already prepared, recording trial. |

Only one pilot should control the simulator. If a response acknowledges an applied action but its camera update fails, request a new observation. Repeating the action can move a control twice.

## Comparing models

Use one configuration for every participant. [Interactive mode](examples/interactive.json) returns an image after supported actions. [Streaming mode](examples/streaming.json) is for a host that continuously requests fresh observations. Both examples use the same shared instrument profile. Neither includes a learned policy, landing teacher, evaluator or automatic recovery.

The benchmark host handles strict action ordering, history, pacing, resets and scoring. Running this server alone does not reproduce a benchmark trial. See [the interface guide](docs/interface.md) for the comparison checklist, privacy details and troubleshooting.

## Manual setup for developers

The Windows launcher handles these steps automatically in its own environment. For a separate development environment, run the following in PowerShell and replace the sample simulator path.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install .
.\.venv\Scripts\python.exe -m xplane_pilot_mcp.check --xplane "C:\Games\X-Plane 12"
.\.venv\Scripts\python.exe examples\observe.py --xplane "C:\Games\X-Plane 12"
```

The file check works offline. The last command requires X-Plane open and paused. Pass `--navigation-airport KIND --navigation-runway 05L` to select a different chart. For manual client setup, replace both absolute paths in [interactive.json](examples/interactive.json) or [streaming.json](examples/streaming.json). Launching the server by itself waits for an MCP client.

## Run the tests

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest -q
```

The tests use synthetic instruments, fixture aircraft files and a real stdio connection to an offline cockpit. They run without X-Plane. Live window capture requires Windows.

The [MIT license](LICENSE) covers this repository's code. Supply your own simulator, aircraft and scenery files.
