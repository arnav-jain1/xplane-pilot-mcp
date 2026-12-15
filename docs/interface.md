# Interface and operation

## What the server owns

A local stdio session translates MCP calls into observations and manual X-Plane inputs. It has no model, training loop or credentials. The client decides when to request observations and what history to retain. It also decides which provider, if any, receives the returned text and images.

| Module | Responsibility |
|---|---|
| `pilot_mcp` | Tool schemas, validation, response blocks and ordered streaming writes |
| `pilot_controls` | Session ownership, command timers, handback and the operator start request |
| `autopilot_policy`, `cockpit_controls`, `aircraft` | Manual-flight checks and installed aircraft control discovery |
| `pilot_capture`, `window_capture` | Camera freshness, optional local feed and Windows client-area capture |
| `pilot_instruments`, `pilot_navigation`, `pilot_buffer` | Instrument profiles, map generation and timestamped observation buffers |
| `sim_control`, `telemetry`, `fresh_rref` | Web API calls, WebSocket control writes and UDP reads |
| `pilot_activity`, `pilot_archive` | Operator activity records and background evidence logging |

The installed aircraft registry recognizes the stock C172 SP, SR22, Citation X and 737-800 file paths. Numeric cockpit readings currently target the stock C172 SP with conventional instruments. Recognition of another aircraft does not establish equivalent support. Discover controls at runtime with `describe_controls`.

## Observations

The client must handle multiple content blocks. Read JSON text blocks and PNG images in the same reply. An image can fail independently of an applied control. Check the acknowledgment before issuing another action. Timestamps ending in `_ns` used for freshness are host monotonic timestamps. A camera frame and the individual instrument measurements need not share an acquisition time.

- The default instrument profile provides rounded cockpit indications and control positions.
- Both example configurations enable `--shared-flight-data`. It uses 0.1° resolution for magnetic heading, pitch and roll, and adds true airspeed in knots, terrain height in metres and a ground-contact flag. The last two are explicit simulator readings.
- The moving map uses rounded GPS and the installed airport scenery. It includes a true runway course, which can differ from magnetic heading. Ground speed and track can be unavailable while paused.
- No tool returns a landing score, touchdown load, teacher command or target control solution.

## Commands

For a manual input, the client sends `set_flight_controls` a JSON object. For example, this sets only the roll axis to neutral for a quarter of a real second.

```json
{"roll": 0, "duration_s": 0.25}
```

Positive pitch pulls back. Positive roll and rudder move right. Signed axes range from −1 to 1. Power and brake ratios range from 0 to 1. Ask the loaded aircraft for the supported fields before commanding it.

A duration must be greater than zero and no more than 15 real seconds, or the string `"unlimited"`. The timer runs even while X-Plane is paused. Timed axes and brakes return to neutral. Other timed controls restore their earlier positions. Omitted fields retain their prior values and timers. Persistent commands need an explicit replacement or handback.

The server checks that manual flight is available and blocks automatic-flight functions. If ownership changes or a manual-flight check fails, pause in the simulator, verify the aircraft and controller state, and reconnect. Use `release_controls` at the end of each run. Disconnect cleanup is best effort. If the process or simulator crashes, verify control ownership in X-Plane before continuing.

## Client choices

| Profile | Use |
|---|---|
| [Interactive](../examples/interactive.json) | Enable `--observe-after-actions` for an updated cockpit frame with supported actions. Good for one tool call at a time. |
| [Streaming](../examples/streaming.json) | Enable `--latest-observations` for bounded-age observations and ordered flight-control writes. The client polls for frames separately. |
| Minimal | Omit both flags if the client requests observations explicitly without streaming. |

Streaming enables post-application observation work and fresh navigation automatically. `--instrument-rate-hz` defaults to 20. This is a sensor request rate. It does not specify a model inference rate. Use `--help` for the full option list.

### Comparing two models

For a fair comparison, use the same server build and arguments, aircraft, chart, start state, weather, camera configuration, history budget, simulator clock and action limits. Log the acknowledgment sequence and `applied_ns` for each successful control. Report rejected starts and incomplete flights alongside actual landings. Keep any teacher or evaluator in a separate process outside the pilot context.

The research host's strict policy requires evidence that a new observation follows the preceding applied control. Its less restrictive policy can overlap more work. The host also handles control pacing and validates timing and receipts. The streaming option alone does not certify a strict run. No specific decision rate or landing performance is guaranteed.

## Local integration points

- The default simulator Web API is `http://127.0.0.1:8086/api/v3`. The instrument stream uses X-Plane RREF on UDP 49000. Keep the installation and model host local to the simulator. A remote model can be invoked by a local client.
- The example clients set `AUTOLAND_COCKPIT_URL` to an empty string to use the Windows capture worker directly. Without this setting the server first checks a local recorder at `http://127.0.0.1:8776/api/cockpit.png`. A recorder is optional. Direct capture verifies the X-Plane window owner and reads the simulator client area.
- For supervised trials only, `unpause` sends a version 2 start request to a separate loopback service. The default is `http://127.0.0.1:8777/unpause`. Set `--trial-start-url` to select a compatible operator service. That service must own a prepared trial with telemetry recording already active. It is not included here. Without one, leave the tool unused and start manually.
- `--fresh-rref-guards` selects the optional local RREF guard transport. The simulator endpoint for that option is loopback HTTP on port 8086. The manual-flight checks remain in place in either mode.

## Privacy and troubleshooting

By default the server stores evidence under `~/.xplane-pilot-mcp/logs`. Session directories can contain cockpit PNGs, navigation records, instrument values, controls, timestamps and local paths. Use `--log-dir` for session data and `--activity-state` for the live activity file. Keep both outside your checkout. Review your MCP host's provider and recording settings before sharing any data. Redact logs and screenshots before posting an issue.

| Symptom | Check |
|---|---|
| No camera image | Use an interior view in an unminimized Windows X-Plane window. Try the direct capture configuration. Request a fresh observation. |
| Airport or runway missing | Run the file check with the same flags. Active scenery priority determines which airport definition is used. |
| Instruments unavailable | Confirm the stock C172 SP, local Web API and UDP telemetry. |
| Automatic-flight or ownership rejection | Pause, turn off automatic flight and ensure another client has released control. |
| Client waits after launch | The server expects an MCP handshake on stdio. Try the included observation client. |
| Trial start unavailable | Use a manual simulator start unless a separate operator has prepared a recording trial. |
