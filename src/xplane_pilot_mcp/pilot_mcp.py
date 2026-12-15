"""Stdio MCP tools for pilot-visible cockpit observations and aircraft controls."""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import logging
import os
import time
from typing import Annotated, Literal

try:
    from pydantic import BaseModel, ConfigDict, Field, StrictBool, ValidationError
except ImportError as exc:
    raise ImportError("Install pilot MCP dependencies with python -m pip install .") from exc

from .defaults import DEFAULT_BASE_URL, DEFAULT_LOG_DIR

logger = logging.getLogger(__name__)
_ACTION_IMAGE_TOOLS = frozenset((
    "unpause", "set_flight_controls", "set_cockpit_control", "press_cockpit_button", "look",
))
_ACTION_IMAGE_TIMEOUT_S = 1.0
_MAX_FRAME_AGE_NS = 200_000_000
_CAMERA_ERROR = (
    "The cockpit image is unavailable; the command acknowledgment is unchanged. "
    "Use observe_cockpit to refresh the image. Do not repeat the command or unpause just to refresh."
)
_NAVIGATION_ERROR = (
    "GPS/map information is unavailable; the command acknowledgment is unchanged. "
    "Use read_navigation to refresh it. Do not repeat a completed aircraft input."
)
_INSTRUMENTS_ERROR = (
    "Cockpit instrument readings are unavailable; any completed aircraft input remains applied. "
    "Use observe_cockpit to refresh the automatically included readings. Do not repeat a completed input."
)
_PUBLIC_BUFFER_ERROR = (
    "The automatic cockpit/GPS feed is unavailable; any completed aircraft input remains applied. "
    "Use observe_cockpit for fresh feedback. Do not repeat a completed input."
)
_PUBLIC_BUFFER_KEYS = frozenset(("instruments", "navigation", "buffer", "snapshot_monotonic_ns"))


class ToolInput(BaseModel):
    model_config = ConfigDict(extra="forbid")


Axis = Annotated[float, Field(strict=True, ge=-1, le=1, allow_inf_nan=False)]
Ratio = Annotated[float, Field(strict=True, ge=0, le=1, allow_inf_nan=False)]
InputDuration = Annotated[float, Field(strict=True, gt=0, le=15, allow_inf_nan=False)] | Literal["unlimited"]


class FlightControlsInput(ToolInput):
    duration_s: InputDuration = Field(description=(
        "Required hold time: a positive number of real seconds up to 15, or 'unlimited'. "
        "The tool returns immediately. Timed pitch/roll/rudder/brakes return to zero; "
        "other timed controls restore their pre-pulse positions. Time counts while paused."))
    pitch: Axis | None = None
    roll: Axis | None = None
    rudder: Axis | None = None
    throttle: Ratio | None = None
    elevator_trim: Axis | None = None
    aileron_trim: Axis | None = None
    rudder_trim: Axis | None = None
    flaps: Ratio | None = None
    gear_down: StrictBool | None = None
    left_brake: Ratio | None = None
    right_brake: Ratio | None = None
    wheel_brake: Ratio | None = None
    parking_brake: StrictBool | None = None
    speedbrake: Annotated[float, Field(strict=True, ge=-.5, le=1, allow_inf_nan=False)] | None = None
    engine_index: Annotated[int, Field(strict=True, ge=0, le=15)] | None = None


class CockpitControlInput(ToolInput):
    control: Annotated[str, Field(strict=True, min_length=1, max_length=200)]
    value: Annotated[float, Field(strict=True, allow_inf_nan=False)]


class CockpitButtonInput(ToolInput):
    control: Annotated[str, Field(strict=True, min_length=1, max_length=200)]
    duration_s: Annotated[float, Field(strict=True, ge=0, le=2, allow_inf_nan=False)] = .1


class LookInput(ToolInput):
    yaw_deg: Annotated[float, Field(strict=True, ge=-180, le=180, allow_inf_nan=False)] = 0.
    pitch_deg: Annotated[float, Field(strict=True, ge=-90, le=90, allow_inf_nan=False)] = 0.
    zoom: Annotated[float, Field(strict=True, ge=.5, le=4, allow_inf_nan=False)] = 1.


_TOOL_DEFINITIONS = (
    ("describe_controls", ToolInput,
     "List the loaded aircraft's available flight controls, cockpit controls, and cockpit buttons with their allowed values."),
    ("observe_cockpit", ToolInput,
     "See the current pilot-seat cockpit image, including the windshield and visible instruments, "
     "with a numeric cockpit-instrument and manual-control-position snapshot."),
    ("read_navigation", ToolInput,
     "Read a GPS-equivalent moving map and the operator-selected destination runway chart. "
     "Provides rounded position, ground speed, ground track, range/bearing to the threshold, and static runway geometry. "
     "This is read-only navigation, not an autopilot or landing-guidance system. Ground speed/track are unavailable while paused. "
     "Chart courses are TRUE, not magnetic; ground speed is not indicated airspeed. "
     "Fresh numeric cockpit instrument readings accompany the map automatically."),
    ("unpause", ToolInput,
     "Unpause an already-recording prepared trial. Operator starts telemetry and video beforehand. "
     "This tool releases the prepared flight once. Repeated calls acknowledge that it already unpaused."),
    ("set_flight_controls", FlightControlsInput,
     "Move aircraft flight controls. Positive pitch pulls back, positive roll banks right, and positive rudder turns right. "
     "Ratios specify control positions, not target attitudes. Require duration_s: 0 < seconds <= 15 or 'unlimited'. "
     "Returns immediately; timed inputs end even while the model is processing. Timed axes/brakes return to zero; "
     "throttle/trim/flaps/gear/speedbrake/parking-brake restore their pre-pulse positions. Unlimited holds until changed/released. "
     "New inputs supersede timers only for the controls/engines supplied; omitted controls keep their existing positions and timers. "
     "Elevator trim is pitch/stabilizer trim. Durations use real time, including while paused. Neutral axes do not hold an attitude. "
     "Use describe_controls for the loaded aircraft's supported controls."),
    ("set_cockpit_control", CockpitControlInput,
     "Set one available cockpit knob, lever, or switch by its control identifier from describe_controls."),
    ("press_cockpit_button", CockpitButtonInput,
     "Press or briefly hold an available cockpit button by its identifier from describe_controls."),
    ("look", LookInput,
     "Turn the pilot's head and adjust cockpit zoom. Positive yaw looks right and positive pitch looks up."),
    ("release_controls", ToolInput,
     "Release this pilot session's held controls and return the aircraft controls to the simulator's normal input handling."),
)


def create_server(session, *, observe_after_actions=False, latest_observations=False,
                  post_apply_observations=False, observation_boundary_provider=None):
    """Build the protocol adapter around a lazily connected pilot session."""
    if observation_boundary_provider is not None and (not latest_observations or not callable(observation_boundary_provider)):
        raise ValueError("An external observation boundary requires a callable and latest-observations mode")
    try:
        from mcp import types
        from mcp.server import Server
    except ImportError as exc:
        raise RuntimeError("Install the MCP dependency with python -m pip install .") from exc

    server = Server("xplane-pilot", version="0.6.0")
    schemas = {name: model for name, model, _description in _TOOL_DEFINITIONS}
    buffer_getter = getattr(session, "public_buffer_snapshot", None)
    buffered = callable(buffer_getter)
    last_completed_action_ns = None
    control_order = asyncio.Lock()
    control_failed = False

    def activity(method, *args, **kwargs):
        publisher = getattr(session, "activity", None)
        if publisher is not None:
            try:
                getattr(publisher, method)(*args, **kwargs)
            except Exception:
                # Display failures must never turn an applied input into a
                # failed tool response that a client could repeat.
                logger.exception("Pilot activity display update failed")

    def record_timing(name, timing, **details):
        recorder = getattr(session, "_log", None)
        if recorder is not None:
            try:
                recorder("mcp_tool_result", tool=name, observe_after_actions=observe_after_actions,
                         **timing, **details)
            except Exception:
                logger.exception("Pilot MCP timing recording failed")

    async def image_content(timing, *, not_before_ns=None):
        timing["image_begin_ns"] = time.perf_counter_ns()
        camera = {}
        image_metadata = None
        try:
            if not_before_ns is None and not latest_observations:
                pixels = await asyncio.to_thread(session.observe_cockpit)
            else:
                pixels, capture = await asyncio.to_thread(
                    session.observe_cockpit, not_before_ns=not_before_ns,
                    timeout_s=_ACTION_IMAGE_TIMEOUT_S, with_capture_info=True)
                started = capture.get("capture_started_ns")
                finished = capture.get("capture_finished_ns")
                if (type(started) is not int or started <= 0 or type(finished) is not int
                        or finished < started or finished > time.perf_counter_ns()
                        or not_before_ns is not None and started < not_before_ns):
                    raise RuntimeError("The cockpit image did not meet its freshness boundary")
                camera = {key: capture[key] for key in (
                    "capture_started_ns", "capture_finished_ns", "captured_ns", "width", "height")
                          if type(capture.get(key)) is int}
                if capture.get("image_transform") == "bilinear_letterbox_512":
                    camera["width"] = capture["source_width"]
                    camera["height"] = capture["source_height"]
                    image_metadata = {"source_width": capture["source_width"],
                                      "source_height": capture["source_height"],
                                      "image_width": capture["width"], "image_height": capture["height"],
                                      "transform": capture["image_transform"]}
                camera["fresh_after_action"] = not_before_ns is not None
        finally:
            timing["image_end_ns"] = time.perf_counter_ns()
        timing["encode_begin_ns"] = time.perf_counter_ns()
        encoded = base64.b64encode(pixels).decode("ascii")
        content = types.ImageContent(type="image", data=encoded, mimeType="image/png", _meta=image_metadata)
        timing["encode_end_ns"] = time.perf_counter_ns()
        return content, len(pixels), camera

    def response(name, timing, content, *, is_error=False, **details):
        result = types.CallToolResult(isError=is_error, content=content)
        timing["response_built_ns"] = time.perf_counter_ns()
        sampled = timing.get("public_buffer_snapshot_ns")
        if type(sampled) is int:
            timing["buffer_to_response_build_ms"] = max(0., (timing["response_built_ns"] - sampled) / 1e6)
        record_timing(name, timing, is_error=is_error, **details)
        return result

    async def latest_public_buffer(timing, *, require_after_ns=None, timeout_s=.75):
        """Take one final buffer copy after other response work has finished."""
        timing["public_buffer_begin_ns"] = time.perf_counter_ns()
        try:
            value = await asyncio.to_thread(buffer_getter, require_after_ns=require_after_ns, timeout_s=timeout_s)
            if (not isinstance(value, dict) or set(value) - _PUBLIC_BUFFER_KEYS
                    or not {"instruments", "navigation", "buffer"} <= value.keys()
                    or not isinstance(value["buffer"], dict)):
                raise ValueError("Invalid public buffer response")
            json.dumps(value, allow_nan=False)
            sampled = value.get("snapshot_monotonic_ns", value["buffer"].get("snapshot_monotonic_ns"))
            if type(sampled) is int:
                timing["public_buffer_snapshot_ns"] = sampled
            return value, None
        except Exception:
            logger.exception("Automatic public buffer delivery failed")
            return {"instruments": None, "navigation": None,
                    "buffer": {"status": "unavailable", "error": _PUBLIC_BUFFER_ERROR}}, _PUBLIC_BUFFER_ERROR
        finally:
            timing["public_buffer_end_ns"] = time.perf_counter_ns()

    async def optional_snapshot(timing, key, getter, error_message, **options):
        timing[key + "_begin_ns"] = time.perf_counter_ns()
        try:
            value = await asyncio.to_thread(getter, **options)
            json.dumps(value, allow_nan=False)
            return value, None
        except Exception:
            logger.exception("Optional pilot %s observation failed", key)
            return None, error_message
        finally:
            timing[key + "_end_ns"] = time.perf_counter_ns()

    async def optional_action_image(timing):
        try:
            pixels, size, camera = await image_content(timing, not_before_ns=timing["action_end_ns"])
            return pixels, size, camera, None
        except Exception:
            logger.exception("Cockpit image unavailable after pilot action")
            return None, 0, {}, _CAMERA_ERROR

    def start_public_update(boundary):
        begin = getattr(session, "begin_public_update", None)
        if buffered and callable(begin):
            try:
                begin(boundary)
            except Exception:
                logger.exception("Could not start cockpit stream refresh before camera work")

    def frame_expired(camera, timing):
        finished = camera.get("capture_finished_ns")
        if finished is None:
            return False
        age_ns = time.perf_counter_ns() - finished
        timing["frame_age_at_reply_ms"] = age_ns / 1e6
        return not 0 <= age_ns <= _MAX_FRAME_AGE_NS

    async def final_observation(timing, boundary, image, size, camera):
        public, error = await latest_public_buffer(timing, require_after_ns=boundary)
        if image is not None and frame_expired(camera, timing):
            # A slow first gauge collection can outlive the captured frame.
            # Refresh only the camera, then sample the gauges without waiting.
            retry = {}
            timing["expired_frame_age_ms"] = timing["frame_age_at_reply_ms"]
            try:
                image, size, camera = await image_content(retry, not_before_ns=time.perf_counter_ns())
            except Exception:
                logger.exception("Replacement cockpit image unavailable")
            finally:
                timing.update({"refresh_" + key: value for key, value in retry.items()})
            public, error = await latest_public_buffer(timing, require_after_ns=boundary, timeout_s=0)
        return public, error, image, size, camera

    @server.list_tools()
    async def list_tools():
        note = (" Returns its acknowledgment and a fresh cockpit image captured after the action; "
                "a separate observe_cockpit call is optional. Pilot instrument readings are also included. "
                "Timed inputs keep running during observation capture.")
        return [types.Tool(name=name, description=description + (note if observe_after_actions and name in _ACTION_IMAGE_TOOLS else ""), inputSchema=model.model_json_schema(),
                           annotations=types.ToolAnnotations(
                               readOnlyHint=name in ("describe_controls", "observe_cockpit", "read_navigation"),
                               destructiveHint=False, openWorldHint=False))
                for name, model, description in _TOOL_DEFINITIONS]

    @server.call_tool()
    async def call_tool(name: str, arguments: dict | None):
        nonlocal last_completed_action_ns, control_failed
        timing = {"request_received_ns": time.perf_counter_ns()}
        try:
            timing["request_id"] = server.request_context.request_id
        except LookupError:
            pass
        model = schemas.get(name)
        if model is None:
            return response(name, timing, [types.TextContent(
                type="text", text="Unknown pilot tool. Use tools/list for the available tools.")], is_error=True)
        try:
            values = model.model_validate(arguments or {}).model_dump(exclude_none=True)
            timing["validated_ns"] = time.perf_counter_ns()
            activity("begin_tool", name)
            if name == "read_navigation":
                timing["image_begin_ns"] = time.perf_counter_ns()
                try:
                    navigation, pixels = await asyncio.to_thread(session.read_navigation)
                finally:
                    timing["image_end_ns"] = time.perf_counter_ns()
                getter = None if buffered else getattr(session, "read_instruments", None)
                instruments, instruments_error = None, None
                if callable(getter):
                    # Loading a first airport diagram can take seconds. Sample
                    # instruments after that work instead of returning readings
                    # which have aged throughout chart initialization.
                    instruments, instruments_error = await optional_snapshot(
                        timing, "instruments", getter, _INSTRUMENTS_ERROR,
                        not_before_ns=time.perf_counter_ns())
                    navigation = dict(navigation)
                    if instruments_error is None:
                        navigation["instruments"] = instruments
                    else:
                        navigation["instruments_error"] = instruments_error
                map_image = types.ImageContent(type="image", data=base64.b64encode(pixels).decode("ascii"),
                                               mimeType="image/png")
                activity("finish_tool", name, values=values)
                buffer_error = None
                if buffered:
                    public, buffer_error = await latest_public_buffer(timing)
                    navigation = dict(navigation)
                    navigation.update(public)
                    navigation["map_sample_note"] = (
                        "Flat chart/map fields describe the map image sample. The nested navigation field is the "
                        "latest GPS buffer sample and may differ; use its buffer freshness metadata.")
                    instruments = public.get("instruments")
                text_result = json.dumps(navigation, allow_nan=False, separators=(",", ":"))
                content = [types.TextContent(type="text", text=text_result), map_image]
                timing["reply_ready_ns"] = time.perf_counter_ns()
                return response(name, timing, content, image_kind="navigation_map", image_png_bytes=len(pixels),
                                result_text_bytes=len(text_result.encode("utf-8")),
                                instruments_included=instruments is not None, instruments_error=instruments_error,
                                public_buffer_error=buffer_error, public_buffer_included=buffered)
            if name == "observe_cockpit":
                boundary = timing["request_received_ns"]
                if not latest_observations:
                    start_public_update(boundary)
                capture_boundary = (last_completed_action_ns if latest_observations else
                                    boundary if callable(getattr(session, "begin_public_update", None)) else None)
                if observation_boundary_provider is not None:
                    external = observation_boundary_provider()
                    if external is not None:
                        if type(external) is not int or not 0 < external <= time.perf_counter_ns():
                            raise ValueError("The external observation boundary must be a past host timestamp")
                        capture_boundary = max(capture_boundary or 0, external)
                getter = None if buffered else getattr(session, "read_instruments", None)
                instruments, instruments_error = None, None
                if callable(getter):
                    image_result, instrument_result = await asyncio.gather(
                        image_content(timing, not_before_ns=capture_boundary),
                        optional_snapshot(timing, "instruments", getter, _INSTRUMENTS_ERROR,
                                          not_before_ns=capture_boundary if latest_observations else timing["request_received_ns"]))
                    image, image_bytes, _camera = image_result
                    instruments, instruments_error = instrument_result
                else:
                    image, image_bytes, _camera = await image_content(timing, not_before_ns=capture_boundary)
                activity("finish_tool", name, values=values)
                content = []
                buffer_error = None
                if buffered:
                    public, buffer_error, image, image_bytes, _camera = await final_observation(
                        timing, capture_boundary if latest_observations else boundary, image, image_bytes, _camera)
                    instruments = public.get("instruments")
                    if latest_observations:
                        # Expose the actual capture boundary for a streaming
                        # host to pair this image with a completed action.
                        public = dict(public)
                        public["camera"] = _camera
                        public["server_timing"] = {
                            "image_begin_ns": timing["image_begin_ns"],
                            "image_end_ns": timing["image_end_ns"],
                            "reply_ready_ns": time.perf_counter_ns(),
                        }
                    content.append(types.TextContent(type="text", text=json.dumps(public, allow_nan=False, separators=(",", ":"))))
                if instruments is not None or instruments_error:
                    if not buffered:
                        readout = {"instruments": instruments} if instruments_error is None else {"instruments_error": instruments_error}
                        content.append(types.TextContent(type="text", text=json.dumps(readout, allow_nan=False, separators=(",", ":"))))
                expired = frame_expired(_camera, timing)
                if expired:
                    content.append(types.TextContent(type="text", text=json.dumps({
                        "camera_error": "Cockpit image expired before reply. Use observe_cockpit to refresh it."})))
                    image_bytes = 0
                else:
                    content.append(image)
                timing["reply_ready_ns"] = time.perf_counter_ns()
                return response(name, timing, content, image_png_bytes=image_bytes, camera=_camera, is_error=expired,
                                instruments_included=instruments is not None, instruments_error=instruments_error,
                                public_buffer_error=buffer_error, public_buffer_included=buffered)
            method = getattr(session, name)
            timing["action_begin_ns"] = time.perf_counter_ns()
            try:
                if latest_observations and name == "set_flight_controls":
                    # Multiple in-flight requests enter this fair async lock in
                    # arrival order; only their native writes are serialized.
                    async with control_order:
                        if control_failed:
                            raise RuntimeError("A previous control failed; queued controls were not applied")
                        try:
                            result = await asyncio.to_thread(method, **values)
                        except Exception:
                            control_failed = True
                            raise
                        if isinstance(result, dict) and (result.get("applied") is False
                                                         or result.get("manual_flight_valid") is False):
                            control_failed = True
                else:
                    result = await asyncio.to_thread(method, **values)
            finally:
                timing["action_end_ns"] = time.perf_counter_ns()
            if name in _ACTION_IMAGE_TOOLS:
                observation_boundary = timing["action_end_ns"]
                if post_apply_observations and name == "set_flight_controls" and isinstance(result, dict):
                    applied = result.get("applied_ns")
                    if (result.get("applied") is True and type(applied) is int
                            and timing["action_begin_ns"] <= applied <= timing["action_end_ns"]):
                        observation_boundary = applied
                if latest_observations:
                    last_completed_action_ns = max(last_completed_action_ns or 0, observation_boundary)
                start_public_update(observation_boundary)
            image, image_bytes, camera_error, navigation_error, instruments_error, camera = None, 0, None, None, None, {}
            instruments_included = False
            observations, observation_keys = [], []
            if name in _ACTION_IMAGE_TOOLS and not buffered:
                for key, getter_name, error in (("navigation", "navigation_snapshot", _NAVIGATION_ERROR),
                                               ("instruments", "read_instruments", _INSTRUMENTS_ERROR)):
                    getter = getattr(session, getter_name, None)
                    if callable(getter):
                        options = {"not_before_ns": timing["action_end_ns"]} if key == "instruments" else {}
                        observations.append(optional_snapshot(timing, key, getter, error, **options))
                        observation_keys.append(key)
            if observe_after_actions and name in _ACTION_IMAGE_TOOLS:
                # A failed camera must never turn an applied/toggling action
                # into a failed tool response that encourages repeating it.
                observations.append(optional_action_image(timing))
                observation_keys.append("camera")
            if observations:
                result = dict(result) if isinstance(result, dict) else {"acknowledgment": result}
                # These read-only feeds use independent connections/locks.
                # Collect them together so instrumentation adds no extra model turn
                # and does not serialize camera, navigation, and instrument I/O.
                for key, observation in zip(observation_keys, await asyncio.gather(*observations)):
                    if key == "camera":
                        image, image_bytes, camera, camera_error = observation
                        if camera_error:
                            result["camera_error"] = camera_error
                        else:
                            result["camera"] = camera
                    else:
                        value, error = observation
                        if error:
                            result[key + "_error"] = error
                        else:
                            result[key] = value
                        if key == "navigation":
                            navigation_error = error
                        else:
                            instruments_error, instruments_included = error, error is None
            activity("finish_tool", name, values=values, result=result)
            buffer_error = None
            include_buffer = buffered and not (latest_observations and name == "set_flight_controls"
                                                and not observe_after_actions)
            if include_buffer:
                result = dict(result) if isinstance(result, dict) else {"acknowledgment": result}
                boundary = timing["action_end_ns"] if name in _ACTION_IMAGE_TOOLS else None
                public, buffer_error, image, image_bytes, camera = await final_observation(
                    timing, boundary, image, image_bytes, camera)
                if image is not None:
                    result["camera"] = camera
                result.update(public)
                instruments_included = public.get("instruments") is not None
            if image is not None and frame_expired(camera, timing):
                image, image_bytes, camera_error = None, 0, _CAMERA_ERROR
                result.pop("camera", None)
                result["camera_error"] = camera_error
            timing["reply_ready_ns"] = time.perf_counter_ns()
            if observe_after_actions and name in _ACTION_IMAGE_TOOLS:
                # The final buffer read precedes serialization. Completed
                # result construction is recorded separately on the server.
                result["server_timing"] = {key: timing[key] for key in (
                    "action_begin_ns", "action_end_ns", "image_begin_ns", "image_end_ns", "reply_ready_ns")}
            elif latest_observations and name == "set_flight_controls":
                result["server_timing"] = {key: timing[key] for key in ("action_begin_ns", "action_end_ns")}
            text_result = json.dumps(result, allow_nan=False, separators=(",", ":"))
            content = [types.TextContent(type="text", text=text_result)]
            if image is not None:
                content.append(image)
            timing.setdefault("reply_ready_ns", time.perf_counter_ns())
            return response(name, timing, content, image_png_bytes=image_bytes,
                            result_text_bytes=len(text_result.encode("utf-8")),
                            camera_error=camera_error, navigation_error=navigation_error, camera=camera,
                            instruments_included=instruments_included, instruments_error=instruments_error,
                             public_buffer_error=buffer_error, public_buffer_included=include_buffer)
        except ValidationError as exc:
            errors = [{"field": ".".join(str(part) for part in error["loc"]), "message": error["msg"]}
                      for error in exc.errors(include_url=False, include_input=False)]
            if buffered:
                public, buffer_error = await latest_public_buffer(timing)
                return response(name, timing, [types.TextContent(type="text", text=json.dumps(
                    {"error": "Invalid tool arguments", "details": errors, **public},
                    allow_nan=False, separators=(",", ":")))], is_error=True,
                    public_buffer_error=buffer_error, public_buffer_included=True)
            return response(name, timing, [types.TextContent(
                type="text", text=json.dumps({"error": "Invalid tool arguments", "details": errors}))], is_error=True)
        except Exception as exc:
            activity("finish_tool", name, error=str(exc))
            logger.exception("Pilot tool %s failed", name)
            message = str(exc) or "The aircraft tool failed. Try observing the cockpit again."
            if buffered:
                public, buffer_error = await latest_public_buffer(timing)
                return response(name, timing, [types.TextContent(type="text", text=json.dumps(
                    {"error": message, **public}, allow_nan=False, separators=(",", ":")))],
                    is_error=True, public_buffer_error=buffer_error, public_buffer_included=True)
            return response(name, timing, [types.TextContent(type="text", text=message)], is_error=True)

    return server


async def serve(session, *, observe_after_actions=False, latest_observations=False,
                post_apply_observations=False) -> None:
    from mcp.server.stdio import stdio_server

    try:
        enable_archive = getattr(session, "enable_background_archive", None)
        if enable_archive is not None:
            enable_archive()
        starter = getattr(session, "start_public_buffer", None)
        if callable(starter):
            await asyncio.to_thread(starter)
        server = create_server(session, observe_after_actions=observe_after_actions,
                               latest_observations=latest_observations,
                               post_apply_observations=post_apply_observations)
        async with stdio_server() as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        try:
            session.close()
        finally:
            publisher = getattr(session, "activity", None)
            if publisher is not None:
                try:
                    publisher.close()
                except Exception:
                    logger.exception("Pilot activity display could not close")
            archive = getattr(session, "_archive", None)
            if archive is not None:
                await asyncio.to_thread(archive.close)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="xplane-pilot-mcp", description="Expose X-Plane aircraft controls and cockpit images through local stdio MCP.")
    parser.add_argument("--xplane", required=True, help="X-Plane installation directory")
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL, help="X-Plane local Web API URL")
    parser.add_argument("--log-dir", default=DEFAULT_LOG_DIR, help="Directory for pilot action and observation logs")
    parser.add_argument("--activity-state", help="Shared public activity JSON for the live video overlay")
    parser.add_argument("--trial-start-url", help="Loopback prepared-trial unpause service URL")
    parser.add_argument("--navigation-airport", default="KMCI", help="Operator-selected GPS/map destination airport")
    parser.add_argument("--navigation-runway", default="01L", help="Operator-selected GPS/map landing runway")
    parser.add_argument("--observe-after-actions", action="store_true",
                        help="Return a fresh cockpit image with action acknowledgments (off by default)")
    parser.add_argument("--latest-observations", action="store_true",
                        help="Return the latest bounded-age image and instrument buffer for streaming pilots")
    parser.add_argument("--instrument-rate-hz", type=int, default=20,
                        help="Requested RREF instrument update rate (default: 20 Hz)")
    parser.add_argument("--navigation-interval-s", type=float,
                        help="Navigation buffer refresh interval (default: 0.05 s for streaming, otherwise 1 s)")
    parser.add_argument("--post-apply-observations", action="store_true",
                        help="Begin fresh observations after the applied write (automatic in streaming mode)")
    parser.add_argument("--fresh-navigation-after-action", action="store_true",
                        help="Refresh navigation after each applied action (automatic in streaming mode)")
    parser.add_argument("--shared-flight-data", action="store_true",
                        help="Expose 0.1-degree heading, pitch and roll, true airspeed, terrain height and ground contact")
    parser.add_argument("--fresh-rref-guards", action=argparse.BooleanOptionalAction,
                        default=os.environ.get("AUTOLAND_FRESH_RREF_GUARDS") == "1",
                        help="Read fresh numeric manual/ownership guards through local X-Plane RREF UDP (loopback only)")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s %(message)s")
    try:
        import mcp  # noqa: F401
        from .pilot_controls import PilotSession
        from .pilot_activity import PilotActivity

        session = PilotSession(xplane_path=args.xplane, base_url=args.base_url, log_dir=args.log_dir,
                               trial_start_url=args.trial_start_url, navigation_airport=args.navigation_airport,
                               navigation_runway=args.navigation_runway,
                               fresh_rref_guards=args.fresh_rref_guards,
                               instrument_interval_s=.05 if args.latest_observations else .2,
                               instrument_rate_hz=args.instrument_rate_hz,
                               navigation_interval_s=(args.navigation_interval_s if args.navigation_interval_s is not None
                                                      else .05 if args.latest_observations else 1.),
                               early_post_apply_observation=args.post_apply_observations or args.latest_observations,
                               fresh_navigation_after_action=args.fresh_navigation_after_action or args.latest_observations,
                               shared_flight_data=args.shared_flight_data,
                               stream_navigation=args.latest_observations)
        session.activity = PilotActivity(path=args.activity_state, archive=session.enable_background_archive())
        options = {"observe_after_actions": args.observe_after_actions}
        if args.latest_observations:
            options["latest_observations"] = True
        if args.post_apply_observations or args.latest_observations:
            options["post_apply_observations"] = True
        asyncio.run(serve(session, **options))
        return 0
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, RuntimeError) as exc:
        logger.error("Pilot MCP server could not run: %s", exc)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
