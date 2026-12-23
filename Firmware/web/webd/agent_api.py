"""What webd says about itself to an AI agent (ADR-009).

An agent arrives with the station's address and an HTTP tool, nothing else. This module serves it
three documents and one rule for everything that goes wrong:

  * the guide (``agent_guide.md``, at ``/api/agent`` and ``/llms.txt``);
  * the index (``/api``), made from the app's own routes: each route's one line is its
    ``summary=``, so a route cannot exist without being listed;
  * the schema (``/api/schema``), made from the same routes' parameters and body models, the
    command table below, and the ``Telemetry`` dataclass;
  * one error body, ``{"error": {"code", "message", "field"?, "choices"?, "see"}}``, for every
    error webd answers, including FastAPI's own 404, 405 and validation errors.

The command table only describes commands. controld's gate decides what is legal; the table is held
to the gate's list by ``tests/test_agent_api.py``.
"""
from __future__ import annotations

import dataclasses
import inspect
import os
import typing
from typing import Any, Optional

from fastapi import FastAPI
from fastapi.exceptions import RequestValidationError
from fastapi.params import Param
from fastapi.responses import JSONResponse
from fastapi.routing import APIRoute, APIWebSocketRoute
from pydantic import BaseModel
from starlette.datastructures import QueryParams
from starlette.exceptions import HTTPException as StarletteHTTPException
from starlette.routing import Match

from .protocol import Telemetry

GUIDE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "agent_guide.md")

#: What a client that is not a browser gets at `/`, in place of the 227 KB HUD.
ROOT_TEXT = (
    "OpenAutoTurret, a camera turret that follows people or animals.\n"
    "\n"
    "This page is the operator's HUD, for a browser.\n"
    "An AI agent: read GET /api/agent (also /llms.txt), your guide, first.\n"
    "The API's index: GET /api. Its schema: GET /api/schema, or ?path=<a path> for one part.\n"
)

#: The HUD's <head> carries these, and its body a line for a reader without scripts.
HEAD_LINKS = (
    '<link rel="service-doc" href="/api">\n'
    '<link rel="service-desc" href="/api/schema">\n'
    '<link rel="help" href="/api/agent" type="text/markdown">\n'
)
NOSCRIPT = ('<noscript><p>AI agents: read <a href="/api/agent">/api/agent</a> first.</p>'
            '</noscript>\n')

WS_ABOUT = ("the state as a stream: one JSON frame like GET /api/state's, about 15 a second, for the "
            "page; an agent reads GET /api/state")


# -- errors -------------------------------------------------------------------------------------

def error(status: int, code: str, message: str, *, field: Optional[str] = None,
          choices: Optional[list] = None, see: str = "/api/schema",
          beside: Optional[dict] = None) -> JSONResponse:
    """The one error body. `beside` keeps a relay's own reply next to it (the page reads those);
    the error comes first, as what must not be missed."""
    body: dict = {"code": code, "message": message}
    if field is not None:
        body["field"] = field
    if choices is not None:
        body["choices"] = list(choices)
    body["see"] = see
    rest = {k: v for k, v in (beside or {}).items() if k != "error"}
    return JSONResponse(status_code=status, content={"error": body, **rest})


def schema_link(path: str) -> str:
    return f"/api/schema?path={path}"


# -- commands (POST /api/command) ---------------------------------------------------------------

def _cmd(name: str, group: str, about: str, *, arg: Optional[str] = None,
         choices: Optional[list] = None, example: Optional[str] = None,
         moves: Optional[str] = None) -> dict:
    entry: dict = {"name": name, "group": group}
    if moves:
        entry["moves"] = moves
    entry["arg"] = arg
    if choices:
        entry["choices"] = choices
    if example is not None:
        entry["example"] = example
    entry["about"] = about
    return entry


_TOOL = "station tool: used by the station's own commissioning and calibration programs, not by hand"
_OLDER = "older form, kept for scripts"

#: Every command controld's gate knows. `moves`: what it can set in motion ("turret", "actuator").
COMMANDS: list = [
    # stopping and the two states
    _cmd("stop_motion", "station",
         "Stop now and hold where it is; also ends an actuator shot. Never refused. During a park it "
         "cancels the park and latches a controlled stop, which start_homing clears"),
    _cmd("start_homing", "station", moves="turret", about=
         "Home: both axes swing to find their stops, then the turret holds its ready pose and starts "
         "AUTO_ROAM. The way out of Shutdown and out of a fault (it recovers the drives first)"),
    _cmd("request_park", "station", moves="turret", about=
         "Park: the turret moves to its rest pose, pitch onto its rest stop, and holds there with the "
         "motors on. set_mode or start_homing leaves the park"),
    _cmd("request_shutdown", "station", moves="turret", about=
         "Park, then switch both motors off: the Shutdown state. The web, cameras and controller stay "
         "up; start_homing starts the turret again"),
    _cmd("recover_motors", "station",
         "Re-enable the drives after a motor fault, without homing. Allowed in a fault, idle or parked; "
         "start_homing does this too"),
    # modes
    _cmd("set_mode", "mode", moves="turret", arg="<mode>",
         choices=["MANUAL", "AUTO_TRACK", "AUTO_ROAM", "SURVEILLANCE"], example="AUTO_ROAM", about=
         "MANUAL holds still and takes manual_step. AUTO_TRACK follows the target. AUTO_ROAM patrols a "
         "sweep, follows a target that appears and returns to the sweep after a loss. SURVEILLANCE "
         "faces the saved watch point, follows a target and returns to the point after a loss. Needs "
         "the turret homed"),
    _cmd("hold", "mode",
         "Switch to MANUAL, which holds still. Not a pause: the automatic mode ends. Always allowed"),
    _cmd("set_watch_point", "mode",
         "Save where the turret points now as SURVEILLANCE's watch point; kept across restarts. Needs "
         "the turret homed and holding, pitch inside its range"),
    _cmd("start_tracking", "older", moves="turret", about=_OLDER + ": the same as set_mode AUTO_TRACK"),
    _cmd("stop_tracking", "older", _OLDER + ": drops the tracking reference; use set_mode"),
    _cmd("enable_search", "older", _OLDER + ": arms the search sweep of a tracking session"),
    _cmd("disable_search", "older", _OLDER + ": disarms the search sweep of a tracking session"),
    # moving by hand
    _cmd("manual_step", "manual", moves="turret", arg="<yaw|pitch><+|-><0.5|1|5>", example="yaw+5",
         about="In MANUAL: move one axis 0.5, 1 or 5 degrees from where it is. Refused when the "
               "target is inside the braking margin of a limit"),
    _cmd("manual_jog_start", "manual", moves="turret",
         arg="<yaw+|yaw-|pitch+|pitch->[|<the other axis>][:<fine|normal|fast|view|coarse|precise>]",
         example="yaw+:fine", about=
         "In MANUAL: move until manual_jog_stop, on a 300 ms lease that manual_jog_keepalive renews. An "
         "HTTP round trip is often too slow for the lease; use manual_step"),
    _cmd("manual_jog_keepalive", "manual", "Renew the jog's lease"),
    _cmd("manual_jog_stop", "manual", "Stop the jog"),
    # what is followed
    _cmd("select_target", "target", arg="<label>", example="3", about=
         "Choose the track to follow, by its label: tracks[].display_index in the state, shown as #N "
         "on the page. Works in any mode; AUTO_TRACK and the automatic modes follow it"),
    _cmd("clear_target", "target", "Drop the chosen target"),
    _cmd("set_target_type", "target", arg="<type>", choices=["HUMAN", "HEAD", "CAT", "DOG"],
         example="CAT", about=
         "What the turret follows. It holds still while perception swaps its model "
         "(target_type_switching); kept across restarts"),
    # settings
    _cmd("set_speed", "settings", arg="<patrol_wide|patrol_detail|track>=<deg/s|default>",
         example="track=30", about=
         "A speed in deg/s: AUTO_ROAM's patrol with the wide or the detail camera on the main display, "
         "or tracking. Capped at the mode's maximum; lasts until a restart; default puts it back"),
    _cmd("select_payload_profile", "settings", arg="<name>", example="NO_LOAD", about=
         "Load a stored payload profile's motion limits (names from GET /api/payload_profiles). Refused "
         "while moving"),
    _cmd("start_payload_verification", "older", moves="turret", about=
         "The payload check of a station with two CyberGear motors; refused on this station's GM6020 yaw"),
    _cmd("start_installation_calibration", "older",
         "Refused by this build: installation calibration is an offline tool"),
    # calibration records (ADR-005, ADR-006)
    _cmd("set_calibration_record", "calibration", arg="<id>", example="5", about=
         "Put a calibration record in force (ids in calibration_records). In Shutdown at once; homed, "
         "the turret holds while it switches. Kept across restarts"),
    _cmd("new_calibration_record", "calibration", arg="<from id> <name>", example="5 MY_LOAD",
         about="Copy a record under a new name"),
    _cmd("rename_calibration_record", "calibration", arg="<id> <name>", example="6 MY_LOAD",
         about="Rename a record. #1 is the shipped backup and cannot be changed"),
    _cmd("delete_calibration_record", "calibration", arg="<id>", example="6",
         about="Delete a record; not #1, not the one in force"),
    _cmd("set_bore_mode", "calibration", arg="<on|off>", choices=["on", "off"],
         about="Aim the payload's bore at the target, rather than the camera's crosshair"),
    _cmd("set_bore_range", "calibration", arg="<metres|inf>", example="25",
         about="The range the bore is aimed for"),
    _cmd("trim_bore", "calibration", arg="<wide|detail> <right|up> <mrad>", example="wide right 0.5",
         about="Trim the record in force's bore for one camera; not #1"),
    _cmd("zero_bore", "calibration", arg="<wide|detail> <metres> <u> <v>", example="wide 25 0.51 0.48",
         about="Zero the bore: in a MANUAL hold, with the payload pointed at a mark at that range; not #1"),
    _cmd("set_bore_offset", "calibration", arg="<wide|detail> <right_mm> <up_mm> <forward_mm>",
         example="wide 145 40 0", about="The bore's offset from the camera, measured; not #1"),
    _cmd("verify_calibration", "calibration", moves="turret", about=
         "Run VERIFY: the turret moves through its range to check the record in force. Needs it homed"),
    _cmd("run_calibration", "calibration", moves="turret", arg="<kind>",
         choices=["RERUN", "RERUN+ACCURACY", "RERUN+CROSSTALK", "RERUN+ACCURACY+CROSSTALK", "MEASURE",
                  "CHECK-PITCH"],
         about="Run a calibration: the turret moves through its range for minutes. Not on #1"),
    _cmd("stop_calibration", "calibration", "Stop a calibration run. Never refused"),
    # the one-shot actuator (ADR-007)
    _cmd("actuate", "actuator", moves="actuator", about=
         "Fire the one-shot actuator: its servo moves to the active pulse, dwells, and returns to rest. "
         "The station cannot see what it presses. Refused in a fault"),
    _cmd("actuator_test", "actuator", moves="actuator", arg="<rest_us> <active_us> <dwell_ms>",
         example="1650 1450 300", about="One shot with these settings, without saving them"),
    _cmd("set_actuator", "actuator", arg="<rest_us> <active_us> <dwell_ms>", example="1650 1450 300",
         about="Save the actuator's rest and active pulses and its dwell"),
    _cmd("actuator_calibration", "actuator", moves="actuator", arg="<start [us]|stop>", example="start",
         about="Open (start) or close (stop) the actuator's calibration session; stop is never refused"),
    _cmd("actuator_pulse", "actuator", moves="actuator", arg="<us>", example="1500",
         about="In the calibration session: hold the servo at this pulse"),
    # the station's own tools
    _cmd("calibration_session", "station_tools", _TOOL, arg="<run> <pitch|yaw> <manifest>"),
    _cmd("calibration_note", "station_tools", _TOOL, arg="<run> <text>"),
    _cmd("calibration_finish", "station_tools", _TOOL, arg="<run> <verdict>"),
    _cmd("response_probe", "station_tools", _TOOL, moves="turret", arg="<axis>:<degrees>:<omega>"),
    _cmd("yaw_control_trial", "station_tools", _TOOL, moves="turret", arg="<settings>"),
    _cmd("pitch_control_trial", "station_tools", _TOOL, moves="turret", arg="<settings>"),
    _cmd("param_prepare", "station_tools", _TOOL, arg="<settings>"),
    _cmd("param_apply", "station_tools", _TOOL, arg="<request_id>"),
    _cmd("param_restore", "station_tools", _TOOL),
    _cmd("param_snapshot", "station_tools", _TOOL),
    _cmd("param_context", "station_tools", _TOOL, arg="<tag>"),
    _cmd("run_test_motion", "station_tools", _TOOL, moves="turret", arg="<yaw radians>"),
]

COMMAND_NAMES = frozenset(c["name"] for c in COMMANDS)

COMMAND_REPLY = (
    "200 {command, ok:true, verdict:'submitted', ack}: controld took it. With ?wait=N, `ack` is "
    "controld's verdict {accepted, reason, controller_state, safety_state, seq}, or null with "
    "`ack_note` when none came in time (some commands report none). Without wait, `ack` is null and "
    "the verdict appears as cmd_ack_* in GET /api/state. 409 refused: the station said no, and the "
    "message says why. 400 unknown_command or a bad body. 503 controld unreachable; 504 controld did "
    "not answer, the verdict is unknown")


# -- state (GET /api/state) ---------------------------------------------------------------------

#: Always in a ?fields= read: whether the rest can be believed.
STATE_ALWAYS = ("telemetry_age_ms", "telemetry_stale", "controld_connected")

#: A line for the fields an agent needs. Every key is a Telemetry field (held by a test); the rest of
#: the fields are listed by name and type, from the dataclass.
STATE_ABOUT: dict = {
    "telemetry_age_ms": "how old this snapshot is; null when none has arrived",
    "telemetry_stale": "true when the snapshot is older than half a second: the numbers are not live",
    "phase": "the control loop: idle (unhomed or Shutdown), homing, hold, parking, parked, fault, "
             "payload_check",
    "fault": "why, while phase is fault",
    "homing_attempt": "the homing attempt under way, 1-3",
    "homing_failure": "the last homing failure; with phase idle the turret holds unhomed",
    "rest_park": "the web's Park or Shutdown: '', moving, touching, parked, releasing",
    "at_ready": "homed and holding the ready pose",
    "operating_mode": "MANUAL, AUTO_TRACK, AUTO_ROAM or SURVEILLANCE",
    "mode_phase": "what the mode is doing: HOLD, WAIT_TARGET, TRACK, COAST, SWEEP, RETURN, WATCH ...",
    "supervisory_state": "READY, HOMING, PARKING, FAULT ...",
    "auto_return_mode": "where a lost target sends the automatic cycle: AUTO_ROAM or SURVEILLANCE",
    "safety_action": "the safety ladder's action this cycle: ALLOW, DERATE, BRAKE, HOLD, FAULT_STOP or DISABLE",
    "q_yaw_rad": "yaw, radians from the homed zero",
    "q_pitch_rad": "pitch, radians from the homed zero",
    "yaw_envelope": "none: yaw turns without end; sector: yaw has soft limits",
    "soft_limits_valid": "false until homing has measured the range",
    "temp_yaw_c": "yaw motor temperature, deg C; null until the drive reports",
    "temp_pitch_c": "pitch motor temperature, deg C; null until the drive reports",
    "tracks": "what perception sees: uuid, display_index (the label #N), label, class_name, state "
              "(CONFIRMED, LOST ...), confidence, bbox [x0,y0,x1,y1] in 0-1 of the frame, selectable, "
              "selected",
    "track_count": "how many tracks",
    "selected_display_index": "the chosen target's label; 0 when none",
    "selected_descriptor": "the chosen target, in words",
    "selection_visibility": "whether the chosen target is in view: NONE, VISIBLE, OCCLUDED, LOST_REACQUIRABLE, STALE",
    "tracking_active": "a tracking reference is being produced",
    "target_type": "what the turret follows: HUMAN, HEAD, CAT or DOG",
    "target_type_switching": "the turret holds while perception swaps its model",
    "watch_point_set": "SURVEILLANCE has a saved watch point",
    "watch_point_usable": "the watch point resolves in this session's joints",
    "watch_yaw_rad": "the watch point's yaw; null when it does not resolve",
    "watch_pitch_rad": "the watch point's pitch; null when it does not resolve",
    "speed_patrol_wide_deg_s": "AUTO_ROAM's patrol speed with the wide camera main (set_speed)",
    "speed_patrol_detail_deg_s": "AUTO_ROAM's patrol speed with the detail camera main (set_speed)",
    "speed_track_deg_s": "the tracking speed (set_speed)",
    "speed_overridden": "a speed differs from its default; it lasts until a restart",
    "cmd_ack_command": "the last command controld executed",
    "cmd_ack_accepted": "its verdict: 1 accepted, 0 refused, -1 none since controld started",
    "cmd_ack_reason": "controld's words for it",
    "cmd_ack_seq": "goes up by one with each verdict",
    "events": "the newest events: t_ns, event, detail",
    "event_generation": "goes up with each event",
    "calibration_record": "the record in force: {id, name}",
    "calibration_blocked": "why the record cannot be used; HOME is refused while it is set",
    "calibration_records": "every record: id, name, why unusable, each part's origin",
    "calibrating": "a calibration run is under way",
    "calibration_run": "the run under way or the last one; null before the first",
    "actuator": "the one-shot actuator: state, rest_us, active_us, dwell_ms, shots ...; null when "
                "the station has none",
    "payload_profile_name": "the payload profile loaded; '' for none",
    "perception_native": "true: perception owns the selection (select_target still works here)",
    "perception_session_uuid": "perception's session, for POST /api/selection",
    "vision_connected": "a camera daemon is publishing to the controller",
    "can_buses": "each CAN bus: device, up, state, frame and error counts",
    "feedback_age_ms": "age of the newest motor feedback",
    "manual_lease_active": "a jog is running",
    "blackbox_capture_id": "goes up when the station keeps a scene of something going wrong",
    "imu": "the inertial sensor and its trace; says so when there is none",
}

#: The fields webd adds to controld's snapshot (app.decorate and the state route).
STATE_ADDED: dict = {
    "type": ("string", "always 'telemetry'"),
    "controld_connected": ("boolean", "webd hears the controller"),
    "video_streams": ("array", "each camera stream: role (wide, detail), camera_id, delivered_fps ..."),
    "video_streams_error": ("string", "why there is no stream list; absent when there is one"),
    "inference": ("object", "the detector's health and main_camera {role}: the camera it sees through"),
}


def _json_type(annotation: Any) -> str:
    """A field's JSON type from its annotation (a string under `from __future__ import annotations`)."""
    text = annotation if isinstance(annotation, str) else repr(annotation)
    nullable = "Optional" in text or "None" in text
    for word, kind in (("list", "array"), ("List", "array"), ("dict", "object"), ("Dict", "object"),
                       ("bool", "boolean"), ("float", "number"), ("int", "integer"),
                       ("str", "string"), ("Literal", "string")):
        if word in text:
            return kind + (" or null" if nullable else "")
    return "any"


def state_fields() -> dict:
    out: dict = {}
    for name, (kind, about) in STATE_ADDED.items():
        out[name] = {"type": kind, "about": about}
    for f in dataclasses.fields(Telemetry):
        entry = {"type": _json_type(f.type)}
        if f.name in STATE_ABOUT:
            entry["about"] = STATE_ABOUT[f.name]
        out[f.name] = entry
    return out


# -- routes: parameters, bodies, index, schema --------------------------------------------------

def query_params(route: APIRoute) -> list:
    """The route's query parameters, from the endpoint's signature (FastAPI's own rule: a plain
    value is a query parameter, a model is the body)."""
    hints = typing.get_type_hints(route.endpoint)
    out = []
    for name, p in inspect.signature(route.endpoint).parameters.items():
        hint = hints.get(name, Any)
        if _model_of(hint) is not None or name in route.param_convertors:
            continue
        if inspect.isclass(hint) and not issubclass(hint, (str, int, float, bool)):
            continue   # Request and the like
        default = p.default
        about = ""
        if isinstance(default, Param):
            about = default.description or ""
            default = default.default
        entry = {"name": name, "type": _json_type(hint)}
        if default is not inspect.Parameter.empty and default is not None and default is not ...:
            entry["default"] = default
        if about:
            entry["about"] = about
        out.append(entry)
    return out


def _model_of(hint: Any) -> Optional[type]:
    for h in (hint, *typing.get_args(hint)):
        if inspect.isclass(h) and issubclass(h, BaseModel):
            return h
    return None


def body_fields(route: APIRoute) -> Optional[list]:
    hints = typing.get_type_hints(route.endpoint)
    for name in inspect.signature(route.endpoint).parameters:
        model = _model_of(hints.get(name, Any))
        if model is None:
            continue
        out = []
        for fname, info in model.model_fields.items():
            entry: dict = {"name": fname, "type": _json_type(info.annotation),
                           "required": info.is_required()}
            literal = [a for a in typing.get_args(info.annotation) if isinstance(a, str)]
            if typing.get_origin(info.annotation) is typing.Literal and literal:
                entry["choices"] = literal
            if not info.is_required() and info.default is not None:
                entry["default"] = info.default
            if info.description:
                entry["about"] = info.description
            out.append(entry)
        return out
    return None


def _api_routes(app: FastAPI) -> list:
    return [r for r in app.routes if isinstance(r, (APIRoute, APIWebSocketRoute))]


def path_entry(route) -> dict:
    if isinstance(route, APIWebSocketRoute):
        return {"methods": ["WEBSOCKET"], "about": WS_ABOUT}
    entry: dict = {"methods": sorted(route.methods), "about": route.summary or ""}
    q = query_params(route)
    if q:
        entry["query"] = q
    body = body_fields(route)
    if body is not None:
        entry["body"] = body
    example = (route.openapi_extra or {}).get("example")
    if example is not None:
        entry["example"] = example
    if route.description:
        entry["reply"] = route.description
    if route.path == "/api/command":
        entry["commands"] = COMMANDS
    if route.path == "/api/state":
        entry["fields"] = state_fields()
    return entry


def index(app: FastAPI) -> dict:
    return {
        "name": "OpenAutoTurret web API",
        "guide": "/api/agent",
        "schema": "/api/schema",
        "paths": [{"path": r.path, **path_entry_brief(r)} for r in _api_routes(app)],
    }


def path_entry_brief(route) -> dict:
    if isinstance(route, APIWebSocketRoute):
        return {"methods": ["WEBSOCKET"], "about": WS_ABOUT}
    return {"methods": sorted(route.methods), "about": route.summary or ""}


def schema(app: FastAPI) -> dict:
    return {
        "about": "Every path, its query and body, every command of POST /api/command and every field "
                 "of GET /api/state. ?path=<a path> returns one path's part.",
        "guide": "/api/agent",
        "errors": "every error is {error: {code, message, field?, choices?, see}} with a 4xx or 5xx "
                  "status; a relay keeps the downstream reply's keys beside it",
        "paths": {r.path: path_entry(r) for r in _api_routes(app)},
    }


def find_route(app: FastAPI, scope: dict):
    """(the route that matches path and method, the routes that match the path only)."""
    partial = []
    for route in app.router.routes:
        match, _ = route.matches(scope)
        if match == Match.FULL:
            return route, partial
        if match == Match.PARTIAL:
            partial.append(route)
    return None, partial


def usage(route: APIRoute) -> dict:
    """What a GET of a POST-only path answers: the action's usage, not an error."""
    entry = path_entry(route)
    entry.pop("methods", None)
    entry.pop("commands", None)
    return {"usage": {"method": "POST", "path": route.path, **entry}, "see": schema_link(route.path)}


# -- wiring -------------------------------------------------------------------------------------

class RefuseUnknownQuery:
    """ASGI middleware: a query name the matched route does not take is refused, never dropped.
    Plain ASGI rather than BaseHTTPMiddleware, which would wrap the MJPEG stream."""

    def __init__(self, app, api: FastAPI) -> None:
        self.app = app
        self.api = api

    async def __call__(self, scope, receive, send):
        if scope["type"] == "http" and scope.get("query_string"):
            route, _ = find_route(self.api, scope)
            if isinstance(route, APIRoute):
                known = [q["name"] for q in query_params(route)]
                unknown = [k for k in QueryParams(scope["query_string"]).keys() if k not in known]
                if unknown:
                    message = (f"{route.path} takes no query parameter {unknown[0]!r}"
                               if known else f"{route.path} takes no query")
                    response = error(400, "unknown_parameter", message, field=unknown[0],
                                     choices=known or None, see=schema_link(route.path))
                    await response(scope, receive, send)
                    return
        await self.app(scope, receive, send)


def install(app: FastAPI) -> None:
    """Give the app the one error body and the silence rules."""
    app.add_middleware(RefuseUnknownQuery, api=app)

    @app.exception_handler(StarletteHTTPException)
    async def http_error(request, exc):
        path, method = request.url.path, request.method
        if exc.status_code == 404:
            return error(404, "not_found", f"no such path: {method} {path}; GET /api lists them",
                         see="/api")
        if exc.status_code == 405:
            _, partial = find_route(app, request.scope)
            routes = [r for r in partial if isinstance(r, APIRoute)]
            allowed = sorted({m for r in routes for m in r.methods})
            if method == "GET" and routes and "POST" in allowed:
                return JSONResponse(usage(next(r for r in routes if "POST" in r.methods)))
            return error(405, "method_not_allowed", f"{path} takes {', '.join(allowed)}",
                         choices=allowed, see=schema_link(path))
        return error(exc.status_code, "http_error", str(exc.detail), see="/api")

    @app.exception_handler(RequestValidationError)
    async def invalid(request, exc):
        first = (exc.errors() or [{}])[0]
        loc = [str(x) for x in first.get("loc", ()) if x not in ("body", "query")]
        field = loc[-1] if loc else None
        kind = first.get("type", "")
        code = {"extra_forbidden": "unknown_field", "missing": "missing_field",
                "json_invalid": "invalid_json"}.get(kind, "invalid")
        message = {"unknown_field": f"the body takes no field {field!r}",
                   "missing_field": f"{field} is required",
                   "invalid_json": "the body is not JSON"}.get(
            code, f"{field}: {first.get('msg', 'invalid')}" if field else first.get("msg", "invalid"))
        choices = None
        ctx = first.get("ctx") or {}
        if "expected" in ctx:
            choices = [c.strip(" '") for c in str(ctx["expected"]).replace(" or ", ",").split(",")]
        return error(400, code, message, field=field, choices=choices,
                     see=schema_link(request.url.path))


def load_guide() -> str:
    with open(GUIDE_PATH, "r", encoding="utf-8") as handle:
        return handle.read()
