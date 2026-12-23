"""webd FastAPI application (architecture §5.3, §42, §54.5).

Wiring:
  * a :class:`ControldClient` keeps the UDS to controld alive and delivers
    telemetry + command responses;
  * a :class:`TelemetryHub` fans telemetry out to connected browser clients
    over WebSockets. Each client has its own bounded queue; a slow client is
    DROPPED rather than blocking anyone (§42.3 "control timing wins over
    browser video"). Because webd is a separate process from controld and
    controld's web server runs on a non-RT thread, browser load can never
    degrade the control loop or CAN feedback staleness (§54.5).
  * FastAPI routes: ``/`` (v3.2 HUD; its engineering numbers are the stats overlay),
    ``/api/state``, ``/api/health``,
    ``/api/command`` (POST), ``/ws`` (telemetry stream).

SAFETY: webd never opens can0 and never decides safety. It relays commands to
controld, whose validation gate (§42.2) is the sole authority.
"""
from __future__ import annotations

import asyncio
import os
import json
import time
import logging
import dataclasses
import queue
import threading
import uvicorn
from contextlib import asynccontextmanager

from common.control_trace import TraceUnavailable, request_trace
from dataclasses import dataclass, field
import uuid
from typing import Literal, Optional

from fastapi import FastAPI, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse, PlainTextResponse, Response, StreamingResponse
from pydantic import BaseModel, ConfigDict, Field

from . import agent_api
from .agent_api import error, schema_link
from .config import WebConfig, load_web_config
from .imu_state import ImuTraceReader
from .blackbox import BlackBoxWriter
from .controld_client import NO_ANSWER, NOT_CONNECTED, ControldClient
from .protocol import TELEMETRY_STALE_AFTER_S
from web.webd.hud import HUD_HTML
from .protocol import ResponseMessage, Telemetry, telemetry_to_json
from .video import VideoSource, mjpeg_frame
from .selection_client import request_main_camera, request_selection, request_snapshot, wait_for_snapshot


log = logging.getLogger("webd")


@dataclass
class ClientSession:
    """One connected browser client: its socket + a bounded telemetry queue."""

    ws: WebSocket
    q: "queue.Queue[str]" = field(default_factory=lambda: queue.Queue(maxsize=256))


class TelemetryHub:
    """Fans telemetry out to browser clients; drops slow clients (§42.3)."""

    def __init__(self) -> None:
        self._sessions: list[ClientSession] = []
        self._lock = threading.Lock()
        self.stopping = threading.Event()

    def add(self, ws: WebSocket) -> ClientSession:
        s = ClientSession(ws=ws)
        with self._lock:
            self._sessions.append(s)
        return s

    def remove(self, s: ClientSession) -> None:
        with self._lock:
            if s in self._sessions:
                self._sessions.remove(s)

    @property
    def client_count(self) -> int:
        with self._lock:
            return len(self._sessions)

    def on_telemetry(self, t: Telemetry) -> None:
        """Called on the controld-client reader thread. Non-blocking: a slow
        client's full queue causes its next frame to be dropped, never a
        block of the reader or the control path."""
        with self._lock:
            if not self._sessions:
                # No browser: nothing to serialise, decorate or queue. /api/state builds its own
                # copy from the client's latest frame when it is asked.
                return
        data = telemetry_to_json(t)
        decorate = getattr(self, "decorate", None)
        if decorate is not None:
            data = json.dumps(decorate(json.loads(data)))
        with self._lock:
            sessions = list(self._sessions)
        for s in sessions:
            try:
                s.q.put_nowait(data)
            except queue.Full:
                pass  # slow client: drop this frame (control wins, §42.3)

    async def serve(self, s: ClientSession, latest: Optional[Telemetry]) -> None:
        """Drain one client's queue until it disconnects."""
        try:
            if latest is not None:
                first = telemetry_to_json(latest)
                decorate = getattr(self, "decorate", None)
                await s.ws.send_text(json.dumps(decorate(json.loads(first))) if decorate else first)
            while not self.stopping.is_set():
                try:
                    data = await asyncio.to_thread(s.q.get, True, 0.1)
                except queue.Empty:
                    continue
                await s.ws.send_text(data)
        except (WebSocketDisconnect, RuntimeError):
            pass
        except Exception:
            pass
        finally:
            self.remove(s)
            try:
                await s.ws.close(code=1001)
            except (WebSocketDisconnect, RuntimeError):
                pass


class CommandRequest(BaseModel):
    # Every body is an action: a field it does not take is refused, never dropped (ADR-009 D4).
    model_config = ConfigDict(extra="forbid")
    command: str = Field(description="a command's name; the list is under commands")
    arg: str = Field("", description="its one argument, as text; see the command's arg")


class VideoStartRequest(BaseModel):
    """Optional start parameters; defaults come from the WebConfig (§53)."""

    model_config = ConfigDict(extra="forbid")
    width: Optional[int] = Field(None, description="preview width, pixels")
    height: Optional[int] = Field(None, description="preview height, pixels")
    fps: Optional[float] = Field(None, description="preview rate")


class SelectionRequest(BaseModel):
    """The page's selection by identity, relayed to perception."""

    model_config = ConfigDict(extra="forbid")
    type: Literal["select_target", "clear_target"]
    session_uuid: str = Field(description="perception_session_uuid from the state")
    track_uuid: Optional[str] = Field(None, description="tracks[].uuid; for select_target")
    request_id: Optional[str] = Field(None, description="any unique text, echoed in the reply")
    track_set_sequence_seen_by_ui: Optional[int] = Field(
        None, description="perception_track_set_sequence when the choice was made")


class CameraMainRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    role: Literal["wide", "detail"] = Field(description="the camera to put on the main display")


#: visiond's refusal reasons that are not "the station said no".
_RELAY_STATUS = {"SELECTION_UNAVAILABLE": 503, "INVALID_REQUEST": 400}


def _relay(reply: dict, field: Optional[str] = None) -> JSONResponse:
    """visiond's reply as it is when accepted; a refusal also carries the one error body, with
    visiond's own keys kept beside it for the page."""
    if reply.get("accepted"):
        return JSONResponse(reply)
    reason = str(reply.get("reason") or "REFUSED")
    return error(_RELAY_STATUS.get(reason, 409), reason.lower(),
                 str(reply.get("detail") or reason), field=field, beside=reply)


#: Roles the /api/video family accepts. Kept here, not imported from perception: webd also runs
#: on a host with no camera package, and a web daemon that cannot start because a sensor module
#: failed to import is a worse outage than a duplicated tuple of two strings.
INFERENCE_STALE_AFTER_S = 3.0   # three missed beats: a paused daemon must not look healthy
IMU_MERGE_INTERVAL_S = 0.5     # see decorate(); the HUD polls at 1 Hz anyway
STREAM_ROLES = ("wide", "detail")


_json_file_cache: dict = {}


def _read_json_cached(path: str):
    """Parse a small JSON file only when it changed. The stream manifest and the inference health
    file are rewritten about once a second and were parsed on every telemetry frame (15 Hz)."""
    st = os.stat(path)
    key = (st.st_mtime_ns, st.st_size, st.st_ino)
    hit = _json_file_cache.get(path)
    if hit is not None and hit[0] == key:
        return hit[1]
    with open(path, "r", encoding="utf-8") as handle:
        payload = json.loads(handle.read())
    _json_file_cache[path] = (key, payload)
    return payload


def _read_streams(manifest_path: str) -> tuple:
    """Read the named-stream manifest visiond publishes. Returns (streams, why_absent).

    ``({}, "…")`` separates three states the UI has to say apart: nothing configured, nothing
    published yet, and a file that exists but does not parse.
    """
    if not manifest_path:
        return {}, "no manifest configured (OTA_VISION_STREAM_MANIFEST is unset)"
    try:
        payload = _read_json_cached(manifest_path)
    except FileNotFoundError:
        return {}, f"no manifest published yet at {manifest_path}"
    except (OSError, ValueError) as exc:
        return {}, f"manifest at {manifest_path} is unreadable: {type(exc).__name__}: {exc}"
    streams = payload.get("streams") or {}
    unknown = sorted(set(streams) - set(STREAM_ROLES))
    if unknown:
        log.warning("stream manifest carries roles webd does not know: %s", ", ".join(unknown))
    return streams, ""


def _role_or_error(camera: Optional[str]) -> tuple:
    """No `camera` parameter means `wide`, so the pre-dual-stream HUD keeps working."""
    role = (camera or "wide").strip().lower()
    if role not in STREAM_ROLES:
        return None, (f"unknown camera {camera!r}; this station publishes "
                      + ", ".join(STREAM_ROLES))
    return role, ""


def create_app(client: ControldClient, config: WebConfig) -> FastAPI:
    """Build the FastAPI app around a live ControldClient."""
    hub = TelemetryHub()

    # Re-point the client's telemetry callback at the hub (so the dashboard
    # gets live frames). Kept off the control path: this only feeds browsers.
    # §80: the hub keeps the page fed; this keeps the evidence. Composed here rather than
    # inside the hub, because the hub's contract is "what the browser sees" and this is a
    # side effect on disk — and because the writer is absent unless a directory is named.
    # Both run on the client's reader thread, which is not the control loop: a hung disk
    # can stall the dashboard, and must never be able to stall the turret.
    blackbox = BlackBoxWriter(config.blackbox_dir)

    def on_telemetry(t: Telemetry) -> None:
        hub.on_telemetry(t)
        blackbox.observe(t)

    client.on_telemetry = on_telemetry

    # Separate low-priority video source (§42.3): its own path from the IMX500,
    # never through the control socket. Off until a client turns it on.
    video = VideoSource(
        enabled=config.video_enabled,
        orientation=config.video_orientation,
        white_balance=config.video_white_balance,
    )

    # One source per named stream. `wide` reuses the instance every existing route already talks
    # to, so a client that never mentions `camera` cannot tell the difference. A second source is
    # created the first time someone asks for that stream, and each keeps its own slot: two
    # viewers, two rates, one file read per stream.
    sources = {"wide": video}

    def source_for(role: str) -> VideoSource:
        if role not in sources:
            sources[role] = VideoSource(enabled=config.video_enabled,
                                        orientation=config.video_orientation,
                                        white_balance=config.video_white_balance)
        return sources[role]

    # Names the stream a page is pointed at. A redeploy restarts webd, and the new process starts a
    # source the old page's <img> was never connected to: comparing this, not waiting for an error
    # event the browser may never fire, is how a pane knows it must re-point (the PIP used to stay
    # frozen until the page was reloaded).
    boot = f"{os.getpid()}-{time.time_ns()}"

    def epoch_of(role: str) -> str:
        return f"{boot}:{source_for(role).starts}"

    # One reader for the process: it keeps the byte offset it has already consumed, so a new
    # instance per request would re-read the whole trace every time the dashboard polls.
    imu_reader = ImuTraceReader(path=config.imu_trace or "/nonexistent/imu.ndjson",
                                fresh_ms=int(config.imu_fresh_ms))

    @asynccontextmanager
    async def lifespan(app: FastAPI):  # noqa: ARG001
        client.start()
        yield
        # Release the camera on shutdown (blocking; keep it off the loop).
        hub.stopping.set()
        await asyncio.gather(asyncio.to_thread(video.stop), asyncio.to_thread(client.stop))

    # One description of the API: the index and schema below (ADR-009). FastAPI's generated
    # OpenAPI pages would be a second one that knows neither the commands nor the state.
    app = FastAPI(title=f"{config.title} webd", lifespan=lifespan,
                  openapi_url=None, docs_url=None, redoc_url=None)
    # Set BEFORE Uvicorn drains connections, not in the post-drain lifespan.
    app.state.begin_shutdown = hub.stopping.set
    agent_api.install(app)
    guide = agent_api.load_guide()   # read at start: a webd without its guide fails here, not later

    @app.get("/", response_class=HTMLResponse,
             summary="the operator's HUD for a browser; any other client gets five lines naming the "
                     "guide, the index and the schema")
    async def index(request: Request):
        # v3.2 s3: the operator view is the camera-dominant HUD. The old card page at
        # /dashboard was removed on 2026-10-03 (owner): its audited numbers are the HUD's stats
        # overlay (MENU > SETTINGS), and its developer commands remain on /api/command.
        if "text/html" not in request.headers.get("accept", ""):
            return PlainTextResponse(agent_api.ROOT_TEXT)
        return HTMLResponse(HUD_HTML)

    @app.get("/api/agent", summary="the guide for an AI agent: read it first (Markdown)")
    async def agent_guide():
        return PlainTextResponse(guide, media_type="text/markdown; charset=utf-8")

    @app.get("/llms.txt", summary="the same guide, where some agents look first")
    async def llms_txt():
        return PlainTextResponse(guide, media_type="text/markdown; charset=utf-8")

    @app.get("/api", summary="this index: every path, its methods, one line")
    async def api_index() -> dict:
        return agent_api.index(app)

    @app.get("/api/schema", summary="every path's query and body, every command, every state field")
    async def api_schema(path: Optional[str] = Query(
            None, description="a path from the index: returns only its part")):
        whole = agent_api.schema(app)
        if path is None:
            return whole
        if path not in whole["paths"]:
            return error(400, "unknown_path", f"no path {path!r} in the index", field="path",
                         choices=list(whole["paths"]), see="/api")
        return {"path": path, **whole["paths"][path]}

    def _stamped(t):
        """Attach webd's own view of how old this snapshot is, on a copy.

        The cached Telemetry object belongs to the client and is shared by every reader, so the age
        is written onto a replacement rather than onto the cached instance: mutating it would make
        the snapshot's age depend on who read it last, which is the class of bug that produces a page
        that looks fresh for exactly as long as nobody looks at it.
        """
        age_s = client.telemetry_age_s()
        age_ms = None if age_s is None else int(round(age_s * 1000.0))
        return dataclasses.replace(
            t,
            telemetry_age_ms=age_ms,
            telemetry_stale=bool(age_s is None or age_s > TELEMETRY_STALE_AFTER_S),
        )


    # One producer for everything controld cannot know: which camera holds which sensor (visiond's
    # manifest) and what the IMU trace is actually doing (the reader owns that file). The HUD is fed
    # by the /ws push, not by /api/state, so an overlay living only on the route is invisible to the
    # page -- which is exactly how a "fixed" IMU chip kept reading ABSENT while the wire said 216 Hz.
    # Both consumers call this one function; the second half of the fix is that there is no second copy.
    #
    # The trace reader tails a file, so at telemetry rate that read is cached briefly. The interval is
    # a module constant with a reason, not a magic number in a function body: the freshness the
    # operator sees is dominated by the HUD's own one-second poll, so half a second of cache is
    # invisible, while an uncached read would tail a 200 Hz file thirty times a second.
    imu_cache = {"at": 0.0, "reading": {}}

    def decorate(payload: dict) -> dict:
        now = time.monotonic()
        if now - imu_cache["at"] >= IMU_MERGE_INTERVAL_S:
            imu_cache["at"] = now
            imu_cache["reading"] = imu_reader.read_once()
        streams, absent = _read_streams(config.stream_manifest)
        wide = streams.get("wide") or {}
        if wide.get("camera_id"):
            payload["camera_id"] = wide["camera_id"]
            payload["camera_identity_source"] = wide.get("identity_source") or ""
        payload["video_streams"] = [
            {"role": role, "camera_id": entry.get("camera_id"),
             "identity_source": entry.get("identity_source"),
             "durable": entry.get("durable"), "delivered_fps": entry.get("delivered_fps"),
             "dropped": entry.get("dropped"), "width": entry.get("width"),
             "height": entry.get("height"),
             "running": bool(sources.get(role) and sources[role].is_running())}
            for role, entry in sorted(streams.items())]
        if absent:
            payload["video_streams_error"] = absent
        # controld's §20 imu block stays the base (it is the control-side claim); what the trace shows
        # is layered on top, because the reader can see samples controld's snapshot does not carry.
        # Beside the manifest, as visiond writes it; neither set means no file to read (not "/...").
        manifest = str(config.stream_manifest or "")
        path = (os.environ.get("OTA_INFERENCE_HEALTH", "").strip()
                or (os.path.join(os.path.dirname(manifest), "inference_health.json")
                    if manifest else ""))
        if not path:
            payload["inference"] = {"present": False,
                                    "reason": "no health file configured (OTA_INFERENCE_HEALTH and "
                                              "OTA_VISION_STREAM_MANIFEST are unset)"}
        else:
            try:
                health = dict(_read_json_cached(path))
                age_ms = (time.time_ns() - int(health.get("updated_ns") or 0)) / 1e6
                health["present"] = True
                health["age_ms"] = round(age_ms, 1)
                health["fresh"] = age_ms < INFERENCE_STALE_AFTER_S * 1000.0
                payload["inference"] = health
            except (OSError, ValueError):
                payload["inference"] = {"present": False,
                                        "reason": f"no health file at {path}"}
        # The dashboard's CONNECTED chip claims `system.connected`, and the ledger maps that claim to
        # `controld_connected` -- which until now lived only in /api/health, so the page read a key the
        # snapshot never carried and the chip was red forever. Publish it beside everything else the
        # page reads, from the same `client.connected()` the health endpoint uses.
        payload["controld_connected"] = bool(client.connected())
        imu = dict(payload.get("imu") or {})
        imu.update(imu_cache["reading"])
        payload["imu"] = imu
        return payload

    hub.decorate = decorate          # the /ws fan-out asks the same function

    @app.get("/api/state", summary="the station's state now: mode, pose, targets, faults, last "
                                   "command's verdict (about 16 KB; ?fields= reads a part)")
    async def state(fields: Optional[str] = Query(
            None, description="comma-separated field names: only those, plus telemetry_age_ms, "
                              "telemetry_stale and controld_connected")) -> JSONResponse:
        t = client.latest_telemetry()
        if t is None:
            return error(503, "no_telemetry", "no state from the controller yet", see="/api/health")
        payload = {"type": "telemetry", "controld_connected": client.connected(),
                   **json.loads(telemetry_to_json(_stamped(t)))}
        decorate(payload)
        if fields is not None:
            names = [n.strip() for n in fields.split(",") if n.strip()]
            unknown = [n for n in names if n not in payload]
            if unknown:
                return error(400, "unknown_field", f"the state has no field {unknown[0]!r}",
                             field=unknown[0], see=schema_link("/api/state"))
            keep = list(agent_api.STATE_ALWAYS) + [n for n in names if n not in agent_api.STATE_ALWAYS]
            payload = {n: payload[n] for n in keep if n in payload}
        return JSONResponse(payload)

    @app.get("/api/health", summary="whether webd hears the controller, and how old its newest "
                                    "state is")
    async def health() -> dict:
        return {
            "ok": True,
            "controld_connected": client.connected(),
            # Non-zero here means controld is publishing and webd is refusing what it hears. It
            # belongs beside `controld_connected` rather than somewhere clever, because the pair
            # is the whole diagnosis: connected but refusing frames looks identical to disconnected
            # from the dashboard, and is a different emergency.
            "telemetry_age_ms": (lambda a: None if a is None else int(round(a * 1000.0)))(
                client.telemetry_age_s()),
            "malformed_frames": getattr(client, "malformed_frames", 0),
            "browser_clients": hub.client_count,
        }

    def selection_socket() -> str:
        return os.environ.get('OTA_SELECTION_SOCKET', '/tmp/ota-selection.sock')

    async def wait_for_ack(name: str, seq_before: Optional[int], wait_s: float) -> Optional[dict]:
        """controld's verdict for `name`, from the telemetry (cmd_ack_*), once its sequence moves
        past `seq_before`; None if none comes in `wait_s`."""
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            t = client.latest_telemetry()
            if (t is not None and t.cmd_ack_command == name and t.cmd_ack_seq
                    and t.cmd_ack_seq != seq_before):
                return {"accepted": t.cmd_ack_accepted == 1, "reason": t.cmd_ack_reason,
                        "controller_state": t.cmd_ack_controller_state,
                        "safety_state": t.cmd_ack_safety_state, "seq": t.cmd_ack_seq}
            await asyncio.sleep(0.02)
        return None

    async def select_by_label(name: str, arg: str, t: Telemetry) -> JSONResponse:
        """select_target / clear_target where perception owns the selection: find the label in the
        newest track list and relay the identity selection, as the page does (ADR-009 D6)."""
        body = {"type": name, "session_uuid": t.perception_session_uuid,
                "request_id": str(uuid.uuid4())}
        if name == "clear_target":
            if arg:
                return error(400, "invalid", "clear_target takes no argument", field="arg",
                             see=schema_link("/api/command"))
        else:
            if not arg.isdigit():
                return error(400, "invalid", "select_target needs the label number (tracks[]."
                             "display_index)", field="arg", see=schema_link("/api/command"))
            track = next((tr for tr in t.tracks if str(tr.get("display_index")) == arg.lstrip("0")),
                         None)
            if track is None:
                return error(409, "refused", f"no track labelled {arg} in the newest track list",
                             field="arg", see=schema_link("/api/state"),
                             beside={"command": name, "ok": False, "verdict": "rejected"})
            body["track_uuid"] = track.get("uuid")
            body["track_set_sequence_seen_by_ui"] = t.perception_track_set_sequence
        reply = await asyncio.to_thread(request_selection, selection_socket(), body)
        result = {"command": name, "ok": bool(reply.get("accepted")),
                  "verdict": "submitted" if reply.get("accepted") else "rejected",
                  "via": "/api/selection", "selection": reply}
        if reply.get("accepted"):
            return JSONResponse(result)
        reason = str(reply.get("reason") or "REFUSED")
        return error(_RELAY_STATUS.get(reason, 409), "refused" if reason not in _RELAY_STATUS
                     else reason.lower(), str(reply.get("detail") or reason),
                     see=schema_link("/api/command"), beside=result)

    @app.post("/api/command", summary="send the station a command; the list is in the schema",
              description=agent_api.COMMAND_REPLY,
              openapi_extra={"example": {"command": "set_mode", "arg": "AUTO_ROAM"}})
    async def command(req: CommandRequest, wait: float = Query(
            0.0, ge=0.0, le=5.0, description="seconds, up to 5: hold the reply until controld's "
                                             "verdict")) -> JSONResponse:
        name = req.command
        if name not in agent_api.COMMAND_NAMES:
            return error(400, "unknown_command", f"no command {name!r}", field="command",
                         see=schema_link("/api/command"))
        t = client.latest_telemetry()
        if name in ("select_target", "clear_target") and t is not None and t.perception_native:
            return await select_by_label(name, req.arg, t)
        seq_before = t.cmd_ack_seq if t is not None else None
        resp = await asyncio.to_thread(client.send_command, name, req.arg)
        body = {"command": resp.command, "ok": resp.ok, "verdict": resp.verdict}
        see = schema_link("/api/command")
        if not resp.ok:
            if resp.error == NOT_CONNECTED:
                return error(503, "unavailable", resp.error, see="/api/health", beside=body)
            if resp.error == NO_ANSWER and resp.verdict is None:
                return error(504, "no_answer", "controld did not answer within 2 s; the command may "
                             "or may not have run: read the state", see="/api/state", beside=body)
            return error(409, "refused", resp.error or "refused", see=see, beside=body)
        if wait <= 0:
            body["ack"] = None
            body["ack_in"] = "cmd_ack_* in GET /api/state, or send with ?wait=2"
            return JSONResponse(body)
        ack = await wait_for_ack(name, seq_before, wait)
        body["ack"] = ack
        if ack is None:
            body["ack_note"] = (f"no verdict from controld within {wait:g} s; some commands report "
                                "none: read the state")
            return JSONResponse(body)
        if not ack["accepted"]:
            body.update(ok=False, verdict="rejected")
            return error(409, "refused", ack["reason"] or "refused", see=see, beside=body)
        return JSONResponse(body)

    @app.post("/api/selection", summary="choose or drop a target by identity (the page's way; "
                                        "select_target on /api/command is simpler)",
              description="visiond's reply: 200 {accepted:true, ...}; a refusal is 409 (400 for a "
                          "bad request, 503 when perception is unreachable) with reason and detail",
              openapi_extra={"example": {"type": "select_target", "session_uuid": "<from the state>",
                                         "track_uuid": "<tracks[].uuid>"}})
    async def selection(req: SelectionRequest) -> JSONResponse:
        reply = await asyncio.to_thread(request_selection, selection_socket(),
                                        req.model_dump(exclude_none=True))
        return _relay(reply)

    @app.post("/api/camera/main", summary="put the wide or the detail camera on the main display, "
                                          "which is also the camera the detector sees through",
              description="visiond's reply: 200 {accepted:true, main_camera:{role, ...}}; a "
                          "refusal is 409 with reason and detail",
              openapi_extra={"example": {"role": "detail"}})
    async def camera_main(req: CameraMainRequest) -> JSONResponse:
        """Put a camera on the main display -- which is also the one camera the Hailo sees.

        A station state, not a page layout (owner, 2026-10-02: only the main display is inferred),
        so visiond holds it and every page draws its panes from the published answer rather than
        from what this request asked for.
        """
        reply = await asyncio.to_thread(request_main_camera, selection_socket(), req.role)
        return _relay(reply, field="role")

    @app.get("/api/payload_profiles", summary="the stored payload profiles' names, for "
                                              "select_payload_profile",
             description="{dir, profiles, error}: `error` is '' when the listing worked, else why "
                         "it is empty")
    async def payload_profiles() -> dict:
        """The stored profile NAMES, for the dashboard's picker (§28.5).

        Names only, and a courtesy: controld re-validates every
        `select_payload_profile` and answers with a reason when a name has no
        file (§31.3), so a stale or mis-pathed listing here is visible, not
        dangerous. `dir` is echoed because the commonest failure is webd and
        controld running from different working directories — the operator has
        to be able to compare it against turret.yaml's payload.profile_dir.
        """
        directory = config.payload_profile_dir
        try:
            names = sorted(
                os.path.splitext(f)[0] for f in os.listdir(directory)
                if f.endswith((".yaml", ".yml")) and not f.startswith("."))
            error = "" if names else (
                f"no profile files in {os.path.abspath(directory)} — check "
                "that this matches payload.profile_dir in config/turret.yaml")
        except OSError as e:
            names, error = [], f"cannot read {os.path.abspath(directory)}: {e.strerror}"
        return {"dir": os.path.abspath(directory), "profiles": names,
                "error": error}

    @app.get("/api/control_trace", summary="the controller's last ~20 s, cycle by cycle, for an "
                                           "incident")
    async def control_trace() -> JSONResponse:
        """controld's per-cycle ring, handed to the browser as-is.

        The ring is the only witness the station has of a per-cycle fault, and it
        wraps in about twenty seconds -- which is exactly the window an operator
        is inside while deciding what to do. Until now the only way to read it was
        a shell on the station (``tools/pull_control_trace.py``); both readers now
        share ``common/control_trace.py`` so the frame-size floor and the
        "skip telemetry until the frame that says so" rule cannot drift apart.

        503 rather than an empty window when the trace cannot be read: "no
        anomalies in the ring" and "the ring was unreadable" have to stay two
        different sentences during an incident.
        """
        try:
            frame = await asyncio.to_thread(request_trace, config.socket_path)
        except TraceUnavailable as exc:
            return error(503, "unavailable", str(exc), see="/api/health")
        return JSONResponse(frame)

    # -- video preview (separate low-priority path, §42.3) ------------------

    camera_query = Query(None, description="wide or detail; default wide")

    def bad_camera(problem: str) -> JSONResponse:
        return error(400, "invalid", problem, field="camera", choices=list(STREAM_ROLES))

    @app.get("/api/video/state", summary="one camera's preview stream: running, its rates",
             description="`error` in this reply is the preview's own last error, '' when none")
    async def video_state(camera: Optional[str] = camera_query):
        role, problem = _role_or_error(camera)
        if problem:
            return bad_camera(problem)
        streams, absent = _read_streams(config.stream_manifest)
        entry = streams.get(role) or {}
        return {**source_for(role).state().to_dict(), "role": role,
                "published": bool(entry), "published_reason": absent,
                "delivered_fps": entry.get("delivered_fps"),
                "camera_id": entry.get("camera_id"), "epoch": epoch_of(role)}

    @app.post("/api/video/start", summary="start one camera's preview stream (the body is "
                                          "optional)",
              openapi_extra={"example": {}})
    async def video_start(camera: Optional[str] = camera_query,
                          req: Optional[VideoStartRequest] = None) -> JSONResponse:
        # Body is optional: a bare POST (no JSON body) starts with the defaults.
        req = req or VideoStartRequest()
        role, problem = _role_or_error(camera)
        if problem:
            return bad_camera(problem)
        streams, absent = _read_streams(config.stream_manifest)
        entry = streams.get(role)
        if not entry and role != "wide":
            # "Not published" is not "start anyway": guessing a filename is how a UI ends up
            # showing one camera twice and calling it two streams.
            why = absent or "visiond published no entry for it"
            return error(409, "not_published", f"no {role} stream published ({why})",
                         field="camera", beside={"ok": False, "role": role})
        # `wide` with no manifest keeps the pre-(b) behaviour (the OTA_VISION_FRAME_TAP file, or
        # webd's own camera): the old HUD and the old deployments must keep working, and the
        # response says which path it took rather than quietly looking like a named stream.
        legacy_fallback = "" if entry else f"no manifest entry ({absent}); served the legacy path"
        width = req.width or config.video_width
        height = req.height or config.video_height
        fps = req.fps if req.fps and req.fps > 0 else float(config.video_fps)
        # Camera open is blocking — keep it off the event loop.
        st = await asyncio.to_thread(
            source_for(role).start, width, height, fps, config.video_quality,
            str((entry or {}).get("path") or ""), role)
        reply = {"ok": st.running, "role": role,
                 "camera_id": (entry or {}).get("camera_id") or "",
                 "manifest_fallback": legacy_fallback, "epoch": epoch_of(role), **st.to_dict()}
        if not st.running:
            return error(503, "not_running", st.error or f"the {role} preview did not start",
                         see="/api/video/state", beside=reply)
        return JSONResponse(reply)

    @app.post("/api/video/stop", summary="stop one camera's preview stream")
    async def video_stop(camera: Optional[str] = camera_query) -> JSONResponse:
        role, problem = _role_or_error(camera)
        if problem:
            return bad_camera(problem)
        st = await asyncio.to_thread(source_for(role).stop)
        return JSONResponse({"ok": True, **st.to_dict()})

    @app.get("/api/video/snapshot", summary="one full-size JPEG from a camera (wide 1920x1080, "
                                            "detail 1280x720)",
             description="image/jpeg; the frame's identity is in the X-OTA-Snapshot header")
    async def video_snapshot(camera: Optional[str] = camera_query, timeout_s: float = Query(
            3.0, description="seconds to wait for the frame, 0.2-10")):
        """One full-resolution frame of a camera, for measurements (ADR-006): wide 1920x1080, detail
        1280x720, the same capture and field of view as the preview and the detector. The live preview
        stays the small leg; this asks visiond for the next full frame once (one copy, one encode off
        the camera thread). The frame's identity is in the X-OTA-Snapshot header."""
        role, problem = _role_or_error(camera)
        if problem:
            return bad_camera(problem)
        reply = await asyncio.to_thread(request_snapshot, selection_socket(), role)
        if not reply.get("accepted"):
            return _relay(reply, field="camera")
        wait = min(max(float(timeout_s), 0.2), 10.0)
        jpeg, meta = await asyncio.to_thread(wait_for_snapshot, reply["path"], reply["request"], wait)
        if jpeg is None:
            return error(504, "timeout", f"no {role} snapshot within {wait:g} s", beside=reply)
        return Response(content=jpeg, media_type="image/jpeg",
                        headers={"X-OTA-Snapshot": json.dumps(meta, separators=(",", ":")),
                                 "Cache-Control": "no-store"})

    @app.get("/api/video", summary="one camera's preview as an MJPEG stream, while it runs "
                                   "(POST /api/video/start)")
    async def video_stream(limit: Optional[int] = Query(None, description="stop after this many "
                                                                          "frames"),
                           camera: Optional[str] = camera_query,
                           t: Optional[str] = Query(None, description="ignored: lets a page "
                                                                      "defeat its image cache")):
        """MJPEG stream (multipart/x-mixed-replace). Only while the video is on;
        every client re-sends a frame only when it changes, so N viewers share
        one capture. ``?limit=N`` caps the number of frames (production safety
        valve; also makes the stream bounded for tests)."""
        role, problem = _role_or_error(camera)
        if problem:
            return bad_camera(problem)
        source = source_for(role)
        if not source.is_running():
            return error(409, "not_running", f"{role} video not running; POST "
                         f"/api/video/start?camera={role} first", see="/api/video/state")

        async def gen():
            last_seq = -1
            sent = 0
            stale_s = 0.0
            while limit is None or sent < limit:
                # End the stream when the source is switched off (or dies). Without
                # this an open <img> keeps the connection — and therefore uvicorn's
                # graceful shutdown — alive indefinitely: `systemctl stop turret-web`
                # would then sit in "Waiting for connections to close" and never run
                # the lifespan shutdown that releases the IMX500, so a browser left
                # open could hold the camera away from visiond until TimeoutStopSec
                # SIGKILLs us.
                if hub.stopping.is_set() or not source.is_running():
                    break
                jpeg, seq, _ts = source.latest()
                if seq != last_seq and jpeg:
                    last_seq = seq
                    sent += 1
                    stale_s = 0.0
                    yield mjpeg_frame(jpeg)
                else:
                    await asyncio.sleep(0.02)
                    stale_s += 0.02
                    if stale_s > 10.0:
                        break        # capture stalled: let the client reconnect

        return StreamingResponse(
            gen(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store"},
        )

    @app.websocket("/ws", name="ws")
    async def ws_endpoint(ws: WebSocket) -> None:
        await ws.accept()
        session = hub.add(ws)
        await hub.serve(session, client.latest_telemetry())

    return app


class WebdServer(uvicorn.Server):
    async def shutdown(self, sockets=None):
        self.config.app.state.begin_shutdown()
        # A client that stopped reading can be blocked inside ASGI send(),
        # before the generator gets to observe the stop flag. Close only the
        # MJPEG transports so Uvicorn delivers disconnect and cancels the send.
        for connection in list(self.server_state.connections):
            scope = getattr(connection, "scope", {})
            if scope.get("type") == "http" and scope.get("path") == "/api/video":
                # close() itself waits for a blocked output buffer to drain.
                connection.transport.abort()
        await super().shutdown(sockets=sockets)


class WebdApp:
    """Lifecycle wrapper: config + client + app (+ optional uvicorn server)."""

    def __init__(self, config: Optional[WebConfig] = None) -> None:
        self.config = config or load_web_config()
        self.client = ControldClient(self.config.socket_path)
        self.app = create_app(self.client, self.config)
        self._server = None

    def run(self) -> int:
        """Run uvicorn in-process (blocking). Used by the daemon entry point."""
        config = uvicorn.Config(
            self.app,
            host=self.config.host,
            port=self.config.port,
            log_level="info",
            # Reserve up to 3 seconds for source cleanup inside the launcher's
            # 5-second window. WebdServer ends streams before connection drain.
            timeout_graceful_shutdown=0.75,
        )
        self._server = WebdServer(config)
        self._server.run()
        return 0


def create_webd_app() -> FastAPI:
    """Factory for the external uvicorn CLI:
    ``uvicorn web.webd.app:create_webd_app --factory``.

    Builds a fresh WebdApp (config from env, §53) and returns its FastAPI app.
    The ControldClient is started by the app's lifespan, so the same app object
    works for both the in-process and external-server paths.
    """
    return WebdApp().app


def main() -> int:
    """Entry point: ``python -m web.webd.app``."""
    WebdApp().run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
