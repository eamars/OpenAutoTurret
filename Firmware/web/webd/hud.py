"""The v3.2 Apache-HUD operator page.

`docs/archive/implemented/design/open_auto_turret_v3_2_apache_hud_ui_revision.md` governs presentation and overrides the v3
dashboard, whose engineering cards are the exact "header plus cards" layout §3 forbids. The
engineering numbers moved into the stats overlay, off by default and turned on from
MENU > SETTINGS; the old `/dashboard` page was removed on 2026-10-03 (owner), and `/api/*` is
untouched, so nothing downstream changes.

Two decisions worth their weight, both recorded in code rather than in chat:

**The video is `contain`, not `cover`.** Cover fills the viewport by cropping, and the one thing
this station's operator has to be able to judge is whether a target is about to LEAVE THE FRAME -
the acceptance margin for the lead requirement. Cropping would hide the true frame edge and show a
boundary that is not the camera's. So the whole frame is always visible and the letterbox bars are
the cost, taken deliberately.

The optical-axis marker uses the camera principal point. With virtual bore alignment
enabled, the main reticle sits on the controller's projected bore sight. Only in calibration
(MENU > CALIBRATION open) is it amber and labelled with its working distance, with the camera
centre as a small separate marker; leaving calibration puts back what it changed (hudCalibrationExit).
The requested measurement point is a white diamond. No bore range is measured here.
"""
from __future__ import annotations

from .agent_api import HEAD_LINKS, NOSCRIPT
from .direction_contract import DIRECTION_JS

# ---------------------------------------------------------------------------
# Pure geometry, kept in one string so a test can execute THESE BYTES under node
# and compare them against an independent Python computation. The page and the
# test cannot drift apart, because the test does not reimplement this.
# ---------------------------------------------------------------------------
HUD_GEOMETRY_JS = DIRECTION_JS + r"""
// Contain-fit layout of a natural-size image inside a viewport: scale down to fit,
// centre the remainder. Returns the scale and the top-left corner of the image
// inside the viewport, in CSS pixels.
function hudLayout(vw, vh, iw, ih) {
  if (!(vw > 0) || !(vh > 0) || !(iw > 0) || !(ih > 0)) {
    return { ok: false, s: 0, ox: 0, oy: 0, w: 0, h: 0 };
  }
  const s = Math.min(vw / iw, vh / ih);
  const w = iw * s, h = ih * s;
  return { ok: true, s: s, ox: (vw - w) / 2, oy: (vh - h) / 2, w: w, h: h };
}

// Map a normalised image coordinate (u, v share the detector's own frame, so they
// are resolution-independent) to CSS pixels in the viewport. Values outside [0,1]
// are returned unsaturated: the caller decides whether that is an off-screen cue
// or a frame-exit warning, and clamping here would hide both.
function hudProject(u, v, lay) {
  if (!lay || !lay.ok) return { ok: false, x: 0, y: 0 };
  // Every published coordinate is in the wide camera's frame (perception/detection/view.py). With
  // the detail camera on the main display, the picture is a centred window `k` times smaller, so
  // the same point sits k times further from the centre of what the operator sees.
  const k = (lay.k > 1) ? lay.k : 1;
  const uu = 0.5 + (u - 0.5) * k, vv = 0.5 + (v - 0.5) * k;
  return { ok: true, x: lay.ox + uu * lay.w, y: lay.oy + vv * lay.h };
}

// The inverse of hudProject: a viewport point (CSS px) as a normalised point of the wide frame, the
// frame every published coordinate is in -- so a tap on the detail picture lands in it too (ADR-006).
// ok is false for a point outside the picture (on a letterbox bar).
function hudUnproject(x, y, lay) {
  if (!lay || !lay.ok || !(lay.w > 0) || !(lay.h > 0)) return { ok: false, u: 0, v: 0 };
  const k = (lay.k > 1) ? lay.k : 1;
  const uu = (x - lay.ox) / lay.w, vv = (y - lay.oy) / lay.h;
  return { ok: uu >= 0 && uu <= 1 && vv >= 0 && vv <= 1, u: 0.5 + (uu - 0.5) / k, v: 0.5 + (vv - 0.5) / k };
}

// Which camera is on the main display, from the station rather than from this page: only that one
// is inferred (owner, 2026-10-02), so every page and every reload must agree. An absent or stale
// inference report means "assume wide" -- every boot starts there.
function hudMainView(t) {
  const inf = (t && typeof t.inference === "object" && t.inference) ? t.inference : null;
  const mc = (inf && inf.present !== false && inf.fresh !== false && inf.main_camera &&
              typeof inf.main_camera === "object") ? inf.main_camera : null;
  const main = (mc && mc.role === "detail") ? "detail" : "wide";
  const view = (mc && mc.views && mc.views.detail) || null;
  const k = (main === "detail" && view && Number(view.scale) > 1) ? Number(view.scale) : 1;
  const available = (mc && Array.isArray(mc.available)) ? mc.available : ["wide"];
  return { main: main, pip: main === "wide" ? "detail" : "wide", k: k,
           canSwap: available.indexOf("detail") >= 0,
           generation: (mc && typeof mc.generation === "number") ? mc.generation : undefined,
           boot: (mc && mc.boot) || "" };
}

// Whether a published main-display report is news to this page. A swap's reply arrives before the
// next health beat, so a report older than it must not flip the panes back for a second; but
// generations count within one visiond, so a restarted one (new boot) is always accepted -- a page
// that saw generation 4 used to ignore the new process's generation 0.
function hudAcceptMainView(seen, view) {
  const sameBoot = !view.boot || view.boot === seen.boot;
  const generation = (typeof view.generation === "number") ? view.generation : null;
  if (sameBoot && generation !== null && generation < seen.generation) return null;
  return { boot: view.boot || seen.boot,
           generation: generation !== null ? generation : (sameBoot ? seen.generation : -1) };
}

// The field of view of the picture on the main display: the wide camera's, or the detail window's
// (a centred window k times smaller in the image plane, so tan(half-angle) shrinks by k).
function hudViewFov(fovDeg, k) {
  if (!(fovDeg > 0) || !(k > 1)) return fovDeg;
  return 2 * Math.atan(Math.tan(fovDeg * Math.PI / 360) / k) * 180 / Math.PI;
}

// One rule for both panes, so the PIP can never again recover differently from the main picture.
// `pane` remembers the stream it was pointed at (`epoch`) and when it last tried; `state` is
// /api/video/state for the pane's role. A stopped source is started; a source that restarted under
// the pane (a redeploy restarts webd, and its new stream is not the one the old <img> was reading,
// whether or not the browser ever fired an error) is re-pointed. Attempts are spaced, so a refusal
// cannot become a request storm.
function hudPaneStep(pane, state, nowMs) {
  if (!state || typeof state !== "object") return "none";
  const due = !(pane.lastAttemptMs > 0) || nowMs - pane.lastAttemptMs >= 1500;
  if (state.running === false) return due ? "start" : "wait";
  if (state.running === true && state.epoch && state.epoch !== pane.epoch) return "point";
  return "none";
}

// Where the optical axis lands, in the same normalised units. This comes from the
// camera's measured principal point, NOT from 0.5 and NOT from the target.
function hudAxisNorm(intr) {
  if (!intr || !(intr.width > 0) || !(intr.height > 0) ||
      !(intr.cx >= 0) || !(intr.cy >= 0)) {
    return null;
  }
  return { u: intr.cx / intr.width, v: intr.cy / intr.height };
}

/**
 * The reticle's cant (roll) reference line, as geometry rather than as four hand-placed strokes.
 *
 * There is ONE line: the parametric point centre + k*(ux, uy). Two visible halves are the samples
 * outside the central box, which is why the middle is missing and why the two halves cannot drift out
 * of line with each other -- they are the same expression evaluated at two intervals. Rotating by
 * `deg` in screen space: 0 = horizontal, positive = clockwise.
 *
 * Returns [darkUnderStroke, greenLine] so the caller decides the order (dark first, always).
 */
function hudReticleCantSvg(cx, cy, reach, inner, deg, colors) {
  const rad = (Number.isFinite(deg) ? deg : 0) * Math.PI / 180;
  const ux = Math.cos(rad), uy = Math.sin(rad);
  const seg = (from, to) =>
    '<line x1="' + (cx + ux * from) + '" y1="' + (cy + uy * from) + '" x2="' +
    (cx + ux * to) + '" y2="' + (cy + uy * to) + '"/>';
  const halves = seg(-reach, -inner) + seg(inner, reach);
  return [halves.replace(/\/>/g, ' stroke="' + colors.stroke + '" stroke-width="3.6"/>'),
          halves.replace(/\/>/g, ' stroke="' + colors.line + '" stroke-width="2"/>')];
}

// Controller-owned projection; the browser never reconstructs mounting geometry. Each camera has its
// own offset from the bore, so the mark is the one for the camera on the main display ("wide" or
// "detail", hudMainView), already in the wide frame both pictures are drawn in.
function hudBoreMark(t, stale, main) {
  const a = t && t.alignment;
  const m = a && a[main === "detail" ? "detail" : "wide"];
  if (stale || !a || !m || a.mode !== "manual_depth" || m.valid !== true ||
      a.range_source !== "manual" || a.range_measured !== false ||
      !Number.isFinite(a.assumed_depth_m) || a.assumed_depth_m <= 0 ||
      !Number.isFinite(m.x_norm) || !Number.isFinite(m.y_norm) ||
      m.x_norm < 0 || m.x_norm > 1 || m.y_norm < 0 || m.y_norm > 1) return null;
  // ADR-006 D5: the working distance the mark is drawn for (infinity is published as 1e6 m).
  return { u: m.x_norm, v: m.y_norm, label: "RANGE " + hudBoreZeroName(a.assumed_depth_m) };
}

// The reticle: where the tracker centres a target -- the bore point with BORE ON, else the optical
// axis. Calibration's aids belong to calibration (owner, 2026-10-25: "I can still see the RANGE 11 m
// marker outside of the calibration mode"): with MENU › CALIBRATION open the bore point is the amber
// bore mark, captioned with its working distance, the optical axis a small circle beside it; outside,
// the same point is the plain green reticle. A bore that cannot be drawn says so in either.
function hudReticle(t, stale, main, calibrating) {
  const bore = hudBoreMark(t, stale, main);
  const axis = hudAxisNorm(t && t.camera_intrinsics) || { u: 0.5, v: 0.5 };
  const aids = !!bore && !!calibrating;
  return { u: bore ? bore.u : axis.u, v: bore ? bore.v : axis.v, amber: aids, axis: aids ? axis : null,
           label: aids ? bore.label : null,
           warning: !bore && t && t.alignment && t.alignment.mode === "manual_depth" ? "BORE ALIGNMENT UNAVAILABLE" : null };
}

function hudMeasurementPointSvg(t, lay, stale, C) {
  if (stale || !t || t.target_aim_valid !== true ||
      !Number.isFinite(t.target_aim_x_norm) || !Number.isFinite(t.target_aim_y_norm) ||
      t.target_aim_x_norm < 0 || t.target_aim_x_norm > 1 ||
      t.target_aim_y_norm < 0 || t.target_aim_y_norm > 1) return "";
  const p = hudProject(t.target_aim_x_norm, t.target_aim_y_norm, lay);
  if (!p.ok) return "";
  // §8's point: the measured position needs no caption -- the green reticle *is* the caption. What
  // still earns words is the two exceptions: "this point is not a box measurement" (ANCHOR) and
  // "the box is off the edge" (CLIPPED, a degraded condition, therefore amber and not green).
  const parts = ['<g class="measurement-point"><path d="M ' + p.x + ' ' + (p.y-5) + ' L ' +
    (p.x+5) + ' ' + p.y + ' L ' + p.x + ' ' + (p.y+5) + ' L ' + (p.x-5) + ' ' + p.y +
    ' Z" fill="none" stroke="#edf2eb" stroke-width="1.5" stroke-linejoin="round"/>'];
  if (t.target_aim_source !== "box_fraction") {
    parts.push('<text x="' + (p.x+9) + '" y="' + (p.y-9) + '" class="lbl" fill="' + C.text +
               '">ANCHOR</text>');
  }
  if (t.target_aim_box_clipped) {
    parts.push('<text x="' + (p.x+9) + '" y="' + (p.y+12) + '" class="lbl" fill="' + C.amber +
               '" font-weight="500">CLIPPED</text>');
  }
  return parts.join("") + '</g>';
}


// --- §21 state deltas and §22 safety presentation -----------------------------
//
// Both builders return data. What the operator sees is derived from it, so "what does the HUD say when
// the station is coasting" is a question with an answer that a test can check without a browser - and
// this is a page whose claims about state have already been wrong once this session for lack of exactly
// that separation.

function hudStateLabel(o) {
  // §21's five states, mapped from what the daemon publishes rather than from the raw phase string.
  // `jogging` is manual_lease_active: a published fact, so "MANUAL / JOG" is read off the station and
  // not inferred from motion that might be a roam or a homing remnant.
  o = o || {};
  const mode = String(o.mode || "").toUpperCase();
  const phase = String(o.phase || "").toUpperCase();
  const auto = mode === "AUTO_TRACK";
  const roam = mode === "AUTO_ROAM";
  const surv = mode === "SURVEILLANCE";
  // The station is Homed or Shutdown (owner ruling 2026-10-03), and a boot is Shutdown: the phase is
  // controld's "idle", and the line says what starts it.
  // A homing that failed without a hazard is no fault (owner, 2026-10-25): it retried, backed off its
  // stop, and holds there unhomed with the pitch held. "SHUTDOWN · MOTORS OFF" would be untrue.
  const homingFailure = String(o.homing_failure || "").trim();
  if (o.supervisory === "idle" && homingFailure)
    return { line1: "HOMING FAILED", line2: "HOLDING · MENU › HOME TO RETRY", named: true };
  if (o.supervisory === "idle") return { line1: "SHUTDOWN", line2: "MOTORS OFF · MENU › HOME", named: true };
  if (o.supervisory === "homing" && Number(o.homing_attempt) > 1)
    return { line1: "HOMING", line2: "RETRY " + Number(o.homing_attempt) + "/3", named: true };
  // At the park pose the station is homed and holding; the line names the next steps.
  if (o.supervisory === "parked") return { line1: "PARKED", line2: "AUTO · MANUAL · SHUTDOWN", named: true };
  // A mode selected on the stop: the park lifts pitch back into its envelope first, then the mode runs.
  if (o.supervisory === "parking" && o.rest === "lifting")
    return { line1: "LEAVING PARK", line2: "PITCH OFF THE REST STOP", named: true };
  if (o.supervisory && o.supervisory !== "hold") return {
    line1: String(o.supervisory).toUpperCase(), line2: "", named: true };

  if (auto && phase === "TRACK") return { line1: "AUTO TRACK", line2: "TRACKING", named: true };
  if (auto && phase === "COAST") return { line1: "AUTO TRACK", line2: "COASTING", named: true };
  // §21.3 says "TARGET LOST / HOLDING or equivalent compact state". Losing the target is the fact the
  // operator has to act on; it goes on the strong line rather than under a mode name.
  if (auto && phase === "LOST_HOLD") return { line1: "TARGET LOST", line2: "HOLDING", named: true };
  if (auto && phase === "WAIT_TARGET") return { line1: "AUTO TRACK", line2: "WAIT TARGET", named: true };
  if (roam && phase === "SWEEP") return { line1: "AUTO ROAM", line2: "SWEEP", named: true };
  // Continuous yaw: the whole circle, one direction (owner, 2026-10-02).
  if (roam && phase === "PATROL") return { line1: "AUTO ROAM", line2: "PATROL", named: true };
  // A fixed camera (owner, 2026-10-05): on its way back to the watch point, or holding it.
  if (surv && phase === "RETURN") return { line1: "SURVEILLANCE", line2: "RETURNING", named: true };
  if (surv && phase === "WATCH") return { line1: "SURVEILLANCE", line2: "WATCHING", named: true };
  if (mode === "MANUAL") {
    // §21.4 asks for SWEEP LEFT|RIGHT; the daemon publishes no sweep direction, so the direction is
    // left off rather than guessed from the sign of a rate that also moves for other reasons.
    return o.jogging ? { line1: "MANUAL", line2: "JOG", named: true }
                     : { line1: "MANUAL", line2: "HOLD", named: true };
  }

  // Anything §21 does not name keeps the daemon's own word on the second line. A label invented here
  // would sound authoritative about a state nobody specified, which is the failure mode this project
  // keeps meeting: the interface asserting more than the station said.
  return {
    line1: (auto ? "AUTO TRACK" : roam ? "AUTO ROAM" : surv ? "SURVEILLANCE" : mode || "--"),
    line2: phase || "--",
    named: false
  };
}

function hudSafetyEdge(t) {
  // §22 requires DERATE to name the relevant travel-tape edge or FOR boundary. The margin that matters
  // is between the COMMAND reference and the soft limit, because that is the quantity the limiter acts
  // on - measuring actual position instead would name an edge the operator has already moved away from.
  t = t || {};
  const d = (r) => (typeof r === "number" ? r * 57.29577951308232 : null);
  const cands = [];
  [["YAW", t.q_ref_yaw_rad, t.q_soft_min_yaw_rad, t.q_soft_max_yaw_rad],
   ["PITCH", t.q_ref_pitch_rad, t.q_soft_min_pitch_rad, t.q_soft_max_pitch_rad]]
    .forEach(function (row) {
      const axis = row[0], q = d(row[1]), lo = d(row[2]), hi = d(row[3]);
      if (q === null || lo === null || hi === null || !(hi > lo)) return;
      cands.push({ axis: axis, side: "MIN", margin_deg: q - lo });
      cands.push({ axis: axis, side: "MAX", margin_deg: hi - q });
    });
  if (!cands.length) return null;
  // Ascending margin: a limit already breached (negative margin) is the one to name, and otherwise the
  // one still ahead. Any ordering that put a far limit ahead of a breached one would point the operator
  // at the wrong edge of the tape while the machine was already past the right one.
  cands.sort((a, b) => a.margin_deg - b.margin_deg);
  const w = cands[0];
  return { axis: w.axis, side: w.side, margin_deg: w.margin_deg };
}

function hudSafetyPresentation(t) {
  // §22's four presentations, plus the two daemon states §22 gives no wording for. tier drives size and
  // placement: normal is a chip, caution a chip with the limit named, prominent is larger amber, and
  // interrupt is a red banner, because a fault stop that shares a chip with "ALLOW" is the "no large
  // banners" rule taken too far - §22 itself asks FAULT to interrupt normal operation.
  t = t || {};
  const a = String(t.safety_action || "").toUpperCase();
  const fault = String(t.fault || "").trim();

  if (fault || a === "FAULT_STOP") {
    // The reason is the point of the panel. A red box that says only FAULT makes the operator go looking
    // for the cause in a log, at the worst moment to be reading logs.
    return { label: "FAULT", reason: fault || "fault stop commanded by controld",
             tone: "red", tier: "interrupt", edge: null };
  }
  // Not a fault (owner, 2026-10-25), but the operator must see why the station is not homed: amber, with
  // the reason, while it retries and once it holds.
  const homingFailure = String(t.homing_failure || "").trim();
  if (homingFailure && t.phase === "idle")
    return { label: "HOMING FAILED", reason: homingFailure + " · HOME to retry", tone: "amber",
             tier: "prominent", edge: null };
  if (homingFailure && t.phase === "homing")
    return { label: "HOMING RETRY " + Number(t.homing_attempt || 0) + "/3", reason: homingFailure,
             tone: "amber", tier: "caution", edge: null };
  if (a === "BRAKE") return { label: "BRAKING", reason: "", tone: "amber", tier: "prominent", edge: null };
  if (a === "DERATE") {
    const e = hudSafetyEdge(t);
    return { label: "DERATE",
             reason: e ? (e.axis + " " + e.side) : "limit not published",
             tone: "amber", tier: "caution", edge: e };
  }
  // §22 names four. The daemon can also answer HOLD and DISABLE, and neither is silently folded into a
  // named one: the daemon's word is shown, so an operator reading "SAFETY HOLD" is reading the station,
  // not my summary of it.
  if (a === "HOLD") return { label: "SAFETY HOLD", reason: "motion held by safety", tone: "amber",
                             tier: "caution", edge: null };
  if (a === "DISABLE") return { label: "DISABLED", reason: "amplifiers disabled", tone: "amber",
                                tier: "prominent", edge: null };
  if (a && a !== "ALLOW" && a !== "NONE" && a !== "?") {
    // A state this file has never seen must not default to green.
    return { label: "SAFETY " + a, reason: "unrecognised safety action", tone: "amber",
             tier: "caution", edge: null };
  }
  return { label: "SAFETY ALLOW", reason: "", tone: "green", tier: "normal", edge: null };
}

// --- §13 dock and §14 drawers --------------------------------------------------
//
// The command list is built as data, not as markup with commands buried in attributes, so that "what
// will this button send to the turret" is a question a test can ask without a browser. The rendering
// is derived from that list. A drawer that looks live and sends nothing - or sends something the daemon
// will refuse - is the failure mode this page keeps meeting, and no screenshot shows it.
//
// Every command name and argument spelling here was read out of the daemon's own handlers rather than
// from prose: select_target takes the DISPLAY INDEX as a number (controld's own refusal says "the label
// on the screen"), manual_jog_start takes yaw+/yaw-/pitch+/pitch- with an optional fine|normal|fast
// profile, manual_step takes yaw+1 / pitch-0.5, set_mode takes MANUAL / AUTO_TRACK / AUTO_ROAM /
// SURVEILLANCE and refuses anything else instead of falling back, set_watch_point takes nothing (it
// saves where the turret points), and STOP MOTION is `hold`.
function hudDockSpecs(o) {
  // §13's controls, in the order the revision lists them. DIAG left the dock on 2026-10-03 (owner):
  // its rows live in the stats overlay, which MENU > SETTINGS turns on, like a video player's
  // "stats for nerds"; an operator who does not ask for engineering numbers does not see them.
  // MANUAL left the dock on 2026-10-24 (owner): the D-pad, shown in MANUAL, is the manual control.
  // MENU > CALIBRATION is a panel of MENU's, so MENU stays lit while it is open.
  const keys = ["TARGETS", "MODE", "MENU"];
  const open = (o && typeof o.open === "string") ? (o.open === "CALIBRATION" ? "MENU" : o.open) : null;
  return keys.map((k) => ({ key: k, active: (k === open) }));
}

// The two-press rule (owner, 2026-10-05: only SHUTDOWN asks twice). A row waits for its second press
// only if it asks for one and it is the row that was pressed: command and argument together. The key
// used to be the bare command, and with nothing pending it was null -- which every inert row's command
// also is, so the active mode read "CONFIRM ... PRESS AGAIN".
function hudConfirmKey(cmd, arg) { return String(cmd || "") + "\u0000" + String(arg || ""); }
function hudRowAwaitsConfirm(row, pending) {
  return !!row && row.kind === "danger" && !!row.command && typeof pending === "string" &&
    pending === hudConfirmKey(row.command, row.arg);
}

function hudDrawerActions(name, t) {
  // What this drawer offers, as commands. kind: "act" | "current" | "gated" | "stop" | "danger".
  t = t || {};
  const tracks = Array.isArray(t.tracks) ? t.tracks : [];
  const mode = String(t.operating_mode || "").toUpperCase();
  const inManual = mode === "MANUAL";

  if (name === "TARGETS") {
    const rows = [];
    tracks.forEach((tr) => {
      // A positive display index is the whole eligibility test, because that is what the daemon
      // demands: it refuses 0 and refuses anything non-numeric. Offering such a target would put a
      // live-looking button on the screen whose only possible outcome is a refusal.
      const di = (tr && typeof tr.display_index === "number") ? tr.display_index : 0;
      if (!(di >= 1 && di <= 65535)) return;
      // The selected row carries no command, matching how the MODE drawer marks the active mode: a
      // renderer that only remembers to disable by kind would otherwise still hold a real command for a
      // row that must not send one. The data is the contract the tests read, so it says what is true.
      rows.push({ label: "#" + di + " " + String(tr.label || tr.class_name || "TRACK").toUpperCase(),
                  command: tr.selected || tr.selectable === false ? null :
                    (t.perception_native ? "select_uuid" : "select_target"),
                  arg: t.perception_native ? JSON.stringify({track_uuid: tr.uuid,
                    session_uuid: t.perception_session_uuid,
                    track_set_sequence_seen_by_ui: t.perception_track_set_sequence}) : String(di),
                  kind: tr.selected ? "current" : tr.selectable === false ? "gated" : "act",
                  note: (typeof tr.confidence === "number" ? Math.round(tr.confidence * 100) + "%" : "") });
    });
    if (!rows.length) rows.push({ label: "NO TARGETS", command: null, kind: "current", note: "" });
    if (t.selected_uuid_valid || tracks.some((x) => x && x.selected)) {
      rows.push({ label: "CLEAR SELECTION", command: "clear_target", arg: "", kind: "act", note: "" });
    }
    return rows;
  }

  if (name === "MODE") {
    // §13: MANUAL / AUTO TRACK / AUTO ROAM, and SURVEILLANCE (owner, 2026-10-05). The mode already in
    // force is rendered as selected and sends nothing: re-issuing the current mode is a command with no
    // effect, and a control that appears to act while doing nothing is what the rest of this file is
    // paranoid about. SURVEILLANCE without a usable watch point is greyed with the reason, because
    // controld would refuse it; SET WATCH POINT saves where the turret points now, in one press.
    const rows = [["MANUAL", "MANUAL"], ["AUTO TRACK", "AUTO_TRACK"], ["AUTO ROAM", "AUTO_ROAM"],
                  ["SURVEILLANCE", "SURVEILLANCE"]]
      .map(function (pair) {
        const shown = pair[0], wire = pair[1], now = (wire === mode);
        if (!now && wire === "SURVEILLANCE" && !t.watch_point_usable)
          return { label: shown, command: null, arg: wire, kind: "gated",
                   note: t.watch_point_set ? "WATCH POINT NOT USABLE · HOME FIRST" : "SET A WATCH POINT FIRST" };
        return { label: shown, command: now ? null : "set_mode", arg: wire,
                 kind: now ? "current" : "act", note: now ? "ACTIVE" : "" };
      });
    const holding = String(t.phase || "") === "hold";
    rows.push(holding
      ? { label: "SET WATCH POINT", command: "set_watch_point", arg: "",
          kind: "act",
          note: t.watch_point_set ? "Replace the saved point with where it points now" : "Save where it points now" }
      : { label: "SET WATCH POINT", command: null, arg: "", kind: "gated", note: "HOME FIRST" });
    return rows;
  }


  if (name === "MENU") {
    // Owner ruling 2026-10-03: three supervisory actions, each of which works from where it is offered.
    //   HOME     recovers whatever latched (fault, drive watchdog) and runs homing; AUTO ROAM after.
    //   PARK     yaw to 0, pitch onto its rest end stop, hold there; any MODE leaves it.
    //   SHUTDOWN PARK, then both motors off; only HOME starts again.
    // Only SHUTDOWN asks twice (owner, 2026-10-05): it switches both motors off. HOME and PARK are one
    // press, like every mode. §14 reserves red for stop and fault, so the confirm state - not colour
    // alone - is what signals danger here.
    const phase = String(t.phase || "");
    const rest = String(t.rest_park || "");
    const parking = rest === "moving" || rest === "touching" || rest === "lifting";
    // Idle after a homing that failed without a hazard holds unhomed with the pitch held (2026-10-25).
    const held = phase === "idle" && String(t.homing_failure || "").trim() !== "";
    const busy = phase === "homing" || phase === "recovering";
    const home = busy
      ? { kind: "gated", note: phase === "recovering" ? "RECOVERING THE DRIVES…" : "HOMING…" }
      : rest === "releasing" ? { kind: "gated", note: "SWITCHING THE MOTORS OFF…" }
      : { kind: "act", note: phase === "fault" ? "Recover the drives, then home both axes"
          : held ? "Homing failed; home again, then AUTO ROAM"
          : phase === "idle" ? "Start: home, then AUTO ROAM" : "Re-home both axes, then AUTO ROAM" };
    const homed = phase === "hold" || phase === "parked" || phase === "parking";
    const park = parking ? { kind: "gated", note: rest === "touching" ? "TOUCHING THE REST STOP…"
                                                : rest === "lifting" ? "LEAVING THE PARK…" : "PARKING…" }
      : rest === "parked" && t.rest_park_on_stop === true ? { kind: "current", note: "PARKED · ANY MODE LEAVES" }
      : rest === "parked" ? { kind: "act", note: "Short of the rest stop: touch it again" }
      : phase === "hold" ? { kind: "act", note: "Yaw to 0, pitch onto its rest stop, hold" }
      : { kind: "gated", note: phase === "idle" && !held ? "MOTORS OFF · HOME FIRST" : "HOME FIRST" };
    const off = rest === "releasing" ? { kind: "gated", note: "SWITCHING THE MOTORS OFF…" }
      : phase === "idle" && !held ? { kind: "gated", note: "MOTORS ARE OFF · HOME TO START" }
      : homed && !busy ? { kind: "danger", note: "Park, then switch both motors off" }
      : { kind: "gated", note: "HOME FIRST" };
    return [
      { label: "HOME", command: home.kind === "act" ? "start_homing" : null, arg: "", kind: home.kind, note: home.note },
      { label: "PARK", command: park.kind === "act" ? "request_park" : null, arg: "", kind: park.kind, note: park.note },
      { label: "SHUTDOWN", command: off.kind === "danger" ? "request_shutdown" : null, arg: "", kind: off.kind, note: off.note }
    ];
  }

  return [];
}

// --- MENU > SETTINGS (owner, 2026-10-03) ------------------------------------------------------
// Speeds are live: controld's set_speed, bounded by each mode's maximum, for this session only (a
// restart returns to turret_mixed.yaml, so a trial speed never becomes the deployment's speed by
// accident). The DPAD's COARSE/FINE paces are the two patrol paces, so they follow too.
const HUD_SPEED_SETTINGS = [
  { key: "patrol_wide", label: "PATROL · WIDE", value: "speed_patrol_wide_deg_s",
    base: "speed_patrol_wide_default_deg_s", max: "speed_roam_max_deg_s", step: 1 },
  { key: "patrol_detail", label: "PATROL · DETAIL", value: "speed_patrol_detail_deg_s",
    base: "speed_patrol_detail_default_deg_s", max: "speed_roam_max_deg_s", step: 0.5 },
  { key: "track", label: "TRACKING", value: "speed_track_deg_s",
    base: "speed_track_default_deg_s", max: "speed_track_max_deg_s", step: 1 }
];
const HUD_SPEED_MIN_DEG_S = 0.5;   // controld's own floor

// What the turret follows (owner, 2026-10-20): one of four types, as chips at the head of the TARGETS
// drawer. controld owns the choice and holds the turret while perception changes model; the page only
// shows it and sends set_target_type. The chosen chip sends nothing (it is already in force). While a
// switch is in progress a thin bar under the row says how far (owner, 2026-10-20: a minimal progress
// bar, not a blinking chip): "wait" while perception swaps (its length is not knowable, so a sliding
// segment, not a fake fill), "fill" over the 0.3 s of matching frames that ends it, "overdue" in amber.
// Absent when the controller does not report a type (older controld).
const HUD_TARGET_TYPES = ["HUMAN", "HEAD", "CAT", "DOG"];
function hudTargetTypeChips(t) {
  t = t || {};
  const requested = String(t.target_type || "").toUpperCase();
  if (HUD_TARGET_TYPES.indexOf(requested) < 0) return null;
  const switching = !!t.target_type_switching;
  const chips = HUD_TARGET_TYPES.map((type) => ({
    type: type, current: type === requested, pending: switching && type === requested,
    command: type === requested ? null : "set_target_type", arg: type }));
  const note = !switching ? "" : t.target_type_overdue ? requested + " NOT APPLIED · HOLDING"
                                                      : "SWITCHING TO " + requested + " · HOLDING";
  const fraction = Math.min(1, Math.max(0, Number(t.target_type_progress) || 0));
  const progress = !switching ? null
    : t.target_type_overdue ? { mode: "overdue", fraction: 1 }
    : fraction > 0 ? { mode: "fill", fraction: fraction } : { mode: "wait", fraction: 0 };
  return { label: "FOLLOW", chips: chips, note: note, progress: progress };
}

// ADR-005: calibration records -- payload sets, chosen, renamed, copied and removed from MENU >
// CALIBRATION (owner, 2026-10-24). controld owns them and holds the turret through a switch, as for
// the target type; the page shows what each record knows and sends the commands. #1 AS SHIPPED is the
// failsafe backup: never renamed, removed, measured into or trimmed.
const HUD_CAL_PARTS = [["yaw", "YAW SERVO"], ["pitch", "PITCH SERVO"], ["accuracy", "ACCURACY"],
                       ["extrinsic", "EXTRINSIC"], ["bore", "BORE"]];
const HUD_CAL_COMMANDS = ["set_calibration_record", "rename_calibration_record", "new_calibration_record",
                          "delete_calibration_record", "set_bore_mode", "set_bore_range", "trim_bore",
                          "zero_bore", "set_bore_offset",
                          "verify_calibration", "run_calibration", "stop_calibration",
                          "actuator_calibration", "actuator_pulse", "actuator_test", "set_actuator"];
function hudCalibrationOrigin(p) {
  if (!p || !p.origin) return { text: "NONE", tone: "warn" };
  const date = String(p.date || "").slice(5);   // 2026-10-02 -> 10-02
  if (p.origin === "measured") return { text: ("MEASURED " + date).trim(), tone: "good" };
  if (p.origin === "shipped") return { text: ("SHIPPED " + date).trim(), tone: "" };
  if (p.origin === "inherited") return { text: "FROM #" + p.from, tone: "dim" };
  if (p.origin === "trimmed") return { text: ("TRIMMED " + date).trim(), tone: "good" };
  return { text: String(p.origin).toUpperCase(), tone: "" };
}
// The MENU row that opens the panel. It is the only place outside the panel that names the record in
// force (owner: calibration is an internal setting, folded under the menu). Null without records.
function hudCalibrationEntry(t) {
  const c = t && t.calibration_record;
  if (!c || !c.id) return null;
  return { label: "CALIBRATION ›", note: "#" + c.id + " " + c.name +
           (t.calibration_switching ? " · SWITCHING" : t.calibration_blocked ? " · CANNOT BE USED" : "") };
}
function hudCalibrationPanel(t, opts) {
  t = t || {};
  const cur = t.calibration_record;
  if (!cur || !cur.id) return null;
  const recs = Array.isArray(t.calibration_records) ? t.calibration_records : [];
  const r = recs.filter((x) => x.id === cur.id)[0] || { id: cur.id, name: cur.name, parts: {}, unusable: "" };
  const switching = !!t.calibration_switching;
  const locked = cur.id === 1;
  const chips = recs.map((x) => ({
    id: x.id, label: "#" + x.id + " " + x.name, current: x.id === cur.id, bad: !!x.unusable,
    title: x.unusable || x.name, command: (x.id === cur.id && !switching) ? null : "set_calibration_record",
    arg: String(x.id) }));
  const fraction = Math.min(1, Math.max(0, Number(t.calibration_progress) || 0));
  const bar = !switching ? null : t.calibration_overdue ? { mode: "overdue", fraction: 1 }
    : fraction > 0 ? { mode: "fill", fraction: fraction } : { mode: "wait", fraction: 0 };
  const notes = [];
  if (switching && t.calibration_overdue)
    notes.push({ warn: true, text: "NOT APPLIED: #" + cur.id + (t.calibration_blocked ? ": " + t.calibration_blocked
      : "'s servos have not settled") + ". Holding in MANUAL; choose a record again to retry." });
  else if (switching)
    notes.push({ warn: false, text: "#" + t.calibration_switch_from + " → #" + cur.id + ": holding while the servos change" });
  else if (t.calibration_blocked)
    notes.push({ warn: true, text: t.calibration_blocked + ". HOME is refused until another record is chosen." });
  const parts = HUD_CAL_PARTS.map((pair) => {
    const o = hudCalibrationOrigin((r.parts || {})[pair[0]]);
    return { label: pair[1], text: o.text, tone: o.tone };
  });
  const rp = r.parts || {};
  const unmeasured = !!(rp.yaw && rp.pitch && rp.yaw.origin === "inherited" && rp.pitch.origin === "inherited");
  // Runs (ADR-005 D7): offered homed and still -- not while a switch, a park or a run holds the turret.
  // Two presses each: a run turns the turret at up to 65 deg/s (D6). controld has the last word (the
  // IMU, the record), and its refusal shows in the panel.
  const busy = switching || !!t.calibrating;
  const gate = t.phase !== "hold" ? "HOME FIRST" : t.rest_park ? "PARKED" : busy ? "WAIT: THE TURRET IS HELD" : "";
  const rerun = hudRerunKind(opts);
  const run = (label, command, arg, note) => gate
    ? { label: label, kind: "gated", command: null, arg: arg, note: gate }
    : { label: label, kind: "danger", command: command, arg: arg, note: note };
  const verify = run("VERIFY", "verify_calibration", "", "~1 MIN · A PROBE OF THE YAW SERVO AGAINST THIS RECORD");
  verify.nudge = !!t.calibration_unverified;
  if (t.calibration_unverified) verify.note = "NOT VERIFIED SINCE SWITCH · " + verify.note;
  const measure = [
    verify,
    locked ? { label: "MEASURE A COPY…", ui: "newcopy", kind: switching ? "gated" : "act",
               note: "#1 stays as shipped: NEW from #1" }
           : Object.assign(run("RE-RUN", "run_calibration", rerun, "~" + HUD_RUN_MINUTES[rerun] + " MIN · PITCH, THEN YAW" +
                               (opts && opts.accuracy ? ", THEN ACCURACY" : "")),
                           { options: [{ key: "accuracy", label: "+ACCURACY", on: !!(opts && opts.accuracy) },
                                       { key: "crosstalk", label: "+CROSSTALK", on: !!(opts && opts.crosstalk) }] }),
    { label: "NEW…", ui: "new", kind: switching ? "gated" : "act", note: "a copy of a record, put in force" }];
  const removable = recs.filter((x) => x.id !== 1 && x.id !== cur.id).map((x) => ({
    id: x.id, title: x.name, command: "delete_calibration_record", arg: String(x.id), kind: "danger" }));
  return { inForce: { id: cur.id, name: cur.name, locked: locked }, chips: chips, bar: bar, notes: notes,
           parts: parts, unmeasured: unmeasured, unmeasuredFrom: unmeasured ? rp.yaw.from : null,
           lastRun: hudCalibrationLastRun(t, r),
           measure: measure, removable: removable,
           stop: { label: "STOP MOTION", command: "hold", arg: "", kind: "stop" } };
}

// ADR-005 D9, the BORE section. Per record (owner, 2026-10-24): ON, the tracker aims the bore rather
// than the camera centre, and the zeroing distance and the MRAD trims apply. Only a still turret is
// trimmed -- a MANUAL hold or Shutdown -- and never #1. Reachable from any mode (it is under MENU), so
// the panel offers the hold itself rather than only refusing.
const HUD_BORE_ZEROS = [5, 10, 25, 50, 100, 200, 500, 1000, 1500, null];   // m; null = infinity
const HUD_BORE_PACES = [0.1, 1, 10];
function hudModeName(mode) { return String(mode || "MANUAL").replace(/_/g, " "); }
function hudBoreZeroName(z) {
  return z === null || z === undefined || !Number.isFinite(z) || z >= 1e5 ? "∞" : Number(z.toFixed(1)) + " m";
}
function hudCalibrationBore(t, pace, resume) {
  t = t || {};
  const cur = t.calibration_record;
  if (!cur || !cur.id) return null;
  if (cur.id === 1) return { locked: true, note: "#1 is the shipped backup: NEW… makes a copy to trim" };
  const recs = Array.isArray(t.calibration_records) ? t.calibration_records : [];
  const b = (recs.filter((x) => x.id === cur.id)[0] || {}).bore || {}, w = b.wide || {}, d = b.detail || {};
  const on = b.mode === "manual_depth", switching = !!t.calibration_switching, parked = !!t.rest_park;
  const still = !switching && !parked && (t.phase === "idle" || (t.phase === "hold" && t.operating_mode === "MANUAL"));
  const why = switching ? "switching…" : parked ? "parked: trim in a MANUAL hold or in Shutdown"
    : t.phase === "hold" ? "trim in MANUAL: HOLD HERE TO TRIM stops the turret where it is" : "trim on a still turret: a MANUAL hold or Shutdown";
  // Calibration's own hold ends with calibration (hudCalibrationExit): the row says so, and while it
  // stands the panel says which mode comes back.
  const hold = !still && !switching && !parked && t.phase === "hold"
    ? { label: "HOLD HERE TO TRIM", command: "set_mode", arg: "MANUAL", kind: "act", ui: "hold",
        note: "MANUAL until you leave calibration, then " + hudModeName(hudResumeMode(t)) + " again" }
    : null;
  const held = resume && resume !== "MANUAL" && still && !switching
    ? "HELD FOR CALIBRATION · " + hudModeName(resume) + " AGAIN WHEN YOU LEAVE · STOP MOTION KEEPS IT HELD" : null;
  pace = HUD_BORE_PACES.indexOf(pace) >= 0 ? pace : 0.1;
  const live = still && on;
  // ADR-006 D5: the working distance (the tracker's assumed range). A distance off the ladder (a zero
  // made at 37.5 m, a file edited by hand) steps to its neighbours on it.
  const range = b.range_m === undefined ? 10 : b.range_m, far = (z) => z === null ? Infinity : z;
  const below = HUD_BORE_ZEROS.filter((z) => far(z) < far(range)).pop();
  const above = HUD_BORE_ZEROS.filter((z) => far(z) > far(range))[0];
  const zarg = (z) => !live || z === undefined ? null : z === null ? "inf" : String(z);
  const offset = Math.hypot(Number(w.right_mm) || 0, Number(w.up_mm) || 0);
  const intr = t.camera_intrinsics || {};
  const px = (mrad, f) => intr.valid && Number.isFinite(f) ? (mrad / 1000 * f).toFixed(1) : null;
  const sign = (v) => (v >= 0 ? "+" : "−") + Math.abs(v).toFixed(1);
  const pacePx = px(pace, intr.fx);
  const trim = (cam, axis, step) => ({ text: step < 0 ? "−" : "+", command: live ? "trim_bore" : null,
                                       arg: cam + " " + axis + " " + String(step * pace) });
  // One camera's row (ADR-006 D3: the detail camera is trimmed like the wide one; its picture is in
  // the wide frame, so the pixels shown are the wide camera's).
  const camera = (cam, c) => {
    const r = Number(c.trim_right_mrad) || 0, u = Number(c.trim_up_mrad) || 0;
    const trimPx = cam !== "wide" || px(r, intr.fx) === null ? ""
      : " (" + sign(Number(px(r, intr.fx))) + " / " + sign(Number(px(u, intr.fy))) + " px)";
    const zeroed = Number(c.zeroed_m) > 0;
    return { buttons: [trim(cam, "right", -1), trim(cam, "right", 1), trim(cam, "up", -1), trim(cam, "up", 1)],
             text: "R " + sign(r) + " · U " + sign(u) + " MRAD" + trimPx,
             zeroed: zeroed ? "ZEROED " + String(c.zeroed_on || "").slice(5) + " AT " + hudBoreZeroName(Number(c.zeroed_m))
                            : "NOT ZEROED",
             installed: Math.round(Number(c.right_mm) || 0) + " R · " + Math.round(Number(c.up_mm) || 0) + " U MM",
             note: on ? "" : "turn the bore on to trim it" };
  };
  return {
    locked: false, on: on, still: still, live: live, hold: hold, held: held,
    note: !still ? why : on ? "the tracker aims the bore" : "the tracker aims the camera centre",
    mode: [{ label: "OFF", on: !on, command: still && on ? "set_bore_mode" : null, arg: "off" },
           { label: "ON", on: on, command: still && !on ? "set_bore_mode" : null, arg: "on" }],
    range: { name: hudBoreZeroName(range), down: zarg(below), up: zarg(above),
             note: !on ? "turn the bore on to set it" : "the tracker's assumed range · " +
               (far(range) < 1e5 && offset > 0 ? (offset / range).toFixed(2) + " mrad parallax from the " +
                 Math.round(offset) + " mm offset" : "no parallax") },
    paces: HUD_BORE_PACES.map((p) => ({ label: String(p), ui: "pace:" + p, on: p === pace })),
    paceNote: "one press moves the amber bore mark " + pace + " mrad" + (pacePx === null ? "" : " (" + pacePx + " px on the wide camera)"),
    // Greyed when moving: the BORE row says why, once.
    wide: camera("wide", w),
    detail: camera("detail", d)
  };
}

// ADR-006: the turret has settled when, over the last 0.6 s, neither axis has moved more than
// 0.3 mrad. The yaw hold band is 4 mrad, so a payload pointed with the D-pad can settle a few mrad
// from where it was sent: the procedure waits for this, and the operator checks the payload is still
// on the target before tapping. samples: [{t: ms, yaw: rad, pitch: rad}], oldest first.
const HUD_SETTLE_MS = 600, HUD_SETTLE_MRAD = 0.3;
function hudSettled(samples, now) {
  const recent = (samples || []).filter((s) => now - s.t <= HUD_SETTLE_MS && Number.isFinite(s.yaw) &&
                                               Number.isFinite(s.pitch));
  if (recent.length < 3 || now - recent[0].t < 0.8 * HUD_SETTLE_MS) return { ok: false, spread: null };
  const span = (k) => Math.max.apply(null, recent.map((s) => s[k])) - Math.min.apply(null, recent.map((s) => s[k]));
  const spread = 1000 * Math.max(span("yaw"), span("pitch"));
  return { ok: spread <= HUD_SETTLE_MRAD, spread: spread };
}

// ADR-006 D6: the ZERO procedure. z is the page's own state: the target's distance as typed and the
// camera whose next tap on the picture is armed. settle is hudSettled's verdict. Null on #1 (the BORE
// rows say why) or with no record. The tap is the camera on the main display's.
function hudCalibrationZero(t, z, settle) {
  t = t || {}; z = z || {};
  const cur = t.calibration_record;
  if (!cur || !cur.id || cur.id === 1) return null;
  const recs = Array.isArray(t.calibration_records) ? t.calibration_records : [];
  const b = (recs.filter((x) => x.id === cur.id)[0] || {}).bore || {};
  const on = b.mode === "manual_depth";
  const hold = t.phase === "hold" && t.operating_mode === "MANUAL" && !t.calibration_switching && !t.rest_park;
  const still = hold || t.phase === "idle";
  const main = hudMainView(t).main;
  const d = Number(z.distance), haveD = z.distance !== null && z.distance !== undefined && Number.isFinite(d) && d > 0;
  const settled = !!(settle && settle.ok);
  const offsets = ["wide", "detail"].map((cam) => {
    const c = b[cam] || {};
    const v = [c.right_mm, c.up_mm, c.forward_mm].map((x) => Math.round(Number(x) || 0));
    return { cam: cam, label: cam.toUpperCase(), values: v, ui: on && still ? "zero:offset:" + cam : null,
             text: v[0] + " R · " + v[1] + " U · " + v[2] + " F MM" };
  });
  const why = !on ? "turn the bore on first"
    : !hold ? "zero in a MANUAL hold: HOLD HERE TO TRIM, then point the payload at the target"
    : !haveD ? "type the target's distance first"
    : !settled ? "wait until the turret has settled" : "";
  const armed = !!z.armed && z.armed === main;
  return {
    on: on, hold: hold, main: main, offsets: offsets,
    distance: { text: haveD ? hudBoreZeroName(d) : "NOT SET", ui: on ? "zero:distance" : null },
    settle: !hold ? { text: "—", ok: false }
      : settled ? { text: "SETTLED", ok: true }
      : { text: "SETTLING" + (settle && settle.spread !== null ? " · " + settle.spread.toFixed(1) + " MRAD" : "…"), ok: false },
    tap: armed ? { label: "CANCEL THE TAP", ui: "zero:cancel", armed: true,
                   note: "tap the target on the " + main + " picture" }
      : { label: "TAP THE TARGET · " + main.toUpperCase(), ui: why ? null : "zero:arm", armed: false,
          note: why || "the payload is on the target: tap it on the " + main + " picture" },
    // What the tap sends, less the point: zero_bore <camera> <metres> <u> <v>.
    arg: haveD ? main + " " + d : null
  };
}

// ADR-007 D8: the one-shot actuator (a servo: rest at A; ACTUATE goes to B, waits the dwell, comes
// back). Its button stays in its place under the D-pad, lit or greyed, whether or not the D-pad shows
// (owner, 2026-10-30): the layout never moves under a finger. One press -- the two-press rule is
// SHUTDOWN's alone. controld has the last word, and its refusal shows under the button for a while.
// Null: this station has no actuator, and there is no button.
function hudActuateButton(t) {
  t = t || {};
  const a = t.actuator;
  if (!a || typeof a !== "object") return null;
  const firing = a.state === "active" || a.state === "returning";
  const why = !a.available ? "UNAVAILABLE"
    : !a.configured ? "NOT CALIBRATED"
    : t.phase === "fault" ? "FAULT"
    : t.phase === "recovering" ? "RECOVERING"   // the gate refuses every command during motor recovery
    : t.calibrating ? "CALIBRATING"
    : a.state === "calibrating" ? "IN CALIBRATION"
    : a.state === "active" ? "FIRING"
    : a.state === "returning" ? "RETURNING"
    : a.state === "stopping" || a.state === "stopped" ? "STOPPING" : "";
  return { label: "ACTUATE", command: why ? null : "actuate", arg: "", note: why, firing: firing,
           title: a.reason || (a.configured ? "A " + a.rest_us + " µs → B " + a.active_us + " µs, " + a.dwell_ms + " ms, → A"
                                            : "not calibrated") };
}

// ADR-007 D6/D8: MENU › CALIBRATION's ACTUATOR section. ADJUST opens controld's session (the servo
// holds its pulse, powered, until DONE); the marks, the step and the dwell are the page's until SAVE.
// ui: {open, step, pulse, rest, active, dwell} (pulse: what this page last sent; null until the
// station's first frame of the session).
const HUD_ACT_STEPS = [50, 10, 2];   // us per press, as tools/actuator_calibrate.py
const HUD_ACT_DWELL_STEP = 50;       // ms per press
function hudActuatorSession(t, open) {
  // The station's session, or a test shot inside it (which leaves "calibrating" for a moment).
  const a = t && t.actuator;
  return !!a && (a.state === "calibrating" || (!!open && (a.state === "active" || a.state === "returning")));
}
function hudCalibrationActuator(t, ui) {
  t = t || {}; ui = ui || {};
  const a = t.actuator;
  if (!a || typeof a !== "object") return null;
  const saved = a.configured ? "A " + a.rest_us + " · B " + a.active_us + " µs · " + a.dwell_ms + " ms" : "NOT CALIBRATED";
  if (!hudActuatorSession(t, ui.open)) {
    const why = !a.available ? (a.reason || "unavailable")
      : t.phase === "fault" ? "faulted: HOME recovers first"
      : t.calibrating ? "a calibration run holds the station"
      : a.state === "active" || a.state === "returning" ? "wait: a shot is running"
      : a.state === "stopping" || a.state === "stopped" ? "the actuator is stopping" : "";
    return { open: false, saved: saved, warn: a.available && !a.configured ? a.reason : "",
             adjust: { label: "ADJUST A / B…", command: why ? null : "actuator_calibration", arg: "start",
                       kind: why ? "gated" : "act",
                       note: why || "the servo goes to " + (a.configured ? "A (" + a.rest_us + " µs)" : "1500 µs") +
                                    " and stays powered until DONE" } };
  }
  const clamp = (us) => Math.max(500, Math.min(2500, Math.round(us)));
  const step = HUD_ACT_STEPS.indexOf(ui.step) >= 0 ? ui.step : 10;
  const pulse = Number.isFinite(ui.pulse) ? ui.pulse : Number.isFinite(a.pulse_us) ? a.pulse_us : null;
  const testing = a.state !== "calibrating";
  const pick = (v, s) => Number.isFinite(v) ? v : a.configured && Number.isFinite(s) ? s : null;
  const rest = pick(ui.rest, a.rest_us), active = pick(ui.active, a.active_us);
  const dwell = Number.isFinite(ui.dwell) ? ui.dwell : a.configured ? a.dwell_ms : 300;
  const marked = rest !== null && active !== null;
  const values = marked ? rest + " " + active + " " + dwell : "";
  const unsaved = marked && !(a.configured && rest === a.rest_us && active === a.active_us && dwell === a.dwell_ms);
  const live = !testing && pulse !== null;
  const mark = (v) => v === null ? "—" : v + " µs";
  return {
    open: true, testing: testing, saved: saved, unsaved: unsaved,
    pulse: { text: pulse === null ? "…" : pulse + " µs",
             down: live && pulse > 500 ? String(clamp(pulse - step)) : null,
             up: live && pulse < 2500 ? String(clamp(pulse + step)) : null },
    steps: HUD_ACT_STEPS.map((s) => ({ label: String(s), ui: "act:step:" + s, on: s === step })),
    rest: { text: mark(rest), ui: live ? "act:rest" : null },
    active: { text: mark(active), ui: live ? "act:active" : null },
    dwell: { text: dwell + " ms", down: dwell > 0 ? "act:dwell:-" : null, up: dwell < 5000 ? "act:dwell:+" : null },
    test: { label: "TEST", command: marked && !testing ? "actuator_test" : null, arg: values,
            note: testing ? "testing…" : marked ? "A → B → " + dwell + " ms → A, with these marks" : "mark A and B first" },
    save: { label: "SAVE", command: marked && !testing && unsaved ? "set_actuator" : null, arg: values,
            note: !marked ? "mark A and B first" : unsaved ? "in force at once, and kept across restarts" : "saved" },
    done: { label: "DONE", command: "actuator_calibration", arg: "stop",
            note: (unsaved ? "unsaved marks are dropped · " : "") + (a.configured ? "back to A, then limp" : "the servo goes limp") }
  };
}

// The calibration lifecycle closes (owner, 2026-10-25). Calibration is MENU › CALIBRATION open on
// this page. Entering it notes the camera on the main display; its HOLD HERE TO TRIM notes the mode
// that hold interrupted. Leaving it -- ‹ MENU, or any dock button -- puts back what calibration
// changed and nothing else: the main display, which the ZERO procedure swaps, and the interrupted
// mode, while the turret still stands in that MANUAL hold. A run ends as its own rules say (the mode
// it interrupted; MANUAL after STOP), so it is the same rule one level down. The page's ZERO state
// (the distance, an armed tap, a dialog) goes too, and the reticle loses calibration's aids.
// session: {main, resume, taken, swapped} or null; t: the station now; fresh: whether t is live.
// Returns what to send. The main display goes back by name (a swap made on this page while
// calibrating: swapped), never by toggling, so a telemetry frame that lags the swap cannot send it the
// wrong way. Nothing resumes on stale telemetry: the turret stays held, which is safe and shown.
function hudCalibrationExit(session, t, fresh) {
  t = t || {};
  if (!session) return { main: null, mode: null };
  const held = t.phase === "hold" && t.operating_mode === "MANUAL" && !t.calibrating && !t.calibration_switching &&
               !t.rest_park;
  return { main: session.swapped && session.main && hudMainView(t).canSwap ? session.main : null,
           mode: fresh && session.resume && session.resume !== "MANUAL" && held ? session.resume : null };
}
// The mode a hold taken now gives back: controld's own rule for runs and swap holds -- a track
// returns to its return mode (AUTO_ROAM or SURVEILLANCE), the target having been left behind.
function hudResumeMode(t) {
  t = t || {};
  return t.operating_mode === "AUTO_TRACK" ? (t.auto_return_mode || "AUTO_ROAM") : (t.operating_mode || null);
}
// The calibration session through one telemetry frame. A STOP -- STOP MOTION (`hold`) or a run's STOP,
// from any page: the ack is the station's -- is the operator's word, so nothing resumes afterwards
// (review 2026-10-25: STOP MOTION in calibration's own MANUAL hold changed nothing the page watched,
// and leaving resumed the roam). Otherwise the hold, once it stands (taken: the frames between HOLD
// HERE and the hold arriving are not an ending), is forgotten when it ends some other way.
function hudCalibrationSessionStep(session, prev, t) {
  if (!session || !session.resume) return session;
  t = t || {};
  const s = Object.assign({}, session);
  const stopped = !!prev && t.cmd_ack_seq !== prev.cmd_ack_seq && t.cmd_ack_accepted !== 0 &&
                  (t.cmd_ack_command === "hold" || t.cmd_ack_command === "stop_calibration");
  if (stopped) s.resume = null;
  else if (hudCalibrationHoldStands(prev, t)) s.taken = true;
  else if (s.taken) s.resume = null;
  return s;
}
// Whether the MANUAL hold calibration took still stands, from the last telemetry (prev) and this one.
// It ends when the station leaves it any other way -- a mode chosen on another page, a fault, PARK,
// Shutdown -- and when a run is STOPPED: STOP is the operator's word (the run ends in MANUAL), so
// leaving calibration afterwards must not start the turret again. Swap holds and runs keep it.
function hudCalibrationHoldStands(prev, t) {
  t = t || {};
  const run = t.calibration_run || {};
  if (prev && prev.calibrating && !t.calibrating && run.state === "stopped") return false;
  if (t.calibrating || t.calibration_switching) return true;
  return t.phase === "hold" && t.operating_mode === "MANUAL";
}

// ADR-005 D7: a calibration run. The station's estimates (workstation runs); calibd's notes say which
// step a line belongs to ("pitch | ..."). STOP is one press and acts at once.
const HUD_RUN_PLANS = {
  "VERIFY": [["check", "CHECK YAW"]],
  "CHECK-PITCH": [["check", "CHECK PITCH"]],
  "RERUN": [["pitch", "PITCH"], ["yaw", "YAW UPDATE"]],
  "RERUN+CROSSTALK": [["pitch", "PITCH"], ["yaw", "YAW + CROSSTALK"]],
  "RERUN+ACCURACY": [["pitch", "PITCH"], ["yaw", "YAW UPDATE"], ["calibrate", "ACCURACY"]],
  "RERUN+ACCURACY+CROSSTALK": [["pitch", "PITCH"], ["yaw", "YAW + CROSSTALK"], ["calibrate", "ACCURACY"]],
  "MEASURE": [["pitch", "PITCH"], ["yaw", "YAW UPDATE"], ["calibrate", "ACCURACY"]]
};
// Measured on the station, 2026-10-24/25 (16 runs): VERIFY 1 min; pitch and yaw 20 (the runs that ended at
// yaw validation); with the accuracy campaign 40 (both accepted runs). +CROSSTALK is the scan's ~2 min.
const HUD_RUN_MINUTES = { "VERIFY": 1, "CHECK-PITCH": 1, "RERUN": 20, "RERUN+CROSSTALK": 22, "RERUN+ACCURACY": 40,
                          "RERUN+ACCURACY+CROSSTALK": 42, "MEASURE": 40 };
function hudRunKindName(kind) {
  return kind === "VERIFY" ? "VERIFY" : kind === "MEASURE" ? "MEASURE" : String(kind || "").replace("RERUN", "RE-RUN").split("+").join(" + ");
}
function hudMinSec(s) {
  s = Math.max(0, Math.round(Number(s) || 0));
  return Math.floor(s / 60) + ":" + String(s % 60).padStart(2, "0");
}
// The re-run the panel offers: RE-RUN, with the operator's +ACCURACY and +CROSSTALK.
function hudRerunKind(opts) {
  opts = opts || {};
  return "RERUN" + (opts.accuracy ? "+ACCURACY" : "") + (opts.crosstalk ? "+CROSSTALK" : "");
}
function hudCalibrationRun(t) {
  const r = t && t.calibration_run;
  if (!t || !t.calibrating || !r || !r.active) return null;
  const plan = HUD_RUN_PLANS[r.kind] || [];
  const note = String(r.note || ""), bar = note.indexOf(" | ");
  const key = bar > 0 ? note.slice(0, bar) : "", line = bar > 0 ? note.slice(bar + 3) : note;
  const at = Math.max(0, plan.findIndex((p) => p[0] === key));
  const s = r.session;
  const session = s
    ? { label: s.label, axis: String(s.axis || "").toUpperCase(), active: true,
        text: hudMinSec(s.elapsed_s) + " / ~" + hudMinSec(s.expected_s),
        fraction: Math.min(1, Math.max(0, (Number(s.elapsed_s) || 0) / Math.max(1, Number(s.expected_s) || 1))) }
    : { label: r.state === "waiting" ? "WAITING FOR CALIBD" : "FITTING AND DESIGNING", axis: "", active: false,
        text: "TURRET HELD", fraction: 0 };
  const c = t.calibration_record || {};
  return {
    title: "CALIBRATING", kind: r.kind, kindName: hudRunKindName(r.kind),
    line2: hudRunKindName(r.kind) + (plan[at] ? " · " + plan[at][1] : ""),
    record: c.id ? "#" + c.id + " " + c.name : "",
    steps: plan.map((p, i) => ({ label: p[1], state: i < at ? "done" : i === at ? "now" : "next" })),
    session: session, note: line, sessions: Number(r.sessions) || 0,
    elapsed: hudMinSec(r.elapsed_s) + " OF ~" + (HUD_RUN_MINUTES[r.kind] || "?") + " MIN",
    stop: { label: "STOP", command: "stop_calibration", arg: "", kind: "stop",
            note: "ends the session now; both axes held; installs nothing" }
  };
}
// The record's own last run (record.json's last_run, ADR-005 D6), under WHAT #N KNOWS. A run that
// just ended on this record says how long it took too.
function hudCalibrationLastRun(t, record) {
  const l = record && record.last_run;
  const r = t && t.calibration_run;
  if (!l || !l.kind) return null;
  const verdict = String(l.verdict || "");
  const good = !/^NOT |^STOPPED|calibd|UPDATE_PARAMETERS/.test(verdict) && verdict !== "";
  const date = String(l.date || "").slice(5);
  const ended = r && !r.active && r.kind === l.kind && r.verdict && verdict.indexOf(String(r.verdict).split(";")[0]) === 0;
  return { text: hudRunKindName(l.kind) + " · " + (verdict || "NO VERDICT"), tone: good ? "good" : "warn",
           elapsed: ended ? hudMinSec(r.elapsed_s) : date };
}

function hudSpeedRows(t) {
  t = t || {};
  const round = (x) => Math.round(x * 10) / 10;
  return HUD_SPEED_SETTINGS.map((s) => {
    const v = t[s.value], base = t[s.base], max = t[s.max];
    const known = typeof v === "number" && v > 0;
    const hasMax = typeof max === "number" && max > 0;
    const down = known ? round(Math.max(HUD_SPEED_MIN_DEG_S, v - s.step)) : null;
    const up = known && hasMax ? round(Math.min(max, v + s.step)) : null;
    return {
      key: s.key, label: s.label,
      value: known ? v : null,
      base: typeof base === "number" && base > 0 ? base : null,
      max: hasMax ? max : null,
      // Each arrow is the exact command it sends; null when it would not change anything.
      down: down !== null && down < v - 1e-9 ? s.key + "=" + down : null,
      up: up !== null && up > v + 1e-9 ? s.key + "=" + up : null,
      reset: known && typeof base === "number" && Math.abs(v - base) > 1e-6 ? s.key + "=default" : null
    };
  });
}

// One policy exists today (perception_v1.json: AUTO_SELECT_SINGLE). The row is a placeholder for the
// choice the owner expects later, so it is shown, named and inert rather than invented.
const HUD_TARGET_POLICY = { label: "TARGET POLICY", value: "ONE PERSON, ALONE 0.5 S",
                            note: "more policies later" };

// --- the stats overlay ("stats for nerds") ----------------------------------------------------
// Off by default, per browser. It replaced both the DIAG drawer and the /dashboard page (owner,
// 2026-10-03), after a field-by-field audit: fields that are constant on this station (installation
// pose, payload verification, the GM6020's torque), legacy v1 tracking state, and anything the HUD
// already shows were left out; what remains is here and nowhere else.
function hudStatsSections(t) {
  t = t || {};
  const deg = (r, dp) => (typeof r === "number" && Number.isFinite(r)
    ? (r * 57.29577951308232).toFixed(dp === undefined ? 1 : dp) : "--");
  const n = (v, dp, unit) => (typeof v === "number" && Number.isFinite(v)
    ? v.toFixed(dp || 0) + (unit || "") : "--");
  const age = (ms) => (typeof ms === "number" && ms >= 0 ? ms + " ms" : "--");
  const control = hudDiagRows(t).filter((kv) => kv[0] !== "MODE / PHASE" && kv[0] !== "IMU");
  control.push(["FEEDBACK AGE", age(t.feedback_age_ms)]);
  control.push(["CONTROL CYCLE", n(t.control_cycle_us, 0, " us")]);
  control.push(["SUPERVISORY", String(t.supervisory_state || "--")]);

  const nf = t.inference || {};
  const streams = Array.isArray(t.video_streams) ? t.video_streams : [];
  const vision = [
    ["PUBLISHER", t.vision_connected ? "CONNECTED" : "NOT CONNECTED"],
    ["MEASUREMENTS", n(t.vision_frames) + "  (" + n(t.vision_dropped) + " dropped)"],
    ["NETWORK", nf.present ? String(nf.adapter || "?").toUpperCase() + "  " + n(nf.inference_fps, 1, " Hz") +
                             "  " + n(nf.model_inference_ms, 1, " ms") : "NO REPORT"]
  ].concat(streams.map((s) => ["STREAM " + String(s.role || "?").toUpperCase(),
    (s.width && s.height ? s.width + "x" + s.height : "--") + "  " + n(s.delivered_fps, 1, " fps") +
    (s.running ? "" : "  (stopped)")]));

  const selection = [
    ["VISIBILITY", String(t.selection_visibility || "--")],
    ["LAST SEEN", age(t.selection_last_seen_age_ms) + "  predicted " + age(t.prediction_age_ms)],
    ["AMBIGUITY", (t.selection_ambiguous ? "AMBIGUOUS" : "CLEAR") + "  reacq " +
                  n(t.reacquisition_score, 2) + "  margin " + n(t.ambiguity_margin, 2)],
    // The installation pose is identity on this station, so this is the line of sight in the base frame.
    ["TARGET LOS AZ / EL", deg(t.target_az_world_rad) + " / " + deg(t.target_el_world_rad) + " DEG (base)"],
    ["INTENT", String(t.intent_source || "--") + " / " + String(t.intent_type || "--") + "  " +
               String(t.confidence_band || "") + "  " + String(t.intent_reason || "")]
  ];

  const axes = [
    ["ASKED YAW / PITCH", t.intent_has_joint_target
      ? deg(t.intent_q_yaw_rad) + " / " + deg(hudPitch(t, t.intent_q_pitch_rad)) + " DEG" : "none"],
    ["RATE YAW / PITCH", deg(t.v_yaw_rad_s) + " / " +
      deg(typeof t.v_pitch_rad_s === "number" ? t.v_pitch_rad_s * HUD_PITCH_UP : null) + " DEG/S"],
    ["PITCH TO LIMIT", deg(t.soft_limit_distance_pitch_rad) + " DEG"],
    // Casual inspection (owner, 2026-10-03): the drives' own sensors, against the supervisor's trip.
    // The GM6020 sends a raw byte, about deg C, which the project does not call calibrated.
    ["MOTOR TEMP YAW / PITCH", (typeof t.temp_yaw_c === "number" ? n(t.temp_yaw_c, 0, "°C")
        : (typeof t.temp_raw_yaw === "number" && t.temp_raw_yaw >= 0
           ? "≈" + t.temp_raw_yaw + "°C (raw)" : "--")) + " / " + n(t.temp_pitch_c, 0, "°C") +
      (typeof t.motor_overtemp_c === "number" && t.motor_overtemp_c > 0
        ? "  (trip " + t.motor_overtemp_c.toFixed(0) + "°C)" : "")],
    ["YAW CURRENT", n(t.current_a_yaw, 2, " A")],
    ["PITCH TORQUE", n(t.effort_pitch, 2, " Nm")],
    ["PAYLOAD PROFILE", String(t.payload_profile_name || "none")]
  ];

  const roam = [
    ["PATTERN", String(t.roam_pattern || "--") + (t.roam_sweep_direction
      ? (t.roam_sweep_direction > 0 ? "  +" : "  -") : "")],
    ["PROGRESS", n(typeof t.roam_progress === "number" ? t.roam_progress * 100 : null, 0, "% of this turn")],
    ["WAYPOINT YAW", typeof t.roam_target_yaw_rad === "number"
      ? hudWrapDeg(t.roam_target_yaw_rad * 57.29577951308232).toFixed(1) + " DEG" : "--"],
    ["JOG LEASE", t.manual_lease_active ? n(t.manual_lease_remaining_ms, 0, " ms") + "  " +
                                         String(t.manual_profile || "") : "idle"]
  ];

  const buses = Array.isArray(t.can_buses) && t.can_buses.length ? t.can_buses
    : (t.can_available ? [{ device: t.can_device, up: t.can_up, state: t.can_state,
        rx_frames: t.can_rx_frames, rx_error_frames: t.can_rx_error_frames, tx_frames: t.can_tx_frames,
        tx_failed: t.can_tx_failed, last_rx_age_ms: t.can_last_rx_age_ms }] : []);
  const busState = (s) => (["ERROR-ACTIVE", "ERROR-WARNING", "ERROR-PASSIVE", "BUS-OFF", "STOPPED",
                            "SLEEPING"][s] || "UNKNOWN");
  const can = buses.length ? buses.map((b) => [String(b.device || "?").toUpperCase(),
    (b.up ? busState(b.state) : "DOWN") + "  rx " + n(b.rx_frames) + " (" + n(b.rx_error_frames) +
    " err)  tx " + n(b.tx_frames) + " (" + n(b.tx_failed) + " fail)  " + age(b.last_rx_age_ms)])
    : [["CAN", "no CAN link reported"]];

  const ack = t.cmd_ack_command ? [["LAST COMMAND", String(t.cmd_ack_command) + "  " +
    (t.cmd_ack_accepted === 1 ? "ACCEPTED" : t.cmd_ack_accepted === 0 ? "REFUSED" : "--") +
    (t.cmd_ack_reason ? "  " + String(t.cmd_ack_reason) : "")]] : [];

  const events = (Array.isArray(t.events) ? t.events.slice() : []).reverse().map((e) => [
    (typeof t.ts_ns === "number" && typeof e.t_ns === "number"
      ? "-" + Math.max(0, (t.ts_ns - e.t_ns) / 1e9).toFixed(0) + " S" : "--"),
    String(e.event || "?") + (e.detail ? "  " + String(e.detail) : "")]);

  return [
    { title: "CONTROL", rows: control },
    { title: "VISION", rows: vision },
    { title: "SELECTION", rows: selection },
    { title: "AXES", rows: axes },
    { title: "ROAM / MANUAL", rows: roam },
    { title: "CAN", rows: can },
    { title: "EVENTS", rows: ack.concat(events.length ? events : [["--", "no events yet"]]) }
  ];
}


// Display origin only. Control, calibration and API joint angles stay raw.
function hudPitchCenter(t) {
  if (!t || t.soft_limits_valid !== true || !Number.isFinite(t.q_soft_min_pitch_rad) ||
      !Number.isFinite(t.q_soft_max_pitch_rad) ||
      !(t.q_soft_max_pitch_rad > t.q_soft_min_pitch_rad)) return null;
  return .5 * (t.q_soft_min_pitch_rad + t.q_soft_max_pitch_rad);
}
// Displayed pitch is UP-POSITIVE, whatever the joint's sign (owner, 2026-10-02: negative means the
// camera points down). The joint's measured screen sign (direction_contract: positive CyberGear pitch
// points the camera down) is what turns one into the other, so a remounted drive changes one constant.
const HUD_PITCH_UP = -otaJointScreenSign.pitch;
function hudPitch(t, raw) {
  const center = hudPitchCenter(t);
  if (center === null || !Number.isFinite(raw)) return null;
  const v = (raw - center) * HUD_PITCH_UP;
  return Math.abs(v) < 1e-12 ? 0 : v;   // no "-0.00" for a camera that is level
}
// The displayed pitch range, low end first, whichever joint limit each end came from.
function hudPitchRange(t) {
  const a = hudPitch(t, t && t.q_soft_min_pitch_rad), b = hudPitch(t, t && t.q_soft_max_pitch_rad);
  return (a === null || b === null) ? null : { lo: Math.min(a, b), hi: Math.max(a, b) };
}
// Yaw on a continuous axis, as an angle: (-180, 180].
function hudWrapDeg(d) {
  if (!Number.isFinite(d)) return d;
  const w = ((d + 180) % 360 + 360) % 360 - 180;
  return w === -180 ? 180 : w;
}

function hudDiagRows(t) {
  // §13: DIAG is "engineering telemetry". Read-only, and deliberately the fields an operator is asked to
  // quote when something behaves oddly - rates and limits rather than impressions. Anything the snapshot
  // does not carry shows as "--", never as a zero that would look like a measured stillness.
  t = t || {};
  const d = (r) => (typeof r === "number" ? r * 57.29577951308232 : null);
  const num = (v, dp) => (typeof v === "number" ? d(v).toFixed(dp === undefined ? 2 : dp) : "--");
  return [
    ["MODE / PHASE", String(t.operating_mode || "--") + " / " + String(t.mode_phase || "--")],
    ["Q YAW / PITCH", num(t.q_yaw_rad) + " / " + num(hudPitch(t, t.q_pitch_rad)) + " DEG"],
    ["REF YAW / PITCH", num(t.q_ref_yaw_rad) + " / " + num(hudPitch(t, t.q_ref_pitch_rad))],
    ["CMD RATE YAW", num(t.q_ref_rate_yaw_rad_s) + " DEG/S"],
    ["CMD ACCEL YAW", num(t.q_ref_accel_yaw_rad_s2) + " DEG/S2"],
    ["LIMITS YAW", t.yaw_envelope === "none"
      ? "BAND " + num(t.yaw_band_min_rad, 1) + " ... " + num(t.yaw_band_max_rad, 1)
        + " DEG (no boundary)"
      : num(t.q_soft_min_yaw_rad, 1) + " ... " + num(t.q_soft_max_yaw_rad, 1) + " DEG"],
    ["LIMITS PITCH", (hudPitchRange(t) ? num(hudPitchRange(t).lo, 1) + " ... " + num(hudPitchRange(t).hi, 1) : "--") + " DEG"],
    ["TRACK RATE", (typeof t.camera_fps === "number" ? t.camera_fps.toFixed(1) : "--") + " HZ"],
    ["SELECTED CONF", (typeof t.selected_confidence === "number"
                        ? Math.round(t.selected_confidence * 100) + "%" : "--")],
    ["PREDICTION HORIZON", (typeof t.prediction_horizon_ms === "number"
                            ? String(t.prediction_horizon_ms) + " MS" : "--")],
    ["ESTIMATOR NIS", Number.isFinite(t.estimator_mahalanobis) ? t.estimator_mahalanobis.toFixed(2) : "--"],
    ["PROCESS NOISE SCALE", Number.isFinite(t.estimator_process_noise_scale) ? t.estimator_process_noise_scale.toFixed(2) : "--"],
    ["ESTIMATOR REJECTS", Number.isFinite(t.estimator_rejected) ? String(t.estimator_rejected) : "--"],
    // §10: with no cue the page used to say nothing, and "nothing" is how a broken intrinsics
    // match hid until somebody noticed the box was missing. The controller states a reason, so
    // the page shows it. LIVE rather than OK: §10 reserves unambiguous words for observations.
    ["PREDICTION", (t.prediction && t.prediction.valid === true) ? "LIVE"
                    : ((t.prediction && t.prediction.reason)
                       ? String(t.prediction.reason) : "--")],
    // Geometry staleness belongs on the engineering panel: every pixel->ray conversion the HUD draws
    // rests on this file, and "measured once, eight months ago" changes how much the centring margin
    // means. Unknown is shown as UNKNOWN, never as a fresh zero.
    // The limit, not just the effort. "CMD RATE YAW" says what the controller asked for; without the
    // ceiling in force beside it, a station held at a third of its configured tracking speed looks like a
    // sluggish controller rather than like a number on the screen. Unknown is UNKNOWN, never 0 - a zero
    // ceiling would read as "forbidden to move", which is a different claim entirely.
    // 200 Hz as the architecture measures it: not "did a cycle take longer than the period" (this host
    // runs ~198 Hz constantly and the design forgives that), but how many consecutive cycles blew the
    // grace, against the grace itself and the count that triggers a Hold. "0/5" is healthy, not empty.
    ["LOOP DEADLINE", (typeof t.control_deadline_misses === "number" &&
                       typeof t.control_deadline_miss_limit === "number"
      ? t.control_deadline_misses + "/" + t.control_deadline_miss_limit +
        "  (+" + (t.control_deadline_grace_us || 0) + "us grace)"
      : "UNKNOWN")],
    // NOT a ceiling, and the wording is the point. This is SafetyEnvelope's v_max, which the code reaches
    // only when travel limits are unknown (safety_envelope.hpp:120 - if (!lim.valid) return p_.v_max_rad_s),
    // and it is written by apply_payload_derate(), not by any mode path. With valid soft limits the speed
    // comes from the braking model against real travel, so this value is not binding. Round 36 measured the
    // tracking reference at 18.56 deg/s while this field read 10.0, so calling it a "ceiling" told the
    // operator the opposite of what the machine was doing. Unknown stays UNKNOWN, never 0.
    // The ceiling that actually binds. Round 40 traced the tracking reference to this value: it is
    // min(hold speed, payload profile v_max) and it is applied to the AUTO_TRACK proposal before the
    // confidence derate, so it answers "why will it not keep up" in a way no other field on this panel can.
    // It is a safety constant, not a tuning knob - which is precisely why it belongs where the operator can
    // read it and disagree with it.
    ["SPEED CEILING", (typeof t.effective_speed_ceiling_deg_s === "number"
      ? t.effective_speed_ceiling_deg_s.toFixed(1) + " DEG/S  (min of hold + payload profile)"
      : "UNKNOWN")],
    ["ENVELOPE V-MAX", (typeof t.envelope_v_max_deg_s === "number"
      ? t.envelope_v_max_deg_s.toFixed(1) + " DEG/S" +
        (t.soft_limits_valid === true ? "  (not in force)"
                                      : "  (FALLBACK IN FORCE: travel limits unknown)") +
        (typeof t.intent_velocity_scale === "number"
          ? "  AUTH " + Math.round(t.intent_velocity_scale * 100) + "%" : "")
      : "UNKNOWN")],
    ["GEOMETRY AGE", (t.camera && typeof t.camera.measurement_age_ms === "number")
      ? (t.camera.measurement_age_ms >= 86400000
          ? (t.camera.measurement_age_ms / 86400000).toFixed(2) + " D"
          : (t.camera.measurement_age_ms / 3600000).toFixed(1) + " H")
      : "UNKNOWN"],
    ["IMU", imuLabel(t.imu)]
  ];
}

// The IMU chip has four states because the two absences mean different work: a station with no
// IMU configured needs a deployment change, one with a trace and no samples needs the acquisition
// process looked at. Collapsing them into "ABSENT" would send the operator to the wrong place.
// A rate nobody measured yet says "rate n/m", never "0 hz": zero is a measurement, and this is
// not one.
function imuLabel(imu) {
  // No block at all is §20's own absence, and it keeps the word the dashboard has always used.
  if (!imu) return "ABSENT";
  // A block that says "nothing was configured here" is a deployment fact, not a dead sensor.
  if (imu.configured === false) return "NOT CONFIGURED";
  if (!imu.present) return "NO SAMPLES";
  if (!imu.fresh) return "STALE " + (typeof imu.age_ms === "number" ? imu.age_ms.toFixed(0) + "ms" : "?");
  const rate = typeof imu.rate_hz === "number" ? imu.rate_hz.toFixed(0) + "HZ" : "RATE N/M";
  const acc = typeof imu.game_rv_accuracy === "number" ? "/A" + imu.game_rv_accuracy : "";
  const gaps = (imu.stats && imu.stats.gaps) ? " G" + imu.stats.gaps : "";
  return "FRESH " + rate + acc + gaps;
}

// --- §10 prediction cue ----------------------------------------------------
//
// The one element on this page whose colour is a safety statement: §10 says the prediction "must not
// be green", because green on this display means measured - something the camera sees now. A
// prediction drawn in green is an intention wearing the uniform of an observation, and the operator
// cannot tell them apart at a glance. So the colour assertions below are not decoration.
function hudPredictionBox(o) {
  // This is a geometric prediction used by the controller. Overlap with the
  // measured target is valid; moving the cue to clear a box invents an offset.
  if (!o || !Number.isFinite(o.cx) || !Number.isFinite(o.cy) || !(o.w > 0) || !(o.h > 0)) return null;
  return { x: o.cx - o.w / 2, y: o.cy - o.h / 2, w: o.w, h: o.h,
           cx: o.cx, cy: o.cy, shifted: false };
}

function hudPredictionSvg(b, C, o) {
  // §10's shape: amber dashed square, small amber + at its centre, small PRED label.
  if (!b) return "";
  const amber = C.amber;
  const parts = [
    '<rect x="' + b.x + '" y="' + b.y + '" width="' + b.w + '" height="' + b.h +
      '" fill="none" stroke="' + amber + '" stroke-width="3" stroke-dasharray="6 4" opacity=".92"/>',
    '<line x1="' + (b.cx - 7) + '" y1="' + b.cy + '" x2="' + (b.cx + 7) + '" y2="' + b.cy +
      '" stroke="' + amber + '" stroke-width="3"/>',
    '<line x1="' + b.cx + '" y1="' + (b.cy - 7) + '" x2="' + b.cx + '" y2="' + (b.cy + 7) +
      '" stroke="' + amber + '" stroke-width="3"/>',
    '<text class="tlbl" x="' + (b.x + b.w / 2) + '" y="' + (b.y - 5) +
      '" text-anchor="middle" fill="' + amber + '">PRED</text>'
  ];
  // "A long error vector across the image is not shown by default. If a short connector is used, it
  // should be very subtle." So: only when the two are already close, and at a quarter opacity. When
  // the prediction is far away - mid-dart, which is exactly when it is most tempting to draw the
  // line - the cue stands on its own.
  if (o && o.near && o.near.length === 2) {
    const d = Math.hypot(o.near[0] - b.cx, o.near[1] - b.cy);
    if (d <= (o.nearMax || 140.0)) {
      parts.unshift('<line x1="' + o.near[0] + '" y1="' + o.near[1] + '" x2="' + b.cx + '" y2="' +
                    b.cy + '" stroke="' + amber + '" stroke-width="1" opacity=".28"/>');
    }
  }
  return parts.join("");
}

// --- §11 field-of-regard inset ------------------------------------------------
//
// Everything in this inset is in LOGICAL JOINT DEGREES, which is what §11.3 asks for and also the
// only space this station can honestly fill: the camera-to-axis boresight is not separable from the
// principal point at the spans the theodolite probe reaches, so an envelope drawn over the picture
// would inherit an offset nobody has measured. In joint degrees every number comes from the encoders,
// and the tape caveat - "JOINT TRAVEL, NOT HEADING" - applies here too: the axes are labelled by
// their own travel, and no cardinal direction appears anywhere.
//
// The scale is ONE number for both axes. Fitting yaw and pitch independently would fill the box more
// attractively and would make the white FOV rectangle a lie - the rectangle's job is to show how big
// the camera's view is next to the region the turret can point, and that comparison is only true if
// both axes share a scale. So the envelope is letterboxed instead of stretched, and the test asserts
// the aspect ratio of the rectangle rather than how nicely it fills the box.
function hudForInset(o) {
  if (!o || !Array.isArray(o.pts) || o.pts.length < 3 || !(o.hfovDeg > 0) || !(o.vfovDeg > 0) ||
      !Array.isArray(o.los)) return null;
  const vw = o.vw, vh = o.vh;
  if (!(vw > 0) || !(vh > 0)) return null;

  // The region the map may use (§11.2: 25-27% wide, 20-23% tall, lower left, above the §12 status
  // strip). Nothing is drawn for the region itself (owner, 2026-10-21: the box was bigger than the map
  // and not needed): the map is sized into it and anchored to its bottom-left corner, and the legend
  // row above the map is all the region's top band holds.
  const w = vw * 0.26, h = vh * 0.215;
  const x = vw * 0.015;                            // "lower left", clear of the bezel
  const y = vh - h - vh * 0.055;                   // above the §12 status strip
  const titleH = 14;                               // the legend row
  const room = { w: w, h: h - titleH };
  if (!(room.w > 0) || !(room.h > 0)) return null;

  // A continuous yaw axis: the map is the whole circle, -180..180, at the envelope's pitch range, and
  // every yaw on it is an angle rather than a count of turns (owner, 2026-10-02: the map used to be
  // the +/-90 deg reference band, so the turret at +104 deg was drawn off the map).
  const ring = !!o.continuousYaw;
  const wrapYaw = (pt) => (ring && Array.isArray(pt) ? [hudWrapDeg(pt[0]), pt[1]] : pt);
  if (ring) {
    const ps = o.pts.map((p) => p[1]);
    const lo = Math.min.apply(null, ps), hi = Math.max.apply(null, ps);
    o = Object.assign({}, o, { pts: [[-180, lo], [180, lo], [180, hi], [-180, hi]],
                               los: wrapYaw(o.los), target: wrapYaw(o.target), pred: wrapYaw(o.pred) });
  }
  let minY = Infinity, maxY = -Infinity, minP = Infinity, maxP = -Infinity;
  for (const pt of o.pts) {
    // typeof checks, not isFinite: in JavaScript isFinite(null) is TRUE, because Number(null) is 0.
    // A malformed vertex would otherwise have been plotted at yaw 0 as a legitimate corner, which is
    // the worst kind of wrong on a map whose entire job is saying where the turret may point.
    if (!Array.isArray(pt) || pt.length < 2 || typeof pt[0] !== "number" ||
        typeof pt[1] !== "number" || !isFinite(pt[0]) || !isFinite(pt[1])) return null;
    minY = Math.min(minY, pt[0]); maxY = Math.max(maxY, pt[0]);
    minP = Math.min(minP, pt[1]); maxP = Math.max(maxP, pt[1]);
  }
  const spanY = Math.max(1e-6, maxY - minY), spanP = Math.max(1e-6, maxP - minP);
  const k = Math.min(room.w / spanY, room.h / spanP);          // the one shared scale
  // The plot is the map itself: no letterbox margins to float in.
  const plot = { x: x, y: y + h - spanP * k, w: spanY * k, h: spanP * k };
  const cx = plot.x + plot.w / 2, cy = plot.y + plot.h / 2;
  const midY = (minY + maxY) / 2, midP = (minP + maxP) / 2;
  // The inset is spatial: left/right/up/down match the camera aim and D-pad.
  // Numeric labels remain joint degrees. Both conversions use the same measured
  // signs as the D-pad and travel tapes.
  // Pitch arrives up-positive (hudPitch), so up the map is up.
  const toPx = (yawDeg, pitchDeg) => [
    cx + (yawDeg - midY) * k * otaJointScreenSign.yaw,
    cy - (pitchDeg - midP) * k
  ];

  const clampMark = (pt) => {
    // Off-map is information, not an error: a target the axis cannot reach is exactly what an
    // operator needs to see, and silently dropping it would make the inset read as "no target".
    // So it is pinned to the border and flagged, which is the same honesty rule as the off-screen
    // target cue in the main view.
    const raw = toPx(pt[0], pt[1]);
    const off = raw[0] < plot.x || raw[0] > plot.x + plot.w ||
                raw[1] < plot.y || raw[1] > plot.y + plot.h;
    return { x: Math.min(Math.max(raw[0], plot.x), plot.x + plot.w),
             y: Math.min(Math.max(raw[1], plot.y), plot.y + plot.h),
             off: off, yawDeg: pt[0], pitchDeg: pt[1] };
  };

  const los = clampMark(o.los);
  const fovW = o.hfovDeg * k, fovH = o.vfovDeg * k;            // §11.3: size from effective HFOV/VFOV
  const fov = { x: los.x - fovW / 2, y: los.y - fovH / 2, w: fovW, h: fovH };
  // On the ring the view across +/-180 is one view: the part past one edge is drawn at the other.
  let fovWrap = null;
  if (ring) {
    const turn = 360 * k;
    if (fov.x < plot.x) fovWrap = Object.assign({}, fov, { x: fov.x + turn });
    else if (fov.x + fov.w > plot.x + plot.w) fovWrap = Object.assign({}, fov, { x: fov.x - turn });
  }
  const envPx = o.pts.map((pt) => { const q = toPx(pt[0], pt[1]); return { x: q[0], y: q[1] }; });
  const ex = envPx.map((p) => p.x), ey = envPx.map((p) => p.y);
  const g = {
    x: x, y: y, w: w, h: h, plot: plot, scale: k, ring: ring,
    envPx: envPx,
    // The drawn map's box (the plot, since the map is sized to it); the legend anchors to this.
    map: { x: Math.min.apply(null, ex), y: Math.min.apply(null, ey),
           w: Math.max.apply(null, ex) - Math.min.apply(null, ex),
           h: Math.max.apply(null, ey) - Math.min.apply(null, ey) },
    fov: fov, fovWrap: fovWrap,
    los: los,
    target: Array.isArray(o.target) ? clampMark(o.target) : null,
    pred: Array.isArray(o.pred) ? clampMark(o.pred) : null,
    titleH: titleH
  };
  return g;
}

function hudForInsetSvg(g, C) {
  if (!g) return "";
  const pts = g.envPx.map((p) => p.x.toFixed(1) + "," + p.y.toFixed(1)).join(" ");
  const parts = [
    // "It is not a full dashboard card" (§11.2), and since 2026-10-21 not a box at all (owner): no
    // panel, no title, no "SAFE ENVELOPE" caption. The envelope itself carries the low-opacity dark
    // underlay that keeps it readable over the video, then its green fill and outline.
    '<polygon points="' + pts + '" fill="' + C.black + '" fill-opacity=".28" stroke="none"/>',
    '<polygon points="' + pts + '" fill="' + C.green + '" fill-opacity=".10" stroke="' + C.green +
      '" stroke-width="1" opacity=".85"/>',
    // The view rectangle is clipped to the map; on a ring its overhang reappears at the other edge.
    '<clipPath id="for-plot-clip"><rect x="' + g.plot.x + '" y="' + (g.plot.y - g.plot.h) +
      '" width="' + g.plot.w + '" height="' + (3 * g.plot.h) + '"/></clipPath>',
    [g.fov].concat(g.fovWrap ? [g.fovWrap] : []).map((r) =>
      '<rect x="' + r.x + '" y="' + r.y + '" width="' + r.w + '" height="' + r.h +
      '" fill="none" stroke="' + C.white + '" stroke-width="1" opacity=".95"' +
      (g.ring ? ' clip-path="url(#for-plot-clip)"' : '') + '/>').join(""),
    '<line x1="' + (g.los.x - 4) + '" y1="' + g.los.y + '" x2="' + (g.los.x + 4) + '" y2="' +
      g.los.y + '" stroke="' + C.white + '" stroke-width="1.2"/>',
    '<line x1="' + g.los.x + '" y1="' + (g.los.y - 4) + '" x2="' + g.los.x + '" y2="' +
      (g.los.y + 4) + '" stroke="' + C.white + '" stroke-width="1.2"/>'
  ];
  if (g.target) {
    parts.push('<circle cx="' + g.target.x + '" cy="' + g.target.y + '" r="4" fill="none" stroke="' +
               C.green + '" stroke-width="1.4"' + (g.target.off ? ' opacity=".45"/>' : '/>'));
  }
  if (g.pred) {
    // Amber, and shaped differently from the target marker: two green symbols side by side would put
    // an intention and a measurement in the same uniform, which §10 already forbids in the main view.
    const d = 4.5, q = g.pred;
    parts.push('<path d="M' + q.x + ' ' + (q.y - d) + 'L' + (q.x + d) + ' ' + q.y + 'L' + q.x + ' ' +
               (q.y + d) + 'L' + (q.x - d) + ' ' + q.y + 'Z" fill="none" stroke="' + C.amber +
               '" stroke-width="1.4"' + (q.off ? ' opacity=".45"/>' : '/>'));
  }
  parts.push(hudForLegendSvg(g, C));
  return parts.join("");
}

// §11's "short legend": one row sitting on the drawn map's top edge, its right end on the map's right
// edge, so it belongs to the map instead of floating over the envelope's corner or the empty box above
// a letterboxed map (owner, 2026-10-21). Laid out right to left from that edge; text.flbl is 9 px
// monospace with .06em spacing.
const HUD_FOR_LEGEND_CHAR_PX = 9 * 0.66;
function hudForLegendSvg(g, C) {
  const cy = Math.max(g.y + 6, g.map.y - 7);
  const marks = {
    FOV: (sx) => '<line x1="' + (sx - 4.5) + '" y1="' + cy + '" x2="' + (sx + 4.5) + '" y2="' + cy +
      '" stroke="' + C.white + '" stroke-width="1"/>',
    TARGET: (sx) => '<circle cx="' + sx + '" cy="' + cy + '" r="3.4" fill="none" stroke="' + C.green +
      '" stroke-width="1.2"/>',
    PRED: (sx) => '<path d="M' + sx + ' ' + (cy - 4) + 'L' + (sx + 4) + ' ' + cy + 'L' + sx + ' ' +
      (cy + 4) + 'L' + (sx - 4) + ' ' + cy + 'Z" fill="none" stroke="' + C.amber + '" stroke-width="1.2"/>'
  };
  const out = [];
  const labels = ["PRED", "TARGET", "FOV"];
  const width = labels.reduce((s, l) => s + l.length * HUD_FOR_LEGEND_CHAR_PX + 8 + 4.5 + 15, -15);
  // A map narrower than the legend: keep the row inside the box rather than off its left side.
  let right = Math.max(g.map.x + g.map.w, g.x + 4 + width);
  for (const label of labels) {
    const tx = right - label.length * HUD_FOR_LEGEND_CHAR_PX, sx = tx - 8;
    out.unshift(marks[label](sx) + '<text class="flbl" x="' + tx.toFixed(1) + '" y="' + (cy + 3) +
                '" fill="' + C.dim + '">' + label + '</text>');
    right = sx - 5 - 10;
  }
  return out.join("");
}

// --- §5 / §6 travel tapes --------------------------------------------------
//
// Geometry and drawing, both as pure functions, deliberately. The revision specifies these tapes
// numerically - "upper 10-15% of the viewport", "middle 55-60% of the image width", endpoints that
// "always show the software-safe travel limits" - and a claim written that specific is supposed to be
// checkable. Keeping the maths and the markup out of the render path means node can execute them
// against a real telemetry payload and assert the result, which is the closest thing to looking at
// the page that exists in this environment.
// HUD_R2D is declared above, beside the other shared constants; declaring it again here would be a
// SyntaxError at load, which in a page script means the whole HUD silently draws nothing.

function hudTickSteps(spanDeg, px) {
  // "Fine tick marks at small angular increments; coarse ticks and labels at meaningful intervals"
  // is not a number, so the number here is chosen from what the tape can actually show: the smallest
  // step that keeps labels at least 52 px apart, which is roughly the width of "+120 deg" at the
  // label size in §16. A fixed 20 deg would either collide on a narrow safe range or produce four
  // ticks across a 200 deg one.
  const steps = [5, 10, 15, 20, 30, 45, 60, 90];
  let coarse = steps[steps.length - 1];
  for (let i = 0; i < steps.length; ++i) {
    if (spanDeg > 0 && (steps[i] / spanDeg) * px >= 52.0) { coarse = steps[i]; break; }
  }
  return { coarse: coarse, fine: Math.max(1.0, coarse / 4.0) };
}

function hudTravelTape(o) {
  // One function for both tapes: the revision gives the yaw tape and the pitch tape the same
  // content and the same hierarchy, and a second near-identical implementation is how the two drift
  // apart into showing different truths about the same travel.
  //
  //   o = { horizontal, x, y, length, minDeg, maxDeg, valueDeg, valid }
  //
  // Returns null when there is no ranged travel to show. That is a real state, not an error: before
  // homing, `soft_limits_valid` is false and the bounds are unset, and drawing invented endpoints
  // would name a limit this machine was never homed to. The caller draws the refusal instead.
  if (!o || !o.valid || !(o.maxDeg > o.minDeg) || !(o.length > 0)) return null;

  const span = o.maxDeg - o.minDeg;
  // How much travel the window shows. The owner's question -- "why 40 deg? that is
  // neither bigger nor smaller than the FOV on purpose" -- was the whole objection: a
  // made-up window size makes the tape a decorative ruler. The window is therefore the
  // CAMERA'S OWN FIELD OF VIEW on that axis (the commissioned `effective_hfov_deg` /
  // `effective_vfov_deg` the safe-envelope polygon already uses), so the tape shows
  // exactly the arc the operator can see, the caret is the boresight at its centre, and
  // the ruler slides under it as the view sweeps past the travel. Before the camera has
  // reported a usable FOV there is nothing to inherit, and the tape says which source it
  // used rather than quietly picking a number.
  const fov = Number.isFinite(o.windowDeg) ? o.windowDeg : 0;
  const windowDeg = Math.min(span, fov > 0 ? fov : Math.max(30, span / 4));
  const windowSource = fov > 0 ? (fov >= span ? "travel" : "fov") : "fallback";
  const steps = hudTickSteps(windowDeg, o.length);
  // Yaw is drawn in joint degrees with its measured screen sign; pitch arrives already up-positive
  // (hudPitch), so up the screen is always up the scale.
  const screenSign = o.horizontal ? otaJointScreenSign.yaw : -1;

  // The MARKER never moves and the SCALE always slides (owner, 2026-09-28, second pass:
  // "在一定角度之后 marker 就会动 —— 我希望 marker 永远不动，只动条带"). The first pass clamped
  // the window inside the travel, which held the caret centred mid-travel but shoved it aside
  // near an end. He rejected that, and with it the dead region I would have had to draw past
  // the end: past the end this tape simply ROLLS OVER, which is what a cyclic axis's ruler
  // is. The window is pinned to the value and never clamped, and the degrees beyond an
  // endpoint are the degrees at the other end -- the seam is a real place on a real axis.
  const lo = o.horizontal ? o.x : o.y;
  const hi = o.horizontal ? o.x + o.length : o.y + o.length;
  const mid = (lo + hi) / 2;
  const half = windowDeg / 2;
  const slope = screenSign * o.length / windowDeg;   // px per degree, direction included
  const centreDeg = Number.isFinite(o.valueDeg) ? o.valueDeg : (o.minDeg + o.maxDeg) / 2;
  const at = (deg) => mid + (deg - centreDeg) * slope;
  // Cyclic coordinates: the declared travel is one cycle of this ruler, period `span`. yaw
  // is a continuous axis so wrapping is what the world already does; pitch is physically
  // blocked and usually never reaches the seam, but it is drawn by the same rule -- one
  // widget, one behaviour, no second design somebody has to remember.
  const wrap = (deg) => {
    const w = (deg - o.minDeg) % span;
    return o.minDeg + (w < 0 ? w + span : w);
  };
  // Ticks dissolve into the last stretch of each end rather than being cut off: that is
  // how a tape says "there is more of this" without spending an element on the idea.
  const FADE = Math.max(18, o.length * 0.09);  // proportional: an absolute px band would
  // appear or vanish depending on how wide the browser made the tape
  const opacityAt = (pos) => {
    const d = Math.min(pos - lo, hi - pos);
    if (d <= 0) return 0;
    return d >= FADE ? 1 : Math.round((0.15 + 0.85 * d / FADE) * 100) / 100;
  };

  const ticks = [];
  const onGrid = (deg, step) => Math.abs(deg / step - Math.round(deg / step)) < 1e-9;
  // A continuous axis (yaw with no envelope) has no ends: its ruler is the whole circle, and +/-180
  // is a direction like any other, so nothing is drawn or labelled as a limit there.
  const continuous = !!o.continuous;
  const push = (deg, forced) => {
    const pos = at(deg), w = wrap(deg);
    const atSeam = !continuous && (Math.abs(w - o.minDeg) < 1e-6 || Math.abs(w - o.maxDeg) < 1e-6);
    const dup = ticks.filter((t) => Math.abs(t.pos - pos) < 1e-6);   // the seam is ONE place
    if (dup.length) {
      if (forced || atSeam) dup.forEach((t) => {
        t.endpoint = true; t.coarse = true; t.label = hudDegLabel(w, true); });
      return;
    }
    const coarse = forced || atSeam || onGrid(w, steps.coarse);
    const shown = (continuous && Math.abs(Math.abs(w) - 180) < 1e-6) ? "180" : hudDegLabel(w, !!atSeam || !!forced);
    ticks.push({ deg: w, pos: pos, coarse: coarse, endpoint: !!(forced || atSeam),
                 label: coarse ? shown : "" });
  };
  // Every fine step the window shows, indexed in window coordinates, labelled in cycle ones.
  for (let k = Math.floor((centreDeg - half) / steps.fine) - 1;
       k <= Math.ceil((centreDeg + half) / steps.fine) + 1; ++k) push(k * steps.fine, false);
  // The seam itself, drawn even when it misses the grid: where the ruler rolls over is
  // information, and on a continuous axis it is the only "endpoint" there ever is.
  for (let cyc = -2; cyc <= 2 && !continuous; ++cyc) {
    [o.minDeg, o.maxDeg].forEach((lim) => {
      const cand = lim + cyc * span;
      if (cand >= centreDeg - half - steps.fine && cand <= centreDeg + half + steps.fine)
        push(cand, true);
    });
  }
  ticks.sort((a, b) => a.pos - b.pos);

  // §22 asks a DERATE indication to include the relevant travel-tape edge. The tape's ends ARE the soft
  // limits - the same numbers the limiter is acting on - so the honest way to do this is to light up the
  // end being named, not to add a separate marker that could disagree with the scale it sits on.
  // Matched on the degree value rather than on index, because which tick is an endpoint depends on
  // whether the limit happened to fall on a fine step.
  if (typeof o.markDeg === "number") {
    // §22: a DERATE indication names the tape edge it is about, and the tape lights that
    // end amber. Matching on the degree value broke the day the ruler became cyclic --
    // +100 wraps to -100, so the mark matched nothing and the amber vanished silently.
    // What survives the wrap is the PIXEL a limit maps to, plus its whole-cycle images.
    const eps = steps.fine * Math.abs(slope) / 2;
    ticks.forEach((tk) => {
      for (let cyc = -2; cyc <= 2; ++cyc) {
        if (Math.abs(tk.pos - at(o.markDeg + cyc * span)) < eps) {
          // Name the limit that was named: the tick at the seam may have been labelled from
          // the other end of the cycle, and an amber highlight about +100 that reads "-100"
          // is worse than no highlight.
          tk.marked = true; tk.deg = o.markDeg; tk.label = hudDegLabel(o.markDeg, true); break;
        }
      }
    });
  }

  // Only what the window can show is drawn -- a label past an end would land on whatever
  // HUD element lives beside the tape. Survivors carry their own opacity.
  const shown = ticks.filter((tk) => tk.pos >= lo - 0.5 && tk.pos <= hi + 0.5)
                     .map((tk) => {
                       // The fade is for the middle of the scale running out of view. An
                       // endpoint never fades to nothing: the limit you are approaching is
                       // the one label that has to stay readable, and the first version of
                       // this painted it to opacity 0 exactly where it mattered.
                       tk.opacity = tk.endpoint ? Math.max(0.6, opacityAt(tk.pos))
                                                : opacityAt(tk.pos);
                       return tk;
                     });
  const seams = shown.filter((tk) => tk.endpoint).length;

  // Clamped along the tape's own axis. The first version clamped the vertical case between o.x and
  // o.x - the line's own column - because the horizontal variable was reused without being thought
  // about, and every pitch marker collapsed onto the tape's x-coordinate. Hand arithmetic caught it
  // (expected 593.7, produced 1842.0); a test now carries that arithmetic.
  const marker = mid;   // literally always: the caret is the vehicle, the world moves
  // SURVEILLANCE's watch point (owner, 2026-10-05), drawn like a quest marker: inside the window at its
  // angle; outside it, pinned at the end it lies beyond with the angle still to go. A continuous axis
  // counts the short way round, which is the way the turret turns back to it.
  let watch = null;
  if (Number.isFinite(o.watchDeg) && Number.isFinite(o.valueDeg)) {
    let delta = o.watchDeg - o.valueDeg;
    if (continuous) delta = ((delta + 180) % 360 + 360) % 360 - 180;
    const pos = mid + delta * slope;
    const inset = 8;
    const inView = pos >= lo + inset && pos <= hi - inset;
    const side = pos < mid ? -1 : 1;   // which screen end, not which sign of degrees
    watch = { deltaDeg: delta, inView: inView, side: side, hollow: !!o.watchHollow,
              pos: inView ? pos : (side < 0 ? lo + inset : hi - inset),
              label: inView ? "" : hudDegLabel(Math.round(delta), true) };
  }
  return {
    horizontal: !!o.horizontal, x: o.x, y: o.y, length: o.length,
    x1: o.horizontal ? o.x + o.length : o.x, y1: o.horizontal ? o.y : o.y + o.length,
    minDeg: o.minDeg, maxDeg: o.maxDeg, steps: steps, ticks: shown, marker: marker,
    centreDeg: centreDeg, seams: seams, cyclic: true,
    windowDeg: windowDeg, windowSource: windowSource,
    valueDeg: o.valueDeg,
    watch: watch,
    // §6.3: the value box is a dark translucent fill with a thin green outline. Sized for
    // "PITCH -12.3 deg" at the label size, and always placed where it cannot leave the viewport.
    box: { w: 96, h: 34, x: 0, y: 0 },
    note: ""
  };
}

function hudWatchStyle(t) {
  // How SURVEILLANCE's watch point is drawn on the tapes (owner, 2026-10-05): solid in the
  // SURVEILLANCE cycle (watching, returning, or following a target it will return from), where the
  // point is in force; hollow in MANUAL, where it is only a reference while the operator aims; not at
  // all in AUTO_ROAM. null when not drawn.
  t = t || {};
  if (!(t.watch_point_usable === true && Number.isFinite(t.watch_yaw_rad) && Number.isFinite(t.watch_pitch_rad)))
    return null;
  const mode = String(t.operating_mode || "");
  if (mode === "MANUAL") return "hollow";
  if (mode === "SURVEILLANCE" || (mode === "AUTO_TRACK" && t.auto_return_mode === "SURVEILLANCE")) return "solid";
  return null;
}

function hudDegLabel(deg, withDegree) {
  if (!Number.isFinite(deg)) return "--";
  const v = Math.abs(deg) < 1e-9 ? 0 : deg;
  const txt = (v > 0 ? "+" : (v < 0 ? "-" : "")) + Math.abs(v).toFixed(Math.abs(v) % 1 ? 1 : 0);
  return txt + (withDegree ? "\u00b0" : "");
}

function hudTravelTapeSvg(t, C, opts) {
  // Drawing only: every number above came from hudTravelTape, so what the test executes is what the
  // page draws rather than a description of it.
  if (!t) return "";
  const base = C.green, fine = C.dim, lbl = C.green, mark = C.white;
  const parts = [];
  const w = t.horizontal;
  // Every line on these scales is drawn twice: a dark line ~3px wide, then the green one on top of it.
  // That is the whole contrast story over a white curtain or a window -- and it is deliberately not a
  // blurred glow, which reads as decoration and disappears against a highlight.
  const spine = (w ? 'x1="' + t.x + '" y1="' + t.y + '" x2="' + t.x1 + '" y2="' + t.y
                 : 'x1="' + t.x + '" y1="' + t.y + '" x2="' + t.x + '" y2="' + t.y1);
  parts.push('<line ' + spine + '" stroke="' + C.stroke + '" stroke-width="3" opacity=".9"/>');
  parts.push('<line ' + spine + '" stroke="' + base + '" stroke-width="1" opacity=".85"/>');
  t.ticks.forEach((tk) => {
    const len = tk.marked ? 17 : (tk.endpoint ? 13 : (tk.coarse ? 10 : 5));
    const col = tk.marked ? C.amber : (tk.coarse ? base : fine);   // §22: caution is amber
    const geom = (w ? 'x1="' + tk.pos + '" y1="' + t.y + '" x2="' + tk.pos + '" y2="' + (t.y + len)
                  : 'x1="' + t.x + '" y1="' + tk.pos + '" x2="' + (t.x - len) + '" y2="' + tk.pos);
    // Major ticks hold the green; minor ticks keep the hue but drop back, so the scale can be read
    // at a glance instead of as a comb of equal-weight marks.
    const weight = typeof tk.opacity === "number" ? tk.opacity : (tk.coarse || tk.marked ? 1 : 0.55);
    parts.push('<line ' + geom + '" stroke="' + C.stroke + '" stroke-width="2.6" opacity=".85"/>');
    parts.push('<line ' + geom + '" stroke="' + col + '" stroke-width="1" opacity="' + weight + '"/>');
    if (tk.label) {
      parts.push('<text class="tlbl" ' +
        (w ? 'x="' + tk.pos + '" y="' + (t.y - 7) + '" text-anchor="middle"'
           : 'x="' + (t.x + 8) + '" y="' + (tk.pos + 4) + '" text-anchor="start"') +
        ' fill="' + (tk.marked ? C.amber : lbl) + '" opacity="' +
         (typeof tk.opacity === "number" ? tk.opacity : 1) + '">' + tk.label + '</text>');
    }
  });
  // Current-position caret (§5.2) and its value box. Drawn last inside the group so it sits over the
  // ticks it overlaps.
  const mk = t.marker;
  // The current-position caret is the strongest thing on the scale, and it earns that with a dark
  // outline rather than with size: the geometry the operator has learned is 12px wide either way.
  parts.push(w
    ? '<path d="M ' + mk + ' ' + (t.y + 2) + ' L ' + (mk - 6) + ' ' + (t.y + 12) + ' L ' +
      (mk + 6) + ' ' + (t.y + 12) + ' Z" fill="' + C.green + '" stroke="' + C.stroke +
      '" stroke-width="1.4" stroke-linejoin="round"/>'
    : '<path d="M ' + (t.x - 2) + ' ' + mk + ' L ' + (t.x - 12) + ' ' + (mk - 6) + ' L ' +
      (t.x - 12) + ' ' + (mk + 6) + ' Z" fill="' + C.green + '" stroke="' + C.stroke +
      '" stroke-width="1.4" stroke-linejoin="round"/>');
  // The watch point's diamond sits on the spine; outside the window an arrow beyond it points the way
  // to go and the angle says how far. Drawn after the caret, so on the point both stay visible.
  if (t.watch) {
    const W = C.watch || "#fff07a", r = 7, p = t.watch.pos;
    const cx = w ? p : t.x, cy = w ? t.y : p;
    const dia = 'd="M ' + cx + ' ' + (cy - r) + ' L ' + (cx + r) + ' ' + cy + ' L ' + cx + ' ' + (cy + r) +
                ' L ' + (cx - r) + ' ' + cy + ' Z"';
    if (t.watch.hollow) {
      // An outline over a dark one, the tapes' own contrast rule, with nothing inside it.
      parts.push('<path class="watch-under" ' + dia + ' fill="none" stroke="' + C.stroke +
                 '" stroke-width="4" stroke-linejoin="round"/>');
      parts.push('<path class="watch hollow" ' + dia + ' fill="none" stroke="' + W +
                 '" stroke-width="1.8" stroke-linejoin="round"/>');
    } else {
      parts.push('<path class="watch" ' + dia + ' fill="' + W + '" stroke="' + C.stroke +
                 '" stroke-width="1.4" stroke-linejoin="round"/>');
    }
    if (!t.watch.inView) {
      const s = t.watch.side, a = r + 2, L = 7;
      parts.push('<path class="watch-arrow" d="' + (w
        ? 'M ' + (cx + s * (a + L)) + ' ' + cy + ' L ' + (cx + s * a) + ' ' + (cy - 5) + ' L ' + (cx + s * a) + ' ' + (cy + 5)
        : 'M ' + cx + ' ' + (cy + s * (a + L)) + ' L ' + (cx - 5) + ' ' + (cy + s * a) + ' L ' + (cx + 5) + ' ' + (cy + s * a)) +
        ' Z" fill="' + W + '" stroke="' + C.stroke + '" stroke-width="1"/>');
      parts.push('<text class="tlbl watch-label" ' +
        (w ? 'x="' + cx + '" y="' + (cy + 24) + '" text-anchor="middle"'
           : 'x="' + (cx - 14) + '" y="' + (cy + 4) + '" text-anchor="end"') +
        ' fill="' + W + '" stroke="' + C.stroke + '" stroke-width="2.5" paint-order="stroke">' +
        t.watch.label + '</text>');
    }
  }
  // The value box sits against the caret on the picture side of its tape, for both tapes (owner,
  // 2026-10-02: the pitch label belongs where the yaw label is, not at the far end of the tape).
  const bx = w ? Math.max(4, Math.min(mk - 48, (opts && opts.vw ? opts.vw - 100 : mk)))
               : Math.max(4, t.x - 16 - t.box.w);
  const by = w ? (t.y + 16) : (mk - t.box.h / 2);
  parts.push('<rect x="' + bx + '" y="' + by + '" width="' + t.box.w + '" height="' + t.box.h +
             '" fill="' + C.black + '" stroke="' + C.green + '" stroke-width="1" rx="2"/>');
  parts.push('<text class="tval" x="' + (bx + t.box.w / 2) + '" y="' + (by + 14) +
             '" text-anchor="middle" fill="' + C.green + '">' + (opts && opts.title ? opts.title : "") +
             '</text>');
  // The dark box stays (it is the one element that was already right), and the number inside it is
  // green: yaw and pitch are level-1 information, which is the whole point of thinning the green out
  // everywhere else.
  parts.push('<text class="tval" x="' + (bx + t.box.w / 2) + '" y="' + (by + 28) +
             '" text-anchor="middle" fill="' + C.green + '" font-weight="600">' +
             (opts && opts.value ? opts.value : "") + '</text>');
  // What the scale actually is, stated on the tape that uses it. §5.3 asks for logical joint travel
  // and forbids compass letters, which the drawing honours - but on this station the joint numbers
  // are surprising enough to be misread: yaw travels -22.6 to +320.2 deg (the config says in terms:
  // "YAW IS A ~360 DEG CONTINUOUS-ROTATION AXIS") and pitch sits -74.7 to -4.9, which an operator
  // will read as elevation unless told otherwise. It is not elevation. The theodolite probe records
  // that camera-to-axis boresight is NOT separable from the principal point at the spans available
  // here, so the world elevation of this scale's zero has never been measured, and the tape says so
  // rather than borrowing an offset from somebody's recollection - mine included.
  // No caption under the value box (owner, 2026-09-28: "简单就是更好"). What used to sit here
  // read "JOINT TRAVEL, NOT HEADING" and "0 = TRAVEL MIDPOINT"; neither changed how anyone
  // read the tape. The knowledge stays where it is acted on: no compass letters are drawn
  // anywhere on this HUD, and pitch is joint travel -- not elevation, because the theodolite
  // probe never separated camera-to-axis boresight from the principal point, so there is no
  // measured offset to borrow. Say that in the design doc, not on the glass.
  return parts.join("");
}

function hudYawTapeRange(t) {
  // Where the yaw tape's endpoints come from, as a function so it can be executed instead of
  // read. Two sources, and the difference between them is stated by `ruler`:
  //   · an axis with a declared envelope -- the soft limits themselves;
  //   · `yaw_envelope: "none"` -- the *reference band* the station file still declares, centred
  //     on the homing origin. Free rotation needs nothing to stop it; an operator still wants
  //     to know how far the barrel has travelled since it was zeroed, and a ruler is not a wall.
  // Nothing to show (no homing, or a band that isn't a band) and the page falls back to the
  // unranged note rather than drawing a tape out of zeros.
  // With no envelope the axis is a full circle (owner, 2026-10-02: the ruler stopped at the +/-90 deg
  // reference band while the turret pointed at +104). The band is a homing reference, not travel.
  const toDeg = (r) => (Number.isFinite(r) ? r * 180.0 / Math.PI : NaN);
  const unbounded = String(t && t.yaw_envelope || "") === "none";
  const minDeg = unbounded ? -180 : toDeg(t.q_soft_min_yaw_rad);
  const maxDeg = unbounded ? 180 : toDeg(t.q_soft_max_yaw_rad);
  return {
    minDeg: minDeg, maxDeg: maxDeg, ruler: unbounded, continuous: unbounded,
    valid: Boolean(t && t.soft_limits_valid === true) &&
      Number.isFinite(minDeg) && Number.isFinite(maxDeg) && maxDeg > minDeg
  };
}

function hudUnrangedNote(x, y, label) {
  // What replaces a tape that has no endpoints to show. Silence here would read as a target-free
  // sky rather than as an un-commissioned axis.
  return '<text class="tlbl" x="' + x + '" y="' + y + '" text-anchor="middle" fill="' +
    "#f2b329" + '">' + label + ' TAPE: TRAVEL UNRANGED (home the turret)</text>';
}

// §25: "stale telemetry stops visual interpolation and indicates stale/disconnected state".
//
// A pure function of what is known, rather than three comparisons scattered through the render path,
// for two reasons. The first is that the whole rule can then be executed and tested outside a
// browser, which is more than the previous version of this page could say about its own staleness
// logic. The second is that the rule has to be one thing: it is answered differently by three
// sources that fail differently, and a rule written three times drifts.
//
//  - transportOk: webd's health says controld is gone, or the socket closed. Announces itself.
//  - telemetryStale / telemetryAgeMs: webd's own judgement, measured from when the frame ARRIVED,
//    polled from /api/health so it stays live even when no frames are coming. This is the case a
//    socket cannot cover: a controld that hangs while holding the connection open stays
//    "connected" forever, and the reticle sits still on live video looking exactly like a target
//    that has stopped moving.
//  - msgAgeMs: the link to THIS page went quiet. Independent of everything above, because the
//    failure can be only between webd and the browser, where the server's opinion is unreachable
//    by definition.
//  - trackListAgeMs: not staleness of the whole picture but of the target list specifically, which
//    controld measures itself. Kept because losing tracks while the attitude stays live is a
//    different and very real emergency - the reticle would still be honest, the boxes would not.
function hudStale(o) {
  if (!o || o.transportOk === false) return true;
  if (o.telemetryStale === true) return true;
  if (typeof o.telemetryAgeMs === "number" && o.telemetryAgeMs > o.staleAfterMs) return true;
  if (typeof o.msgAgeMs === "number" && o.msgAgeMs > o.quietAfterMs) return true;
  if (typeof o.trackListAgeMs === "number" && o.trackListAgeMs > o.trackAfterMs) return true;
  return false;
}
"""


HUD_JS = HUD_GEOMETRY_JS + r"""
const $ = (id) => document.getElementById(id);

function fmt(v, digits, suffix) {
  if (typeof v !== "number" || !isFinite(v)) return "--";
  return v.toFixed(digits) + (suffix || "");
}

function deg(rad) { return Number.isFinite(rad) ? rad * 180.0 / Math.PI : NaN; }

// §15 color tokens, verbatim from the revision.
// ---------------------------------------------------------------------------
// Reticle cant (roll) reference. UI foundation only: nothing here reads the IMU, and the value is
// not wired to anything. Convention, screen space: 0 deg = horizontal, POSITIVE rotates the line
// CLOCKWISE on screen, negative counter-clockwise. Whatever the IMU's roll sign eventually means is
// a mapping problem for whoever connects it -- one expression, at one place, in front of this number.
//
// This is the single value that renders the line. To check the geometry by eye during development:
//     otaSetReticleCant(5)      // or -5, 2, -2, 0
// which repaints from the last telemetry it saw. There is deliberately no operator-facing control:
// an operator cannot change the roll of the camera by pressing a button.
let reticleCantDeg = 0;

const C = {
  // The dark partner of every primary overlay: a line over arbitrary video is only readable with
  // something non-luminous under it. Kept in the palette so no drawing site invents its own black.
  stroke: "#05070a", text: "#c5d0c5", text_dim: "#8c998c",
  green: "#95f58b", dim: "rgba(149,245,139,.56)", faint: "rgba(149,245,139,.22)",
  amber: "#f2b329", red: "#ff5d5d", white: "#edf2eb", black: "rgba(3,6,5,.80)",
  line: "rgba(230,245,230,.24)",
  // SURVEILLANCE's watch point (owner, 2026-10-05): pale lemon, lighter and less orange than the
  // amber that means caution, so a glance cannot read "watch point" as "near a limit".
  watch: "#fff07a"
};

let lastTelemetry = null;
let lastTelemetryAt = 0;
// Consecutive ticks on which only the PAGE's own clock said 'quiet'. The §25 verdict is the
// station's condition; a browser that stalled decoding 1080p MJPEG is not the station losing
// telemetry, and a WebSocket that closed one second before its scheduled reconnect never said
// the station stopped. Both used to paint the overlay instantly or on a single tick, which is
// the flash the operator reported seeing.
let linkOverdue = 0;
let transportOk = true;      // false => show the stale/disconnected state (§25)
let healthAgeMs = null;      // webd's own age of controld's data, from /api/health (§25)

const STALE_AFTER_MS = 500;  // webd's threshold, mirrored so server and page agree
const QUIET_AFTER_MS = 1500; // silence on the link to THIS page: three times the server's own
                             // threshold, so when webd can see the problem its verdict arrives
                             // first, and under the 2 s health poll, so the page never has to wait
                             // on polling alone to notice that nothing is coming.
const TRACK_AFTER_MS = 500;  // target-list staleness, as measured and reported by controld

function chip(label, state, value) {
  // §8: small translucent chips with a status dot; near-white text; no header bar.
  const d = document.createElement("div");
  d.className = "chip " + (state === "red" ? "bad" : (state === "amber" ? "warn" : "ok"));
  const dot = state === "red" ? C.red : (state === "amber" ? C.amber : C.green);
  d.innerHTML = '<span class="dot" style="background:' + dot + '"></span>' +
                '<span class="lbl">' + label + '</span>' +
                (value ? '<span class="val">' + value + '</span>' : "");
  return d;
}

function render(t) {
  renderManualPad(t);
  renderActuate(t);
  const video = $("video"), svg = $("overlay");
  if (!video || !svg) return;

  const vw = window.innerWidth, vh = window.innerHeight;
  const iw = video.naturalWidth || 0, ih = video.naturalHeight || 0;
  const lay = hudLayout(vw, vh, iw, ih);
  const view = hudMainView(t);
  lay.k = view.k;
  window.otaLastLayout = lay;   // ADR-006: a tap is unprojected through what was drawn
  if (window.otaPanesFollow) window.otaPanesFollow(view);
  svg.setAttribute("viewBox", "0 0 " + vw + " " + vh);
  svg.setAttribute("width", vw);
  svg.setAttribute("height", vh);

  const stale = updateStaleness(t);

  // --- what the overlay is made of, rebuilt each frame -------------------
  const layers = { cand: "", sel: "", reticle: "", pred: "", for: "", tape: "" };

  // §7 + §9: boxes are drawn from the detector's own normalised bbox; the anchor is
  // the point the controller centres, and it is drawn - never as a dot on the reticle.
  const tracks = Array.isArray(t.tracks) ? t.tracks : [];
  tracks.forEach((tr) => {
    const ax = tr.anchor_x, ay = tr.anchor_y;
    if (typeof ax !== "number" || typeof ay !== "number") return;
    const bb = Array.isArray(tr.bbox) && tr.bbox.length === 4 ? tr.bbox : null;
    const selected = !!tr.selected;
    const st = String(tr.state || "").toUpperCase();
    const inside = ax >= 0 && ax <= 1 && ay >= 0 && ay <= 1;
    const conf = (typeof tr.confidence === "number") ? Math.round(tr.confidence * 100) + "%" : "";
    const label = String(tr.label || tr.display_index || ("#" + (tr.track_id || "?"))).toUpperCase();

    if (!inside) {
      // §73's off-screen cue, kept from v3: a selected target the camera is not looking
      // at must not look like a dropped frame.
      const e = hudProject(Math.min(Math.max(ax, 0), 1), Math.min(Math.max(ay, 0), 1), lay);
      if (e.ok) layers.cand += '<circle cx="' + e.x + '" cy="' + e.y + '" r="7" fill="none" ' +
        'stroke="' + C.amber + '" stroke-width="1.5"/>';
      return;
    }
    if (!bb) return;
    const p0 = hudProject(bb[0], bb[1], lay), p1 = hudProject(bb[2], bb[3], lay);
    const a = hudProject(ax, ay, lay);
    if (!p0.ok || !p1.ok) return;
    const w = p1.x - p0.x, h = p1.y - p0.y;
    const stroke = selected ? C.green : C.dim;
    const dash = selected ? "" : ' stroke-dasharray="6 5"';
    const glow = selected ? ' filter="url(#softglow)"' : "";
    const group = (selected ? "sel" : "cand");
    layers[group] +=
      '<g' + glow + '>' +
      '<rect x="' + p0.x + '" y="' + p0.y + '" width="' + w + '" height="' + h +
      '" fill="none" stroke="' + stroke + '" stroke-width="' + (selected ? 2 : 1) + '"' +
      dash + '/>' +
      '<text x="' + p0.x + '" y="' + (p0.y - 6) + '" class="lbl" fill="' + stroke + '">' +
      label + ' ' + conf + '</text>' +
      '<line x1="' + (a.x - 7) + '" y1="' + a.y + '" x2="' + (a.x + 7) + '" y2="' + a.y +
      '" stroke="' + stroke + '" stroke-width="1"/>' +
      '<line x1="' + a.x + '" y1="' + (a.y - 7) + '" x2="' + a.x + '" y2="' + (a.y + 7) +
      '" stroke="' + stroke + '" stroke-width="1"/>' +
      '</g>';
  });

  // §7: the optical axis. Sparse brackets, verticals above and below, short bars
  // left and right, open centre - and never on the target.
  const intr = t.camera_intrinsics;
  const ret = hudReticle(t, stale, view.main, drawerOpen === "CALIBRATION");
  const c = hudProject(ret.u, ret.v, lay);
  if (c.ok) {
    const g = ret.amber ? C.amber : C.green, r = 26, gap = 8, len = 12;
    const corner = (sx, sy) =>
      '<path d="M ' + (c.x + sx * r) + ' ' + (c.y + sy * gap) + ' L ' + (c.x + sx * r) + ' ' +
      (c.y + sy * r) + ' L ' + (c.x + sx * gap) + ' ' + (c.y + sy * r) + '" fill="none" ' +
      'stroke="' + g + '" stroke-width="3"/>';
    // The cant line, from the geometry module (see hudReticleCantSvg for why it is one line). The
    // corner brackets are the aiming reference and neither rotate nor move with cant.
    const cant = hudReticleCantSvg(c.x, c.y, r + 12, gap + 8, reticleCantDeg,
                                   {stroke: C.stroke, line: g});
    layers.reticle =
      corner(-1, -1) + corner(1, -1) + corner(-1, 1) + corner(1, 1) + cant[0] + cant[1] +
      (intr ? "" : '<text x="' + (c.x + r + 18) + '" y="' + (c.y + 4) + '" class="lbl" ' +
        'fill="' + C.amber + '">RETICLE UNCALIBRATED (assumed centre)</text>');
    if (ret.axis) {
      const optical = hudProject(ret.axis.u, ret.axis.v, lay);
      if (optical.ok) layers.reticle += '<circle cx="' + optical.x + '" cy="' + optical.y +
        '" r="3" fill="none" stroke="' + C.dim + '" stroke-width="1"/>';
    }
    if (ret.label || ret.warning)
      layers.reticle += '<text x="' + (c.x+36) + '" y="' + (c.y+25) +
        '" class="lbl" fill="' + C.amber + '">' + (ret.label || ret.warning) + '</text>';
  }
  layers.sel += hudMeasurementPointSvg(t, lay, stale, C);

  // §10: the prediction cue, from webd's `prediction` block. Absent when invalid - the revision says
  // prediction disappears when invalid or stale (§661's rule), and an empty group is the honest
  // rendering of "the controller is not predicting anything right now".
  // §10: the prediction cue, from webd's `prediction` block. Two gates, both the controller's:
  // `valid` means it predicted anything at all, and `anchor_in_frame` means that point is on the
  // picture rather than off the edge of it. Prediction disappears when there is nothing to predict
  // (the revision's own rule at §661), and an empty group is the honest rendering of that.
  const pred = (t.prediction && typeof t.prediction === "object") ? t.prediction : null;
  layers.pred = "";
  if (pred && pred.valid === true && pred.anchor_in_frame === true &&
      Array.isArray(pred.predicted_anchor_norm) && pred.predicted_anchor_norm.length === 2 && !stale) {
    const a = hudProject(pred.predicted_anchor_norm[0], pred.predicted_anchor_norm[1], lay);
    if (a.ok) {
      const sel = tracks.find(x => x && x.selected);
      const measured = sel ? hudProject(sel.anchor_x, sel.anchor_y, lay) : null;
      layers.pred = hudPredictionSvg(
        hudPredictionBox({ cx: a.x, cy: a.y, w: 28, h: 28 }), C,
        { near: measured && measured.ok ? [measured.x, measured.y] : null });
    }
  }

  // §5 + §6 travel tapes. Placement is taken from the revision's own numbers rather than from
  // judgement: the yaw tape sits in the upper 10-15% band (12.5%) across the middle 55-60% of the
  // width (57.5%), the pitch tape in the middle 40-45% of the height (42.5%) near the right edge.
  // Those figures are asserted in the test, because a claim this specific is only worth writing if
  // something checks it, and "visually centered" is how a tape ends up wherever the last edit left
  // it. Both tapes show LOGICAL JOINT TRAVEL (§5.3) from the encoders, never a compass heading, and
  // no cardinal letters appear anywhere.
  // §22: a DERATE indication has to include the relevant travel-tape edge. The edge is computed from
  // the same published soft limits the tape is drawn from, so the highlighted end and the drawer's
  // "DERATE YAW MAX" text cannot drift apart - which matters more than it sounds, because an amber
  // highlight pointing at the wrong end of the tape is worse than no highlight at all.
  const dEdge = String(t.safety_action || "").toUpperCase() === "DERATE" ? hudSafetyEdge(t) : null;
  const yawRange = hudYawTapeRange(t);
  // The watch point (owner, 2026-10-05): solid in the SURVEILLANCE cycle, hollow in MANUAL.
  const watchStyle = hudWatchStyle(t);
  const yawTape = hudTravelTape({
    horizontal: true, x: vw * (1 - 0.575) / 2, y: vh * 0.125, length: vw * 0.575,
    minDeg: yawRange.minDeg, maxDeg: yawRange.maxDeg,
    markDeg: (dEdge && dEdge.axis === "YAW")
      ? (dEdge.side === "MIN" ? yawRange.minDeg : yawRange.maxDeg) : undefined,
    valueDeg: deg(t.q_yaw_rad), windowDeg: hudViewFov(t.effective_hfov_deg, view.k),
    valid: yawRange.valid, continuous: yawRange.continuous,
    watchDeg: watchStyle ? deg(t.watch_yaw_rad) : undefined, watchHollow: watchStyle === "hollow"
  });
  // A continuous yaw reads as an angle, not as a count of turns since homing.
  const yawShown = yawRange.continuous ? hudWrapDeg(deg(t.q_yaw_rad)) : deg(t.q_yaw_rad);
  const pitchLen = vh * 0.425;
  const pitchSpan = hudPitchRange(t);
  const pitchTape = hudTravelTape({
    horizontal: false, x: vw - Math.max(78.0, vw * 0.055), y: vh / 2 - pitchLen / 2,
    length: pitchLen, minDeg: pitchSpan ? deg(pitchSpan.lo) : NaN,
    maxDeg: pitchSpan ? deg(pitchSpan.hi) : NaN,
    markDeg: (dEdge && dEdge.axis === "PITCH")
      ? (dEdge.side === "MIN" ? deg(hudPitch(t, t.q_soft_min_pitch_rad)) : deg(hudPitch(t, t.q_soft_max_pitch_rad)))
      : undefined,
    valueDeg: deg(hudPitch(t, t.q_pitch_rad)), windowDeg: hudViewFov(t.effective_vfov_deg, view.k),
    valid: t.soft_limits_valid === true,
    watchDeg: watchStyle ? deg(hudPitch(t, t.watch_pitch_rad)) : undefined, watchHollow: watchStyle === "hollow"
  });
  // §11: the FOR inset, drawn from the daemon's own block. The coordinate_frame check is not
  // ceremony - if the server ever starts sending a polygon in a different frame, drawing it as joint
  // travel would be quietly wrong rather than visibly wrong, and this station has already been burned
  // once by a number whose frame was assumed.
  const forB = (t.field_of_regard && typeof t.field_of_regard === "object") ? t.field_of_regard : null;
  layers.for = "";
  if (hudPitchCenter(t) !== null && forB && forB.valid === true && forB.coordinate_frame === "joint_deg" &&
      Array.isArray(forB.safe_envelope_points) && t.effective_hfov_deg > 0 &&
      t.effective_vfov_deg > 0 && typeof t.q_yaw_rad === "number" &&
      typeof t.q_pitch_rad === "number") {
    const hasIntent = t.intent_has_joint_target === true &&
                      typeof t.intent_q_yaw_rad === "number" && typeof t.intent_q_pitch_rad === "number";
    // PRED is the controller's resolved predicted aim, not the intermediate
    // trajectory reference. Hide it when there is no active prediction.
    const hasAim = !stale && pred && pred.valid === true && t.tracking_aim_joint_valid === true &&
                   Number.isFinite(t.tracking_aim_yaw_rad) && Number.isFinite(t.tracking_aim_pitch_rad);
    const gi = hudForInset({
      vw: vw, vh: vh, continuousYaw: yawRange.continuous,
      pts: forB.safe_envelope_points.map(p => [p[0], deg(hudPitch(t, p[1] * Math.PI / 180.0))]),
      hfovDeg: hudViewFov(t.effective_hfov_deg, view.k),
      vfovDeg: hudViewFov(t.effective_vfov_deg, view.k),
      los: [deg(t.q_yaw_rad), deg(hudPitch(t, t.q_pitch_rad))],
      target: hasIntent ? [deg(t.intent_q_yaw_rad), deg(hudPitch(t, t.intent_q_pitch_rad))] : null,
      pred: hasAim ? [deg(t.tracking_aim_yaw_rad), deg(hudPitch(t, t.tracking_aim_pitch_rad))] : null
    });
    layers.for = hudForInsetSvg(gi, C);
  }

  layers.tape =
    hudTravelTapeSvg(yawTape, C, { title: "YAW", vw: vw, vh: vh,
                                   value: hudDegLabel(yawShown, true) }) +
    hudTravelTapeSvg(pitchTape, C, { title: "PITCH", vw: vw, vh: vh,
                                     value: hudDegLabel(deg(hudPitch(t, t.q_pitch_rad)), true) }) +
    ((yawTape || pitchTape) ? ""
     : hudUnrangedNote(vw / 2, vh * 0.125, "YAW / PITCH"));

  $("g-candidates").innerHTML = layers.cand;
  $("g-selected").innerHTML = layers.sel;
  $("g-reticle").innerHTML = layers.reticle;
  $("g-prediction").innerHTML = layers.pred;
  $("g-for").innerHTML = layers.for;
  $("g-tapes").innerHTML = layers.tape;

  // The requested measurement point is a white diamond; the assumed bore sight
  // is an amber reticle. The optical axis remains a separate camera-centre mark.

  // §4.1 mode block, §21's state wording. Three lines, first line strongest.
  const st = hudStateLabel({ mode: t.operating_mode, phase: t.mode_phase, supervisory: t.phase,
                             rest: t.rest_park, jogging: !!t.manual_lease_active,
                             homing_attempt: t.homing_attempt, homing_failure: t.homing_failure });
  const runNow = hudCalibrationRun(t);
  if (runNow) { st.line1 = "CALIBRATING"; st.line2 = escapeMarkup(runNow.line2); st.named = true; }
  if (window.otaPipNoteStreams) window.otaPipNoteStreams(t.video_streams);
  $("mode-block").innerHTML =
    '<div class="m1">' + st.line1 + '</div>' +
    '<div class="m2' + (st.named ? "" : " raw") + '">' + st.line2 + '</div>' +
    '<div class="m3">' + escapeMarkup(t.selected_label || t.selected_descriptor || (t.selected_display_index ? "Person #" + t.selected_display_index : "--")) +
    '</div>';

  // §8 health chips. Anything the snapshot does not carry is shown as absent, because
  // an HUD that invents health is worse than one that admits a gap.
  const hs = $("health");
  hs.innerHTML = "";
  // `controld_connected` is a /api/health field, not a field of the telemetry snapshot: reading it off
  // `t` asked for a key that is never published there, so the chip was red since the day it shipped
  // (it is red in the owner's screenshot from before any of today's changes). transportOk is the page's
  // own verdict, computed from /api/health and the socket, and it is the honest source.
  // The field is published on this payload now (webd's decorate), so the chip reads it as the ledger
  // says it does; transportOk is the fallback for a snapshot that predates the field, not a second
  // opinion. Before this, the expression was `!!t.controld_connected` against a key that was never
  // published here -- which is why the chip was red in every screenshot since it shipped.
  const connected = (typeof t.controld_connected === "boolean") ? t.controld_connected
                                                                : (transportOk === true);
  hs.appendChild(chip("CONNECTED", connected ? "ok" : "red"));
  const serviceReady = t.phase === "hold" && t.soft_limits_valid && t.supervisory_state === "READY";
  hs.appendChild(chip(serviceReady ? "HOMED" : "NOT READY", serviceReady ? "ok" : "amber"));
  const vis = (typeof t.vision_track_sets === "number" && t.vision_track_sets > 0) ? "ok" : "amber";
  hs.appendChild(chip("VISION", vis, vis === "ok" ? "" : "NO SETS"));
  // Was a hardcoded amber "ABSENT" -- an unconditional assertion on the one strip the operator
  // actually reads. The four states exist because they mean different work; the chip now derives
  // from the same payload the drawer uses.
  {
    const lbl = imuLabel(t.imu);
    const st = lbl.indexOf("FRESH") === 0 ? "ok" : "amber";
    // State, not details (owner, 2026-09-29): the row is a glance, and rate / accuracy / the sensor's
    // own attitude are still on the wire and in the drawer for anyone who asks.
    // FRESH alone is the glance; any other state keeps its words ("NO SAMPLES" read as "NO" on
    // 2026-10-03, the day the folded bar made the chip pop out).
    hs.appendChild(chip("IMU", st, st === "ok" ? lbl.split(" ")[0] : lbl));
  }
  {
    // Which network is actually producing the tracks -- the fact the whole Hailo switch turns on, and
    // the one thing a station running the other backend would otherwise hide behind a working picture.
    const nf = t.inference || {};
    // Any Hailo adapter is the accelerator in use: the station's is "hailo_pose", and a test for exactly
    // "hailo" kept this chip amber on a healthy station (owner's screenshot, 2026-10-03).
    const state = !nf.present ? "red" : (nf.fresh ? (/^hailo/.test(String(nf.adapter || "").toLowerCase()) ? "ok" : "amber") : "amber");
    // Only the backend's name (owner, 2026-09-29): HAILO or IMX500. The model id, the leg it reads and
    // the produced-versus-kept counters stay on the wire, where I read them to diagnose exactly what
    // is wrong tonight (emitted 91 671 frames' worth, tracks 0), without spending the operator's row.
    const shown = !nf.present ? "NO REPORT"
      : (!nf.fresh ? "STALE"
                   : String(nf.adapter || "?").toUpperCase());
    hs.appendChild(chip("NN", state, shown));
  }
  // §22. Normal is green and compact; anything heavier gets its own element, sized by tier, and the
  // FAULT case is allowed to interrupt precisely because §22 asks it to.
  const sf = hudSafetyPresentation(t);
  if (sf.tier === "normal") hs.appendChild(chip("SAFETY", "ok", "ALLOW"));
  else if (sf.tier === "caution") hs.appendChild(chip(sf.label, "amber", sf.reason));
  const banner = $("safety");
  if (sf.tier === "normal" || sf.tier === "caution") {
    banner.hidden = true;
    banner.innerHTML = "";
  } else {
    banner.hidden = false;
    banner.className = sf.tone + " " + sf.tier;
    banner.innerHTML = '<div class="s1">' + sf.label + '</div>' +
                       (sf.reason ? '<div class="s2">' + sf.reason + '</div>' : "");
  }

  // §12 bottom strip. FPS here is `camera_fps`: the inter-TrackSet cadence, which is what
  // §12's example strip quotes ("FPS 29"). The browser's preview rate is a different, separately
  // limited number and is not what this cell claims..
  // The strip merged with the health chips (owner, 2026-10-03). MODE, STATE and SAFETY left it: the
  // mode block and the safety banner say them already, louder. What stays are readings.
  const cell = (k, v, cls) => '<span class="k">' + k + '</span><span class="' + (cls || "v") + '">' + v + '</span>';
  $("strip-cells").innerHTML =
    cell("TARGETS", String(t.track_count == null ? "--" : t.track_count), "v") + '<span class="sep">|</span>' +
    cell("FPS", fmt(t.camera_fps, 0), "v") + '<span class="sep">|</span>' +
    cell("AGE", fmt(t.vision_measurement_age_ms, 0, " ms"), stale ? "warn" : "v");
  renderStatusFold();
  renderStats(t);
}

// Folded by default: one summary dot, and a healthy chip stays hidden. A chip that is not healthy
// is never folded away; it shows on its own until it recovers. Unfolding is remembered per browser.
let statusExpanded = hudPref("ota.hud.status.expanded", false);
function renderStatusFold() {
  const strip = $("strip"), fold = $("status-fold");
  strip.classList.toggle("folded", !statusExpanded);
  const bad = $("health").querySelectorAll(".chip.bad").length;
  const warn = $("health").querySelectorAll(".chip.warn").length;
  const tone = bad ? C.red : (warn ? C.amber : C.green);
  const text = bad || warn ? (bad + warn) + (bad + warn === 1 ? " ALERT" : " ALERTS") : "ALL OK";
  const html = '<span class="dot" style="background:' + tone + '"></span><span class="lbl">' + text +
               '</span><span class="arr">' + (statusExpanded ? "\u25C2" : "\u25B8") + "</span>";
  if (fold.innerHTML !== html) fold.innerHTML = html;
  fold.setAttribute("aria-expanded", String(statusExpanded));
}

// --- stats overlay -----------------------------------------------------------------------------
let statsOn = hudPref("ota.hud.stats", false), statsPaintedAt = 0;
function renderStats(t, force) {
  const box = $("stats");
  if (!statsOn) { if (!box.hidden) { box.hidden = true; box.innerHTML = ""; } return; }
  const now = Date.now();
  if (!force && !box.hidden && now - statsPaintedAt < 250) return;   // 4 Hz is enough to read
  statsPaintedAt = now;
  box.hidden = false;
  box.innerHTML = '<div class="stitle"><span>STATS</span><button type="button" data-ui="stats" ' +
    'aria-label="Close stats">\u00D7</button></div>' + hudStatsSections(t).map((s) =>
    '<div class="ssec">' + escapeMarkup(s.title) + "</div>" + s.rows.map((kv) =>
      '<div class="srow"><span class="sk">' + escapeMarkup(kv[0]) + '</span><span class="sv">' +
      escapeMarkup(kv[1]) + "</span></div>").join("")).join("");
}

function hudPref(key, fallback) {
  try { const v = localStorage.getItem(key); return v === null ? fallback : v === "1"; }
  catch (e) { return fallback; }
}
function hudSetPref(key, on) {
  try { localStorage.setItem(key, on ? "1" : "0"); } catch (e) { /* private window: this page only */ }
}
function setStats(on) {
  statsOn = !!on;
  hudSetPref("ota.hud.stats", statsOn);
  renderStats(lastTelemetry || {}, true);
  if (drawerOpen === "MENU") renderDrawer();
}

function paint(t) {
  // Track churn must not replace MENU buttons between pointer-down and click.
  // Phase changes must refresh their Home/recovery gates even with no tracks.
  const calKey = value => value ? [value.calibration_record, value.calibration_switching, value.calibration_overdue,
    Math.round(10 * (Number(value.calibration_progress) || 0)), value.calibration_unverified, value.calibration_blocked,
    value && value.calibration_records, value.phase, value.operating_mode, value.rest_park,
    value.calibration_run && [value.calibration_run.id, value.calibration_run.active, value.calibration_run.verdict],
    value.actuator] : null;
  // ADR-005 D7: a run takes the drawer; when it ends the panel shows how it went.
  if (t && t.calibrating && drawerOpen !== "RUN") { drawerOpen = "RUN"; pendingConfirm = null; closeCalibrationDialog(); renderDock(); }
  else if (t && !t.calibrating && drawerOpen === "RUN") { drawerOpen = "CALIBRATION"; enterCalibration(); renderDock(); renderDrawer(); }
  const drawerKey = value => JSON.stringify(drawerOpen === "RUN" ? [value && value.calibration_run]
    : drawerOpen === "CALIBRATION" ? calKey(value)
    : drawerOpen === "MENU"
    ? [value && value.phase, value && value.rest_park, value && value.rest_park_on_stop,
       value && value.homing_failure,
       hudSpeedRows(value).map(r => [r.value, r.max]), value && value.calibration_record,
       value && value.calibration_switching, value && value.calibration_blocked]
    : [value && value.operating_mode, value && value.phase,
      value && value.watch_point_set, value && value.watch_point_usable,
      value && value.selected_uuid, value && value.perception_session_uuid,
      // TARGETS > FOLLOW draws these: without them the chip kept blinking after the switch ended,
      // because nothing else the drawer draws changed on that frame (station, 2026-10-20 23:04).
      value && value.target_type, value && value.target_type_switching, value && value.target_type_overdue,
      Math.round(10 * ((value && value.target_type_progress) || 0)),
      ((value && value.tracks) || []).map(x => [x.uuid, x.selected, x.selectable, x.state])]);
  // A refused calibration command repaints the panel once, to say why; other acks never do.
  const drawerChanged = drawerKey(lastTelemetry) !== drawerKey(t) ||
    (noteCalibrationAck(t) && drawerOpen === "CALIBRATION");
  const settledBefore = hudSettled(calSamples, Date.now()).ok;
  if (t && Number.isFinite(t.q_yaw_rad) && Number.isFinite(t.q_pitch_rad)) {
    calSamples.push({ t: Date.now(), yaw: t.q_yaw_rad, pitch: t.q_pitch_rad });
    while (calSamples.length && Date.now() - calSamples[0].t > 3000) calSamples.shift();
  }
  const settleFlipped = hudSettled(calSamples, Date.now()).ok !== settledBefore && drawerOpen === "CALIBRATION";
  // An armed tap ends when its reason does: the turret left the MANUAL hold, the cameras swapped, or
  // another record came into force (the tap would zero that one).
  if (calZero.armed && (!t || t.phase !== "hold" || t.operating_mode !== "MANUAL" || hudMainView(t).main !== calZero.armed ||
                        t.calibration_switching || (t.calibration_record || {}).id !== calZero.record))
    disarmZero();
  if (calSession) calSession = hudCalibrationSessionStep(calSession, lastTelemetry, t);
  const actOpenBefore = calAct.open;
  syncCalAct(t);
  noteActuateAck(t);
  lastTelemetry = t; lastTelemetryAt = Date.now();
  transportOk = true;
  render(t);
  // The panel's HELD line follows the page's own session too (a STOP cancels it with no telemetry change).
  const heldMoved = drawerOpen === "CALIBRATION" && ((calSession && calSession.resume) || null) !== calResumeShown;
  const actClosed = drawerOpen === "CALIBRATION" && actOpenBefore !== calAct.open;
  if (drawerOpen && (drawerChanged || settleFlipped || heldMoved || actClosed) && !calZero.armed) renderDrawer();
}

function updateStaleness(t) {
  // §25. Applies the verdict, and returns it so the caller can colour the fields it is about to
  // draw. Re-rendering is how "stops visual interpolation" is enforced rather than merely asserted:
  // the overlay is rebuilt from the payload that is on hand, and when that payload is old the whole
  // viewport desaturates and declares itself - nothing keeps drifting on numbers that died.
  const serverStaleNow = !!(t && t.telemetry_stale === true)
      || (typeof healthAgeMs === "number" && healthAgeMs > STALE_AFTER_MS);
  const msgAgeMs = lastTelemetryAt ? (Date.now() - lastTelemetryAt) : null;
  const rawVerdict = hudStale({
    // A closed socket is the page's condition, not the station's. While the last message is still
    // inside the quiet grace the reconnect is already in flight, so it must not assert §25 staleness;
    // if the link really is gone, the message-age path below declares it within the same grace.
    transportOk: transportOk || (msgAgeMs !== null && msgAgeMs < QUIET_AFTER_MS),
    telemetryStale: !!(t && t.telemetry_stale === true),
    telemetryAgeMs: healthAgeMs,
    msgAgeMs: lastTelemetryAt ? (Date.now() - lastTelemetryAt) : null,
    trackListAgeMs: (t && typeof t.track_list_age_ms === "number") ? t.track_list_age_ms : null,
    staleAfterMs: STALE_AFTER_MS,
    quietAfterMs: QUIET_AFTER_MS,
    trackAfterMs: TRACK_AFTER_MS
  });
  const vp = document.getElementById("viewport");
  // Server-clock verdicts act at once - they are the station's own words. Verdicts resting only on
  // this page's clock need two consecutive ticks, because a stalled main thread drains its queued
  // messages the moment it resumes and so can never produce two, while a dead link produces all of
  // them. Detection of a real loss is therefore delayed by at most one 250 ms tick, not hidden.
  if (rawVerdict && !serverStaleNow) { linkOverdue += 1; }
  else if (!rawVerdict) { linkOverdue = 0; }
  const verdict = serverStaleNow || (rawVerdict && linkOverdue >= 2);
  if (vp) vp.classList.toggle("stale", verdict);   // a no-op when the verdict did not change
  return verdict;
}

// --- transport -----------------------------------------------------------
function connect() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(proto + "//" + location.host + "/ws");
  ws.onmessage = (ev) => {
    try { paint(JSON.parse(ev.data)); } catch (e) { /* malformed frames are counted server-side */ }
  };
  ws.onclose = () => { transportOk = false; setTimeout(connect, 1000); };
  ws.onerror = () => { transportOk = false; };
}

// The preview does not autostart: /api/video answers 409 until something asks for it. That is how
// this page first shipped a dead black video panel - the symbology was drawing correctly over
// nothing at all. So the HUD asks for the stream itself, and if the camera is held by something
// else (visiond can own the IMX500 and both cannot) it says why on the notices layer, rather than
// leaving the operator to guess whether the target is gone or the picture is.
function notice(msg) {
  const n = $("notices");
  if (n) n.textContent = msg || "";
}

// The two camera panes. They differ in which role they show -- the station decides that, see
// hudMainView -- and in where a refusal is written; they recover by exactly the same rule
// (hudPaneStep). The PIP once had its own, weaker path: it re-requested a stream nobody had started,
// so after every deploy it stayed frozen until the page was reloaded while the main picture healed.
const panes = {
  main: { el: "video", role: "wide", epoch: "", lastAttemptMs: 0, busy: false },
  pip: { el: "pipimg", role: "detail", epoch: "", lastAttemptMs: 0, busy: false, wanted: true }
};

function paneSays(pane, ok, why) {
  if (pane === panes.main) {
    notice(ok ? "" : "VIDEO UNAVAILABLE: " + why + " - symbology below is live, the picture is not");
  } else if ($("pipfps")) {
    if (!ok) $("pipfps").textContent = "refused: " + why;
  }
}

function pointPane(pane, epoch) {
  pane.epoch = epoch || "";
  const img = $(pane.el);
  // A new URL every time: the browser never retries a failed or ended <img> on its own.
  if (img) img.src = "/api/video?camera=" + pane.role + "&t=" + Date.now();
  paneSays(pane, true, "");
}

async function startPane(pane) {
  if (pane.busy) return false;
  pane.busy = true;
  pane.lastAttemptMs = Date.now();
  try {
    const r = await fetch("/api/video/start?camera=" + pane.role, {
      method: "POST", headers: { "Content-Type": "application/json" }, body: "{}" });
    const j = await r.json();
    if (r.status >= 400 || j.ok === false || j.running === false) {
      // An error is {error: {code, message}} (ADR-009); the preview's own state also has an `error` text.
      const why = (j.error && j.error.message) || j.error || ("HTTP " + r.status);
      paneSays(pane, false, why);
      return false;
    }
    pointPane(pane, j.epoch);
    return true;
  } catch (e) {
    paneSays(pane, false, String(e));
    return false;
  } finally {
    pane.busy = false;
  }
}

async function pollPanes() {
  for (const pane of [panes.main, panes.pip]) {
    if (pane.wanted === false) continue;
    let s = null;
    try { s = await (await fetch("/api/video/state?camera=" + pane.role)).json(); }
    catch (e) { continue; }
    const step = hudPaneStep(pane, s, Date.now());
    if (step === "start") await startPane(pane);
    else if (step === "point") pointPane(pane, s.epoch);
    if (pane === panes.pip && $("pipfps") && step !== "start") {
      // visiond's measured rate for the stream this pane shows; unmeasured reads "rate n/m".
      $("pipfps").textContent = (typeof s.delivered_fps === "number")
        ? (s.delivered_fps.toFixed(1) + " fps") : "rate n/m";
    }
  }
}

// An <img> error is how a stopped stream shows up: start it again (spaced by hudPaneStep, so a
// source that keeps refusing is asked every 1.5 s rather than in a tight loop of 409s).
function paneErrored(pane) {
  if (hudPaneStep(pane, { running: false }, Date.now()) === "start") startPane(pane);
}

// The station moved the main display (this page's swap, another page's, or a restart back to wide):
// both panes change role, and both are started afresh rather than waiting for a poll.
let paneSeen = { boot: "", generation: -1 };
window.otaPanesFollow = function (view) {
  const seen = hudAcceptMainView(paneSeen, view);
  if (!seen) return;                 // an older report than the swap this page already saw answered
  paneSeen = seen;
  if ($("pipswap")) $("pipswap").style.display = view.canSwap ? "" : "none";
  if (view.main === panes.main.role) return;
  panes.main.role = view.main;
  panes.pip.role = view.pip;
  for (const pane of [panes.main, panes.pip]) {
    pane.epoch = "";
    pane.lastAttemptMs = 0;
    if (pane.wanted !== false) startPane(pane);
  }
  if ($("piplabel")) $("piplabel").textContent = "PIP " + panes.pip.role;
};

// webd keeps serving the last snapshot it received after controld dies, which has already
// fooled a test script and would equally fool an operator. §25 makes it a defect; until the
// server stops doing it, the page checks the connection itself and says so.
async function pollHealth() {
  try {
    const r = await fetch("/api/health");
    const h = await r.json();
    if (!h.controld_connected) transportOk = false; else transportOk = true;
    // webd's own measure of how stale controld's data is, live, independent of whether any frames
    // are arriving - which is the only way this page can notice a daemon that hung rather than
    // died. Absent (older webd, or no telemetry yet) stays null and simply does not vote.
    healthAgeMs = (typeof h.telemetry_age_ms === "number") ? h.telemetry_age_ms : null;
    if (lastTelemetry) render(lastTelemetry);
    // Self-heal both panes: a stopped stream is started, a restarted one re-pointed, instead of
    // letting a frozen frame keep looking like a live one.
    await pollPanes();
  } catch (e) { transportOk = false; if (lastTelemetry) render(lastTelemetry); }
}


// --- §13 dock / §14 drawer behaviour -----------------------------------------
const dock = $("dock"), drawer = $("drawer");
let drawerOpen = null;
let pendingConfirm = null;    // hudConfirmKey of the row awaiting a second press; see the two-press rule

// Line icons, drawn rather than filled: §13.1 asks for a green line icon and explicitly rules out the
// raised solid-fill card look, which is the fastest way for an overlay to stop reading as a HUD.
function dockIcon(k) {
  const g = 'stroke="' + C.green + '" stroke-width="1.4" fill="none"';
  const inner = {
    TARGETS: '<circle cx="7" cy="7" r="4" ' + g + '/><line x1="7" y1="0.5" x2="7" y2="3.5" ' + g +
             '/><line x1="7" y1="10.5" x2="7" y2="13.5" ' + g + '/><line x1="0.5" y1="7" x2="3.5" y2="7" ' +
             g + '/><line x1="10.5" y1="7" x2="13.5" y2="7" ' + g + '/>',
    MODE: '<path d="M2 5h8L7.5 2.5M12 9H4l2.5 2.5" ' + g + '/>',
    MANUAL: '<line x1="7" y1="13" x2="7" y2="5" ' + g + '/><path d="M4 8l3-3 3 3" ' + g +
            '/><line x1="2.5" y1="13" x2="11.5" y2="13" ' + g + '/>',
    DIAG: '<polyline points="1.5,10 4,10 5.5,4 8,12 10,7 12.5,7" ' + g + '/>',
    MENU: '<line x1="2" y1="4" x2="12" y2="4" ' + g + '/><line x1="2" y1="7" x2="12" y2="7" ' + g +
          '/><line x1="2" y1="10" x2="12" y2="10" ' + g + '/>'
  }[k] || "";
  return '<svg viewBox="0 0 14 14" width="14" height="14" aria-hidden="true">' + inner + "</svg>";
}

function renderDock() {
  const running = drawerOpen === "RUN";
  dock.classList.toggle("held", running);
  dock.innerHTML = hudDockSpecs({ open: running ? "MENU" : drawerOpen }).map((b) =>
    '<button type="button" class="dockbtn' + (b.active ? " on" : "") + '" data-key="' + b.key +
    '" aria-pressed="' + (b.active ? "true" : "false") + '"' + (running ? " disabled" : "") + ">" + dockIcon(b.key) +
    "<span>" + b.key + "</span></button>").join("");
}

function escapeMarkup(value) {
  return String(value).replace(/[&<>"']/g, c =>
    ({'&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;'}[c]));
}

function renderDrawer() {
  if (!drawerOpen) { drawer.hidden = true; drawer.innerHTML = ""; drawer.classList.remove("calpanel"); return; }
  if (drawerOpen === "RUN") {
    drawer.classList.add("calpanel");
    drawer.innerHTML = renderCalibrationRun(lastTelemetry || {});
    drawer.hidden = false;
    return;
  }
  if (drawerOpen === "CALIBRATION") {
    const top = drawer.scrollTop;
    drawer.classList.add("calpanel");
    drawer.innerHTML = renderCalibrationPanel(lastTelemetry || {});
    drawer.hidden = false;
    drawer.scrollTop = top;
    return;
  }
  drawer.classList.remove("calpanel");
  let rows;
  {
    rows = hudDrawerActions(drawerOpen, lastTelemetry || {}).map((a) => {
      const inert = a.command === null || a.kind === "current" || a.kind === "gated";
      const cls = "drow " + (a.kind === "stop" ? "stop" : a.kind === "danger" ? "danger" :
                             a.kind === "gated" ? "gated" : a.kind === "current" ? "on" : "");
      const waiting = hudRowAwaitsConfirm(a, pendingConfirm);
      return '<button type="button" class="' + cls + (waiting ? " confirm" : "") + '" data-cmd="' +
             escapeMarkup(a.command || "") + '" data-arg="' + escapeMarkup(a.arg || "") + '" data-kind="' + a.kind + '"' +
             (inert ? " disabled" : "") + '><span class="rl">' +
             escapeMarkup(waiting ? "CONFIRM " + a.label : a.label) + '</span><span class="rn">' +
             escapeMarkup(waiting ? "PRESS AGAIN" : (a.note || "")) + "</span></button>";
    }).join("");
    if (drawerOpen === "MENU") rows += renderSettings(lastTelemetry || {});
    if (drawerOpen === "TARGETS") rows = renderTargetTypes(lastTelemetry || {}) + rows;
  }
  drawer.innerHTML = '<div class="dtitle">' + drawerOpen + "</div>" + rows;
  drawer.hidden = false;
}

function renderTargetTypes(t) {
  const spec = hudTargetTypeChips(t);
  if (!spec) return "";
  const chips = spec.chips.map((c) =>
    '<button type="button" class="sbtn chip' + (c.current ? " on" : "") + (c.pending ? " pending" : "") +
    '" data-cmd="' + (c.command || "") + '" data-arg="' + c.arg + '" data-kind="act" aria-pressed="' +
    String(c.current) + '"' + (c.command ? "" : " disabled") + ">" + c.type + "</button>").join("");
  const p = spec.progress;
  const bar = !p ? "" : '<span class="tbar ' + p.mode + '" role="progressbar" aria-valuemin="0" aria-valuemax="100"' +
    (p.mode === "fill" ? ' aria-valuenow="' + Math.round(p.fraction * 100) + '"' : "") + '><i style="width:' +
    (p.mode === "wait" ? 30 : Math.round(p.fraction * 100)) + '%"></i></span>';
  return '<div class="drow setting ttype"><span class="rl">' + spec.label + '</span><span class="stepper">' +
    chips + "</span>" + bar + (spec.note ? '<span class="snote warn">' + escapeMarkup(spec.note) + "</span>" : "") +
    "</div>";
}

// MENU > CALIBRATION (ADR-005): the panel takes the drawer's place, MENU stays lit, ‹ MENU goes back.
let calRefusal = null, calSeenSeq = null;
// ADR-006: the ZERO procedure's page state, and the turret's recent position for the settle check.
let calZero = { distance: null, armed: null, record: null };
const calSamples = [];
// What calibration found and changed, to put back on leaving it (hudCalibrationExit).
let calSession = null, calResumeShown = null;
function enterCalibration() {
  if (!calSession) calSession = { main: hudMainView(lastTelemetry || {}).main, resume: null, taken: false, swapped: false };
}
// The PIP's swap, while calibrating, is calibration's to put back.
function noteCalibrationSwap() { if (calSession) calSession.swapped = true; }
function leaveCalibration() {
  const fresh = !!lastTelemetryAt && Date.now() - lastTelemetryAt < 1000 && !$("viewport").classList.contains("stale");
  const exit = hudCalibrationExit(calSession, lastTelemetry || {}, fresh);
  calSession = null;
  disarmZero();
  calZero = { distance: null, armed: null, record: null };
  closeCalibrationDialog();
  calRefusal = null;
  // ADR-007: an actuator session ends with calibration, wherever it was left from -- including one a
  // reload or another tab opened, and one mid-test (controld never refuses the close, and ignores it
  // with no session open).
  if (calAct.open || hudActuatorSession(lastTelemetry, true)) actuatorRequest("actuator_calibration", "stop");
  resetCalAct();
  if (exit.mode) sendCommand("set_mode", exit.mode);
  if (exit.main && window.otaSetMain) window.otaSetMain(exit.main);
}
function noteCalibrationAck(t) {
  // The station's word on a refused calibration command shows in the panel for a few seconds: these
  // refusals say something the operator must act on (#1 is the backup, the record cannot be read).
  // True only when a new refusal arrived; an accepted command, or any other, changes nothing here.
  if (!t || t.cmd_ack_seq === calSeenSeq) return false;
  const first = calSeenSeq === null;
  calSeenSeq = t.cmd_ack_seq;
  if (first || HUD_CAL_COMMANDS.indexOf(t.cmd_ack_command) < 0 || t.cmd_ack_accepted !== 0) return false;
  calRefusal = { reason: String(t.cmd_ack_reason || "").replace(/^web gate: /, ""), at: Date.now() };
  return true;
}
let calPace = 0.1;   // MRAD per press; the page's own, like the main display choice
function renderCalibrationBore(t) {
  calResumeShown = (calSession && calSession.resume) || null;   // what this paint drew from
  const s = hudCalibrationBore(t, calPace, calSession && calSession.resume);
  if (!s) return "";
  if (s.locked)
    return '<div class="drow setting gated"><span class="rl">BORE</span><span class="rn">LOCKED</span>' +
      '<span class="snote warn">' + escapeMarkup(s.note) + "</span></div>";
  const sb = (text, command, arg, cls) => '<button type="button" class="sbtn' + (cls || "") + '"' +
    (command ? ' data-cmd="' + command + '" data-arg="' + escapeMarkup(arg) + '" data-kind="act"' : " disabled") + ">" +
    text + "</button>";
  const snote = (text, warn) => text ? '<span class="snote' + (warn ? " warn" : "") + '">' + escapeMarkup(text) + "</span>" : "";
  let h = s.hold ? '<button type="button" class="drow calhold" data-calui="' + s.hold.ui + '"><span class="rl">' +
    s.hold.label + '</span><span class="rn">' + escapeMarkup(s.hold.note) + "</span></button>" : "";
  if (s.held) h += '<div class="drow setting"><span class="snote">' + escapeMarkup(s.held) + "</span></div>";
  h += '<div class="drow setting"><span class="rl">BORE</span><span class="stepper">' +
       s.mode.map((m) => sb(m.label, m.command, m.arg, " chip" + (m.on ? " on" : ""))).join("") + "</span>" +
       snote(s.note, !s.still) + "</div>";
  h += '<div class="drow setting' + (s.on ? "" : " gated") + '"><span class="rl">RANGE</span><span class="stepper">' +
       sb("−", s.range.down && "set_bore_range", s.range.down) + '<span class="sval">' + escapeMarkup(s.range.name) + "</span>" +
       sb("+", s.range.up && "set_bore_range", s.range.up) + "</span>" + snote(s.range.note, false) + "</div>";
  h += '<div class="drow setting"><span class="rl">STEP</span><span class="stepper">' +
       s.paces.map((p) => '<button type="button" class="sbtn chip' + (p.on ? " on" : "") + '" data-calui="' + p.ui + '">' +
                          p.label + "</button>").join("") + "&nbsp;MRAD</span>" + snote(s.paceNote, false) + "</div>";
  for (const [label, c] of [["WIDE", s.wide], ["DETAIL", s.detail]]) {
    const b = c.buttons;
    h += '<div class="drow setting' + (s.on ? "" : " gated") + '"><span class="rl">' + label + '</span><span class="stepper">R ' +
         sb(b[0].text, b[0].command, b[0].arg) + sb(b[1].text, b[1].command, b[1].arg) + "&nbsp; U " +
         sb(b[2].text, b[2].command, b[2].arg) + sb(b[3].text, b[3].command, b[3].arg) + "</span>" +
         snote(c.text + " · " + c.zeroed, false) + snote(c.note, true) + "</div>";
  }
  return h;
}
// ADR-005 D7: the run view takes the drawer while a run is in progress: steps, the session, calibd's
// last line, STOP. The dock is dimmed and the D-pad hidden: nothing manual acts until it ends.
let calRerunOpts = { accuracy: false, crosstalk: false };
function renderCalibrationRun(t) {
  const r = hudCalibrationRun(t);
  if (!r) return '<div class="dtitle">CALIBRATING</div><div class="dnote">The run has ended.</div>';
  const steps = r.steps.map((s) => '<span class="rstep ' + s.state + '">' + (s.state === "done" ? "✓ " : s.state === "now" ? "● " : "") +
                                   escapeMarkup(s.label) + "</span>").join('<span class="rsep">›</span>');
  const s = r.session;
  let h = '<div class="dtitle">CALIBRATING</div>';
  h += '<div class="drow setting"><span class="rl">' + escapeMarkup(r.kindName) + '</span><span class="rn">' +
       escapeMarkup(r.record) + " · " + escapeMarkup(r.elapsed) + "</span></div>";
  h += '<div class="drow setting"><span class="rsteps">' + steps + "</span></div>";
  h += '<div class="drow setting"><span class="rl">' + (s.active ? "SESSION " + escapeMarkup(s.axis) : escapeMarkup(s.label)) +
       '</span><span class="rn">' + escapeMarkup(s.text) + "</span>" +
       (s.active ? '<span class="snote">' + escapeMarkup(s.label) + '</span><span class="tbar fill"><i style="width:' +
                   Math.round(s.fraction * 100) + '%"></i></span>' : "") + "</div>";
  if (r.note) h += '<div class="drow setting"><span class="snote rnote">' + escapeMarkup(r.note) + "</span></div>";
  h += '<div class="pstop"><button type="button" class="drow stop" data-cmd="' + r.stop.command + '" data-arg="" data-kind="stop">' +
       '<span class="rl">' + r.stop.label + '</span><span class="rn">' + escapeMarkup(r.stop.note) + "</span></button></div>";
  return h;
}
function renderCalibrationPanel(t) {
  const spec = hudCalibrationPanel(t, calRerunOpts);
  if (!spec) return '<div class="dtitle">CALIBRATION</div><div class="dnote">This station keeps no calibration records.</div>';
  const cls = (tone) => tone ? " " + tone : "";
  const row = (a, extra) => {
    const waiting = hudRowAwaitsConfirm(a, pendingConfirm);
    const inert = (!a.command && !a.ui) || a.kind === "gated";
    return '<button type="button" class="drow' + (a.kind === "gated" ? " gated" : "") + (a.kind === "stop" ? " stop" : "") +
      (a.nudge ? " nudge" : "") + (waiting ? " confirm" : "") + '"' + (a.ui ? ' data-calui="' + a.ui + '"' : "") +
      (a.command ? ' data-cmd="' + escapeMarkup(a.command) + '" data-arg="' + escapeMarkup(a.arg || "") + '"' : "") +
      ' data-kind="' + a.kind + '"' + (inert ? " disabled" : "") + '><span class="rl">' +
      escapeMarkup(waiting ? "CONFIRM " + a.label : a.label) + '</span><span class="rn">' +
      escapeMarkup(waiting ? "PRESS AGAIN" : (a.note || "")) + "</span></button>" + (extra || "");
  };
  let h = '<div class="ptop"><button type="button" class="pback" data-calui="back">‹ MENU</button>' +
          '<span class="dtitle">CALIBRATION</span></div>';
  h += '<div class="drow setting calrec"><span class="rl">IN FORCE&nbsp; <b>#' + spec.inForce.id + " " +
       escapeMarkup(spec.inForce.name) + "</b></span>" + (spec.inForce.locked
         ? '<span class="rn locked">SHIPPED BACKUP · LOCKED</span>'
         : '<button type="button" class="sbtn chip" data-calui="rename">RENAME</button>') + "</div>";
  const chips = spec.chips.map((c) => '<button type="button" class="sbtn chip' + (c.current ? " on" : "") +
    (c.bad ? " bad" : "") + '" data-cmd="' + (c.command || "") + '" data-arg="' + c.arg + '" data-kind="act"' +
    ' title="' + escapeMarkup(c.title) + '"' + (c.command ? "" : " disabled") + ">" + escapeMarkup(c.label) +
    (c.bad ? " !" : "") + "</button>").join("");
  const bar = !spec.bar ? "" : '<span class="tbar ' + spec.bar.mode + '" role="progressbar"><i style="width:' +
    (spec.bar.mode === "wait" ? 30 : Math.round(spec.bar.fraction * 100)) + '%"></i></span>';
  const notes = spec.notes.map((n) => '<span class="snote' + (n.warn ? " warn" : "") + '">' + escapeMarkup(n.text) + "</span>");
  if (calRefusal && Date.now() - calRefusal.at < 8000)
    notes.push('<span class="snote warn">' + escapeMarkup(calRefusal.reason) + "</span>");
  h += '<div class="drow setting calchips"><span class="stepper wrap">' + chips + "</span>" + bar + notes.join("") + "</div>";
  h += '<div class="dsec">WHAT #' + spec.inForce.id + " KNOWS</div><div class=\"drow setting\"><div class=\"calparts\">" +
       spec.parts.map((q) => '<span class="k">' + q.label + '</span><span class="v' + cls(q.tone) + '">' +
                             escapeMarkup(q.text) + "</span>").join("") + "</div>" +
       (spec.unmeasured ? '<span class="snote warn">NOT MEASURED: its servo parts are copied from #' +
                          spec.unmeasuredFrom + ".</span>" : "") +
       (spec.lastRun ? '<span class="snote' + (spec.lastRun.tone === "warn" ? " warn" : "") + '">LAST RUN: ' +
                       escapeMarkup(spec.lastRun.text) + " (" + spec.lastRun.elapsed + ")</span>" : "") + "</div>";
  h += '<div class="dsec">MEASURE</div>' + spec.measure.map((a) => row(a, !a.options ? "" :
    '<div class="drow setting ropts"><span class="stepper">' + a.options.map((o) => '<button type="button" class="sbtn chip' +
      (o.on ? " on" : "") + '" data-calui="opt:' + o.key + '">' + o.label + "</button>").join("") +
    '</span><span class="snote">+ACCURACY measures the limits again (~20 min); +CROSSTALK after a yaw motor change</span></div>')).join("");
  const removable = spec.removable.map((x) => {
    const armed = hudRowAwaitsConfirm(x, pendingConfirm);
    return '<button type="button" class="sbtn chip del' + (armed ? " armed" : "") + '" data-cmd="' + x.command +
      '" data-arg="' + x.arg + '" data-kind="danger" title="' + escapeMarkup(x.title) + '">' +
      (armed ? "CONFIRM REMOVE #" + x.id : "#" + x.id + " ×") + "</button>";
  }).join("");
  h += '<div class="drow setting"><span class="rl">REMOVE</span><span class="stepper wrap">' +
       (removable || '<span class="snote">nothing to remove</span>') +
       "</span><span class=\"snote\">#1 is the shipped backup; the record in force can't be removed. Two presses.</span></div>";
  h += '<div class="dsec">BORE</div>' + renderCalibrationBore(t) + renderCalibrationZero(t);
  h += renderCalibrationActuator(t);
  h += '<div class="pstop">' + row(spec.stop) + "</div>";
  return h;
}

// ADR-007: the actuator's section. The page's marks live in calAct until SAVE; controld's session is
// opened by ADJUST and closed by DONE, by leaving calibration (leaveCalibration), or by controld itself.
let calAct = { open: false, since: 0, step: 10, pulse: null, rest: null, active: null, dwell: null };
function resetCalAct() { calAct = { open: false, since: 0, step: calAct.step, pulse: null, rest: null, active: null, dwell: null }; }
function renderCalibrationActuator(t) {
  const s = hudCalibrationActuator(t, calAct);
  if (!s) return "";
  const snote = (text, warn) => text ? '<span class="snote' + (warn ? " warn" : "") + '">' + escapeMarkup(text) + "</span>" : "";
  const sb = (text, command, arg) => '<button type="button" class="sbtn"' +
    (command ? ' data-cmd="' + command + '" data-arg="' + escapeMarkup(arg) + '" data-kind="act"' : " disabled") + ">" + text + "</button>";
  const ub = (text, ui, cls) => '<button type="button" class="sbtn' + (cls || "") + '"' +
    (ui ? ' data-calui="' + ui + '"' : " disabled") + ">" + text + "</button>";
  const act = (a, cls) => '<button type="button" class="drow' + (a.command ? "" : " gated") + (cls || "") + '"' +
    (a.command ? ' data-cmd="' + a.command + '" data-arg="' + escapeMarkup(a.arg) + '" data-kind="act"' : " disabled") +
    '><span class="rl">' + escapeMarkup(a.label) + '</span><span class="rn">' + escapeMarkup(a.note) + "</span></button>";
  let h = '<div class="dsec">ACTUATOR</div>';
  h += '<div class="drow setting"><span class="rl">SAVED</span><span class="rn' + (s.saved === "NOT CALIBRATED" ? " warn" : "") +
       '">' + escapeMarkup(s.saved) + "</span>" + snote(s.warn, true) + "</div>";
  if (!s.open) return h + act(s.adjust);
  h += '<div class="drow setting"><span class="rl">PULSE</span><span class="stepper">' +
       sb("−", s.pulse.down && "actuator_pulse", s.pulse.down) + '<span class="sval">' + escapeMarkup(s.pulse.text) + "</span>" +
       sb("+", s.pulse.up && "actuator_pulse", s.pulse.up) + "</span>" +
       snote(s.testing ? "testing…" : "near an end stop, small steps: back off at the first buzz", false) + "</div>";
  h += '<div class="drow setting"><span class="rl">STEP</span><span class="stepper">' +
       s.steps.map((p) => ub(p.label, p.ui, " chip" + (p.on ? " on" : ""))).join("") + "&nbsp;µS</span></div>";
  h += '<div class="drow setting"><span class="rl">MARK</span><span class="stepper">' +
       ub("REST (A)", s.rest.ui, " chip") + '<span class="sval">' + escapeMarkup(s.rest.text) + "</span>" +
       ub("ACTIVE (B)", s.active.ui, " chip") + '<span class="sval">' + escapeMarkup(s.active.text) + "</span>" +
       "</span>" + snote("marks the pulse the servo holds now", false) + "</div>";
  h += '<div class="drow setting"><span class="rl">DWELL</span><span class="stepper">' +
       ub("−", s.dwell.down) + '<span class="sval">' + escapeMarkup(s.dwell.text) + "</span>" + ub("+", s.dwell.up) +
       "</span>" + snote("the wait at B, " + HUD_ACT_DWELL_STEP + " ms a press", false) + "</div>";
  return h + act(s.test) + act(s.save) + act(s.done);
}
// What a press on the section changes on this page (the commands themselves go through the drawer's
// usual path). Returns true when the panel should repaint.
function actuatorCalUi(k) {
  if (k.indexOf("act:step:") === 0) { calAct.step = Number(k.slice(9)); return true; }
  const s = hudCalibrationActuator(lastTelemetry || {}, calAct);
  if (!s || !s.open) return false;
  const pulse = Number.isFinite(calAct.pulse) ? calAct.pulse : (lastTelemetry.actuator || {}).pulse_us;
  if (k === "act:rest" && Number.isFinite(pulse)) { calAct.rest = pulse; return true; }
  if (k === "act:active" && Number.isFinite(pulse)) { calAct.active = pulse; return true; }
  if (k === "act:dwell:-" || k === "act:dwell:+") {
    const now = Number.parseFloat(s.dwell.text);
    calAct.dwell = Math.max(0, Math.min(5000, now + (k === "act:dwell:+" ? HUD_ACT_DWELL_STEP : -HUD_ACT_DWELL_STEP)));
    return true;
  }
  return false;
}
// The actuator's commands go in order, one after the other, like the D-pad's: two quick PULSE presses
// must not reach controld reversed and leave the servo a step from what the page shows.
let actuatorRequests = Promise.resolve();
function actuatorRequest(cmd, arg) {
  actuatorRequests = actuatorRequests.then(() => sendCommand(cmd, arg)).catch(() => {});
  return actuatorRequests;
}
// A page that goes away (reload, closed tab) closes its session on the way out; controld closes a
// session left idle for minutes if even this is lost.
window.addEventListener("pagehide", () => {
  if (!calAct.open) return;
  try {
    fetch("/api/command", { method: "POST", headers: { "Content-Type": "application/json" }, keepalive: true,
                            body: JSON.stringify({ command: "actuator_calibration", arg: "stop" }) });
  } catch (e) {}
});
// The page's side of a command it sends to the actuator.
function noteActuatorCommand(cmd, arg) {
  if (cmd === "actuator_calibration" && arg === "start") { resetCalAct(); calAct.open = true; calAct.since = Date.now(); }
  else if (cmd === "actuator_calibration" && arg === "stop") resetCalAct();
  else if (cmd === "actuator_pulse") calAct.pulse = Number(arg);
  else if (cmd === "set_actuator") { const v = String(arg).split(" ").map(Number); calAct.rest = v[0]; calAct.active = v[1]; calAct.dwell = v[2]; }
}
// Each frame: the session's first pulse comes from the station, and a session the station no longer
// has (refused, closed elsewhere, ended by controld) ends here too. A second and a half covers the
// command's round trip.
function syncCalAct(t) {
  if (!calAct.open) return;
  const a = (t && t.actuator) || {};
  if (hudActuatorSession(t, true)) {
    // A test shot moves the servo away from what this page last sent and back to the test's A, not
    // to that pulse: forget it, and take the station's pulse again once the session holds (review
    // 2026-10-30: the next "+" was nearly a full stroke from where the servo stood).
    if (a.state !== "calibrating") calAct.pulse = null;
    else if (!Number.isFinite(calAct.pulse) && Number.isFinite(a.pulse_us)) calAct.pulse = a.pulse_us;
  } else if (Date.now() - calAct.since > 1500) resetCalAct();
}

// ADR-006 D6: ZERO. Offsets per camera, the target's distance, the settle check, and the tap.
function renderCalibrationZero(t) {
  const s = hudCalibrationZero(t, calZero, hudSettled(calSamples, Date.now()));
  if (!s) return "";
  const chip = (text, ui) => '<button type="button" class="sbtn chip"' + (ui ? ' data-calui="' + ui + '"' : " disabled") +
    ">" + escapeMarkup(text) + "</button>";
  let h = '<div class="dsec">ZERO</div>';
  h += s.offsets.map((o) => '<div class="drow setting' + (s.on ? "" : " gated") + '"><span class="rl">' + o.label +
    '</span><span class="stepper">' + chip(o.text, o.ui) + '</span><span class="snote">from the payload\'s aim axis</span></div>').join("");
  h += '<div class="drow setting' + (s.on ? "" : " gated") + '"><span class="rl">TARGET</span><span class="stepper">' +
       chip(s.distance.text, s.distance.ui) + '</span><span class="snote">the zero target\'s distance</span></div>';
  h += '<div class="drow setting"><span class="rl">TURRET</span><span class="rn' + (s.settle.ok ? "" : " warn") + '">' +
       escapeMarkup(s.settle.text) + "</span></div>";
  h += '<button type="button" class="drow' + (s.tap.ui ? "" : " gated") + (s.tap.armed ? " confirm" : "") + '"' +
       (s.tap.ui ? ' data-calui="' + s.tap.ui + '"' : " disabled") + '><span class="rl">' + escapeMarkup(s.tap.label) +
       '</span><span class="rn">' + escapeMarkup(s.tap.note) + "</span></button>";
  return h;
}
function zeroDistanceDialog() {
  calibrationDialog('<div class="dt">ZERO TARGET</div><div class="dl">DISTANCE TO THE TARGET, METRES</div>' +
    '<input inputmode="decimal" spellcheck="false" value="' + (calZero.distance === null ? "" : calZero.distance) + '">' +
    '<div class="dn">Measured from the payload. The zero is made at this distance; the crosshairs are then right at ' +
    'every distance, from the installation offsets.</div><div class="err dn warn"></div>' +
    '<div class="db"><button type="button" data-k="ok">SET</button><button type="button" data-k="cancel">CANCEL</button></div>', (d) => {
    const input = d.querySelector("input");
    input.focus();
    const ok = () => {
      const v = Number(input.value.trim());
      if (!(v >= 0.5 && v <= 5000)) { d.querySelector(".err").textContent = "A distance from 0.5 to 5000 m."; return; }
      calZero.distance = v;
      closeCalibrationDialog();
      renderDrawer();
    };
    d.querySelector('[data-k="ok"]').onclick = ok;
    d.querySelector('[data-k="cancel"]').onclick = closeCalibrationDialog;
    input.addEventListener("keydown", (e) => { if (e.key === "Enter") ok(); if (e.key === "Escape") closeCalibrationDialog(); });
  });
}
function zeroOffsetDialog(cam) {
  const s = hudCalibrationZero(lastTelemetry || {}, calZero, null);
  const o = s && s.offsets.filter((x) => x.cam === cam)[0];
  if (!o) return;
  const field = (label, v) => '<div class="dl">' + label + '</div><input inputmode="decimal" spellcheck="false" value="' + v + '">';
  calibrationDialog('<div class="dt">' + o.label + ' CAMERA · INSTALLATION OFFSET</div>' +
    field("RIGHT OF THE PAYLOAD'S AIM AXIS, MM (SEEN FROM BEHIND)", o.values[0]) +
    field("UP, MM", o.values[1]) + field("FORWARD, MM", o.values[2]) +
    '<div class="dn">A new offset needs a new zero for this camera.</div><div class="err dn warn"></div>' +
    '<div class="db"><button type="button" data-k="ok">SET</button><button type="button" data-k="cancel">CANCEL</button></div>', (d) => {
    const inputs = d.querySelectorAll("input");
    inputs[0].focus();
    const ok = () => {
      const v = Array.prototype.map.call(inputs, (i) => Number(i.value.trim()));
      if (!v.every((x) => Number.isFinite(x) && Math.abs(x) <= 1000)) {
        d.querySelector(".err").textContent = "Each offset is a number of millimetres, at most 1000 either way.";
        return;
      }
      sendCommand("set_bore_offset", cam + " " + v.join(" "));
      closeCalibrationDialog();
    };
    d.querySelector('[data-k="ok"]').onclick = ok;
    d.querySelector('[data-k="cancel"]').onclick = closeCalibrationDialog;
  });
}
// The tap: the drawer steps aside so the whole picture can be tapped; a bar says what to do.
function armZero() {
  const s = hudCalibrationZero(lastTelemetry || {}, calZero, hudSettled(calSamples, Date.now()));
  if (!s || s.tap.ui !== "zero:arm") return;
  calZero.armed = s.main;
  calZero.record = ((lastTelemetry || {}).calibration_record || {}).id;
  const bar = document.createElement("div");
  bar.id = "zerobar";
  bar.innerHTML = '<span>TAP THE TARGET ON THE ' + s.main.toUpperCase() + ' PICTURE</span><button type="button">CANCEL</button>';
  bar.querySelector("button").onclick = (e) => { e.stopPropagation(); disarmZero(); };
  $("viewport").appendChild(bar);
  $("viewport").classList.add("zeroing");
  drawer.hidden = true;
}
function disarmZero() {
  calZero.armed = null;
  const bar = $("zerobar");
  if (bar) bar.remove();
  $("viewport").classList.remove("zeroing");
  if (drawerOpen) renderDrawer();
}
$("viewport").addEventListener("pointerdown", (e) => {
  // A press on a control (the bar, a dialog, the D-pad, the dock) is that control's, never a zero tap.
  if (!calZero.armed || (e.target && e.target.closest &&
                         e.target.closest("#zerobar, #caldlg, #manual-pad, #actuate-slot, #dock, #drawer, #pip, button"))) return;
  e.preventDefault();
  e.stopPropagation();
  const s = hudCalibrationZero(lastTelemetry || {}, calZero, hudSettled(calSamples, Date.now()));
  const rect = $("viewport").getBoundingClientRect();
  const p = hudUnproject(e.clientX - rect.left, e.clientY - rect.top, window.otaLastLayout);
  if (!s || !s.arg || s.main !== calZero.armed) { disarmZero(); return; }
  // What armed the tap must still be true when it lands: the picture is live and the turret has not
  // moved since (someone jogging on another page, a hold drifting). The tap stays armed.
  const say = (text) => { $("zerobar").querySelector("span").textContent = text; };
  if ($("viewport").classList.contains("stale")) { say("NO LIVE DATA FROM THE STATION: WAIT, THEN TAP"); return; }
  if (!s.settle.ok) { say("THE TURRET IS MOVING: WAIT UNTIL IT SETTLES, THEN TAP"); return; }
  if (!p.ok) { say("TAP INSIDE THE PICTURE"); return; }
  sendCommand("zero_bore", s.arg + " " + p.u.toFixed(6) + " " + p.v.toFixed(6));
  disarmZero();
}, true);

// Dialogs sit outside the drawer: its repaint rewrites its innerHTML, which would wipe an input.
let calDialog = null;
function closeCalibrationDialog() { if (calDialog) calDialog.remove(); calDialog = null; }
function calibrationDialog(html, ready) {
  closeCalibrationDialog();
  calDialog = document.createElement("div");
  calDialog.id = "caldlg";
  calDialog.innerHTML = '<div class="box" role="dialog" aria-modal="true">' + html + "</div>";
  $("viewport").appendChild(calDialog);
  calDialog.addEventListener("click", (e) => { if (e.target === calDialog) closeCalibrationDialog(); });
  ready(calDialog);
}
const HUD_CAL_NAME = /^[A-Za-z0-9 _-]{1,24}$/;
function renameCalibrationDialog() {
  const spec = hudCalibrationPanel(lastTelemetry || {});
  if (!spec || spec.inForce.locked) return;
  const id = spec.inForce.id;
  calibrationDialog('<div class="dt">RENAME #' + id + '</div><input maxlength="24" spellcheck="false" value="' +
    escapeMarkup(spec.inForce.name) + '"><div class="dn">1-24 letters, digits, spaces, - or _. The id #' + id +
    ' stays.</div><div class="db"><button type="button" data-k="ok">RENAME</button>' +
    '<button type="button" data-k="cancel">CANCEL</button></div>', (d) => {
    const input = d.querySelector("input"), note = d.querySelector(".dn");
    input.focus(); input.select();
    const ok = () => {
      const v = input.value.trim();
      if (!HUD_CAL_NAME.test(v)) { note.textContent = "Not a name: 1-24 letters, digits, spaces, - or _."; note.classList.add("warn"); return; }
      sendCommand("rename_calibration_record", id + " " + v.toUpperCase());
      closeCalibrationDialog();
    };
    d.querySelector('[data-k="ok"]').onclick = ok;
    d.querySelector('[data-k="cancel"]').onclick = closeCalibrationDialog;
    input.addEventListener("keydown", (e) => { if (e.key === "Enter") ok(); if (e.key === "Escape") closeCalibrationDialog(); });
  });
}
function newCalibrationDialog(from) {
  const t = lastTelemetry || {};
  const recs = (Array.isArray(t.calibration_records) ? t.calibration_records : []).filter((r) => !r.unusable);
  const state = { from: from || (t.calibration_record || {}).id, measure: false };
  const homed = t.phase === "hold";
  function draw(d) {
    d.querySelector(".from").innerHTML = recs.map((r) => '<button type="button" class="chip' +
      (r.id === state.from ? " on" : "") + '" data-from="' + r.id + '">#' + r.id + " " + escapeMarkup(r.name) + "</button>").join("");
    // ADR-005 D7, NEW's measurement: opt-in, and only on a homed turret (from Shutdown: HOME, then RE-RUN).
    d.querySelector(".measure").innerHTML = homed
      ? '<button type="button" class="chip' + (state.measure ? " on" : "") + '" data-measure="1">MEASURE IT NOW</button>'
      : "";
    d.querySelector(".sum").textContent = "Makes a copy of #" + state.from + " (every part marked FROM #" + state.from +
      ") and puts it in force" + (homed ? ": the turret holds while the servos change" : ".") +
      (!homed ? " To measure it, HOME, then RE-RUN."
        : state.measure ? ", then measures it: pitch, yaw and its accuracy, about 40 min. The turret turns up to 65 deg/s: keep clear."
        : ", then carries on. It measures nothing: RE-RUN does.");
  }
  calibrationDialog('<div class="dt">NEW CALIBRATION RECORD</div><div class="dl">NAME</div>' +
    '<input maxlength="24" spellcheck="false" placeholder="e.g. RANGEFINDER">' +
    '<div class="dl">A COPY OF</div><div class="from row"></div><div class="measure row"></div><div class="sum dn"></div>' +
    '<div class="err dn warn"></div>' +
    '<div class="db"><button type="button" data-k="go">CREATE</button><button type="button" data-k="cancel">CANCEL</button></div>', (d) => {
    draw(d);
    const input = d.querySelector("input");
    input.focus();
    d.addEventListener("click", (e) => {
      const f = e.target.closest && e.target.closest("[data-from]");
      if (f) { state.from = Number(f.dataset.from); draw(d); }
      if (e.target.closest && e.target.closest("[data-measure]")) { state.measure = !state.measure; draw(d); }
    });
    const go = () => {
      const v = input.value.trim();
      if (!HUD_CAL_NAME.test(v)) { d.querySelector(".err").textContent = "Name it first: 1-24 letters, digits, spaces, - or _."; return; }
      sendCommand("new_calibration_record", state.from + (state.measure && homed ? " +MEASURE " : " ") + v.toUpperCase());
      closeCalibrationDialog();
    };
    d.querySelector('[data-k="go"]').onclick = go;
    d.querySelector('[data-k="cancel"]').onclick = closeCalibrationDialog;
    input.addEventListener("keydown", (e) => { if (e.key === "Enter") go(); if (e.key === "Escape") closeCalibrationDialog(); });
  });
}

function renderSettings(t) {
  const btn = (arg, text, label) => '<button type="button" class="sbtn" data-cmd="set_speed" data-kind="act"' +
    ' data-arg="' + escapeMarkup(arg || "") + '" aria-label="' + label + '"' + (arg ? "" : " disabled") + ">" +
    text + "</button>";
  const speeds = hudSpeedRows(t).map((r) =>
    '<div class="drow setting"><span class="rl">' + r.label + '</span><span class="stepper">' +
    btn(r.down, "\u2212", r.label + " slower") +
    '<span class="sval">' + (r.value === null ? "--" : r.value.toFixed(1) + "\u00B0/s") + "</span>" +
    btn(r.up, "+", r.label + " faster") +
    btn(r.reset, "\u21BA", r.label + " back to " + (r.base === null ? "default" : r.base.toFixed(1))) +
    '</span><span class="snote">' + (r.base === null ? "" : "default " + r.base.toFixed(1)) +
    (r.max === null ? "" : " \u00B7 max " + r.max.toFixed(1)) + "</span></div>").join("");
  const cal = hudCalibrationEntry(t);
  const entry = !cal ? "" : '<button type="button" class="drow calentry" data-calui="open"><span class="rl">' +
    cal.label + '</span><span class="rn">' + escapeMarkup(cal.note) + "</span></button>";
  return '<div class="dsec">SETTINGS</div>' + entry + speeds +
    '<div class="dnote">Speeds hold until the station restarts.</div>' +
    '<div class="drow setting gated"><span class="rl">' + HUD_TARGET_POLICY.label + '</span><span class="rn">' +
    HUD_TARGET_POLICY.value + '</span><span class="snote">' + HUD_TARGET_POLICY.note + "</span></div>" +
    '<button type="button" class="drow' + (statsOn ? " on" : "") + '" data-ui="stats" aria-pressed="' +
    String(statsOn) + '"><span class="rl">STATS FOR NERDS</span><span class="rn">' +
    (statsOn ? "ON" : "OFF") + "</span></button>";
}

// §13.2: only one drawer at a time, and pressing the same button again closes it. There is one
// `drawerOpen` variable rather than five toggles, which makes the rule structural instead of something
// each handler has to remember to honour.
function setDrawer(key) {
  const leaving = drawerOpen === "CALIBRATION" && key !== "CALIBRATION";
  drawerOpen = (drawerOpen === key) ? null : key;
  pendingConfirm = null;
  if (leaving) leaveCalibration();
  renderDock();
  renderDrawer();
}

async function sendCommand(cmd, arg) {
  // The page does not narrate commands (owner, 2026-10-05: "less is more"). What a command did shows
  // where it lands -- the mode block, the drawer's ACTIVE row, the turret itself -- and the daemon's own
  // verdict, the only thing entitled to say ACCEPTED or REFUSED, is STATS FOR NERDS > LAST COMMAND
  // (cmd_ack_*). The drawer's ack line went: it echoed raw command names, and the DPAD's keepalive,
  // sent every 75 ms, rewrote it -- and rebuilt the drawer -- thirteen times a second.
  if (cmd === "select_uuid" || (cmd === "clear_target" && lastTelemetry && lastTelemetry.perception_native)) {
    try {
      const body = cmd === "select_uuid" ? JSON.parse(arg) :
        {session_uuid: lastTelemetry.perception_session_uuid};
      body.type = cmd === "select_uuid" ? "select_target" : "clear_target";
      body.request_id = (globalThis.crypto && crypto.randomUUID) ? crypto.randomUUID() :
        String(Date.now()) + "-" + String(Math.random());
      await fetch("/api/selection", {method: "POST",
        headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
    } catch (e) {
      // The TARGETS rows show what is selected; a lost request leaves them as they were.
    }
    return;
  }
  try {
    await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ command: cmd, arg: arg || "" })
    });
  } catch (e) {
    // A transport loss shows in the status bar's staleness, not as a line about one command.
  }
}

// The pad's DOM stays in place while telemetry updates, preserving pointer capture.
// Requests are serialized so a released pointer cannot be followed by a late start.
let jogActive = false, jogTimer = null, jogBusy = false;
let jogRequests = Promise.resolve();
function jogRequest(command, arg) {
  jogRequests = jogRequests.then(() => sendCommand(command, arg)).catch(() => {});
  return jogRequests;
}
function stopPadJog() {
  if (!jogActive) return;
  jogActive = false;
  clearInterval(jogTimer);
  document.querySelectorAll("#manual-pad button").forEach(b => b.classList.remove("pressed"));
  jogRequest("manual_jog_stop", "");
}
function padReady(t) {
  return t && t.operating_mode === "MANUAL" && t.phase === "hold" &&
    !t.target_type_switching && !t.calibration_switching && !t.calibrating &&
    !t.telemetry_stale && transportOk && Date.now() - lastTelemetryAt < 300 &&
    (t.safety_action === "ALLOW" || t.safety_action === "DERATE");
}
function renderManualPad(t) {
  const pad = $("manual-pad");
  if (!pad) return;
  const hidden = !(t && t.operating_mode === "MANUAL" && t.phase === "hold") || !!(t && t.calibrating);
  if (pad.hidden !== hidden) { pad.hidden = hidden; renderDock(); }
  const enabled = padReady(t);
  pad.querySelectorAll("button[data-jog]").forEach(b => { b.disabled = !enabled; });
  // A swap hold (target type or calibration record): controld refuses jogs, so the pad says so.
  pad.classList.toggle("held", !!(t && (t.target_type_switching || t.calibration_switching)));
  // Releasing an arrow is the stop. The centre is the pace: the camera's, or outlined when the
  // operator pinned it.
  const pace = padPace() === "precise" ? "FINE" : "COARSE";
  if ($("pad-pace").textContent !== pace) $("pad-pace").textContent = pace;
  $("pad-pace").setAttribute("aria-pressed", String(!!padPaceOverride));
  $("pad-pace").title = padPaceOverride ? "Pace pinned; tap to follow the camera" : "Pace follows the camera; tap to pin the other";
  if (!enabled) stopPadJog();
}
// ADR-007 D8: the ACTUATE button. Greyed, with the reason on it, whenever controld would refuse it or
// the page cannot see the station; controld's own refusal, if one comes, shows under it for 6 s.
let actuateRefusal = null, actuateSeenSeq = null, actuatePressedAt = 0;
function noteActuateAck(t) {
  if (!t || t.cmd_ack_seq === actuateSeenSeq) return;
  const first = actuateSeenSeq === null;
  actuateSeenSeq = t.cmd_ack_seq;
  if (!first && t.cmd_ack_command === "actuate" && t.cmd_ack_accepted === 0)
    actuateRefusal = { reason: String(t.cmd_ack_reason || "").replace(/^web gate: /, ""), at: Date.now() };
}
function renderActuate(t) {
  const slot = $("actuate-slot");
  if (!slot) return;
  const s = hudActuateButton(t);
  if (slot.hidden !== !s) slot.hidden = !s;
  if (!s) return;
  const seen = !!t && !t.telemetry_stale && transportOk && Date.now() - lastTelemetryAt < 1000;
  const b = $("actuate");
  const note = !seen ? "NO TELEMETRY" : s.note;
  const html = escapeMarkup(s.label) + (note ? "<small>" + escapeMarkup(note) + "</small>" : "");
  if (b.innerHTML !== html) b.innerHTML = html;
  b.disabled = !seen || !s.command || Date.now() - actuatePressedAt < 800;
  b.classList.toggle("firing", s.firing);
  b.title = s.title;
  const r = actuateRefusal && Date.now() - actuateRefusal.at < 6000 ? actuateRefusal.reason : "";
  if ($("actuate-note").textContent !== r) $("actuate-note").textContent = r;
}
// A double tap would send the second press before the station's next frame greys the button, and come
// back as a refusal: the page holds the button for 0.8 s after a press instead (actuatePressedAt).
$("actuate").addEventListener("click", () => {
  const s = hudActuateButton(lastTelemetry);
  if (!s || !s.command || $("actuate").disabled || Date.now() - actuatePressedAt < 800) return;
  actuatePressedAt = Date.now();
  actuateRefusal = null;
  sendCommand(s.command, s.arg);
  renderActuate(lastTelemetry);
});
// The pad's pace: null follows the main camera; "coarse" | "precise" is the operator's pin, which a
// camera swap clears (the new view brings its own pace back).
let padPaceOverride = null, padPaceRole = null;
function padPace() {
  if (padPaceRole !== panes.main.role) { padPaceRole = panes.main.role; padPaceOverride = null; }
  return padPaceOverride || (panes.main.role === "detail" ? "precise" : "coarse");
}
const manualPad = $("manual-pad");
manualPad.querySelectorAll("button[data-direction]").forEach(b => {
  b.dataset.jog = otaJogForArrow(b.dataset.direction);
});
manualPad.addEventListener("pointerdown", (e) => {
  const b = e.target.closest("button[data-jog]");
  if (!b || b.disabled || !padReady(lastTelemetry) || jogActive || (e.pointerType === "mouse" && e.button !== 0)) return;
  e.preventDefault();
  b.setPointerCapture(e.pointerId);
  jogActive = true;
  b.classList.add("pressed");
  jogBusy = true;
  // Owner, 2026-10-03: AUTO_ROAM's paces. "view" lets controld follow the camera on the main display
  // (coarse on wide, fine on detail); the centre button pins one of them instead.
  padPace();
  jogRequest("manual_jog_start", b.dataset.jog + ":" + (padPaceOverride || "view"))
    .finally(() => { jogBusy = false; });
  jogTimer = setInterval(() => {
    if (!padReady(lastTelemetry)) { stopPadJog(); return; }
    if (!jogActive || jogBusy) return;
    jogBusy = true;
    jogRequest("manual_jog_keepalive", "").finally(() => { jogBusy = false; });
  }, 75);
});
["pointerup", "pointercancel", "lostpointercapture"].forEach(event => manualPad.addEventListener(event, stopPadJog));
window.addEventListener("blur", stopPadJog);
document.addEventListener("visibilitychange", () => { if (document.hidden) stopPadJog(); });
$("pad-pace").addEventListener("click", () => {
  const camera = panes.main.role === "detail" ? "precise" : "coarse";
  const next = padPace() === "coarse" ? "precise" : "coarse";
  padPaceOverride = next === camera ? null : next;   // back to the camera's pace un-pins it
  renderManualPad(lastTelemetry);
});
// The Manual / Hold and Auto buttons are gone (owner, 2026-10-05): every mode, SURVEILLANCE included,
// is one press in the MODE drawer, and MODE > MANUAL holds where the turret is.
setInterval(() => { renderManualPad(lastTelemetry); renderActuate(lastTelemetry); }, 100);

dock.addEventListener("click", (e) => {
  const b = e.target && e.target.closest ? e.target.closest("button[data-key]") : null;
  if (b && !b.disabled && drawerOpen !== "RUN") setDrawer(b.getAttribute("data-key"));
});

drawer.addEventListener("click", (e) => {
  const cal = e.target && e.target.closest ? e.target.closest("button[data-calui]") : null;
  if (cal) {
    if (cal.disabled) return;
    const k = cal.getAttribute("data-calui");
    if (k === "open") { drawerOpen = "CALIBRATION"; enterCalibration(); pendingConfirm = null; renderDock(); renderDrawer(); drawer.scrollTop = 0; }
    else if (k === "hold") {
      // Calibration's own hold: the mode it interrupts comes back when calibration ends.
      const s = hudCalibrationBore(lastTelemetry || {}, calPace);
      if (!s || !s.hold) return;
      enterCalibration();
      calSession.resume = hudResumeMode(lastTelemetry);
      calSession.taken = false;
      sendCommand(s.hold.command, s.hold.arg);
    }
    else if (k === "back") setDrawer("MENU");
    else if (k === "rename") renameCalibrationDialog();
    else if (k === "new") newCalibrationDialog();
    else if (k === "newcopy") newCalibrationDialog(1);
    else if (k.indexOf("pace:") === 0) { calPace = Number(k.slice(5)); renderDrawer(); }
    else if (k === "zero:distance") zeroDistanceDialog();
    else if (k.indexOf("zero:offset:") === 0) zeroOffsetDialog(k.slice(12));
    else if (k === "zero:arm") armZero();
    else if (k === "zero:cancel") disarmZero();
    else if (k.indexOf("opt:") === 0) { const o = k.slice(4); calRerunOpts[o] = !calRerunOpts[o]; pendingConfirm = null; renderDrawer(); }
    else if (k.indexOf("act:") === 0) { if (actuatorCalUi(k)) renderDrawer(); }
    return;
  }
  const ui = e.target && e.target.closest ? e.target.closest("button[data-ui]") : null;
  if (ui) { setStats(!statsOn); return; }
  const b = e.target && e.target.closest ? e.target.closest("button[data-cmd]") : null;
  if (!b || b.disabled) return;
  const cmd = b.getAttribute("data-cmd");
  if (!cmd) return;
  if (calSession && (cmd === "hold" || cmd === "stop_calibration")) calSession.resume = null;
  if (b.getAttribute("data-kind") === "danger") {
    // Two presses for the actions that move the turret somewhere it was not just asked to go. The label
    // changes and the row says PRESS AGAIN, so the waiting state is on screen, not in someone's memory.
    // Match a stable command, since the displayed label changes to CONFIRM …
    // after the first press. Comparing that label made confirmation impossible.
    const key = hudConfirmKey(cmd, b.getAttribute("data-arg") || "");
    if (pendingConfirm !== key) { pendingConfirm = key; renderDrawer(); return; }
  }
  noteActuatorCommand(cmd, b.getAttribute("data-arg") || "");
  const actuatorCmd = cmd.indexOf("actuator") === 0 || cmd === "set_actuator";
  if (actuatorCmd) actuatorRequest(cmd, b.getAttribute("data-arg") || "");
  else sendCommand(cmd, b.getAttribute("data-arg") || "");
  if (pendingConfirm !== null) { pendingConfirm = null; renderDrawer(); }
  else if (cmd.indexOf("actuator") === 0 || cmd === "set_actuator") renderDrawer();
});

renderDock();
$("status-fold").addEventListener("click", () => {
  statusExpanded = !statusExpanded;
  hudSetPref("ota.hud.status.expanded", statusExpanded);
  renderStatusFold();
});
$("stats").addEventListener("click", (e) => {
  if (e.target && e.target.closest && e.target.closest("button[data-ui]")) setStats(false);
});

window.addEventListener("resize", () => { if (lastTelemetry) render(lastTelemetry); });
document.addEventListener("DOMContentLoaded", () => {
  $("video").addEventListener("loadedmetadata", () => { if (lastTelemetry) render(lastTelemetry); });
  // An <img> error is how a stopped stream shows up; both panes answer it the same way.
  $("video").addEventListener("error", () => { paneErrored(panes.main); });
  if ($("pipimg")) $("pipimg").addEventListener("error", () => { paneErrored(panes.pip); });
  startPane(panes.main);
  startPane(panes.pip);
  connect();
  pollHealth();
  setInterval(pollHealth, 2000);
  // The watchdog §25 actually needs. /api/health can be polled twice a second, and the transport
  // announces a close, but between those two a link that merely goes SILENT - no close event, webd
  // still healthy, controld still publishing to everyone else - leaves this page showing its last
  // frame indefinitely. Checking the clock costs a DOM class toggle four times a second and is the
  // only mechanism that does not assume someone will eventually tell us. It re-evaluates the verdict
  // rather than repainting the page: the overlay is rebuilt from payloads when payloads exist, and
  // rebuilding the DOM four times a second to notice that nothing arrived is a lot of work to
  // discover an absence.
  setInterval(() => { if (lastTelemetry) updateStaleness(lastTelemetry); }, 250);

  // Development handle for the reticle cant (§16): set the angle and repaint from whatever telemetry
  // the page last held. Not a control, not a setting, and not persisted -- it is for checking the
  // geometry at 0/+2/-2/+5/-5 degrees by eye.
  window.otaSetReticleCant = function (deg) {
    reticleCantDeg = Number.isFinite(Number(deg)) ? Number(deg) : 0;
    if (lastTelemetry) paint(lastTelemetry);
    return reticleCantDeg;
  };
});
"""

HUD_CSS = r"""
/* One 1px shadow, not a stack of them: the outline lives in the geometry (see the under-strokes),
   and a filter that blurs two radii is how a reticle starts looking like a neon sign. */
#g-reticle, #g-prediction { filter: drop-shadow(0 0 1px #000); }
#g-prediction .tlbl { font-weight: 500; paint-order: stroke fill; stroke: var(--hud-stroke);
  stroke-width: 2.4px; stroke-linejoin: round; }
/* Over-video text: a crisp dark outline, not a halo. `paint-order: stroke fill` puts the stroke behind
   the fill, so the glyph stays thin while the background stops fighting it; the two drop-shadows that
   were carrying this were a glow, which is what made everything look equally loud. */
#overlay text { paint-order: stroke fill; stroke: var(--hud-stroke); stroke-width: 2px;
  stroke-linejoin: round; }
/* The pane's own frame, from the token rather than a literal grey: the inline block below owns the
   pane's pinned place and its metadata colours, and this is the one line about its border. */
#pip { border: 1px solid var(--hud-line-quiet); }

:root {
  --hud-green: #95f58b;
  --hud-green-dim: rgba(149,245,139,.56);
  --hud-green-faint: rgba(149,245,139,.22);
  --hud-amber: #f2b329;
  --hud-red: #ff5d5d;
  --hud-white: #edf2eb;
  --hud-black: rgba(3,6,5,.80);
  --hud-line: rgba(190,205,190,.40);
  --hud-line-quiet: rgba(190,205,190,.22);
  /* §8's four classes, and the reason they are tokens: the green is the identity, so anything that is
     not yaw, pitch, the tracked target or the reticle has to stop borrowing it. Neutral here means
     green-grey, not a grey dashboard. */
  --hud-text: #c5d0c5;
  --hud-text-dim: #8c998c;
  /* A token nobody spends is a lie about the palette, so there is one dark fill, not three: the
     pane's metadata bar. The overlay's own darkness is --hud-black plus the under-stroke. */
  --hud-dark-soft: rgba(0,0,0,.6);
  /* The dark under-stroke every primary overlay uses instead of a glow: crisp at 2px, and it is the
     only thing that keeps a green line readable across a white curtain or a window. */
  --hud-stroke: #05070a;
  /* §16's stack, declared as a token because three later rules read var(--hud-mono) inside a `font:`
     SHORTHAND. An undefined custom property makes the whole shorthand invalid at computed-value time,
     which drops the size and weight too - so an undeclared token is not "falls back to the inherited
     font", it is "the dock renders in the browser's serif default at 13px". Static review does not show
     that; a test that every var() is declared does. */
  --hud-mono: "IBM Plex Mono", "Roboto Mono", "SFMono-Regular", Consolas, monospace;
}
/* §16: narrow monospaced sensor display, not a proportional UI font. */
html, body { margin: 0; height: 100%; background: #05070a; overflow: hidden;
  /* The stack lives in one place. An earlier revision of this file carried it here as a literal AND in
     var(--hud-mono), which a test written before that change had already warned about: "the font stack
     is set once; three copies is how they drift". */
  font-family: var(--hud-mono);
  color: var(--hud-white); }
#viewport { position: fixed; inset: 0; }
/* §18 layering, exactly as specified. */
#video { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: contain;
  background: #000; z-index: 0; }
#overlay { position: absolute; inset: 0; z-index: 10; pointer-events: none; }
#mode-block { position: absolute; left: 1%; top: 1.2%; z-index: 20; text-shadow: 0 0 6px rgba(0,0,0,.9); }
#mode-block .m1 { color: var(--hud-green); font-size: 20px; letter-spacing: .12em; }
#mode-block .m2 { color: var(--hud-white); font-size: 11px; letter-spacing: .12em; opacity: .86; }
#mode-block .m3 { color: var(--hud-white); font-size: 11px; letter-spacing: .12em; opacity: .62; }
#health { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; }
#strip.folded #health .chip.ok { display: none; }
#strip.folded #health:not(:has(.chip.warn, .chip.bad)) { display: none; }
#status-fold { display: flex; align-items: center; gap: 5px; padding: 2px 6px; font: inherit;
  font-size: 10px; letter-spacing: .1em; color: var(--hud-text); background: transparent;
  border: 1px solid var(--hud-line-quiet); border-radius: 3px; cursor: pointer; }
#status-fold .dot { width: 6px; height: 6px; border-radius: 50%; }
#status-fold .arr { color: var(--hud-text-dim); }
#strip-cells { display: flex; gap: 7px; align-items: baseline; }
#stats { position: absolute; left: 1%; top: 21%; z-index:40; width: min(380px, 94vw);
  max-height: calc(79% - 60px); overflow-y: auto; padding: 6px 9px 8px; box-sizing: border-box;
  background: rgba(5,7,10,.9); border: 1px solid var(--hud-line); border-radius: 4px;
  font-size: 10px; letter-spacing: .05em; color: var(--hud-text); }
#stats[hidden] { display: none; }
#stats .stitle { display: flex; justify-content: space-between; align-items: center;
  color: var(--hud-green); letter-spacing: .14em; margin-bottom: 2px; }
#stats .stitle button { font: inherit; font-size: 14px; line-height: 1; color: var(--hud-text);
  background: transparent; border: 0; cursor: pointer; padding: 0 2px; }
#stats .ssec { color: var(--hud-text-dim); margin-top: 6px; letter-spacing: .14em; }
#stats .srow { display: flex; gap: 8px; justify-content: space-between; line-height: 1.45; }
#stats .sk { color: var(--hud-text-dim); white-space: nowrap; }
#stats .sv { text-align: right; overflow-wrap: anywhere; }
.chip { display: flex; align-items: center; gap: 5px; padding: 3px 7px; font-size: 10px;
  letter-spacing: .1em; background: var(--hud-black); border: 1px solid var(--hud-line);
  border-radius: 3px; }
.chip .dot { width: 6px; height: 6px; border-radius: 50%; }
.chip .val { opacity: .7; }
/* The dot carries the state; the words are just words (§8). A chip whose text also glows green says
   nothing that the dot has not already said, and it competes with yaw and pitch for the same green. */
.chip { border-color: var(--hud-line-quiet); }
.chip .lbl { color: var(--hud-text); }
#strip { position: absolute; left: 1%; bottom: 1.4%; z-index: 20; display: flex; gap: 7px;
  align-items: center; flex-wrap: wrap; max-width: 70%; padding: 4px 9px; font-size: 11px; letter-spacing: .08em;
  background: var(--hud-black); border: 1px solid var(--hud-line); border-radius: 3px; }
#strip .k { color: var(--hud-text-dim); margin-right: 3px; }
#strip .v { color: var(--hud-text); }        /* ordinary value: light, neutral, readable */
#strip .hot { color: var(--hud-green); }     /* the state the operator is actually steering */
#strip .warn { color: var(--hud-amber); }
#strip .fault { color: var(--hud-red); }   /* §15: red is a fault, and the selector says so */
#strip .sep { color: var(--hud-line); }
text.tlbl { font-size: 11px; letter-spacing: .04em; font-family: inherit; }   /* scale labels */
text.tval { font-size: 12px; letter-spacing: .06em; font-family: inherit; }   /* value boxes */
/* 16's hierarchy is a size RELATIONSHIP, not a list of names. Three of its rows used to share one 11px
   rule, which left the hierarchy true only in the document: scale labels, candidate labels and the FOR
   legend all measured the same. The sizes below are the section read out in order - 12px is the strongest
   numeric (yaw/pitch values), 11px scale labels (medium-small), 10px candidate labels (small, the same
   step the bottom strip uses, as the section asks), 9px the FOR legend at the smallest readable size. */
text.lbl { font-size: 10px; letter-spacing: .08em; font-family: inherit; }    /* candidate labels */
text.flbl { font-size: 9px; letter-spacing: .06em; font-family: inherit; }    /* FOR legend */
/* §25: stale telemetry stops visual interpolation and says so. The filter is presentation
   only - the overlay keeps drawing the last known geometry, dimmed, with the AGE cell amber. */
#viewport.stale #video { filter: grayscale(.55) brightness(.72); }
#viewport.stale #overlay { opacity: .55; }
#viewport.stale::after { content: "TELEMETRY STALE / DISCONNECTED"; position: absolute;
  left: 50%; bottom: 8%; transform: translateX(-50%); z-index: 20; font-size: 11px;
  letter-spacing: .18em; color: var(--hud-amber); background: var(--hud-black);
  border: 1px solid var(--hud-amber); padding: 3px 8px; }
#notices { position: absolute; left: 1%; top: 14%; z-index: 20; font-size: 11px;
  letter-spacing: .08em; color: var(--hud-amber); text-shadow: 0 0 6px rgba(0,0,0,.9); }

/* --- §13.1 dock, §14 drawer ------------------------------------------------- */
#dock { position:absolute; right:1.2%; bottom:8.5%; display:flex; gap:6px; z-index:30; }
#manual-pad { position:absolute; left:24px; top:calc(50% - 95px); z-index:30; display:grid;
  grid-template-columns:repeat(3,48px); gap:5px; padding:10px; border:1px solid var(--hud-line);
  border-radius:12px; background:var(--hud-black); touch-action:none; user-select:none; }
#manual-pad[hidden] { display:none; }
#manual-pad button { height:46px; border:1px solid var(--hud-green-dim); border-radius:7px;
  background:rgba(149,245,139,.08); color:var(--hud-green); font:22px var(--hud-mono); touch-action:none; }
#manual-pad button.pressed { background:var(--hud-green); color:#05070a; }
#manual-pad button:disabled { opacity:.3; }
#manual-pad #pad-pace { font-size:10px; }
#manual-pad #pad-pace[aria-pressed="true"] { border-color:var(--hud-white); color:var(--hud-white); }
.dockbtn { display:flex; flex-direction:column; align-items:center; gap:3px; width:46px;
           padding:5px 2px 4px; background:rgba(3,6,5,.62); border:1px solid rgba(230,245,230,.22);
           border-radius:2px; color:#edf2eb; font:500 8.5px/1 var(--hud-mono); letter-spacing:.06em;
           cursor:pointer; }
.dockbtn:hover { border-color:rgba(149,245,139,.55); }
.dockbtn.on { border-color:#95f58b; background:rgba(3,6,5,.78); }
.dockbtn span { color:#edf2eb; }

/* §14: translucent black body, thin green/neutral border, monospaced, compact, boxes inside boxes kept
   rare. Absolutely positioned over the video, so opening it never rescales the picture - §13.2's
   explicit requirement, and the reason this is not a flex sibling of the viewport. */
#drawer { position:absolute; right:1.2%; bottom:calc(8.5% + 58px); width:min(330px,32vw); max-height:52vh;
          overflow:auto; background:rgba(2,5,4,.86); border:1px solid rgba(149,245,139,.38);
          border-radius:2px; padding:7px 8px 6px; z-index:40; font:400 10px/1.45 var(--hud-mono);
          color:#edf2eb; }
#drawer[hidden] { display:none; }
#drawer .dtitle { color:#95f58b; font-size:9px; letter-spacing:.14em; margin:0 0 5px; }
#drawer .drow { display:flex; justify-content:space-between; gap:10px; width:100%; text-align:left;
                background:none; border:0; border-bottom:1px solid rgba(230,245,230,.09); color:#edf2eb;
                font:inherit; padding:3px 1px; cursor:pointer; }
#drawer .drow:hover:not(:disabled) { background:rgba(149,245,139,.10); }
#drawer .drow .rn { color:rgba(149,245,139,.56); white-space:nowrap; }
#drawer .drow.on .rl { color:#95f58b; }
#drawer .drow.gated { opacity:.42; cursor:not-allowed; }
#drawer .drow.gated .rn { color:#f2b329; }
#drawer .drow.stop .rl { color:#ff5d5d; }
#drawer .drow.stop:hover { background:rgba(255,93,93,.14); }
#drawer .drow.confirm { background:rgba(242,179,41,.16); }
#drawer .drow.confirm .rl { color:#f2b329; }
/* MENU > SETTINGS: a section rule, steppers that send the exact value they show, and the restart note. */
#drawer .dsec { color:#95f58b; font-size:9px; letter-spacing:.14em; margin:9px 0 3px; padding-top:5px;
                border-top:1px solid rgba(149,245,139,.38); }
#drawer .dnote { font-size:9px; color:rgba(237,242,235,.55); padding:2px 1px 4px; }
#drawer .drow.setting { flex-wrap:wrap; align-items:center; cursor:default; box-sizing:border-box; }
#drawer .drow.setting:hover { background:none; }
#drawer .stepper { display:flex; align-items:center; gap:4px; }
#drawer .sbtn { min-width:24px; height:22px; font:inherit; font-size:12px; color:#95f58b;
                background:rgba(149,245,139,.08); border:1px solid rgba(149,245,139,.38); border-radius:3px;
                cursor:pointer; }
#drawer .sbtn:disabled { opacity:.25; cursor:default; }
#drawer .sval { min-width:52px; text-align:center; color:#edf2eb; }
/* TARGETS > FOLLOW: the type in force is lit and inert (not dimmed like a refused control). A switch in
   progress draws a 2 px bar under the row: a sliding segment while perception swaps, a fill over the
   settle, amber when overdue. */
#drawer .sbtn.chip { padding:0 6px; font-size:10px; letter-spacing:.08em; }
#drawer .sbtn.chip.on, #drawer .sbtn.chip.on:disabled { opacity:1; color:#0b100b; background:#95f58b; }
#drawer .tbar { position:relative; width:100%; height:2px; margin-top:4px; overflow:hidden;
                background:rgba(149,245,139,.15); }
#drawer .tbar i { position:absolute; left:0; top:0; height:100%; background:#95f58b; transition:width .1s linear; }
#drawer .tbar.wait i { animation: tslide .9s ease-in-out infinite; }
#drawer .tbar.overdue i { background:#f2b329; }
@keyframes tslide { from { transform:translateX(-100%); } to { transform:translateX(340%); } }
#drawer .snote.warn { color:#f2b329; }
#drawer .snote { width:100%; font-size:9px; color:rgba(237,242,235,.45); }

/* MENU > CALIBRATION (ADR-005): a panel in the drawer's place, wider; its chips and rows are the
   drawer's own vocabulary, amber for "not yet / refused", red only for removal and stop. */
#drawer.calpanel { width: min(440px, 92vw); max-height: calc(100vh - 8.5% - 58px - 90px); }
#drawer .ptop { display:flex; align-items:center; justify-content:space-between; margin:0 0 4px; }
#drawer .ptop .dtitle { margin:0; }
#drawer .pback { font:inherit; font-size:9px; letter-spacing:.1em; color:#95f58b; background:none;
                 border:1px solid rgba(149,245,139,.38); border-radius:3px; padding:2px 7px; cursor:pointer; }
#drawer .pback:hover { background:rgba(149,245,139,.10); }
#drawer .calentry .rl { color:#95f58b; }
#drawer .calentry .rn { color:#edf2eb; }
#drawer .calrec { align-items:baseline; }
#drawer .calrec .rl b { color:#95f58b; font-weight:400; }
#drawer .rn.locked { color:#f2b329; font-size:9px; letter-spacing:.08em; }
#drawer .stepper.wrap { flex-wrap:wrap; gap:4px; }
#drawer .calhold .rl { color:#95f58b; }
/* The panel's notes are sentences, not the one-word states MENU's rows carry: they wrap rather than
   run off a phone's edge (2026-10-24, 375 px). The label keeps its width. */
#drawer.calpanel .drow .rn { white-space:normal; text-align:right; }
#drawer.calpanel .drow .rl { flex-shrink:0; }
#dock.held { opacity:.35; }
#drawer .rsteps { display:flex; flex-wrap:wrap; gap:6px; font-size:11px; letter-spacing:.08em; }
#drawer .rstep.done { color:#95f58b; }
#drawer .rstep.now { color:#edf2eb; }
#drawer .rstep.next { color:rgba(237,242,235,.45); }
#drawer .rsep { color:rgba(237,242,235,.35); }
#drawer .rnote { font-family:inherit; color:#c5d0c5; white-space:normal; }
#drawer .sbtn.chip.bad { color:#f2b329; border-color:rgba(242,179,41,.6); }
#drawer .sbtn.chip.del { color:rgba(255,93,93,.85); border-color:rgba(255,93,93,.45); background:rgba(255,93,93,.06); }
#drawer .sbtn.chip.del.armed { color:#f2b329; border-color:#f2b329; background:rgba(242,179,41,.16); }
#drawer .calchips .tbar { margin-top:5px; }
#drawer .calparts { width:100%; display:grid; grid-template-columns:96px 1fr; gap:0 8px; font-size:9px; margin-top:3px; }
#drawer .calparts .k { color:rgba(237,242,235,.55); letter-spacing:.06em; }
#drawer .calparts .v.good { color:#95f58b; }
#drawer .calparts .v.dim { color:rgba(237,242,235,.45); }
#drawer .calparts .v.warn { color:#f2b329; }
#drawer .drow.nudge .rn { color:#f2b329; }
#drawer .pstop { margin-top:8px; border-top:1px solid rgba(255,93,93,.35); }
/* Phones: the drawer's 32vw is ~120 px, too narrow for MENU's rows (owner, 2026-10-24). */
@media (max-width: 600px) { #drawer { width: min(330px, 92vw); } #drawer.calpanel { width: min(440px, 92vw); } }
/* A swap hold refuses jogs: the pad says so instead of looking live. */
#manual-pad.held { opacity:.25; pointer-events:none; }
/* ADR-007 D8: ACTUATE, under the D-pad's place whether or not the D-pad shows (owner, 2026-10-30). The
   pad is 176 px wide (3 x 48 + 2 x 5 + 2 x 10 + 2) and ends at 50% + 75 px; the button keeps that width
   and starts 10 px below it. Red, at the owner's word, although red is otherwise a fault's (§15). */
#actuate-slot { position:absolute; left:24px; top:calc(50% + 85px); width:176px; z-index:30;
  display:flex; flex-direction:column; gap:4px; }
#actuate-slot[hidden] { display:none; }
#actuate { height:46px; border:1px solid var(--hud-red); border-radius:7px; background:rgba(255,93,93,.14);
  color:var(--hud-red); font:600 13px/1 var(--hud-mono); letter-spacing:.16em; touch-action:manipulation; }
#actuate small { display:block; margin-top:3px; font:9px/1 var(--hud-mono); letter-spacing:.08em; }
#actuate:disabled { opacity:.35; }
#actuate.firing { background:var(--hud-red); color:#05070a; opacity:1; }
#actuate-note { min-height:11px; font:10px/1.2 var(--hud-mono); letter-spacing:.04em; color:var(--hud-amber);
  text-shadow:0 0 4px #000; }
/* The drawer's layer (40), later in the document so above it; never above the safety banner (50). */
#caldlg { position:absolute; inset:0; z-index:40; background:rgba(0,0,0,.45); display:flex; align-items:center;
          justify-content:center; }
#caldlg .box { width:min(380px, 86vw); background:rgba(2,5,4,.95); border:1px solid rgba(149,245,139,.45);
               border-radius:2px; padding:10px 11px; font:400 10px/1.5 var(--hud-mono); color:#edf2eb; }
#caldlg .dt { color:#95f58b; font-size:10px; letter-spacing:.14em; margin-bottom:6px; }
#caldlg .dl { color:rgba(237,242,235,.55); font-size:9px; letter-spacing:.08em; margin:7px 0 3px; }
#caldlg .dn { font-size:9px; color:rgba(237,242,235,.6); margin-top:6px; }
#caldlg .warn { color:#f2b329; }
/* ADR-006: an armed ZERO tap. The drawer steps aside; the bar says what to do and cancels. */
#viewport.zeroing { cursor:crosshair; }
#zerobar { position:absolute; top:10px; left:50%; transform:translateX(-50%); z-index:40; display:flex; gap:10px;
           align-items:center; padding:6px 10px; background:rgba(2,5,4,.9); border:1px solid #f2b329; border-radius:2px;
           font:500 11px/1.4 var(--hud-mono); letter-spacing:.1em; color:#f2b329; max-width:92vw; }
#zerobar button { height:22px; font:inherit; font-size:10px; color:#f2b329; background:transparent;
                  border:1px solid rgba(242,179,41,.6); border-radius:3px; padding:0 8px; cursor:pointer; }
#caldlg input { width:100%; box-sizing:border-box; height:26px; background:rgba(149,245,139,.06); color:#edf2eb;
                border:1px solid rgba(149,245,139,.38); border-radius:3px; font:inherit; font-size:12px;
                letter-spacing:.08em; text-transform:uppercase; padding:0 6px; }
#caldlg .row { display:flex; flex-wrap:wrap; gap:4px; }
#caldlg .chip, #caldlg .db button { height:22px; font:inherit; font-size:10px; letter-spacing:.06em; color:#95f58b;
                background:rgba(149,245,139,.08); border:1px solid rgba(149,245,139,.38); border-radius:3px;
                padding:0 7px; cursor:pointer; }
#caldlg .chip.on { color:#0b100b; background:#95f58b; }
#caldlg .db { display:flex; gap:6px; margin-top:10px; }

/* --- §22 safety presentation ------------------------------------------------ */
#safety { position:absolute; left:50%; top:16%; transform:translateX(-50%); text-align:center;
          font-family:var(--hud-mono); z-index:50; }
#safety[hidden] { display:none; }
#safety .s1 { font-size:22px; letter-spacing:.22em; }
#safety .s2 { font-size:11px; letter-spacing:.08em; margin-top:3px; opacity:.9; }
#safety.amber .s1 { color:#f2b329; }
#safety.amber .s2 { color:rgba(242,179,41,.8); }
#safety.prominent .s1 { font-size:30px; }
/* §22: FAULT is red and "prominent enough to interrupt normal operation". §14 reserves red for stop and
   fault, which is exactly the case this rule is for. */
#safety.red .s1 { color:#ff5d5d; text-shadow:0 0 12px rgba(255,93,93,.45); }
#safety.red .s2 { color:rgba(255,150,150,.92); }
#safety.interrupt .s1 { font-size:38px; letter-spacing:.3em; }
#mode-block .m2.raw { color:rgba(237,242,235,.55); }   /* a phase §21 does not name, dimmed as the
                                                          daemon's own word rather than HUD wording */
"""

HUD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
""" + HEAD_LINKS + """<title>OpenAutoTurret — HUD</title>
<style>""" + HUD_CSS + """</style>
</head>
<body>
""" + NOSCRIPT + """<div id="viewport">
  <!-- z=0 camera image. Whole frame always visible: the frame edge is a number the
       operator has to be able to read, so the video is contained, never cropped. -->
  <img id="video" alt="camera">
  <!-- The PIP: the camera that is NOT on the main display, for display only (owner, 2026-10-02:
       only the main display is inferred). Always open; which camera it shows is the station's
       choice, published in the inference report, and the swap button asks the station. -->
  <style>
    /* Pinned: the same column as the mode block, below it, always open, never repositioned.
       88px clears the mode block's three lines at every window ratio tried so far -- the earlier
       version computed the pane's place from the letterboxed picture and therefore moved when the
       window or the frame geometry changed, which the owner correctly called "还乱跑". The trade is
       accepted on purpose: at extreme ratios the pane sits over a black bar instead of over the
       picture; what it must never do is cover a control. */
    /* Centred horizontally, low, where the operating-mode buttons sat until they were removed
       (owner, 2026-10-05): 65px is the line they were anchored to, clear of the status bar. Still
       constants -- no measurement at run time, which is what made the pane drift before -- and still
       under the chrome layer, so if a ratio ever gets tight a control wins the overlap and the
       preview is the thing that gets covered. */
    #pip { position: absolute; left: 50%; bottom: 65px; width: 280px; transform: translateX(-50%);
           border: 1px solid #444; background: #000;
           /* Below the chrome layer (every control sits at z-index 20), above the picture. The owner's
              ruling of 2026-09-29 after the pane covered the D-pad: keep the pinned position and let
              the D-pad paint over the preview -- chrome wins over a preview, always, which is cheaper
              to reason about than any placement. The swap button sits at the pane's right edge, which
              the aim pad does not reach, so the pane keeps its one control clickable. */
           z-index: 15; }
    #pip img { width: 100%; display: block; }
    /* Level 3: the pane's chrome is information about a second camera, not state about the turret.
       Neutral frame, dim metadata, and the one control brightens when the pointer is on it. */
    #pip .bar { display: flex; justify-content: space-between; font-size: 10px;
                color: var(--hud-text-dim); padding: 2px 4px; background: var(--hud-dark-soft); }
    #pip button { background: none; border: 0; color: var(--hud-text-dim); cursor: pointer;
                  font-size: 10px; }
    #pip button:hover { color: var(--hud-text); }
  </style>
  <div id="pip">
    <img id="pipimg" alt="secondary preview">
    <div class="bar"><span id="piplabel">PIP</span><span id="pipfps">rate n/m</span>
      <button id="pipswap" type="button">swap</button></div>
  </div>
  <script>
  (function () {
    function el(id) { return document.getElementById(id); }

    // Rendered state, not a control: a station publishing one stream has no second tap to start, so
    // the pane says so instead of showing a frozen frame or firing requests at a role nobody owns --
    // and says so only while it is true: the stream coming back (visiond restarted) brings the pane
    // back, where the old one-way latch kept it hidden until a reload.
    window.otaPipNoteStreams = function (streams) {
      if (!Array.isArray(streams) || typeof panes === "undefined") return;
      const two = streams.length >= 2;
      if (two === panes.pip.wanted) return;
      panes.pip.wanted = two;
      el("pipimg").style.display = two ? "" : "none";
      el("piplabel").textContent = two ? "PIP " + panes.pip.role : "NO SECOND STREAM";
      el("pipfps").textContent = "";
      if (two) { panes.pip.lastAttemptMs = 0; startPane(panes.pip); }
    };

    // Swap asks the STATION to change the main display -- which is also the camera the Hailo sees
    // (owner, 2026-10-02) -- and the panes follow the published answer (otaPanesFollow), so every
    // open page shows the same thing and a reload does not undo it.
    // By name: the station answers a request for the camera already there with no change.
    window.otaSetMain = async function (role) {
      el("pipfps").textContent = "swapping...";
      try {
        const r = await fetch("/api/camera/main", { method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ role: role }) });
        const j = await r.json();
        if (!j.accepted) {
          el("pipfps").textContent = "refused: " + (j.detail || j.reason || "?");
          return;
        }
        const mc = j.main_camera || {};
        window.otaPanesFollow({ main: mc.role, pip: mc.role === "wide" ? "detail" : "wide",
                                canSwap: true, generation: mc.generation, boot: mc.boot });
      } catch (e) { el("pipfps").textContent = "refused: " + e; }
    };
    window.otaSwapPip = function () { noteCalibrationSwap(); return window.otaSetMain(panes.pip.role); };
    el("pipswap").addEventListener("click", window.otaSwapPip);
    el("piplabel").textContent = "PIP detail";       // every boot starts with wide on the main display
  })();
  </script>
  

  <!-- z=10 candidates, z=11 selected, z=20 reticle: separate layers, because §18 orders
       them and because "the reticle never represents the target" is easier to keep true
       when they are not the same drawable. -->
  <svg id="overlay" xmlns="http://www.w3.org/2000/svg">
    <defs>
      <filter id="softglow" x="-40%" y="-40%" width="180%" height="180%">
        <feGaussianBlur stdDeviation="2.2" result="b"/>
        <feMerge><feMergeNode in="b"/><feMergeNode in="SourceGraphic"/></feMerge>
      </filter>
    </defs>
    <!-- s18 wants candidates 10, selected 11, reticle 20. Inside one SVG that ordering is
         achieved by DOCUMENT ORDER, not by z-index: SVG has no z-index for child elements, so
         putting z-index on a <g> would be decoration that the renderer ignores while the markup
         appears compliant. The order below is the layering: candidates, then selected, then the
         reticle on top of both, which is also the only way to keep "the reticle never represents
         the target" literally true - it is painted last, over anything in a box. -->
    <g id="g-candidates"></g>
    <g id="g-selected"></g>
    <g id="g-prediction"></g>
    <g id="g-reticle"></g>
    <g id="g-for"></g>
    <g id="g-tapes"></g>
  </svg>

  <div id="mode-block"></div>
  <div id="notices"></div>
  <!-- The status bar: the health chips folded behind one summary, then the readings (owner,
       2026-10-03: the top-right chip row merged into the bottom bar). -->
  <div id="strip" class="folded"><button id="status-fold" type="button" aria-expanded="false"
    aria-label="Show system status"></button><span id="health"></span><span id="strip-cells"></span></div>
  <div id="stats" hidden role="region" aria-label="Stats for nerds"></div>

  <!-- §13 dock and §14 drawer. Outside the SVG deliberately: these are the only parts of the overlay the
       operator presses, and real elements keep focus, hover and button semantics away from a hit-test on
       painted geometry. They come last in document order, which on this page IS the z-order (§18: dock
       30, drawer 40); the z-index in the CSS states it rather than relying on it. -->
  <div id="dock" role="toolbar" aria-label="context controls"></div>
  <div id="manual-pad" hidden role="group" aria-label="Manual direction pad">
    <button data-direction="up-left" aria-label="Aim camera up and left">↖</button><button data-direction="up" aria-label="Aim camera up">↑</button><button data-direction="up-right" aria-label="Aim camera up and right">↗</button>
    <button data-direction="left" aria-label="Aim camera left">←</button><button id="pad-pace" type="button" aria-pressed="false" aria-label="Jog pace">COARSE</button><button data-direction="right" aria-label="Aim camera right">→</button>
    <button data-direction="down-left" aria-label="Aim camera down and left">↙</button><button data-direction="down" aria-label="Aim camera down">↓</button><button data-direction="down-right" aria-label="Aim camera down and right">↘</button>
  </div>
  <!-- ADR-007 D8: the actuator's button, in its own place under the D-pad's (hidden only on a station
       with no actuator). -->
  <div id="actuate-slot" hidden><button id="actuate" type="button" aria-label="Actuate">ACTUATE</button><span id="actuate-note" role="status"></span></div>
  <!-- §22 safety indication. Outside the health chips, because BRAKING and FAULT are asked to be more
       prominent than a chip and a fault to interrupt normal operation. -->
  <div id="safety" hidden role="status" aria-live="assertive"></div>
  <div id="drawer" hidden role="dialog" aria-modal="false"></div>
</div>
<script>""" + HUD_JS + """</script>
</body>
</html>
"""
