# Documentation map

Every operation has exactly one card, and every card is reachable from this page in one hop. If you
cannot find an operation here, it is undocumented — say so in your report rather than improvising a
procedure from a flag list.

## Start here, by what you are about to do

| I am about to… | Read |
|---|---|
| put new source onto the station | [`operations/deploy.md`](operations/deploy.md) — including **where compilation happens**, which is the question every new operator gets wrong |
| start / stop / inspect the running stack | [`operations/start-stop-status.md`](operations/start-stop-status.md) |
| prepare the station's OS (fresh install, new SD card, new operator, or controld logs `SCHED_FIFO ... refused`) | [`operations/os-setup.md`](operations/os-setup.md) — the one sudo step, which the owner runs; which threads are real time and why |
| read what the station did (logs, traces, evidence) | [`STATION_OPERATIONS.md`](STATION_OPERATIONS.md) §"Reading the per-cycle control trace", §"Stop and preserve evidence" |
| run a bounded motor / IMU / pitch commissioning session | [`STATION_OPERATIONS.md`](STATION_OPERATIONS.md) §"Bounded commissioning, without automatic startup" |
| commission or re-commission the yaw / pitch servo (after a payload, camera, weight, bearing or motor change) | [`operations/servo-commissioning.md`](operations/servo-commissioning.md) — a run from the page (MENU › CALIBRATION: VERIFY, RE-RUN, NEW), or `commission.py` from the workstation: identify, design, verify on the station, keep the asset |
| work on camera tracking (ADR-003: target estimator, Level-1 reference, its stages and status) | [`ADR-003/IMPLEMENTATION.md`](ADR-003/IMPLEMENTATION.md) — the plan, the decisions taken against the architect's package, and the state of each stage; stage 1 is `tools/tracking/tracking.py stage1` |
| work on calibration records (several payload sets: switch, rename, re-run, trim the bore from the web) | [`ADR-005/ADR-005.md`](ADR-005/ADR-005.md) — stages 1 and 2 built and in use: what a record holds, the station store, the switch, the MENU › CALIBRATION panel, runs in CALIBRATING inside controld; stage 3 (the extrinsic) only when the camera box is remounted |
| zero the cameras (each camera's crosshair on the payload's line of sight, after a payload is mounted or an offset changes) | [`operations/camera-zero.md`](operations/camera-zero.md) — from the page (MENU › CALIBRATION › ZERO: tap the target) or from the workstation (`tools/camera_zero.py`: measured from full-resolution snapshots); the commands, what a zero proves, its refusals |
| understand why the camera zero works the way it does | [`ADR-006/ADR-006.md`](ADR-006/ADR-006.md) — closed 2026-10-25: the decisions, the measurements on NO_LOAD, the calibration lifecycle and its failure modes |
| fire, calibrate or recover the one-shot actuator (the GPIO15 servo) | [`operations/actuator.md`](operations/actuator.md) — ACTUATE, MENU › CALIBRATION › ACTUATOR, the bench tool, the overlay, what each "unavailable" means |
| make the stack run indefinitely (bounded counters, log and storage budgets, process restarts, crash evidence) | [`ADR-008/ADR-008.md`](ADR-008/ADR-008.md) — closed 2026-11-10 (built, reviewed, proven on the station): after the 10.5-day label overflow, four invariants, the audit, decisions D1-D6, and what the station proofs changed (the kill mode) |
| change the web API, or point an AI agent at the station | [`ADR-009/ADR-009.md`](ADR-009/ADR-009.md) — closed 2026-12-23 (built, deployed, checked live): the API as an agent meets it: the guide (`web/webd/agent_guide.md`, served at `/api/agent`), the index `/api`, the schema `/api/schema`, one error body, nothing dropped in silence, `?wait=` for a command's verdict; a new route or command needs its line, or the tests fail |
| work on the one-shot actuator (the GPIO15 hobby servo: rest A, fire to B, dwell, back) | [`ADR-007/ADR-007.md`](ADR-007/ADR-007.md) — closed 2026-10-31 (built, two reviews, checked): why GPIO15 and not GPIO18, the overlay and mux, the supply finding, the commands, telemetry and page |
| plan the precision mount (0.3 MOA rangefinder: per-axis requirement, actuators, drives, development order) | [`Hardware/HDP-001/HDP-001.md`](../../Hardware/HDP-001/HDP-001.md) — proposal, primary and secondary hardware, candidate comparison (§8); servo selection: [`servo-selection.md`](../../Hardware/HDP-001/servo-selection.md) |
| plan or record a design decision | a new `ADR-NNN/` directory (see "New document convention" below) |
| look up a legacy document | [`archive/README.md`](archive/README.md), which indexes them by implementation state and states each one's limits |
| look up a vendor protocol or manual | [`references/`](references/), grouped by device |

## The operating runbook

[`STATION_OPERATIONS.md`](STATION_OPERATIONS.md) stays at that path because the repository's
`AGENTS.md` requires it, and it remains authoritative for **current state, safety history, owner
rulings and measured limits**. Operational *procedure* lives in `operations/` so that it can be read
in one sitting without wading through history; where the two overlap, the runbook holds the facts
that justify the procedure.

## Cards

| Card | Covers |
|---|---|
| [`operations/README.md`](operations/README.md) | the card index and the fixed skeleton every card follows |
| [`operations/deploy.md`](operations/deploy.md) | build location, the two different things named "deploy", the three things a handover needs, and what to do on a host with no cross-toolchain |
| [`operations/start-stop-status.md`](operations/start-stop-status.md) | launcher actions, run dir, what `stop` proves, what it does not |
| [`operations/os-setup.md`](operations/os-setup.md) | the real-time grant, CPU split and UI-last priorities; the per-thread table; how to verify it took |
| [`operations/servo-commissioning.md`](operations/servo-commissioning.md) | calibration runs from the page (VERIFY, RE-RUN, NEW's measurement) and `commission.py` from the workstation |
| [`operations/camera-zero.md`](operations/camera-zero.md) | the camera zero: offsets, the target's distance, the tap or the snapshot measurement, checking it, its refusals |
| [`operations/actuator.md`](operations/actuator.md) | the one-shot actuator: firing it, calibrating it (page or bench tool), the overlay, its unavailable states |

## Verify the tree

```bash
.venv/bin/python Firmware/tools/doc_tree_check.py     # or: python3, it uses only the standard library
```

It fails if any card is unreachable from this page, if any relative link in `docs/` is broken, or if
the runbook has moved off the path `AGENTS.md` promises. Run it after touching any document.

## New document convention

`ADR-001/` is the first development plan in the new convention. The next new project document starts
at `ADR-002/`; continue with monotonically increasing `ADR-NNN/` directories. Keep each new plan or
decision and its supporting material inside its own ADR directory. A plan for the device's hardware
(mechanics, actuators, electronics) is not an ADR: it lives at the repository root as
`Hardware/HDP-NNN/`, numbered on its own, and the software work it calls for gets its own ADR here. Do not add new dated project
reports to the legacy root or archive folders. Operational procedure is not a dated report: it goes
in `operations/`, and a procedure change is edited in place rather than appended as a new file.

## Legacy archive status

All pre-ADR project documents have been filed under `archive/` by their dominant implementation
state. The archive index lists each item and its limits. In particular, "implemented" means the
documented software or procedure existed; it does not establish physical acceptance on the current
station. "Partially implemented" records mixed progress or outstanding qualification. "Not
implemented" identifies a legacy proposal whose planned result was not delivered in that form.
"Superseded" marks retired hardware, old architecture, or stale status and operating material.
