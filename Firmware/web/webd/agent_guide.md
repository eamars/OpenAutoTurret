# OpenAutoTurret: a guide for an AI agent

You are helping a person who owns this turret: a two-axis mount (yaw turns, pitch tilts) with two
cameras that finds people or animals and follows them, and a one-shot actuator. The person can see
the turret and the space it swings through; you read its state and send its commands over this API.
Everything below is on the station itself: `GET /api` (the index of paths) and `GET /api/schema`
(every command with its argument, every state field; `?path=/api/command` or `?path=/api/state`
gives one part).

## Must do

1. Read the state first: `GET /api/state?fields=phase,operating_mode,mode_phase,fault,at_ready`.
2. Before your first command that moves the turret, ask the person once that the space it swings
   through is clear. The station cannot see it. Commands that move have `moves` in the schema.
3. Fire the actuator (`actuate`) only when the person asks for that shot. The station cannot see what
   it presses.
4. Send commands as `POST /api/command?wait=2` with `{"command": "...", "arg": "..."}`. 200 is done;
   409 is refused, and the message says why.
5. `stop_motion` is never refused. Send it whenever something looks wrong.
6. When you finish, leave the turret as you found it (mode, main camera, speeds), or tell the person
   what you left changed.

## The two states

The station is either **Shutdown** (motors off, nothing moves) or **Homed**. A start or a reboot is
Shutdown. `start_homing` swings both axes to find their stops, holds the ready pose, then starts
AUTO_ROAM; it is also the way out of a fault. `request_park` moves to the rest pose and holds there;
`request_shutdown` parks, then switches the motors off.

## The modes (`set_mode`, needs Homed)

- **AUTO_ROAM**: patrols a sweep, follows a target that appears, returns to the sweep after a loss.
- **SURVEILLANCE**: faces the saved watch point, follows a target, returns to the point after a
  loss. `set_watch_point` saves where the turret points now.
- **AUTO_TRACK**: follows the target.
- **MANUAL**: holds still. `hold` is the same as `set_mode MANUAL`: the automatic mode ends.

To aim by hand: `set_mode MANUAL`, then `manual_step` with `yaw+5`, `pitch-1` and so on. Each step is
0.5, 1 or 5 degrees. The jog commands need a keep-alive every 300 ms, which an HTTP round trip often
misses.

What to follow: `set_target_type` (HUMAN, HEAD, CAT, DOG). Which one: `select_target <label>`, with the
label from `tracks[].display_index` (the page shows it as #N); `clear_target` drops it.

## How the station behaves

- Angles in the state are radians (`*_rad`) from the homed zero; `set_speed` takes deg/s and
  `manual_step` takes degrees. `yaw_envelope: "none"` means yaw turns without end.
- The state is a snapshot about 15 times a second. `telemetry_stale: true` means its numbers are
  not live; say so rather than act on them.
- A command reply without `?wait` comes before controld acts. Its verdict then appears as `cmd_ack_*`
  in the state, and `cmd_ack_seq` goes up by one with each verdict.
- Speeds set by `set_speed` last until a restart. The target type, the watch point and the
  calibration record in force are kept.
- A command the station cannot take in its present state is refused with the reason (not homed,
  parked, faulted, busy). Read the state, put that right or wait, and send it again.
- The calibration commands change how the payload is aimed against the cameras; they are the
  person's work with their runbook. `verify_calibration` and `run_calibration` swing the turret
  through its range for minutes. Commands in the `station_tools` group belong to the station's own
  programs; leave them alone.
- `GET /api/video/snapshot?camera=wide` returns one full-size JPEG from that camera.
- The main display's camera (`POST /api/camera/main`, `{"role": "wide"|"detail"}`) is also the one
  camera the detector sees through.

## Helping a person diagnose

- `fault`, `homing_failure` and `calibration_blocked` say why the turret will not move; `events`
  holds the newest events with their detail.
- `GET /api/health`: whether webd hears the controller, and how old the newest snapshot is.
- `GET /api/control_trace`: the controller's last ~20 s, cycle by cycle, for an incident.
- `temp_yaw_c`, `temp_pitch_c`, `can_buses` and `inference` cover the motors, the buses and the
  detector.

## Limits

The station sees only what its cameras' detector reports. It cannot see people outside the frame,
what the actuator presses, or whether the space the turret swings through is clear: those are the
person's to say. The page's STOP MOTION and MENU › SHUTDOWN are always in the person's hands.
