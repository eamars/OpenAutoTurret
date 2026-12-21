# Hardware

Plans for the device's hardware: mechanics, actuators, electronics, and how they connect. Firmware
decisions stay in [`Firmware/docs/`](../Firmware/docs/README.md) as ADRs; mechanical models are in
[`CAD/`](../CAD).

| Plan | Subject | Status |
|---|---|---|
| [`HDP-001`](HDP-001/HDP-001.md) | Precision mount for a 0.3 MOA rangefinder: per-axis requirement, actuators, drives, candidate comparison, development order | proposal, 2026-10-12; revised 2026-10-31 |

Studies outside the turret, kept here because they reuse its supplier data:

- [`eyou-6dof-arm.md`](eyou-6dof-arm.md): which EYOU joints for a 6-DOF research arm that also serves OpenTrickler and non-planar printing (2026-12-21)

Numbering: `HDP-NNN/`, monotonically increasing, one directory per plan with its supporting material.
