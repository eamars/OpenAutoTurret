# Which EYOU joints for a 6-DOF arm

- Date: 2026-12-21. A study for the owner, not a plan for the turret.
- **Question:** which combination of EYOU (意优) joints to buy for a 6-DOF arm used for:
  - training, learning and AI research, including world-model data;
  - sometimes, automating OpenTrickler;
  - sometimes, non-planar 3D printing.
- **Sources:**
  - EYOU's own spec sheets and manuals, transcribed in
    [`HDP-001/eyou-phu-datasheets.md`](HDP-001/eyou-phu-datasheets.md). The small joints below
    (PHU08, PHU11, RHU14–20) are read from the same PHU sheet A and RHU sheet A, 2026-12-21.
  - Prices from EYOU's official Taobao shop
    ([`HDP-001/eyou-ph-phu-listings.md`](HDP-001/eyou-ph-phu-listings.md) §5).
- **Sizing:** a simple stretched-arm model (§3), not a CAD model. Redo it once the links are drawn.

## 1. Recommendation

A UR3-class arm: **2 kg at about 680 mm reach**, about 7.7 kg of arm. The owner's tools come to
0.4–1.4 kg (§3.1), and each joint's own output bearing carries its link with at least 5× margin, so
no extra bearings are needed (§3.2).

| Joint | Pick | Why | Price |
|---|---|---|---|
| J1 base yaw | **PHU20-101, no brake** | no gravity load. The base's bearing (141 N·m) and stiffness (2.3×10⁴ N·m/rad) are what every other joint stands on. Same part as J2 | ¥2,275 |
| J2 shoulder | **PHU20-101 B** | gravity takes 56 % of its rated torque at full stretch with 2 kg, 32 % of its peak with acceleration | ¥2,475 |
| J3 elbow | **PHU17-101 B** | 38 % of rated. Stiffer than the lighter RHU20L (1.3 against 0.71×10⁴). The same part as the turret's pitch joint (HDP-001 §8.11), so one set of spares and one backend | ¥2,275 |
| J4 forearm roll | **RHU14L-52-100 B** | 0.40 kg, 5.4 N·m rated, 19 N·m peak, 8 mm bore | not published: ask |
| J5 wrist pitch | **RHU14L-52-100 B** | 52 % of rated with 2 kg at 130 mm; the peak (19 N·m) has ample room | ask |
| J6 flange roll | **RHU14L-52-100** | same part as J4 and J5: one spare covers the wrist | ask |

- **Known prices: ¥7,025 for J1–J3.** The wrist (3 × RHU14L) is not priced anywhere: ask EYOU with
  the order.
- **Bus: CANopen, two buses of three joints, 250–500 Hz CSP.** §5 explains why, and when EtherCAT
  pays.
- **Configure every joint in full closed loop:** 0x221A = 2 (eyou-phu-datasheets §4.1). The factory
  default closes the position loop on the motor encoder. That leaves gear wind-up (§3) and lost
  motion in the tool's position, which matters most for printing.

### What the alternatives cost

| Instead | Gains | Costs |
|---|---|---|
| **Lighter arm for 1 kg:** PHU17 / PHU17 / RHU17L / RHU14L ×3 | about 1.7 kg less arm, ≈ ¥400 less on J1–J2 | J2 at 64 % of rated with only 1 kg. A printhead with its cables, or a gripper holding a part, is already 1 kg: no margin |
| **Heavier arm for 3 kg at 780 mm:** PHU20 / PHU25 / PHU20 / RHU17L ×2 / RHU14L | payload and reach | about 9.3 kg of arm. PHU25 is not on the Taobao shop (price to ask); J1 needs a heavier base |
| **All PHU (PHU11H at the wrist, PHU08L at J6)** | one product line | the wrist joints are softer (2430 against 5000 N·m/rad) with a lower peak (11 against 19 N·m). PHU08L has no brake option, a 17-bit motor encoder, a 4.4 mm bore, and no STO (STO only from Ø60). Prices also unknown |
| **RHU25L / RHU25L / RHU20L at J1–J3** | about 1.3 kg lighter | J2's stiffness drops from 2.3 to 1.27×10⁴: twice the gear wind-up (§3). RHU is unpriced and sold only through EYOU's site |
| **Force-control (-F) joints at J1–J3** | joint torque sensing (the sheet lists 8 kHz sampling and a 1 kHz impedance loop): hand-guiding, collision detection, force-aware learning | about ¥500 more per joint (Taobao), longer (+8 mm), and a much smaller output bearing (PHU20-F 91 N·m against 141). The maker is still changing the design (dowels to be removed). Rated −10 °C, not −20 °C. A 6-axis force/torque sensor at the flange gives contact force more directly for the trickler and printing; see §4.1 |

## 2. The three uses: what each asks of the arm

| | AI research, learning, world models | OpenTrickler | Non-planar printing |
|---|---|---|---|
| Payload | gripper + object, 0.5–1.5 kg | pan, case, funnel: < 0.3 kg | direct-drive extruder + hotend + fan + cable drag: 0.5–1 kg |
| Accuracy | repeatability matters more than accuracy; mm-level | ~1 mm to drop a charge into a case funnel *(assumed)* | **about 0.1 mm along the path**, the figure robot-arm FFF studies aim for |
| Motion | 180°/s joints, quick reversals | slow and gentle | smooth continuous paths; flow ∝ tool speed |
| Key need | state logged at the servo rate; safe contact; a way to teleoperate | **the arm must not disturb the scale** | path accuracy, stiffness, sync with the extruder |

**OpenTrickler (inferred; the trickler has no arm interface today).** The arm would carry the pan
between the scale and the case. A milligram scale is disturbed by vibration, air currents and heat:
the joints' housings may run up to 60 °C above ambient. The arm should park away from the scale
while it weighs, and settle (brakes on) before the reading. Payload and accuracy are trivial for
this arm.

**Non-planar printing.** At 680 mm reach, 0.1 mm is 30″ at J2. So each joint's error must be about
10–20″, including the output encoder's absolute accuracy, which EYOU does not publish (ask). Three
things make it reachable:
- **full closed loop**, so gear wind-up and lost motion stay out of the path;
- **a kinematic calibration** of link lengths and joint offsets (with a probe or a camera): uncalibrated
  link errors are usually larger than joint errors;
- **the extruder driven by the same planner as the arm**, because non-planar deposition is very
  sensitive to changes in flow rate.

A Klipper CAN toolhead board (as on the Voron builds) needs only four wires through the wrist (24 V,
GND, CAN H/L), which fit RHU14L's 8 mm bore; §3.1 uses it for every tool. But Klipper has no 6-axis
kinematics. So for printing, the arm's planner must drive the extruder itself, for example as a
seventh CSP axis on a CANopen stepper drive.

## 3. Sizing (stretched-arm model)

Assumptions:
- upper arm 0.30 m, forearm 0.25 m; J4 0.10 m past the elbow; J6 0.05 m past J5;
- payload centre 0.13 m past J5;
- tubes 0.5 and 0.35 kg; 0.15 kg of bracket per joint; masses with brake;
- 180°/s² joint acceleration.

Each pitch joint's torque is Σ m·g·x over everything beyond it (gravity) plus Σ m·x²·α
(acceleration), with x measured from that joint along the stretched arm.

| Combination (J1 / J2 / J3 / J4 / J5 / J6), payload | J2: gravity / rated · with accel / peak | J3 | J5 | Arm mass |
|---|---|---|---|---|
| **PHU20 / PHU20 / PHU17 / RHU14L ×3, 2 kg** | 28.0 / 50 N·m (56 %) · 33 / 102 (32 %) | 11.4 / 30 (38 %) | 2.8 / 5.4 (52 %) | 7.7 kg |
| PHU17 / PHU20 / RHU20L / RHU14L ×2 / PHU08L, 2 kg | 25.6 / 50 (51 %) · 30 / 102 | 10.8 / 28 (39 %) | 2.7 / 5.4 | 6.6 kg |
| PHU17 / PHU17 / RHU17L / RHU14L ×3, 1 kg | 19.2 / 30 (64 %) · 22.5 / 66 | 7.6 / 16 (48 %) | 1.5 / 5.4 | 6.0 kg |
| RHU25L / RHU25L / RHU20L / RHU14L ×2 / PHU08L, 2 kg | 25.6 / 47 (54 %) · 30 / 110 | 10.8 / 28 | 2.7 / 5.4 | 6.2 kg |
| PHU20 / PHU25 / PHU20 / RHU17L ×2 / RHU14L, 3 kg, 0.35 + 0.30 m | 43.2 / 84 (51 %) · 52 / 194 | 17.7 / 50 (35 %) | 4.1 / 16 | 9.3 kg |

The first row is the recommendation. PHU08L at J6 instead of RHU14L saves about 0.7 N·m at J2.

**What the table says:**
- Gravity, not acceleration, sizes this arm. At 180°/s², acceleration adds only 10–20 % at J2.
- About 50 % of rated torque at full stretch is a comfortable continuous hold for hours of printing.
- **Stiffness is the row that separates the options.** At full gravity load the gear winds up
  torque / K:
  - J2 on PHU20: 28 / 2.3×10⁴ = 251″, about 0.8 mm at the tool;
  - J2 on RHU25L: 415″;
  - J3 on RHU20L: 314″, against 180″ on PHU17.
- In full closed loop the output encoder sees that wind-up and the loop removes it. In the factory
  semi-closed loop it stays in the tool's position, and it changes along a path as the gravity
  torque changes. That is the second reason for full closed loop.
- **Sanity check against Universal Robots:** UR's max-torque table puts the UR3/UR3e (3 kg, 500 mm)
  at about 54 N·m in base and shoulder, 28 N·m at the elbow and 9 N·m at the wrists. That is the
  same class as PHU20 / PHU17 / RHU14L.
- **J1 and J4 bearing moments:**
  - J1 carries about 29 N·m of overturning moment with the arm stretched: PHU20 allows 141, PHU17
    78.
  - J4 carries about 7.5 N·m: RHU14L allows 35.

### 3.1 The payload, from the owner's tool list (2026-12-21)

The tools: a suction cup, a small servo-driven gripper, a 3D-printer hotend with its fan, and a
small camera with its controller.

The masses are typical ranges for such parts, not weighed. Weigh the real ones and redo this table.

| Item | Typical mass | Note |
|---|---|---|
| Suction cup, fitting, small valve | 30–80 g | the vacuum pump stays off the arm, with a tube |
| Small servo gripper (micro or mini servo, printed or aluminium jaws) | 50–250 g | |
| Hotend, heater block, heatsink, fans, shroud | 150–250 g | with the extruder: see below |
| Direct-drive extruder with its motor | +150–250 g | only if the filament is pushed at the tool; a Bowden tube keeps it off the arm but suits non-planar paths badly (the tube's drag and lag) |
| Camera module and a small controller, in a housing | 50–120 g | |
| CAN toolhead board | 20–40 g | see below |
| Tool plate or quick-change coupling | 100–250 g | |
| Tool cables hanging off the flange | 50–150 g | |
| **One tool at a time, with the camera** | **≈ 0.4–0.9 kg** | centre of mass about 150 mm past J5 |
| **Every tool on one head** | **≈ 0.8–1.4 kg** | centre about 200 mm past J5 |

**The 2 kg arm of §1 is the right size.**
- Even the full multi-tool head leaves J2 and J5 near half their rating.
- J5 carries 3.0 N·m of its 5.4 with 1.4 kg at 200 mm, and 1.6 N·m with one tool.
- The 1 kg arm would be at its limit on the first day, with nothing left for a heavier extruder or
  a longer tool.

**One controller for every tool.** A Klipper CAN toolhead board (EBB- or SB-class, as on the Voron
builds) has outputs for:
- the heater, thermistor, fans and an extruder stepper;
- spare PWM pins for the gripper's servo and the suction valve.

So the wrist needs only four wires for every tool: 24 V, GND, CAN H, CAN L. Put that board on **its
own CAN bus**, apart from the joints' CANopen buses. Klipper's protocol and CANopen do not share a
bus.

**The camera cannot go over CAN.** CAN carries 1 Mbit/s. Even a small compressed video stream needs
several Mbit/s. A MIPI camera link (the Pi's CSI connector; DSI is the display side) reaches only a
few tens of cm on its ribbon. Two ways that work, simplest first:
1. **A USB (UVC) camera** at the tool, with its USB cable run to the computer: one more thin cable.
2. **A tiny computer at the wrist** (a Pi Zero 2 W class board with a CSI camera) streaming over
   Wi-Fi or Ethernet. It adds 20–30 g and its own 5 V.

### 3.2 Links and bearings: no extra bearing needed

**An integrated joint carries the link on its own bearing.** Each EYOU joint has a crossed-roller
bearing at its output flange. The maker designs the flange to be bolted straight to the next link,
through its centring register, and gives the allowed loads (eyou-phu-datasheets §6). A link sees
three kinds of load, and two parts take them:

| Load | Taken by | Rating in the datasheet |
|---|---|---|
| Torque **about** the joint's axis (gravity on a pitch joint, accelerating the arm) | the motor and strain-wave gear | rated / peak torque (§3) |
| Force across or along the axis (the weight of everything beyond) | the output bearing | radial and axial load |
| Tilting moment: that force times its offset along the axis | the output bearing | allowable bending moment |

For the recommended arm with 2 kg, stretched out, assuming the link's load line sits 60 mm from
each bearing along its axis (40 mm at the wrist):

| Joint | Force | Bearing allows | Tilting moment | Bearing allows |
|---|---|---|---|---|
| J1 (vertical: the whole arm on it) | 76 N axial | 2826 N (×37) | 29 N·m with the arm stretched | 141 N·m (**×5**) |
| J2 | 58 N | 2826 N | 3.5 N·m | 141 (×41) |
| J3 | 39 N | 1727 N | 2.3 N·m | 78 (×33) |
| J4 (carries the wrist cantilevered) | 30 N | 1050 N | 7.5 N·m | 35 (**×5**) |
| J5 | 25 N | 1050 N | 1.0 N·m | 35 (×35) |
| J6 | 20 N | 1050 N | 0.8 N·m | 35 (×45) |

The tightest are J1 and J4, at five times the load. That margin is for knocks and fast stops, which
the drive's torque limit (0x6072) bounds. **Design each link single-sided** (cantilevered off one
joint, as a UR arm is).

A second, outboard bearing (a fork with a bearing on the far side) is the wrong fix here:
- it carries nothing the joint cannot;
- it fights the joint's own bearing unless both are aligned to a few µm (an over-constrained shaft);
- it costs machining.

Add one only if the joint fails a load check later, for example under a much longer arm.

**Mounting** (user manual §3.3):
- clean, burr-free faces;
- the load's register machined to the depth in Table 3-3;
- medium threadlocker, and the screws torqued in a cross pattern at 30 %, 60 % and 100 % of the
  table value;
- never lift a joint by its output flange, and never hammer a part on.

**Link tubes.** Aluminium is stiff enough at this size; the joints, not the links, limit accuracy.
A cantilevered 6061 tube under everything beyond it:
- upper arm Ø60 × 3 mm, 300 mm: 23 µm of sag, 24″ of slope;
- forearm Ø50 × 3 mm, 250 mm: 19 µm and 23″;
- forearm Ø40 × 2 mm: 53 µm and 66″. Too soft for printing.

Tubes close to the joints' own diameter (Ø70–80 mm on the upper arm, Ø60 on the forearm, 3 mm
wall) halve those figures again and give room for flanges and cables. CNC'd end flanges bonded or
clamped onto a tube are cheaper and stiffer than links milled from solid.

**Starting lengths** (a proposal; the workspace drawing decides):
- shoulder about 150 mm above the base, upper arm 300 mm, forearm 250 mm, wrist and tool 130 mm;
- that reaches about 680 mm from the shoulder;
- a 250 × 250 mm print area, a trickler and a pick-and-place tray fit in front of the base;
- that is the arm §3 sized. Longer links raise every joint's load faster than the length grows
  (both the lever and the tube's mass grow): redo §3 before changing them.

## 4. Research features worth using

### 4.1 Teleoperation and force

A 100:1 strain-wave joint cannot be pushed by hand, so kinesthetic teaching needs torque sensing.
There are three routes, cheapest first:
1. **A leader arm** (a small, back-drivable copy of the arm's kinematics, as in ALOHA and GELLO)
   drives the EYOU arm in CSP. This is the common way to collect imitation-learning data. It needs
   no torque sensing.
2. **MIT mode** (0x6060 = 11): position, velocity, Kp, Kd and feed-forward torque per joint, the
   interface used by legged-robot research. It allows impedance control without sensors; the drive's
   current gives torque to ±5 % (EYOU's FAQ, for PH) plus gear friction.
3. **-F joints or a flange force/torque sensor** for real force data (§1's alternatives).

### 4.2 A free torque signal *(an idea, untested)*

Each joint reports both encoders: the motor's (0x2773) and the output's (0x2774).
- Their difference, after the ratio, is the gear's wind-up. Times the stiffness, that is the joint
  torque.
- On PHU20, one output count (2.47″) is about 0.28 N·m.
- It is coarse and the gear's stiffness is not linear, but it costs nothing. As a logged signal for
  world-model training it may beat motor current, which friction blurs.
- Worth one bench session against a known weight.

### 4.3 Logging for world models

At each servo cycle, log, per joint:
- output and motor position;
- velocity and torque (0x6077);
- temperatures (0x2779, 0x277A);
- status and error code.

All are PDO-mappable (eyou-phu-datasheets §4.4). Stamp them on the SYNC, so camera frames and joint
states share one clock.

## 5. Bus and electronics

- **CANopen first.**
  - Classic CAN 1 Mbit/s; 4 RxPDO and 4 TxPDO of 8 bytes.
  - One CSP cycle per joint (a 6-byte command plus an 8-byte state frame) is about 240 bits, so six
    joints take about 1500 bits per cycle. On one bus that is at most about 650 Hz at full load,
    and **250–300 Hz** at a sane load.
  - Two buses of three joints double it, to about **500 Hz**. The drive interpolates between targets.
  - That covers teleoperation and learning (policies run at 10–50 Hz) and printing at
    printing speeds. It reuses the SocketCAN and controld work from the turret.
- **EtherCAT when it pays:** distributed clocks up to 2 kHz, one cable, but a master is needed
  (IgH EtherLab or SOEM, on a real-time Linux PC).
  - Every PHU/RHU has both ports.
  - The host tool selects which bus commands the joint (user manual §5.3), so ordering CANopen
    should not lock EtherCAT out. Confirm with EYOU, since the model code also carries an E/C letter.
- **Power:** 48 V ± 10 % (bus 24–60 V; the brakes will not release below 22 V).
  - Rated currents: PHU20 5 A, PHU17 3.8 A, RHU14L 0.5 A. About 15 A if every joint drew its rating
    at once; far less in practice.
  - Size the supply at 600–750 W.
  - Plan for regenerated energy: decelerating joints push the bus up, and the drives trip at 60 V.
    The manual's §4.4 recommends a clamp or a braking resistor with a switching supply.
- **STO:** two 24 V channels per joint. Either wire an E-stop chain to all six (worth it for a
  research arm near people), or set mode 2 (alarm only).
- **Cables:**
  - bores are 13 mm (PHU20), 10.8 mm (PHU17) and 8 mm (RHU14L);
  - 48 V, CAN and STO through each bore as loose thin wires, as on the turret (HDP-001 §1.4 F5);
  - the tool's own wiring outside, or reduced to four wires with a CAN toolhead board (§2).

## 6. Open, for EYOU at order time

1. Prices and lead times: RHU14L-52-100 (B and N), and PHU25-101 if the heavier arm is wanted.
2. The output encoder's absolute accuracy and repeatability. This decides printing (§2).
3. That shipped firmware supports full closed loop (0x221A = 2) on RHU as well as PHU.
4. CANopen in classic CAN frames at 1 Mbit/s, and the shortest CSP interpolation period accepted.
5. Brake holding torques (J2, J3, J5).
6. Whether one unit can switch between CANopen and EtherCAT after purchase.

## Sources

- EYOU: PHU spec sheet v1.15 (sheets A and B), RHU spec sheet v1.47 (sheets A and B), user manual
  v1.27, CANopen / EtherCAT manual v1.12, from EYOU's support folder; see
  [`HDP-001/eyou-phu-datasheets.md`](HDP-001/eyou-phu-datasheets.md).
- Universal Robots, [max joint torques by joint size](https://www.universal-robots.com/articles/ur/max-joint-torques/)
  (2015): sizes 0–4 at 9 / 28 / 54 / 150 / 330 N·m, and their use per model.
- UFactory xArm 6: 5 kg, 700 mm, 12.2–12.5 kg arm
  ([robodk](https://robodk.com/robot/uFactory/xArm6), [UFactory](https://ufactory.cc/pages/xarm));
  a reference for mass and reach, no joint torques published.
- Robot-arm FFF: [Applied Sciences 14(21) 9845, 2024](https://mdpi.com/2076-3417/14/21/9845) (UR5
  pose accuracy, repeatability and compliance for FDM); the ±0.1 mm printing target and flow-rate
  sensitivity of non-planar deposition as summarised in a web search of
  [TU Delft](https://repository.tudelft.nl/file/File_4b045be8-efa1-4c77-892f-a2d25b8254d9?preview=1)
  and [UT Austin](https://utw10945.utweb.utexas.edu/sites/default/files/2023/066%20PathPlanningforNonPlanarRoboticAdditiveManufacturing.pdf)
  papers, not read in full.
