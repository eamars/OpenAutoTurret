# EYOU 意优 PHU and RHU joints: the maker's datasheets transcribed

Transcribed 2026-12-21 from the support package EYOU sent the owner, so nobody has to extract it
again. The evaluation against HDP-001 is in [HDP-001 §8.11](HDP-001.md). This file supersedes the
listing figures in [`eyou-ph-phu-listings.md`](eyou-ph-phu-listings.md) wherever they differ
(§8 below). The PDFs are not in the repository (vendor copyright). They are in EYOU's shared Feishu
folder "意优关节资料包" (described as 对外技术支持提供, "provided for external technical support"):
<https://hqx24ftdp6t.feishu.cn/drive/folder/Y4pZfRYaglED62d4qXxc3dGWnWf>, under `PHU产品发布包/` and
`RHU产品发布包/`. The manuals are bilingual (Chinese and English); where the English is unclear, the
Chinese was read. Anything inferred rather than read is marked *(inferred)*.

| File (folder) | What it is |
|---|---|
| `PHU系列规格书v1.15-20260717.pdf` (PHU/1) | spec sheet, 4 pages: tables A (PHU08–11), **B (PHU14H–25H)**, C (PHU32–40), PHU-F |
| `RHU系列产品规格书v1.47-20260811.pdf` (RHU/1) | spec sheet, 3 pages: RHU A, **B (RHU25L–40H)**, RHU-F |
| `EYou-PHU&RHU关节模组用户手册v1.27-20261105.pdf` (PHU/2) | user manual, 146 pages: specs, terms, structure, interfaces, mounting, power, setup, brake, STO, full closed loop, faults |
| `EYou-PHU&RHU系列关节CANopen与EtherCAT通信手册v1.12-20261105.pdf` (PHU/3) | communication manual: CANopen and EtherCAT, CiA 402 modes, the object dictionary, fault codes. For firmware **V0.37 and above** |
| `EYOU_ServoModule_261021_V0.66.eds` (PHU/5) | CANopen EDS for firmware V0.66 (2026-10-21) |
| `PHU-17H-80-XX-XX-E&C-A04-20261014.pdf`, `PHU-20H-90-…-A04`, `PHU-25H-110-…-A05`, `RHU-25L-80-…-A03` (PHU/9, RHU/8) | outline drawings |

Also in the package, not read for HDP-001: CE, UL and RoHS certificates, renders, 3D models, the
EYouServoStudio and CANopen host tools (Windows installers), firmware images (PHU11–40:
`V0.0.0.66_D_APP2_261021`), an SDK, and folders for EYOU's other lines (EC, PD, RL, RP, and the
older PH series' CANopen and custom-CAN documents).

## 1. Spec sheet B: PHU14H to PHU25H (v1.15, 2026-07-17)

All torques and speeds at the output unless the row says "motor".

| Row (maker's label) | PHU14H-70 | **PHU17H-80** | **PHU20H-90** | PHU25H-110 |
|---|---|---|---|---|
| Reducer (减速器方式) | strain-wave | strain-wave | strain-wave | strain-wave |
| Motor rated output power (内部电机额定输出功率) | 105 W | 251 W | 267 W | 586 W |
| Motor rated / peak torque | 0.25 / 0.75 N·m | 0.6 / 1.8 | 0.85 / 2.55 | 1.6 / 4.8 |
| Ratio (减速比) | 51 / 101 | 51 / **101** | 81 / **101** / 121 | 81 / 101 / 121 |
| Joint rated output power, life-limited (关节额定输出功率-寿命约束) | 27 / 20 W | 81 / 62 | 109 / 104 / 87 | 202 / 174 / 145 |
| Rated torque at 2000 rpm motor (输入2000rpm时额定扭矩) | 6.6 / 9.6 N·m | 19.8 / **30** | 42 / **50** / 50 | 78 / 84 / 84 |
| Average load torque (输出端平均负载扭矩) | 8.6 / 13.5 | 32 / 49 | 58 / 61 / 61 | 107 / 133 / 133 |
| Start-stop peak torque (输出端启停峰值扭矩) | 23 / 34 | 42 / **66** | 91 / **102** / 108 | 169 / 194 / 207 |
| Momentary max external torque (输出端瞬间容许外部最大扭矩) | 43 / 66 | 86 / 134 | 158 / 182 / 182 | 315 / 351 / 376 |
| Backlash (背隙) | ≤ 20″ | **≤ 20″** | **≤ 20″** | ≤ 20″ |
| Rated speed, life-limited (输出端额定转速-寿命约束) | 39 / 20 rpm | 39 / **20** | 25 / **20** / 17 | 25 / 20 / 17 |
| Peak speed (输出端峰值转速) | 90 / 45 rpm | 88 / **44** | 38 / **31** / 25 | 44 / 36 / 30 |
| Brake (是否抱闸) | B or N | B or N | B or N | B or N |
| Size Ø × axial (尺寸) | Ø70 × 75.4 mm | **Ø80 × 78** | **Ø90 × 85.8** | Ø110 × 94 |
| Mass B / N (重量) | 0.89 / 0.81 kg | **1.25 / 1.14** | **1.74 / 1.58** | 2.61 / 2.42 |
| Hollow bore (中空直径) | 10.8 mm | **10.8** | **13** | 13 |
| Finish | black anodised, not blasted; reducer outer ring blackened | | | |
| Radial load, dynamic / static (输出端径向允许载荷) | 1040 N | **1727** | **2826** | 3909 |
| Axial load, dynamic / static (输出端轴向允许载荷) | 1040 N | **1727** | **2826** | 3909 |
| Allowable bending moment (输出端负载允许弯矩) | 42 N·m | **78** | **141** | 243 |
| **Torsional stiffness (减速器扭转刚性)** | 4600 / 6000 N·m/rad | 10700 / **13000** | **23000** (all ratios) | 46000 |
| Reducer input inertia (B) | 36.733 kg·mm² | 85.734 | 137.378 | 251.975 |
| Reflected inertia at the output (B) (折算关节输出端转动惯量) | 95543 / 374713 kg·mm² | 222994 / **874573** | 901337 / **1401393** / 2011351 | 1653208 / 2570397 / 3689166 |
| Rated / range voltage | 48 / 24–48 V DC | | | |
| Drive | built in | | | |
| Encoders (编码器/位数) | **dual absolute, motor side 19 bit and reducer (output) side 19 bit** | | | |
| Drive ports | power (DC in, DC out), CAN FD (in, out), EtherCAT (in, out), STO (1, 2) | | | |
| Protocol | EtherCAT / CANopen | | | |
| Modes | PP, PV, PT, CSP, CSV, and others | | | |
| Operating temperature | −20 … 60 °C | | | |
| Housing temperature rise | ≤ 60 °C | | | |
| Noise | ≤ 60 dB | | | |
| Life | > 10000 h (sheet A, PHU08–11: > 8000 h) | | | |

No IP rating anywhere in the sheet. The user manual's change log says protection ratings were
**removed** in v1.24 (2026-04-09).

**Sheet A, for reference:** PHU11H-52 Ø52 × 70, 8 mm bore, 30 N·m moment, 2250 / 2430 N·m/rad,
backlash ≤ 30″; PHU08L-40 ≤ 40″.

**PHU-F (force control), same sheet:** the same motor, gear torques and stiffness; ratios 50 / 100
(PHU14-F, PHU17-F) and 80 / 100 / 120 (PHU20-F, PHU25-F). Longer (PHU17H-80-F Ø80 × 86, PHU20H-90-F
Ø90 × 94), heavier (1.39 / 1.28, 1.95 / 1.79 kg), bore 10 mm on PHU17-F. Extra rows for the torque
sensor (8 kHz sampling, 1 kHz impedance loop). Operating temperature −10 … 60 °C. Its output bearing
is much smaller (user manual Table 3-9, §6 below).

## 2. Spec sheet B: RHU25L-80 (v1.47, 2026-08-11)

| Row | RHU25L-80 |
|---|---|
| Motor rated output power, rated / peak torque | 381 W, 1.04 / 3.12 N·m |
| Ratio | 50 / 80 / 100 |
| Rated torque at 2000 rpm | 27 / 44 / 47 N·m |
| Average / start-stop peak / momentary | 38 / 60 / 75; 69 / 96 / 110; 127 / 179 / 184 N·m |
| Backlash | ≤ 20″ |
| Rated / peak speed | 40 / 25 / 20; 79 / 50 / 40 rpm |
| Size, mass B / N, bore | Ø80 × 80.5 mm, 1.294 / 1.266 kg, **18 mm** |
| Radial and axial load; moment | 1500 N; 85 N·m (RHU25L-80-F: 1100 N; 62 N·m) |
| **Torsional stiffness** | **12700 N·m/rad** (all ratios) |
| Reflected inertia at the output | 189875 / 486080 / 759500 kg·mm² |
| Encoders | dual absolute, **motor side 17 bit**, reducer side 19 bit |
| Temperature, life | −20 … 60 °C, > 8000 h |

Its stiffness is the PHU17-101's class, not a size 20 gear's: the "25" in the name does not mean a
size 25 gear.

## 3. How the maker defines its figures (user manual §1.4, §2.2)

- **Backlash (背隙), "≤ 20 arcsec":** citing GB/T 35089-2018 §3.7. "Hysteresis loss is primarily
  caused by internal friction and is virtually non-existent at minimal torque … When the joint is
  under braking conditions, it represents the difference in output torque angle values at ±3 % of
  the rated torque." So it is measured at the output with the input held (brake on), between ±3 %
  of rated torque: a **lost-motion type figure at small torque**, the same kind of figure as
  Harmonic Drive's lost motion (HDP-001 A9).
- **Torsional stiffness:** "When the input side (wave generator) is fixed and torque is applied to
  the output side, the output shaft will generate torsion almost proportional to the torque." One
  figure per size; at what torque range it is measured is not said (K1, K2 or K3 in Harmonic Drive's
  terms).
- **Encoder:** "dual absolute encoders … at both the motor end and output end". The output encoder
  has **524 288 counts per output turn (19 bit)**. "Position feedback pulse count / 524288 × 360° =
  current angle; speed feedback pulse count / 524288 × 60 = rpm." The exploded view labels it "dual
  absolute magnetic / inductive encoder".
- **Hollow bore:** "the diameter of the cylindrical cross-section of the hollow part". The exploded
  view (Figure 2-1) shows a long tube fixed to the output flange running back through the joint, so
  the bore wall **turns with the output** *(inferred from the drawing; the text does not say)*.
- **Brake:** a power-off brake, released when powered, between the drive and the motor in the
  exploded view, so on the motor side *(inferred)*. **No holding torque is given anywhere.** Engages
  in about 150 ms. After disabling, wait ≥ 300 ms before re-enabling; after enabling, wait ≥ 500 ms
  before commanding motion. "Primarily designed for static holding"; do not use it as a dynamic brake
  and avoid emergency stops at high speed or heavy load. More than 100 000 engagements.
- **Weight:** ±20 g.

## 4. Control, protocol and protection (communication manual v1.12, user manual v1.27)

### 4.1 Which encoder closes the position loop

- **Factory default: semi-closed loop.** Communication manual §4.2: "the motor-side encoder is
  responsible for position/velocity/current loop related calculations, while the load-side encoder
  records the absolute position of the load side." User manual §5.8, Chinese text: 关节模组默认出厂
  半闭环控制（以电机位置闭环）— "the joint ships with semi-closed-loop control (loop closed on the
  motor position)".
- **Full closed loop on request:** "to improve positioning accuracy, use position full closed loop
  (closed on the output position)". Set **P02.1A / object 0x221A "second feedback mode" = 2**,
  then save with **0x2130 = 1**. Values: 0 = second encoder inactive, used only for the initial
  position (default); 1 = inactive, not detected; 2 = active, in the closed loop (the manual prints
  "3" in one place; the object's maximum is 2). In full closed loop "the motor-side encoder handles
  the speed and current loops, while the load-side encoder manages the position loop". The host tool
  shows the parameter as "change when stopped, takes effect immediately".
- Added to the manual in v1.25 (2026-06-26), with friction compensation and velocity / torque
  feed-forward.
- **0x6064 Position Actual Value** is described as both "the position actual value of the output
  encoder feedback" and "the motor position feedback value". Which one it reports in each mode is
  not clear.
- The output encoder can be read directly in either mode: **0x2774 Second Encoder Position
  Feedback** and **0x2772 Second Encoder Single Turn Position** (both DINT, counts, TxPDO-mappable).
  0x2773 is the motor encoder's; 0x2770 "Encoder Multi Turn Position" is the turn count.
- **E212 "Dual Encoder Position Deviation Excessive"** (fault): the two encoders disagree by more
  than a settable limit. Causes listed: backlash or elastic deformation, a wrong encoder zero, or a
  threshold set too small. The fix: "adjust the Dual Encoder Position Deviation Limit to the actual
  mechanical accuracy".

### 4.2 Units, range, zero, limits

- Position objects (0x607A target, 0x6064 actual, 0x6062 demand, 0x6065 following-error window,
  0x607D software limits, 0x60F4 following error) are in **"plus" (pulses)**, signed 32-bit.
- Reduction ratio objects 0x26A2 / 0x26A3 (numerator default 101, maximum 161); 0x6091 gear ratio,
  0x6092 feed constant, 0x608F encoder resolution exist.
- **Zero:** set the current position to zero with 0x6060 = 6 (homing), 0x6040 = 0x10, then save
  (0x2130 = 1) and restart; or P02.62 = 35 and P02.63 in the host tool. **0x607C Home Offset**
  exists.
- **Software position limits 0x607D**; reaching one raises warnings A126 / A127 / A128, not faults.
- Modes (0x6060): PP 1, PV 3, PT 4, HM 6, **CSP 8**, CSV 9, CST 10, CSF 13 (force joints), MIT 11.
  Mode changes are allowed while enabled and stationary; before entering PP or CSP, copy 0x6064 into
  0x607A.

### 4.3 Bus

- **CAN bit rate, 0x26A1:** default **1 000 000 bit/s**; 500, 250, 125, 100, 50 and 20 kbit/s
  selectable. **CAN FD data rate, 0x26AD:** default 5 Mbit/s (maximum 8). Sample points 0x26AE
  (FD), 0x26AF (CAN). Node ID set in the dictionary; restart to apply.
- **4 RxPDO and 4 TxPDO, each up to 8 bytes**, standard COB-IDs (0x180/0x200 + node, …). SYNC
  (0x1005–0x1007), EMCY (0x80 + node), heartbeat (producer 0x1017, consumer 0x1016) and node
  guarding are supported.
- CAN FD is named only for the MIT mode's broadcast frames ("via CAN FD broadcast or CANopen
  SDO/PDO"). That CANopen itself runs in classic CAN frames is **not stated**, but every CANopen
  element documented fits classic frames *(inferred)*.
- **0x60C2 Interpolation Time Period**, in ms. Fault E404 "Command Interpolation Cycle Not
  Supported" exists; which periods are supported is not listed.
- EtherCAT: DC sync up to 2 kHz (500 µs multiples).

### 4.4 Torque limits and telemetry

- **0x6072 Max Torque**, **0x60E0 / 0x60E1 positive / negative torque limit**, 0x6073 max current,
  0x6080 max motor speed.
- Telemetry objects include 0x6064, 0x6077 torque, 0x603F error code, 0x6041 status word,
  0x2774 / 0x2772 output encoder, 0x2779 drive temperature, 0x277A power-module temperature, and the
  last 40 faults with their time (0x2542).

### 4.5 What happens on a fault or a stop

- Faults are Class I, Class II, or warnings (Class III). Cleared by a rising edge on 0x6040 bit 7
  once the cause is gone; most are marked auto-reset in Table 8-1.
- **0x605E Fault reaction:** 0 = disable, motor free; 1 = ramp down on the slow-down ramp; 2 = on the
  quick-stop ramp; 3 = at the current limit; 4 = at the voltage limit. There is no option that keeps
  the axis energised and holding.
- **0x605A Quick stop:** 0 = disable at once and coast; 2 = decelerate, engage the brake, then
  disable; **6 = decelerate and stay enabled, brake not engaged**.
- 0x605B shutdown and 0x605C disable-operation: 0 = disable at once; 1 = decelerate, then disable.
- **Shutdown mode, P01.03** (user manual §6.5.5): the joints support only modes 0 and 3. Mode 3
  (default) decelerates on a fault; mode 0 stops freely. Both end disabled.
- **Brake, automatic mode:** releases only once the drive is enabled and holding torque; on
  disabling, the drive stays enabled until the brake has engaged. A manual mode releases the brake
  by command, independent of enable.
- **Heartbeat consumer 0x1016:** a lost heartbeat is fault **E406** (Fieldbus fault).
- Fault list (Table 8-1, selection): over-current (E120, E121), motor and MOSFET over-temperature
  (E123, E124), overload (E125, E127), stall (E126), phase loss (E129), bus over- and under-voltage
  (E130, E131), encoder communication loss and CRC (E203, E204, E209, E210), **dual encoder
  mismatch (E212)**, **STO (E301)**, **position error excess (E302)**, velocity error excess
  (E303), over-speed (E304), emergency stop (E323), homing failure (E326), lost heartbeat (E406).
  Warnings: overloads, bus under-voltage, soft limits.

### 4.6 STO

- Two channels (STO1, STO2), 4-pin GH 1.25 mm. "Both STO circuits must be connected to **24 V** at
  the same time for the joint to operate normally."
- **0x253B STO mode:** 0 disabled ("for debugging only, prohibited during operation"); 1 smart
  (alarm if disabled, fault and emergency stop if enabled); 2 alarm only; 3 fault only; 4 (manual
  v1.27) fault with a ramp-down. **The default is 1 in the communication manual, 0 in the EDS.**
  0x253C: manual (0) or automatic (1) recovery.

## 5. Power and connectors (user manual §2.4, §4)

- **48 V ± 10 %**; bus range 24–60 V. Over 60 V: over-voltage alarm. Under 24 V: under-voltage
  alarm. **Below 22 V the brake will not release.** Below 48 V the top speed drops; torque does not.
- Rated current per joint (Table 4-1): **PHU17H 3.8 A, PHU20H 5 A**, PHU25H 8 A, RHU25L 3 A.
- Rear panel (PHU17 drawing): 2-pin power block (GND, VCC); ECAT-OUT, ECAT-IN; UART; RS-485 (the
  torque sensor's, on -F); **CAN-FD ×2** (3-pin GH 1.25 mm: CAN-H, CAN-L, E_GND = shell ground);
  **STO ×2**; EtherCAT and joint status LEDs.

## 6. Output bearing (user manual Table 3-9)

A "precision cross roller bearing" (the mounting text) carries the output flange.

| Joint | Roller pitch Ø dp | Offset R | Dynamic C | Static Co | Allowable static moment Mc |
|---|---|---|---|---|---|
| PHU17 | 0.059 m | 0.0184 m | 10.8 kN | 16.8 kN | **78 N·m** |
| PHU20 | 0.0705 | 0.0195 | 16.2 | 25.2 | **141** |
| PHU25 | 0.085 | 0.0239 | 23.5 | 36.5 | 243 |
| PHU17-F | 0.0425 | 0.0095 | 5.3 | 7.6 | 64 |
| PHU20-F | 0.05 | 0.0095 | 5.8 | 9.0 | 91 |

Moment check: Mmax = Frmax · (Lr + R) + Famax · La ≤ Mc. **Tilt (moment) stiffness is not given.**

## 7. Drawings

- **PHU20H (A05 title block, file A04, 2026-10-14):** Ø90 h7 output spigot, Ø70 h7, Ø89.5 body;
  **73.3 ± 0.5 mm from the rear to the mounting flange plus 12.5 ± 0.3 mm to the output face =
  85.8 mm overall**, as the spec sheet gives; (77.02) is a reference dimension, not the overall
  length. Output: 16 × M3 ↓6 and 16 × Ø3.5 ↓11.5 on Ø62; 12 × M3 ↓6 on Ø84. Rear: bore Ø13, Ø25 boss,
  4 × M2 ↓3 on Ø81.
- **PHU17 (A04, "Preview"):** as the Taobao drawing (listings §3.4): Ø80 h7 / Ø60 h7, Ø79.5 body,
  67.5 ± 0.5 / 78 / 81.2 overall, mounting spigot depth 10.5 ± 0.3, output 16 × M3 ↓6 and
  16 × Ø3.5 ↓9.5 on Ø54, 12 × M3-6H ↓6 on Ø74, bore Ø10.8.

## 8. What the datasheets change in the listings file

| Listings said | The maker's documents say |
|---|---|
| Backlash "≤ 20", unit not printed | ≤ 20 **arcsec**, defined at ±3 % of rated torque (§3): a lost-motion figure |
| Taobao PHU17 avg max 134, momentary 66 | sheet: 49 and 134 (the site was right) |
| Rated power 251 / 267 W (Taobao) against 62–109 W (site) | both are on the sheet: the first is the **motor's** rated output power, the second the joint's |
| PHU20 length 77.02 (Taobao) or 85.8 mm (site) | **85.8 mm overall**; 77.02 is a reference dimension |
| IP54 (Taobao parameter field) | no IP rating; the manual removed ratings in v1.24 |
| PHU life > 8000 h (site) or > 10000 h (Taobao) | > 10000 h for PHU14–40 on the sheet |
| PHU25H-110 mass 2354 / 2545 g (site) | 2.42 / 2.61 kg |
| Torsional stiffness, bearing loads, inertia: not stated | stated (§1, §6) |
| Loop rates 16 / 8 / 8 kHz (FAQ) | not in the documents; the FAQ stands as the only source |
| Position range ±2³¹, unit not given (FAQ) | the unit is output counts at 2¹⁹ per turn, so **±4096 output turns** |

## 9. Not stated anywhere in the package

- The brake's holding torque.
- At what torque range the torsional stiffness is measured; tilt stiffness of the output bearing.
- Output encoder accuracy, repeatability or noise; joint positioning accuracy or repeatability.
- Loop rates (current, velocity, position).
- Whether CANopen frames are classic CAN; which interpolation periods CSP accepts.
- What 0x6064 reports in semi-closed and in full closed loop.
- Prices.
