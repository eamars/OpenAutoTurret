# EYOU 意优 PH, PHU and RHU joints: listings and maker's pages transcribed

Transcribed 2026-12-20 from the maker's official Taobao shop (意优科技, Jiangsu EYOU Robot Technology,
江苏意优机器人科技有限公司, Wuxi) and from the maker's site eyoubot.com, so nobody has to extract
them again. Most of the Taobao data is in images. The evaluation against HDP-001 is in
[HDP-001 §8.10](HDP-001.md). **The maker's datasheets arrived on 2026-12-21:** they are transcribed
in [`eyou-phu-datasheets.md`](eyou-phu-datasheets.md), whose §8 lists every row here that they
correct, and they win wherever the two differ. This file stays as the record of the listings, and
for the PH series, which the package does not cover. Chinese labels are translated;
the original term is kept where it matters. Anything inferred rather than read is marked
*(inferred)*.

| Source | What it is | Covers |
|---|---|---|
| Taobao item 684850638075, "机械臂中空谐波伺服电机 机器人关节模组微型一体机" | the combined PH listing: one spec table per size, a feature card, an exploded view, drawings of every size, prices per SKU | **PH08–PH25** |
| Taobao items 764917212335 (PH17), 765038987873 (PH20), 765031451628 (PH25) | one listing per size | the same images as the combined listing |
| Taobao items 1093387955946 (PHU17), 1096702644247 (PHU20) | per-size listings: spec table, feature card, drawing, rear-panel connector drawing, prices | **PHU17, PHU20** |
| Taobao items 1104004586683 (PHU20H), 1106154332575 (PHU17H), 1106482460889 (PHU25H), 1105932372711 (PHU14H), 1093360899598 (PHU14) | "带力控" (with force control) versions; only PHU20H's was read | PHU-F |
| eyoubot.com product pages (`/products/<model>`) | text spec tables for every current model | **PHU, RHU, PHA** |
| eyoubot.com FAQ, dated 2026-11-02 | short answers by the maker | position range, loop rates, CAN FD |
| eyoubot.com `/documents`, `/software` | downloads | documents: only an RHU-F spec sheet; software: host tool and SDK for PHU, RHU, PHA, RP, PP. **Nothing for PH** |

The shop notice says every product has a manual and a 3D model on eyoubot.com. On 2026-12-20 the
documents page held only the RHU-F spec sheet.

**Model names differ between the shop and the site:** Taobao "PHU20" is the site's PHU20H-90, and
Taobao "PHU20H 带力控" is the site's PHU20H-90-F (F = force-control module). On the site, H and L
are variants within a size.

## 1. Series in one view

| | **PH** | **PHU** "增强型" (enhanced) | **RHU** "人形专用" (humanoid) |
|---|---|---|---|
| Where it is sold | official Taobao shop; **not on the maker's site** (no product page, no software) | Taobao and the site | **site only**: no Taobao listing found |
| Sizes | PH08, 11, 14, 17, 20, 25 | PHU08 … PHU40 | RHU14 … RHU40 |
| Encoders | dual magnetic (双磁编), **18 bit** (Taobao feature card) | dual magnetic (Taobao) / dual absolute (site), **19 bit** | dual absolute, 19 bit |
| Backlash (反向背隙) | **15 arcsec** | **≤ 20**, unit not printed | not stated |
| Bus | "EtherCAT/CAN"; drawings label CAN-H/CAN-L/CAN-GND | EtherCAT and CANopen on the same unit, switched in software (site); Taobao drawing: ECAT in/out, **CAN-FD** ×2, UART, RS-485, STO ×2 | EtherCAT/CANopen |
| Brake | optional, +¥300 | optional, +¥200; "built-in brake, power-off hold and emergency braking, integrated STO" (Taobao) | optional |
| Operating temperature | −20 … 80 °C | −20 … 60 °C | −20 … 60 °C |
| Life | 10000 h | > 8000 h (site), > 10000 h (Taobao) | > 8000 h |
| Noise | < 60 dB at 30 cm | < 60 dB | < 60 dB |
| Motor | inner-rotor torque motor, "full hardware FOC" | the same | — |
| IP | IP54 (listing parameter field) | IP54 (PHU20 listing parameter field) | — |
| Construction | motor + strain-wave gear in one housing; a hollow tube from the output flange runs through the joint to the rear encoder board (exploded view) | **split design (分体式)**: motor and reducer are separate sub-assemblies, built and tested on separate lines, and one motor serves several ratios (site). "Shorter than PH, up to ~10 % lighter (PHU14)" (Taobao) | — |

**Why PHU costs less than PH (maker's own account, site):** PHU is the newer generation, designed
for production. The motor and the gear are made and tested as separate modules, and each motor
size is shared across ratios. On paper nothing is cut: the torque tables are identical to PH's,
the encoder is one bit finer, and the loop rates are documented. What PHU gives up against PH, by
the listings: 20 °C of upper operating temperature, and a backlash of "≤ 20" against PH's 15″. PH
has no page, host software or SDK on the maker's site, so it looks like the previous generation
*(inferred)*: ask EYOU whether PH is still made.

## 2. Spec tables per size

All torques at the output. "Peak" is 启停峰值扭矩 (start-stop peak); "avg max" is 平均负载最大扭矩
(maximum average-load torque); "momentary" is 瞬时允许最大扭矩 (momentary allowable maximum).

### 2.1 PH (Taobao spec images)

| Model | OD | Bore | Mass N / B | V | Ratio | Rated power | Rated speed | Rated torque | Peak | Avg max | Momentary |
|---|---|---|---|---|---|---|---|---|---|---|---|
| PH08-51 / -101 | 40 | 4.4 | 186 / — g | 24–36 | 51 / 101 | 38 / 35 W | 60 / 30 rpm | 1.8 / 2.4 | 3.3 / 4.8 | 2.3 / 3.3 | 6.6 / 9 |
| PH11-51 / -101 | 52 | 6 | 400 / 455 | 24–48 | 51 / 101 | 50 W | 60 / 30 | 3.5 / 5 | 8.3 / 11 | 5.5 / 8.8 | 17 / 25 |
| PH14-51 / -101 | 70 | 10.8 | 906 / 990 | 24–48 | 51 / 101 | 80 W | 60 / 30 | 6.6 / 9.6 | 23 / 34 | 8.6 / 13.5 | 43 / 66 |
| **PH17-51 / -101** | 80 | **10.8** | 1090 / 1178 | 24–48 | 51 / 101 | 170 W | 60 / 30 | 19.8 / 30 | 42 / 66 | 32 / 49 | 86 / 134 |
| **PH20-81 / -101 / -121** | 90 | **13** | 1606 / 1790 | 24–48 | 81 / 101 / 121 | 210 W | 26 / 22 / 18 | 42 / 50 / 50 | 91 / 102 / 108 | 58 / 61 / 61 | 158 / 182 / 182 |
| **PH25-81 / -101 / -121** | 110 | **13** | 2600 / 2780 | 24–48 | 81 / 101 / 121 | 270 W | 26 / 22 / 18 | 78 / 84 / 84 | 169 / 194 / 207 | 107 / 133 / 133 | 315 / 351 / 376 |

mm, g, V, N·m. Only PH20-81/121 and PH25-81/121 are offered as SKUs: **the 101:1 is in the
table but not for sale** on the combined listing.

### 2.2 PHU (eyoubot.com, cross-checked with Taobao)

| Model (site) | Size Ø × L | Bore | Mass N / B | Ratio | Rated output power | Rated torque | Avg | Peak | Momentary |
|---|---|---|---|---|---|---|---|---|---|
| PHU08L-40 | 40 × 56 | 4.4 | 196 | | | | | | |
| PHU11H-52 / 11L-52 | 52 × 70 / 52 × 65 | 8 | 403 / 441; 355 / 392 | | | | | | |
| PHU14H-70 | 70 × 75.4 | 10.8 | 812 / 893 | | | | | | |
| **PHU17H-80** | **80 × 78** | **10.8** | 1143 / 1240 | 51 / 101 | 81 / 62 W | 19.8 / 30 | 32 / 49 | 42 / 66 | 86 / 134 |
| **PHU20H-90** | **90 × 85.8** | **13** | 1582 / 1739 | 81 / 101 / 121 | 109 / 104 / 87 W | 42 / 50 / 50 | 58 / 61 / 61 | 91 / 102 / 108 | 158 / 182 / 182 |
| **PHU25H-110** | 110 × 94 | 13 | 2354 / 2545 | 81 / 101 / 121 | 202 / 174 / 145 W | 78 / 84 / 84 | 107 / 133 / 133 | | |
| PHU32H-142 | 142 × 144 | **22** | 5650 / 6130 | 81 / 101 / 121 / 161 | 377 / 350 / 293 / 220 W | 146 / 169 / 169 / 169 | 206 / 267 / 267 / 267 | 376 / 411 / 436 / 459 | 702 / 800 / 848 / 848 |
| PHU40H-170 | 170 × 149 | 23 | 8520 / 9160 | | | | | | |

The site calls the rated torque "2000rpm额定扭矩" (at 2000 rpm motor speed). F versions exist for
PHU14, 17, 20 and 25.

**The F (force-control) version is a different construction** (FAQ "PHU-F/RHU力控传感器端子",
2026-11-02):
- a force (torque) sensor sits between the reducer and the output, with its own connector in front
  of the output; one sensor per joint, wired to the joint's rear control board;
- two dowel pins locate the reducer and the sensor. The maker says they "will be removed in future,
  because they may cause abnormal noise", and that a block drawn beside the drawing will go too.
  The design is still changing.
- A torque sensor is a flexure in the load path *(inferred from how such sensors work; EYOU gives no
  stiffness)*. That lowers the joint's torsional stiffness.
- On Taobao the F versions are the listings titled "PHU…H 带力控", about ¥500 above the plain
  joint. The plain "PHU17" / "PHU20" listings are the site's PHU17H-80 / PHU20H-90 without F: the
  PHU20 listing's photo is labelled "ProServo-HU20H".

**Where Taobao and the site disagree:**
- PHU17-101: Taobao's table gives avg max 134 and momentary 66; the site gives 49 and 134 (PH17's
  figures). Taobao's row is swapped.
- Rated power: Taobao 251 W (PHU17) and 267 W (PHU20); the site 62–109 W "rated output power".
  Different definitions *(inferred: motor input versus output)*.
- PHU17 rated speed: Taobao 39 / 20 rpm (51 / 101); PH17 60 / 30.
- PHU20 length: Taobao drawing 73.3 ± 0.5 mm (77.02 overall); the site 85.8 mm. Perhaps with and
  without brake *(inferred)*. Ask.
- PHU20H (force-control) Taobao table: ratios 80 / 100 / 120, the bore printed as the "diameter",
  Φ80 × 86, and a PHU14H photo. Low care; do not use.

### 2.3 RHU (eyoubot.com only)

| Model | Size Ø × L | Bore | Mass N / B | Ratio | Rated output power | Rated torque | Avg | Peak | Momentary |
|---|---|---|---|---|---|---|---|---|---|
| RHU20L-70 | 70 × 68 | 13 | 811 / 832 | 50 / 80 / 100 | 71 / 63 / 59 W | 17 / 24 / 28 | 24 / 33 / 34 | | |
| **RHU25L-80** | **80 × 80.5** | **18** | **1266 / 1294** | 50 / 80 / 100 | 113 / 115 / 98 W | 27 / 44 / 47 | 38 / 60 / 75 | 69 / 96 / 110 | 127 / 179 / 184 |
| RHU32H-120 | 120 × 126 | **22** | 4080 / 4360 | 120 / 160 | 216 / 221 W | 124 / 169 | 197 / 267 | 270 / 459 | 848 / 848 |
| RHU40H-130 | 130 × 136 | 22 | 5820 / 6150 | | | | | | |

19 bit dual absolute encoders, EtherCAT/CANopen, brake optional, −20 … 60 °C. RHU25L-80's
torque matches a size 20 gear at 80–100:1 (eRob90: 52 / 107 N·m), not size 25, despite the name
*(inferred)*. Price not published.

### 2.4 PHA (site; for completeness)

PHA14H-101-C: Ø70 × 61.5, bore 10.8, 645 g. PHA17H-101-C: Ø80 × 68, bore 10.8, 900 g. **16-bit**
encoder, CANopen. Out on A4.

## 3. Drawings (Taobao 总成示意图, "assembly diagram")

### 3.1 PH17
- Output spigot Ø80 h7 and Ø60 h7 (Ø59.5 relief); gear housing Ø79.5 ± 0.1; **motor housing
  Ø68 −0.05/−0.1**: the joint steps down behind the gear.
- Length **68.5 ± 0.2 mm (73.83 overall)**; gear section 31, output 19 + 10.5.
- Output face: 16 × M3 ↓6 and 16 × Ø3.5 ↓9.5 on Ø54; outer ring 8 × M3 ↓12 and 8 × Ø3.5 ↓19 on
  Ø74 (pitch 27° / 9° / 15° as drawn). "Locate here" (使用此处定位) on the output spigot.
- Rear: bore **Ø10.8**; boss Ø27.8 / Ø22 × 2.9; power VCC + GND (two XT30-style, in and out, per
  the photo); two CAN connectors, each CAN-H, CAN-L, CAN-GND.

### 3.2 PH20
- Ø90 h7 / Ø70 h7 (Ø69.5); body Ø89.5 ± 0.1; **75.8 ± 0.2 (81.33 overall)**; output 20.5 + 12.5.
- Output: 16 × M3 ↓7 and 16 × Ø3.5 ↓11.5 on Ø62; 8 × M3 ↓19.5 and 8 × Ø3.5 ↓20.5 on Ø84.
- Rear: bore **Ø13**; boss Ø31 / Ø25 × 3; connectors as PH17.

### 3.3 PH25
- Ø110 h7 / Ø85 h7 (Ø84.5); body Ø109.5 ± 0.1; motor Ø90; 59.5 ± 0.2, **81.8 (87.33 overall)**.
- Output: 16 × M4 ↓8 and 16 × Ø4.5 ↓14 on Ø77; 8 × M4 ↓29 and 8 × Ø4.5 ↓22 on Ø102.
- Rear: bore Ø13; boss Ø31 / Ø25 × 3.

### 3.4 PHU17 and PHU20
- **PHU17:** Ø80 h7 / Ø60 h7 (Ø59.5); full-diameter body Ø79.5 ± 0.1 (no step); 67.5 / **78 /
  81.2 overall**. Output: 16 × M3 (thread 6) and 16 × Ø3.5; 12 × M3 on the fixed flange. Mounting
  spigot depth 10.5.
- **PHU20:** Ø90 h7 / Ø70 h7 (Ø69.5); body Ø89.5; **73.3 ± 0.5 (77.02 overall)**; output 12.5.
  Output: 16 × M3 ↓6 and 16 × Ø3.5 ↓11.5 on Ø62; 12 × M3 ↓6 on Ø84. Rear: bore **Ø13**, boss Ø25,
  4 × M2 ↓3 on Ø81.
- **Rear panel (PHU17 drawing, labelled):** one 2-pin power block (GND, VCC); **ECAT-OUT,
  ECAT-IN, UART, RS-485, CAN-FD ×2, STO ×2**; an EtherCAT status LED and a joint status LED.

## 4. What the maker's FAQ says (eyoubot.com/faq, 2026-11-02)

| Question | Answer, translated | Matters for |
|---|---|---|
| 实际位置字典的返回值最大值及溢出行为？ Maximum of the actual-position object, and its overflow | "In position mode, multi-turn overflows at **±2³¹**; at the maximum it changes to the minimum of the opposite sign. **Continuous rotation in position mode has problems.** Velocity mode supports continuous rotation, but the actual position also drifts (有偏差)." | yaw's multi-turn gate (G1, G2). The unit of the count is not given |
| PHU系列电流环、位置环、速度环控制周期 | **current loop 16 kHz, position loop 8 kHz, velocity loop 8 kHz** | E6. Which encoder closes the position loop is not said |
| CANFD的波特率可以达到多少？ | "Default **1 Mbit/s arbitration, 5 Mbit/s data**; the hardware runs CAN FD, the software the traditional CANopen protocol." | G1: classic CAN 2.0 not stated |
| 不带力控传感器的模组力矩输出精度 | "PH series modules are Kt-calibrated: torque from current improves from ±10 % to within ±5 %." | D4 |

Other FAQ titles show that PH also comes as PH-E (EtherCAT) and in a PH11 48 V version, that a
**custom CAN protocol** exists beside CANopen, and that CSP, PDO and MIT modes are supported (tag
list). Not read: they were not about HDP-001's rows.

## 5. Prices (official shop, 2026-12-20, after the platform subsidy)

| | No brake (N) | Brake (B) |
|---|---|---|
| PH11 | ¥2,975 | ¥3,275 |
| PH14 | ¥3,275 | ¥3,575 |
| **PH17**-51 / -101 | **¥3,575** | **¥3,875** |
| **PH20**-81 / -121 | **¥3,875** | **¥4,175** |
| PH25-81 / -121 | ¥4,175 | ¥4,475 |
| PHU14 | ¥1,975 | — |
| **PHU17**-51 / -101 | **¥2,075** | **¥2,275** |
| **PHU20**-81 / -101 / -121 | **¥2,275** | **¥2,475** |
| PHU14H / 17H / 20H / 25H (force control, -F) | from ¥2,675 / 2,575 / 2,775 / 2,975 | |

Prices do not depend on the ratio. Third-party shops list PH08/11/14 at ¥995 (云学江工厂店) and
"意优关节模组, 议价" at ¥1,918–2,241 (中安工控店): not the maker's, not checked.

The 30 reviews on the PH listing are all default ratings with no text. The PHU listings have
0–5 sales and no reviews.

## 6. Not stated anywhere read

- Which encoder closes the position loop (G2), and the output encoder's position on the bus:
  counts per turn in 0x607A / 0x6064.
- Whether CANopen runs on classic CAN 2.0 at 1 Mbit/s, or only on CAN FD.
- Torsional stiffness, lost motion and how "背隙" is measured, output bearing moment and tilt
  stiffness.
- Brake holding torque.
- Output encoder accuracy, repeatability; joint repeatability or absolute accuracy.
- Fault behaviour: which faults disable, which hold, whether the brake drops.
- Maximum (no-load) output speed.
- Whether the bore's wall is static, turns with the output, or spins with the motor. The PH
  exploded view shows a tube fixed to the output flange running through the joint, so it turns
  with the output *(inferred)*.
- RHU price.
