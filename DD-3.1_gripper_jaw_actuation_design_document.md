# DD-3.1 — Gripper Jaw Actuation, Bearing and Actuator Design Document

**WBS:** 3.1.1, 3.2.1, 3.2.2, 3.2.3
**Supersedes:** DN-04 (narrative form)
**Issue:** A — Draft

---

## 1. Requirements

| ID | Requirement | Trace |
|---|---|---|
| L2-GRP-001 | Jaw interfaces shall match the cooperative capture fixture geometry; stroke sized to target | L1-R-001, L1-R-012 |
| L2-GRP-002 | Drive shall apply programmable grasp force F1–F2 N under closed-loop force control | L1-R-014 |
| L2-GRP-003 | Retention shall survive total loss of power and processor reset | L1-R-002, L1-R-018 |
| L2-GRP-004 | Integrated contact and force sensing shall verify acquisition | L1-R-013, L1-R-017 |
| L2-GRP-005 | Full actuation, unlatched to release, within 3.0 s of command | L1-R-004 |
| L2-GRP-006 | No separating force imparted to the target during capture | L1-R-010, L1-R-020 |

**Derived requirements**

| ID | Requirement | Source |
|---|---|---|
| D-01 | Jaw contact normal shall remain radial (±0.5°) throughout the stroke | L2-GRP-002, form-closure validity |
| D-02 | Jaw radial stroke ≥ 23.0 mm | L2-GRP-001 + §3 assumptions |
| D-03 | Mechanism mobility M = 1 | Synchronisation without friction assumption |
| D-04 | Kinematic chain shall use lower pairs only (R, P, S, H) | Full-surface contact constraint, DN-02 |
| D-05 | Transmission angle 45° ≤ μ_t ≤ 135° across full stroke | Alt's criterion |
| D-06 | Grasp force command resolution ≤ 0.10 N | L2-GRP-002 "programmable" |
| D-07 | Retention shall be inherent to the transmission, not a separate brake | L2-GRP-003, single-fault tolerance |
| D-08 | Zero backlash in the force transmission path | L2-GRP-002 closed-loop stability |

---

## 2. Inputs

| Parameter | Symbol | Value | Source |
|---|---|---|---|
| Maximum grasp force per jaw | F_n | 20 N | L2-GRP-002 (F2) |
| Number of jaws | — | 3 at 120° | DN-01 |
| Maximum actuation time | t_act | 3.0 s | L2-GRP-005 |
| Supply voltage | V | 24 V DC | Avionics ICD |
| Operating environment | — | Ground testbed (1 g, air); flight case per TBD-03 | — |
| Mission actuation cycles | N | ~10³ | Systems |

---

## 3. Assumptions

All items below are assumptions pending release of the capture-fixture ICD and environment spec. They propagate directly into §6.

| ID | Assumption | Value | Impact if wrong |
|---|---|---|---|
| A-01 | Conical flange head base diameter | D_b = 80 mm | Sets r_open, hence crank length a |
| A-02 | Cone half-angle | β = 30° | Sets radial ride from axial excursion s_z |
| A-03 | Tri-flat flat-to-flat diameter | d_f = 64 mm | Sets r_closed |
| A-04 | Lateral misalignment allowance | ±10 mm | Sets r_open |
| A-05 | Non-contact caging clearance at open | 5 mm | Sets r_open |
| A-06 | Launch quasi-static acceleration | 20 g | Sets bearing static design load |
| A-07 | Random-vibration amplification on quasi-static | ×4 | Sets bearing static design load |
| A-08 | Jaw + coupler assembly mass | 0.12 kg | Sets launch load |
| A-09 | Screw/nut friction coefficient, nominal | μ = 0.15 | Sets motor torque |
| A-10 | Screw/nut friction coefficient, end-of-life minimum | μ = 0.08 | Sets self-locking margin |
| A-11 | Bushing friction coefficient | μ_b = 0.10 | Sets parasitic loss allowance |
| A-12 | Contact stiffness at the jaw pad | k = 50 N/mm | Sets force resolution |
| A-13 | Motion time allocation within L2-GRP-005 | 2.0 s of 3.0 s | Sets motor speed |
| A-14 | Friction/uncertainty factor on torque | ×2.0 (ECSS practice) | Sets motor torque |

---

## 4. Configuration

### 4.1 Architecture

Single stepper motor → self-locking leadscrew → translating collar → three S–S struts at 120° → three bell cranks → three planar parallelogram four-bars, one per meridian plane → three translating jaws.

### 4.2 Kinematic definition, one jaw

Planar four-bar in the meridian (r, z) plane. Crank angle φ measured from the radial direction ê_r.

| Link | Joints | Length |
|---|---|---|
| Ground O₂O₄ (radial) | R–R | d = 25.0 mm |
| Crank O₂A | R–R | a = 34.0 mm |
| Coupler AB (carries jaw) | R–R | b = 25.0 mm |
| Rocker O₄B | R–R | c = 34.0 mm |

a = c and b = d ⇒ parallelogram ⇒ coupler in pure translation.

**Fixed pivot coordinates** (origin on gripper axis, coupler datum plane z = 0):

| Point | r (mm) | z (mm) |
|---|---|---|
| O₂ | 31.13 | 0 |
| O₄ | 56.13 | 0 |

**Jaw pad offset from pin A:** p_r = 12.5 mm, p_z = 25.0 mm.

**Working range:** φ ∈ [70°, 110°], hard stops at 65° / 115°.

| φ | Jaw pad r (mm) | Jaw pad z (mm) | State |
|---|---|---|---|
| 70° | 55.26 | 56.95 | Open |
| 90° | 43.63 | 59.00 | Mid |
| 110° | 32.00 | 56.95 | Closed |

### 4.3 Joint axis orientation — mandatory constraint

All four revolute axes of each jaw four-bar are **tangential**, i.e. along ê_θ at that jaw's azimuth, normal to the meridian plane. They are mutually parallel and do not intersect the gripper Z-axis. Radial pin axes would make each loop spherical and invalidate all planar synthesis in §6.

### 4.4 Central drive definition

| Parameter | Symbol | Value |
|---|---|---|
| Bell-crank input arm length | e | 22.0 mm |
| Strut inclination from gripper axis | α | 25° |
| Strut joints | — | S at collar, S at crank input arm |
| Collar stroke | Δz_c | 16.95 mm |
| Leadscrew | — | Tr10×2, single start |
| Screw pitch diameter | d_m | 10.0 mm |
| Lead | L | 2.0 mm |
| Thread normal half-angle | α_n | 14.5° (Acme) |

---

## 5. Components and their functions

| Item | Function |
|---|---|
| Stepper motor | Sole actuation input; provides position command and, through microstepping, the force command resolution |
| Leadscrew Tr10×2 | Converts rotary to linear motion; provides the reduction ratio; provides unpowered retention by self-locking (L2-GRP-003) |
| Leadscrew nut | Motion transfer to collar; carries the self-locking friction pair |
| Duplex angular-contact bearing pair (DB) | Reacts leadscrew axial load and locates the screw; only continuously rotating joint in the mechanism |
| Collar (translating) | Distributes single-input motion to three struts; its axial position is the mechanism's single generalised coordinate |
| Collar anti-rotation guide pads (×3) | Reacts nut friction torque; prevents collar spin |
| Anti-backlash compression spring | Removes axial lash so grasp force is monotonic in commanded position (D-08); biases mechanism off the change point when unpowered; second independent retention path |
| Struts (×3), S–S | Pure distance constraints; each removes one DOF, reducing 4 DOF to M = 1; three-fold symmetry cancels radial reaction on the leadscrew |
| Spherical plain bearings, strut ends (×6) | Provide the S pairs as lower pairs (D-04); threaded rod-end form gives strut-length adjustment for jaw phasing |
| Bell cranks (×3) | Convert strut force into crank torque; set the drive reduction between collar and crank |
| Cranks O₂A (×3) | Sole torque-carrying link of each four-bar |
| Couplers AB (×3) | Carry the jaw pads in pure translation; keep contact normal radial (D-01) |
| Rockers O₄B (×3) | Two-force members; constrain coupler orientation. Transmit zero power |
| Journal bushings, four-bar revolutes (×12) | Provide the R pairs; eliminate false brinelling under 40° oscillation; provide zero-backlash pivots |
| Pins, four-bar revolutes (×12) | Bushing running surface; carry joint loads in double shear |
| Jaw pads (×3) | Contact interface to the tri-flat fixture flats; area contact for the Hunt–Crossley model |
| Hard stops (×2 per jaw) | Limit φ to 65°–115°, preventing approach to the parallelogram change point |

---

## 6. Calculations

### 6.1 Required stroke

r_closed = d_f / 2 = 32.0 mm
r_open = D_b/2 + e_lat + clearance = 40 + 10 + 5 = 55.0 mm
**Δr_req = 23.0 mm**

### 6.2 Pure-translation condition

Coupler angular velocity of a planar four-bar:

ω₃ = ω₂ · a·sin(θ₂ − θ₄) / [ b·sin(θ₄ − θ₃) ]

ω₃ ≡ 0 ∀θ₂ ⇒ θ₄ ≡ θ₂ ⇒ **a = c, b = d** (parallelogram). This is the only four-bar satisfying D-01.

### 6.3 Crank length and path error

For a translating coupler, every coupler point moves on a circle of radius a:

r(φ) = r₀ + a·cos φ, z(φ) = z₀ + a·sin φ

Radial sensitivity dr/dφ = −a·sin φ is maximised at φ = 90° ⇒ swing centred on 90°.

Δr = 2a·sin(Δφ/2)
s_z = a·[1 − cos(Δφ/2)]
**s_z / Δr = ½·tan(Δφ/4)** (scale-free)

| Δφ | a (mm) | s_z (mm) | s_z/Δr | μ_t,min |
|---|---|---|---|---|
| 60° | 23.0 | 3.08 | 0.134 | 60° |
| **40°** | **33.62 → 34.0** | **2.05** | **0.089** | **70°** |
| 30° | 44.4 | 1.51 | 0.067 | 75° |

Selected Δφ = 40°, a = c = 34.0 mm.
Achieved Δr = 2(34.0)sin20° = **23.26 mm** ≥ 23.0 ✔
Achieved s_z = 34.0(1 − cos20°) = **2.05 mm**

### 6.4 Transmission angle

In a parallelogram the coupler is always parallel to the ground, so the coupler–rocker angle equals the ground–crank angle:

μ_t = φ ∈ [70°, 110°], **μ_t,min = 70°** vs. 45° required (D-05). Margin 25°. μ_t = 90° at mid-stroke.

### 6.5 Grashof classification

s + l = 25 + 34 = 59; p + q = 25 + 34 = 59 ⇒ **s + l = p + q**, a change-point (Grashof-neutral) mechanism. Change points at φ = 0° and 180°; nearest working-range boundary is 70° away. Branch determinacy secured by (i) hard stops at 65°/115°, (ii) three-jaw kinematic coupling, (iii) spring static bias.

### 6.6 Mobility

| Sub-chain | Mobility |
|---|---|
| Leadscrew + collar (R + H + P, coaxial) | +1 |
| Three planar four-bars, each M = 3(4−1) − 2(4) = 1 | +3 |
| Three S–S struts, each a pure distance constraint | −3 |
| **Total** | **M = 1** |

Plus 3 idle DOF (strut spin about own axis). Synchronisation is a geometric consequence of M = 1 with three-fold symmetry (D-03).

### 6.7 Crank torque

The rocker O₄B is a two-force member; its force acts along O₄B while v_B ⊥ O₄B, so F_B · v_B = 0 — the rocker transmits zero power. Power balance on the coupler:

F_n · (a·φ̇·sin φ) = T₂ · φ̇

**T₂ = F_n · a · sin φ** (exact, independent of pad overhang p_z)

At φ = 110°: T₂ = 20 × 0.034 × 0.93969 = **0.639 N·m per jaw**

### 6.8 Pin loads

Moment balance on the coupler about A:

F_B = p_z·F_n / (b·sin φ) = (25 × 20) / (25 × 0.93969) = **21.3 N** (rocker pins B, O₄)
|F_A| = √(F_n² + F_B²) = √(20² + 21.3²) = **29.2 N** (crank pin A)
O₂ reaction = vector sum of F_A and strut force ≤ **58 N**

**Launch case:** 0.12 kg × 20 g × 4 (random amplification) = 94 N → **design static 150 N per joint**.

### 6.9 Strut and collar loads

F_s = T₂ / e = 0.639 / 0.022 = **29.0 N per strut**
Radial components cancel by three-fold symmetry ⇒ zero net side load on the leadscrew.
F_c = 3·F_s·cos α = 3 × 29.0 × cos25° = **79.0 N**
Δz_c = e·Δφ / cos α = (0.022 × 0.6981) / 0.9063 = **16.95 mm**

### 6.10 Leadscrew self-locking (L2-GRP-003)

λ = arctan(L / πd_m) = arctan(2 / 31.416) = **3.643°**
ρ_eff = arctan(μ·sec α_n) = arctan(0.15 × 1.0329) = **8.808°**

λ < ρ_eff ⇒ **self-locking, margin ratio 2.42** ✔

Minimum friction coefficient at which self-locking is retained:
μ_min = tan λ · cos α_n = 0.06366 × 0.96815 = **0.0616**
Against A-10 (μ_EOL = 0.08), margin = 1.30. **Governing risk is low friction, not high.**

### 6.11 Leadscrew torque and efficiency

T_sc = (F_c·d_m / 2) · (L + πμd_m·sec α_n) / (πd_m − μL·sec α_n)
= (79.0 × 0.010 / 2) × (0.0068679 / 0.0311060)
= 0.395 × 0.22079 = **0.0872 N·m**

η = (F_c·L / 2π) / T_sc = 0.025146 / 0.0872 = **28.8%**

Cross-check: a screw is self-locking iff η < 50%. Confirms §6.10 independently.

### 6.12 Motor torque budget

| Contribution | N·m at screw |
|---|---|
| Leadscrew raising torque (§6.11) | 0.0872 |
| Joint, guide and bearing friction (25% allowance, A-11) | 0.0218 |
| Anti-backlash spring at full compression (16.5 N × 0.005 × 0.22079) | 0.0182 |
| **Required** | **0.1272** |
| × 2.0 uncertainty factor (A-14) | 0.254 |
| **Specified** | **≥ 0.30 N·m** |

### 6.13 Speed

Revolutions per stroke = 16.95 / 2.0 = **8.48 rev**
n = 8.48 / 2.0 s = 4.24 rev/s = **254 rpm** = 848 full-steps/s at 1.8°

Within the flat torque region of a 42 mm hybrid stepper on 24 V ⇒ **no gearhead**, avoiding backlash injection into the force loop (D-08).

### 6.14 Resolution and force controllability

dr_jaw/dz_c = (a·sin φ)·(Δφ / Δz_c) = (34 × 0.93969) × (0.6981 / 16.95) = **1.316 mm/mm**

| Microstep | Collar step | Jaw radial step | Force step at k = 50 N/mm |
|---|---|---|---|
| Full (1.8°) | 10.0 µm | 13.16 µm | 0.66 N |
| 1/8 | 1.25 µm | 1.64 µm | 0.082 N |
| 1/16 | 0.63 µm | 0.82 µm | 0.041 N |

D-06 (≤ 0.10 N) requires **≥ 1/8 microstepping**; 1/16 selected.

### 6.15 Bearing regime

Oscillation amplitude at every four-bar joint = Δφ = 40°.
False-brinelling criterion: damage regime when θ_osc < 2·θ_pitch, θ_pitch = 360°/Z.
For a candidate miniature ball bearing, Z ≈ 7–8 ⇒ 2·θ_pitch ≈ 90–103°.
40° < 90° ⇒ **inside the false-brinelling regime**, with no possibility of full-rotation exercise.

⇒ Rolling elements rejected for the twelve four-bar revolutes; self-lubricating plain bushings selected.

Mission cycles ~10³ ⇒ **L10 fatigue life is not a design driver**; static launch capacity and fretting are.

### 6.16 Bushing and pin sizing

Bushing projected area = 5 mm bore × 6 mm length = 30 mm²
p = 150 N / 30 mm² = **5.0 MPa** vs. PTFE-fabric liner allowable ≈ 400 MPa ⇒ **MoS ≈ 79**

Pin double shear, Ø5 mm: τ = 150 / (2 × 19.63 mm²) = **3.8 MPa** vs. τ_allow ≈ 500 MPa (15-5PH H1025) ⇒ MoS ≫ 100.

Joint sizing is governed by bearing availability and stiffness, not strength.

### 6.17 Parasitic bushing loss

T_f = μ_b · F · r_pin = 0.10 × 29.2 × 0.0025 = 7.3 × 10⁻³ N·m per joint
Reflected to the collar ≈ 8 N added to F_c — within the 25% allowance of §6.12.

### 6.18 Residual axial excursion effect

s_z = 2.05 mm on a β = 30° cone ⇒ jaw rides 2.05 / tan30° = **3.55 mm** radially along the cone surface. Jaw pad face must accommodate this without edge loading.

---

## 7. Final specifications

### 7.1 Mechanism

| Parameter | Value |
|---|---|
| Topology | Three planar parallelogram four-bars, 120° apart, single-input |
| Crank / rocker length, a = c | 34.0 mm |
| Coupler / ground length, b = d | 25.0 mm |
| Crank swing, Δφ | 40° (φ = 70° → 110°) |
| Hard stops | 65° / 115° |
| Fixed pivot O₂ | r = 31.13 mm, z = 0 |
| Fixed pivot O₄ | r = 56.13 mm, z = 0 |
| Jaw pad offset from A | p_r = 12.5 mm, p_z = 25.0 mm |
| Jaw radial stroke | 23.26 mm (32.0 → 55.26 mm radius) |
| Residual axial excursion | 2.05 mm |
| Minimum transmission angle | 70° |
| Grashof class | Change-point (s+l = p+q) |
| Mobility | M = 1 (+3 idle) |
| Revolute axis orientation | Tangential (ê_θ), mandatory |
| Joint pin diameter | Ø5.0 mm h6 |

### 7.2 Drive

| Parameter | Value |
|---|---|
| Bell-crank input arm, e | 22.0 mm |
| Strut inclination, α | 25° from axis |
| Strut end joints | Spherical both ends (S–S) |
| Collar stroke | 16.95 mm |
| Leadscrew | Tr10×2, single start, Acme 14.5° |
| Lead angle λ | 3.643° |
| Effective friction angle ρ_eff (μ=0.15) | 8.808° |
| Self-locking | Yes; retained down to μ = 0.0616 |
| Transmission efficiency | 28.8% |
| Screw torque at 20 N/jaw | 0.0872 N·m |
| Revolutions per full stroke | 8.48 |

### 7.3 Actuator

| Parameter | Specification |
|---|---|
| Type | 2-phase hybrid stepper, bipolar |
| Step angle | 1.8° (0.9° acceptable) |
| Holding torque | ≥ 0.40 N·m |
| Torque at 254 rpm, 24 V chopper | ≥ 0.30 N·m |
| Detent torque | ≤ 0.03 N·m |
| Microstepping | 1/16 |
| Windings | Dual-wound redundant (flight); single (testbed) |
| Frame | 42 mm (NEMA 17 class) |
| Gearhead | None |
| Operating speed | 254 rpm, 848 full-steps/s |
| Actuation time | 2.0 s motion + 1.0 s margin = 3.0 s ✔ L2-GRP-005 |

### 7.4 Performance summary

| Requirement | Specified | Achieved | Status |
|---|---|---|---|
| D-01 contact normal radial | ±0.5° | 0° exact (parallelogram) | ✔ |
| D-02 stroke | ≥ 23.0 mm | 23.26 mm | ✔ |
| D-03 mobility | M = 1 | M = 1 | ✔ |
| D-04 lower pairs only | R, P, S, H | R, P, S, H | ✔ |
| D-05 transmission angle | 45°–135° | 70°–110° | ✔ |
| D-06 force resolution | ≤ 0.10 N | 0.041 N at 1/16 | ✔ |
| D-07 inherent retention | Transmission-level | Self-locking screw + spring | ✔ |
| D-08 zero backlash | — | Bushings + preload spring, no gearhead | ✔ |
| L2-GRP-005 | ≤ 3.0 s | 2.0 s + 1.0 s margin | ✔ |

---

## 8. Bill of materials

### 8.1 Mechanism

| # | Qty | Item | Specification | Material / Source |
|---|---|---|---|---|
| 1 | 3 | Crank, O₂A | 34.0 mm centres | Ti-6Al-4V or 7075-T73 |
| 2 | 3 | Coupler, AB | 25.0 mm centres, jaw pad boss at (12.5, 25.0) | Ti-6Al-4V or 7075-T73 |
| 3 | 3 | Rocker, O₄B | 34.0 mm centres | Ti-6Al-4V or 7075-T73 |
| 4 | 3 | Bell-crank input arm | 22.0 mm, integral with item 1 | Ti-6Al-4V |
| 5 | 3 | Jaw pad | Flat contact face, tolerant of 3.55 mm cone ride | Ti-6Al-4V, hard-anodised or Vespel insert |
| 6 | 12 | Joint pin | Ø5.0 h6 × 8, hard-chrome or HVOF WC-Co, Ra ≤ 0.2 µm | 15-5PH H1025 or A286 |
| 7 | 12 | Journal bushing | Ø5.0 bore × Ø7 OD × 6 long, PTFE-fabric lined | Kamatics KAron V; alt. RBC Duralon, GGB DP4-B. Testbed: igus JSM-0506-06 |
| 8 | 3 | Strut | Adjustable length, S–S | Ti-6Al-4V, threaded both ends |
| 9 | 6 | Spherical plain bearing / rod end | M5 × Ø5 bore, PTFE-lined, self-lubricating | Kamatics KAron rod end; alt. Aurora AB-M5T / AM-M5T, RBC Heim M5 |
| 10 | 6 | Hard stop | Adjustable, sets φ = 65° / 115° | 17-4PH, locking |
| 11 | 1 | Gripper housing / ground structure | Carries O₂, O₄ ×3; OD ≈ 135 mm | 7075-T73 or Ti-6Al-4V |

### 8.2 Drive

| # | Qty | Item | Specification | Material / Source |
|---|---|---|---|---|
| 12 | 1 | Leadscrew | Tr10×2 single start, Acme 14.5°, ≥ 40 mm useful travel | 15-5PH H1025 or A286, burnished MoS₂ |
| 13 | 1 | Leadscrew nut | Tr10×2, anti-backlash preferred | Al-bronze C63000 or PTFE-composite |
| 14 | 1 set | Duplex angular-contact bearing pair, DB | Ø8×22×7 or Ø10×26×8, ABEC-7, preload 40–60 N | GRW 618/8 or 619/8; alt. CEROBEAR hybrid, Barden/Schaeffler SR, NHBB Astro. 440C or Cronidur 30 rings, Si₃N₄ balls, Vespel SP-3 cage |
| 15 | 1 | Translating collar | 3 × strut ball seats at 120°, r_s per layout | 7075-T73, hard-anodised |
| 16 | 3 | Anti-rotation guide pad | MoS₂ dry-film coated flat or PTFE-composite slider | — |
| 17 | 1 | Anti-backlash compression spring | k = 0.5 N/mm, preload 8 N, working deflection 17 mm (8.0 → 16.5 N), shot-peened, design stress ≤ 40% τ_ult | 17-7PH CH900 or Elgiloy. No cadmium |
| 18 | — | Lubricant, bearings | Castrol Braycote 601EF (PFPE) **or** sputtered MoS₂ — not both | Nye Rheolube 2000/2004 alt. |

### 8.3 Actuator and control

| # | Qty | Item | Specification | Source candidates |
|---|---|---|---|---|
| 19 | 1 | Stepper motor, flight | 42 mm, 1.8°, ≥ 0.40 N·m holding, ≥ 0.30 N·m at 254 rpm, dual-wound | Phytron VSS 42 / ZSS 42; Moog Type 4/5; Portescap 35DBM; Sagebrush custom. AML / Empire Magnetics for TVAC article |
| 20 | 1 | Stepper motor, testbed | 42 mm, 1.8°, ≥ 0.45 N·m holding | Lin Engineering 4118M-01; Nanotec ST4118L1804-B; Trinamic QSH4218-51-10-049; Oriental PKP264D14A2; Applied Motion HT17-275 |
| 21 | 1 | Driver | ≥ 1/16 microstep, 24 V, ≥ 2 A/phase, current sensing | Trinamic TMC5160 or TMC2209 (StallGuard as coarse contact detect); Applied Motion STF06-R; Phytron MCC-2 / phyMOTION |
| 22 | 1 | Motor–screw coupling | Zero-backlash, torsionally stiff | Bellows or single-piece flexure, no jaw/elastomer type |

### 8.4 Open procurement notes

| ID | Note |
|---|---|
| P-01 | Items 7 and 9 are below the stock bore range of several suppliers at Ø5 mm; expect semi-custom lead times |
| P-02 | Item 19 torque–speed curve at 254 rpm must be verified against §6.12 before baselining |
| P-03 | Items 12/13 friction pair must be life-tested in vacuum to EOL; §6.10 margin is against low friction |
| P-04 | Item 18: PFPE and MoS₂ must not be combined; select one lubrication architecture and apply it consistently |
| P-05 | Bearing static capacities and motor torques quoted are catalogue-class estimates requiring datasheet confirmation |
