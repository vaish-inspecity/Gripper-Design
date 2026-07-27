# DN-03 — Three-Jaw Synchronisation: Kinematic Comparison of Candidate Architectures

**WBS:** 3.1.1 (Fingers/Jaws), 3.2 (Gripper Drive), 3.2.3 (Bearings)
**Requirements touched:** L2-GRP-001 (stroke), L2-GRP-002 (grasp force), L2-GRP-005 (actuation time)
**Standing constraints:** lower pairs only; single actuator; three jaws at 120°; form closure required for GJM validity.

**Supersedes:** DN-02 §5.1–5.2 constraint accounting. That section stated Config 1 was "exactly constrained" and Config 2 "16× over-constrained." Both figures were wrong in a way that flattered Config 1; the corrected accounting is in §4 and the conclusion is narrower.

---

## 1. Scope

Two architectures convert a single ball-screw actuator into synchronous radial motion of three jaws at 120°:

- **Config 1** — ball screw drives an axially translating central hub; three struts connect the hub to the input crank of three four-bar linkages; the **coupler** of each four-bar carries the jaw.
- **Config 2** — ball screw drives an axially translating wedge; the wedge drives three jaws directly along radial prismatic guides.

For Config 1, three strut end-joint variants are assessed: **R–R**, **S–R**, **S–S**.

This note covers kinematics and constraint state only. Force transmission, contact mechanics, lubrication and packaging are treated in DN-02 and are referenced here only where they resolve a kinematic tie.

---

## 2. Geometric definitions

Work in the meridian plane `(ρ, z)` of one branch, `z` along the gripper axis.

| Symbol | Definition |
|---|---|
| `s` | hub (or wedge) axial displacement from datum |
| `r_h` | radius of the hub joint centre `H = (r_h, s)` |
| `O₂ = (ρ₀, z₀)` | crank ground pivot, fixed |
| `a, b, c, d` | crank, coupler, rocker, ground link lengths |
| `θ₂, θ₃, θ₄` | crank, coupler, rocker angles |
| `A = O₂ + a(\cos θ₂, \sin θ₂)` | crank pin (strut attachment) |
| `ℓ` | strut length |
| `û = (A − H)/ℓ` | strut unit vector |
| `t̂ = (−\sin θ₂, \cos θ₂)` | crank pin velocity direction |
| `r₅, φ` | jaw tip offset and angular offset on the coupler |
| `α_w` | wedge face inclination to the gripper axis (Config 2) |
| `s_r, s_a` | radial jaw stroke, axial drive travel |

**Planarity of the strut motion.** `H` lies in the meridian plane and translates along `ẑ`, which lies in that plane. `A` rotates about an axis normal to the same plane. **Both strut endpoints therefore remain in one plane**, and the strut's nominal motion is planar.

> **Consequence.** The strut end-joint choice (R–R, S–R, S–S) does not affect the mobility, the input–output ratio, the dead-point locations, the coupler curve, or the jaw orientation history. It affects **only the constraint state** — whether the three branches bind when parts are imperfect. §3 and §5–§7 are therefore common to all three Config 1 variants; §4 is where they differ.

---

## 3. Displacement and velocity relations

### 3.1 Config 1, stage 1: hub → crank

Constraint `|A(θ₂) − H(s)| = ℓ`. Differentiating:

$$
\hat{u}\cdot\left(a\,\hat{t}\,\frac{d\theta_2}{ds} - \hat{z}\right) = 0
\quad\Longrightarrow\quad
\boxed{\frac{d\theta_2}{ds} = \frac{\hat{u}\cdot\hat{z}}{a\,(\hat{u}\cdot\hat{t})}}
$$

### 3.2 Config 1, stage 2: crank → coupler-mounted jaw tip

$$
\mathbf{P} = \mathbf{O}_2 + a e^{j\theta_2} + r_5 e^{j(\theta_3+\phi)}
$$

$$
\frac{\partial\mathbf{P}}{\partial\theta_2} = j a e^{j\theta_2} + j r_5 \frac{d\theta_3}{d\theta_2} e^{j(\theta_3+\phi)},
\qquad
\frac{d\theta_3}{d\theta_2} = \frac{a\sin(\theta_4-\theta_2)}{b\,\sin(\theta_3-\theta_4)}
$$

### 3.3 Config 1: overall actuator Jacobian

$$
\mathbf{J}_1(s) = \frac{\partial\mathbf{P}}{\partial\theta_2}\cdot\frac{d\theta_2}{ds}
$$

A product of two configuration-dependent ratios. Neither factor is constant, so `J₁` varies over the stroke.

### 3.4 Config 2

The wedge–jaw prismatic pair requires the relative displacement of wedge and jaw to lie along the face direction `û_w`:

$$
(s_r\hat{r} - s_a\hat{z}) \parallel \hat{u}_w
\quad\Longrightarrow\quad
\boxed{s_r = s_a\tan\alpha_w,\qquad J_2 = \tan\alpha_w = \text{const}}
$$

Exactly linear, configuration-independent, valid over the full stroke.

### 3.5 Kinematic consequences of the two Jacobians

| | Config 1 | Config 2 |
|---|---|---|
| Encoder count → jaw position | nonlinear map, must be tabulated or computed | single constant |
| Jaw resolution per screw revolution | varies over stroke | invariant |
| Backlash amplification to the jaw tip | position-dependent | position-independent |
| Jaw velocity for constant screw rate | varies | constant |

The last row bears on **L2-GRP-006**: with Config 1 the approach velocity at first contact depends on where in the stroke contact occurs, so the impact condition is a function of target position error. Config 2's approach velocity is set solely by the commanded screw rate.

---

## 4. Mobility and constraint state — the strut variants

### 4.1 The five-freedom rule

A rigid rod connecting two bodies requires **five rotational freedoms** distributed across its two ends to be exactly constrained. A sixth is the idle spin of the rod about its own axis, which transmits no motion.

| End-joint pair | Freedoms supplied | Verdict |
|---|---|---|
| R–R | 2 | three short — over-constrained |
| S–R | 4 | one short — one benign redundancy |
| **S–U** | **5** | **exact, no idle DOF** |
| S–S | 6 | exact, one idle spin |

### 4.2 Branch mobility, spatial count

Loop: ground → (P) → hub → (joint) → strut → (joint) → crank → (R) → ground. `n = 4`, `j = 4`.

$$M = 6(n-1) - \sum_i(6-f_i) = 18 - \sum_i(6-f_i)$$

| Variant | `Σf` | `M_Grübler` | True `M` | Idle DOF | Redundant constraints |
|---|---|---|---|---|---|
| R–R | 1+1+1+1 = 4 | −2 | 1 | 0 | **3** |
| S–R | 1+3+1+1 = 6 | 0 | 1 | 0 | **1** |
| S–U | 1+3+2+1 = 7 | 1 | 1 | 0 | **0** |
| S–S | 1+3+3+1 = 8 | 2 | 1 | 1 | **0** |

All four variants give `F_useful = 1`. They are kinematically equivalent and differ only in the last two columns.

### 4.3 What the R–R redundancy demands

R–R assembles without internal load only if three conditions hold **exactly and simultaneously**:

1. the hub travel axis is parallel to the gripper centreline,
2. each crank axis is normal to its own meridian plane,
3. the three branches are indexed at exactly 120°.

Each violated condition asks the rod to lie in two planes at once. It cannot, so the mismatch resolves as rod bending and hinge side-load. These are **cross-part** alignments spanning the hub, three crank pivot mounts and the housing, and they must hold not only after machining but through launch load and orbital thermal gradients across a CTE-mismatched assembly.

**R–R is rejected on constraint state.** It is kinematically valid and would run on a bench; it is not defensible as a dry-lubricated flight mechanism whose bearing races are sized for a clean radial load.

### 4.4 Why the single S–R redundancy is acceptable

The one remaining constraint prevents the rod tilting out of plane at the hinge end. This is benign because of **where** it acts. The strut is a slender two-force member, so its bending stiffness is smaller than its axial stiffness by roughly the square of its slenderness ratio:

$$
\frac{k_{\text{bend}}}{k_{\text{axial}}} \sim \left(\frac{r_g}{\ell}\right)^2 \ll 1
$$

A residual misalignment of a few tenths of a millimetre is absorbed as elastic rod bending at negligible stress, while the axial load path remains stiff.

> **General principle.** Over-constraint is only harmful when the redundant constraint acts in a **stiff** direction. Counting redundancies without asking which direction they act in gives the wrong answer.

### 4.5 Joint assignment for S–R

**Spherical at the hub, revolute at the crank.**

- The hub is a single part carrying three joint seats, so its dominant errors are three-way indexing and decentre — exactly the errors a ball joint absorbs.
- The crank end is the high-load end feeding the four-bar; it should be a preloaded angular-contact rolling pair with deterministic stiffness and friction, not a sliding spherical liner.

### 4.6 S–S and the idle spin

S–S is exactly constrained and absorbs everything S–R absorbs, but introduces a free spin of the rod about its own axis. It carries no load and does no work during actuation, but it is **undamped**: under launch vibration a free-spinning rod chatters in its sockets, producing fretting and wear debris that must be argued away in the qualification case. S–R removes it outright; S–U removes it while also eliminating the last redundancy.

**Counter-cost, applying to both S–R and S–S:** a self-lubricating spherical bearing has clearance that cannot be preloaded out. That clearance sits directly in the actuator-to-jaw-tip chain. For a form-closure grasp — where the entire premise is geometric immobilisation — lost motion is a first-order error and must be budgeted, not assumed small.

### 4.7 Whole-mechanism redundancy, both configurations

Counted excluding the screw sub-loop, which contributes 4 redundant constraints identically to both:

| Architecture | Four-bar loops | Strut/wedge branches | **Total in the loaded path** |
|---|---|---|---|
| Config 1, R–R | 3 × 3 = 9 | 3 × 3 = 9 | **18** |
| Config 1, S–R | 3 × 3 = 9 | 3 × 1 = 3 | **12** |
| Config 1, S–S | 3 × 3 = 9 | 0 | **9** |
| Config 2 | — | 3 × 4 = 12 | **12** |

**Correction to DN-02.** Config 1 with S–R carries the **same** number of redundant constraints as Config 2 — twelve. The earlier claim that Config 1 was exactly constrained ignored the nine redundancies inherent to the three planar four-bar loops embedded in a spatial mechanism.

The distinction that survives is not the count but **what each redundancy demands**:

- A planar four-bar loop's three redundancies require only that **four bearing axes within one finger be parallel**. All four bores can be machined in a single setup on one part. This is a within-part alignment.
- Config 2's twelve redundancies require that **three radial guides and three wedge faces be mutually parallel and concurrent across separate parts**, and there is no compliant member anywhere in that chain to absorb the mismatch — the redundancy sits in the stiff, sliding, loaded path.

That is the defensible form of the argument, and it is considerably weaker than what DN-02 claimed.

---

## 5. Singularities

### 5.1 Config 1

Four distinct singularity sets, all of which must be excluded across the full commanded stroke **simultaneously**:

| Set | Condition | Effect |
|---|---|---|
| Strut dead point | `û ⊥ t̂` (strut collinear with crank) | `dθ₂/ds → ∞`; jaw runs away for a finite screw increment |
| Strut drive loss | `û ⊥ ẑ` (strut normal to hub travel) | `dθ₂/ds → 0`; hub motion produces no crank rotation |
| Four-bar toggle | `\sin(θ₃−θ₄) → 0`, i.e. transmission angle μ → 0 or π | `dθ₃/dθ₂` unbounded; branch ambiguity |
| Coupler cusp | `∂P/∂θ₂ = 0`, jaw tip at the instantaneous centre | jaw tip velocity vanishes |

This is a materially harder synthesis problem than a rocker-output four-bar, and it is where the current placeholder link set already fails: `r1 = 30, r2 = 52, r3 = 30, r4 = 52 mm` gives `s + l = p + q` exactly, a change-point parallelogram whose commanded stroke passes directly through a toggle at `θ₂ = 0`.

### 5.2 Config 2

**None.** `J₂ = \tan α_w` is constant and non-zero for all `α_w ∈ (0°, 90°)`. There is no configuration in which the jaws stop responding to the input.

---

## 6. Jaw path and orientation

### 6.1 Config 1

The tip traces a **coupler curve** — a tricircular sextic with up to three double points. Radial motion is an *approximation*; the residual is the straight-line deviation `δ_SL` over the working portion of the curve, typically 0.1–1 % of stroke for a well-synthesised Hoeken, Watt or Chebyshev geometry.

Jaw orientation is `θ₃ + φ`, varying by `Δθ₃` across the stroke, so **the contact normal rotates as the jaw closes.**

Prescribing both path and orientation is a **motion generation** problem, and Burmester theory caps a four-bar at **five prescribed positions**. Those five positions are the entire design budget, and they must cover path straightness, orientation constancy, and the transmission-angle bound together.

### 6.2 Config 2

Exact straight-line radial translation; jaw orientation invariant by construction. The contact normal points in a fixed direction from first touch to full grip.

### 6.3 Why this matters at the target interface

On a conical seat (DN-01, Family B), a rotating contact normal means the **effective wedge angle presented to the jaw changes during closure**. Two coupled effects follow: the self-locking margin `\tan α > μ` is evaluated against a moving α, and the seating radius drifts. Config 2 removes both by construction. Config 1 must show that `Δθ₃` over the stroke is small enough that neither margin is eroded.

The equivalent defect for a **rocker-mounted** jaw is worse and is quantified in DN-02 §4.2: axial sag `r₅(1−\cos(Δθ₄/2))` = 1.36 mm at `r₅ = 40 mm`, `Δθ₄ = 30°`. Coupler mounting exists precisely to avoid this, at the cost of the coupler ceasing to be a two-force member.

---

## 7. Synchronisation

### 7.1 Config 1

Jaw tip position per branch depends on: hub joint seat location (2 dims), strut length, crank ground pivot location (2 dims), and four link lengths — **roughly nine dimensions per branch**. Jaw-to-jaw scatter is the RSS of these across three independent branches.

Synchronisation is geometric in principle but **tolerance-limited in practice**.

### 7.2 A structural point requiring resolution

Each crank rotates in its own meridian plane, so the three crank axes are azimuthal and point in **three different directions**. Three bodies rotating about three non-parallel, non-intersecting axes cannot be one rigid body.

> The **integral three-armed spider crank** — the feature that previously made synchronisation geometrically certain by collapsing `M = 4` to `M = 1` — is therefore **not present in this architecture**. Config 1 as now defined uses three separate cranks.

This removes the strongest synchronisation argument previously held for the linkage architecture, and it is the specific ground on which Config 2 wins. **Open action:** confirm whether the integral crank was superseded when the ball-screw hub drive was adopted, or whether it survives in some form.

### 7.3 Config 2

One rigid wedge drives all three jaws. Branch-to-branch scatter reduces to wedge face-to-face indexing and guide alignment — a chain of roughly three dimensions rather than twenty-seven, and one in which the dominant terms are machined into a single part.

---

## 8. Comparison summary

| Kinematic property | **Config 1, R–R** | **Config 1, S–R** | **Config 2** |
|---|---|---|---|
| `F_useful` with one actuator | 1 | 1 | 1 |
| Freedoms at strut ends (5 needed) | 2 | 4 | n/a |
| Idle DOF | 0 | 0 | 0 |
| Redundant constraints, loaded path | 18 | 12 | 12 |
| Nature of the redundancy | cross-part, stiff direction | within-part (four-bars) + one benign | cross-part, stiff sliding path |
| Compliant member available to absorb mismatch | no | yes (strut bending) | **no** |
| Tolerates hub decentre / tilt | no | yes | no |
| Tolerates 120° indexing error | no | yes | partly (faces on one part) |
| Actuator→jaw map | nonlinear | nonlinear | **exactly linear** |
| Jacobian variation over stroke | significant | significant | **zero** |
| Singularities in working range | 4 types | 4 types | **none** |
| Jaw path | sextic coupler curve, straight to `δ_SL` | same | **exact straight line** |
| Jaw orientation | rotates by `Δθ₃` | rotates by `Δθ₃` | **constant** |
| Synthesis budget | 5 Burmester positions | 5 Burmester positions | none required |
| Synchronisation chain | ~9 dims × 3 branches | ~9 dims × 3 branches | **wedge indexing + guides** |
| Lost-motion source | preloadable to near zero | **ball joint clearance** | guide + wedge clearance |
| Axial travel for given `s_r` | short (link ratios) | short | **long**: `s_a = s_r/\tan α_w` |

---

## 9. Findings

1. **Strut end-joint choice is not a kinematic variable.** Both strut endpoints move in one meridian plane, so R–R, S–R and S–S give identical mobility, Jacobian, dead points and jaw path. The choice is a constraint-state and lost-motion decision only.
2. **R–R is rejected.** It supplies two of the five required freedoms, leaving three redundancies that demand exact cross-part alignment of the hub axis, three crank axes and the 120° indexing — through launch and orbital thermal gradients.
3. **S–R is the recommended Config 1 variant.** Ball at the hub, revolute at the crank. One redundancy remains, and it is benign because it acts against the strut's bending stiffness rather than its axial stiffness. S–S over-solves the problem and pays with an undamped free spin; S–U is exactly constrained with no idle DOF and should be evaluated if the spin proves objectionable in the vibration case.
4. **Config 2 dominates on every kinematic axis.** Exactly linear actuator-to-jaw map, no singularities, exact straight-line jaw path, invariant contact normal, and a synchronisation chain an order of magnitude shorter.
5. **The DN-02 constraint claim was wrong and is corrected here.** Config 1 (S–R) and Config 2 carry the same number of redundant constraints — twelve. What differs is that Config 1's redundancies are mostly within-part bore-parallelism, and it has a compliant strut to absorb what remains, whereas Config 2 has no compliant member anywhere in a stiff sliding load path.
6. **The integral spider crank is absent from Config 1 as now defined**, because three cranks rotating in three meridian planes cannot be one rigid body. Config 1's synchronisation is consequently tolerance-dependent, not geometrically certain.
7. **Config 1's case is not kinematic.** It rests on rolling rather than sliding contact under dry lubrication, and on axial packaging length. Those are the grounds on which the trade must actually be argued.

---

## 10. Open items

| ID | Item | Governing relation | Blocks |
|---|---|---|---|
| TBD-16 | Confirm status of the integral three-armed spider crank | §7.2 | Config 1 synchronisation argument |
| TBD-17 | Lost-motion budget for the hub spherical bearing | ball joint clearance → jaw tip via `J₁` | Config 1 viability for form closure |
| TBD-18 | Coupler-curve synthesis meeting all four singularity exclusions plus μ ∈ [50°, 130°] | §5.1, Burmester 5-position limit | replaces the change-point placeholder link set |
| TBD-19 | `Δθ₃` over stroke, and its effect on the seating wedge angle | §6.3 | Config 1 vs DN-01 Family B compatibility |
| TBD-20 | Jaw-to-jaw synchronisation error, RSS over 9 dims × 3 branches | §7.1 | architecture down-select |
| TBD-21 | Axial travel budget | `s_a = s_r/\tan α_w` | architecture down-select |
| TBD-22 | S–U variant evaluation if the S–S/S–R spin or clearance proves limiting | §4.1, §4.6 | contingency |

**Down-select gate.** The trade cannot close until TBD-20 and TBD-21 return numbers. Config 2 wins the kinematics outright; Config 1 must win on lubrication duty and packaging or it does not win at all.

---

## 11. Nomenclature

| Symbol | Meaning |
|---|---|
| `s`, `s_a`, `s_r` | hub/wedge axial displacement; axial drive travel; radial jaw stroke |
| `r_h`, `H` | hub joint radius; hub joint centre |
| `a, b, c, d` | crank, coupler, rocker, ground link lengths |
| `θ₂, θ₃, θ₄` | crank, coupler, rocker angles |
| `ℓ`, `û` | strut length; strut unit vector |
| `t̂` | crank pin velocity direction |
| `r₅, φ` | jaw tip offset and angular offset on the coupler |
| `α_w` | wedge face inclination to the gripper axis |
| `J₁, J₂` | actuator-to-jaw-tip Jacobian, Config 1 and Config 2 |
| `δ_SL` | straight-line deviation of the coupler curve |
| `μ` | transmission angle |
| `r_g` | radius of gyration of the strut cross-section |
| `R, P, H, S, U, C` | revolute, prismatic, helical, spherical, universal, cylindrical pairs |
