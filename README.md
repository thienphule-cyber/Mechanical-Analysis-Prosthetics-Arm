# Bio-Adaptive Mechatronic Prosthetic Arm

A multi-phase engineering project that takes a transradial prosthetic arm from a biological digital twin, through
a MATLAB mechanical analysis and SolidWorks CAD, to a physical prototype. This document is both the entry point
of the repository and the technical record that each later phase builds on.

> **Status (2026-12-11):** Phase 1 delivered. Phase 2 implemented (11 MATLAB files), first full validation run
> pending. CAD and Phase 3 not started. All numerical results are **preliminary** and **not for clinical use**
> (see [Section 10](#10-safety-intended-use-and-disclaimer)).

---

## Contents

1. [Project at a glance](#1-project-at-a-glance)
2. [Repository layout](#2-repository-layout)
3. [Quick start (Phase 2)](#3-quick-start-phase-2)
4. [Phase 2 reference: mechanical analysis](#4-phase-2-reference-mechanical-analysis)
5. [Phase 1 handoff: what Phase 2 received](#5-phase-1-handoff-what-phase-2-received)
6. [Interface contract for later phases](#6-interface-contract-for-later-phases)
7. [Extending the project](#7-extending-the-project)
8. [Troubleshooting](#8-troubleshooting)
9. [Roadmap](#9-roadmap)
10. [Safety, intended use and disclaimer](#10-safety-intended-use-and-disclaimer)
11. [Conventions, versioning and changelog](#11-conventions-versioning-and-changelog)
12. [Citation, licence and references](#12-citation-licence-and-references)

---

## 1. Project at a glance

| Phase | Name | Tooling | Status | Main outputs |
|-------|------|---------|--------|--------------|
| 1 | Human-Prosthetic Digital Twin | Python (FastAPI) + simulation modules | Delivered (export schema 1.0, 2026-12-08) | `phase1_report.json`, `phase1_parameters.csv`, `phase1_report.md`, `load_phase1.m` |
| 2 | Mechanical analysis | MATLAB (base toolboxes only) | Implemented, validation pending | `engineering_report.pdf`, `design_dimensions.csv`, `results.mat` |
| CAD | 3D modelling and assembly | SolidWorks | Not started | Part and assembly files, drawings |
| 3 | Physical prototype | Fabrication, electronics, firmware | Not started | Prototype, test results |

```mermaid
flowchart LR
    A[Phase 1<br/>Bio digital twin<br/>anatomy, tissue limits,<br/>load and heat budgets] -->|phase1_report.json| B[Phase 2<br/>MATLAB mechanical analysis<br/>7 modules]
    B -->|engineering_report.pdf<br/>design_dimensions.csv| C[SolidWorks CAD<br/>3D model, assembly]
    C --> D[Phase 3<br/>Physical prototype]
    B -. feedback: budget exceeded,<br/>payload, hand mass .-> A
```

The dotted arrow matters: Phase 2 can show that a requirement is incompatible with the Phase 1 biological
budget (see [Section 5](#5-phase-1-handoff-what-phase-2-received)). That feedback goes back to Phase 1, not into CAD.

---

## 2. Repository layout

Recommended monorepo layout (folders for later phases are added when they start):

```text
.
├── README.md                      this document
├── LICENSE.md
├── references.md                  bibliography and sources to verify
├── .gitignore
├── phase1-digital-twin/           Phase 1 (FastAPI + simulation modules)
├── mechanical-analysis/           Phase 2 (this phase)
│   ├── main.m                     runs everything, collects results
│   ├── config.m                   inputs, design limits, candidate materials
│   ├── phase1/
│   │   └── phase1_report.json     Phase 1 export (input snapshot, committed)
│   ├── analysis/
│   │   ├── kinematics.m
│   │   ├── dynamics.m
│   │   ├── structural.m
│   │   ├── materials.m
│   │   ├── thermal.m
│   │   ├── fatigue.m
│   │   └── optimization.m
│   ├── report/
│   │   └── generate_report.m
│   ├── tests/
│   │   └── test_analysis.m
│   └── results/                   generated, not committed (see .gitignore)
├── cad/                           SolidWorks models (to be added)
└── prototype/                     Phase 3 (to be added)
```

The Phase 2 folder has exactly 11 MATLAB files: 7 analysis modules, `config.m`, `main.m`,
`generate_report.m` and `test_analysis.m`.

---

## 3. Quick start (Phase 2)

**Requirements**

- MATLAB R2020a or newer (`exportgraphics` merges the report pages into one PDF; older releases write one PDF per page).
- Base MATLAB only. No toolbox is required.
- A Phase 1 export at `mechanical-analysis/phase1/phase1_report.json`.

**Run**

```matlab
cd mechanical-analysis
R = main();                          % full pipeline, summary on screen, report and files written
```

```matlab
R = main('verbose');                 % console output of every module
R = main('path/to/phase1_report.json');
R = main('noreport', 'nosave');      % compute only
R = main(struct('dynamics', struct('duty', 0.2), ...
                'optimization', struct('hand_mass_kg', 0.3)));   % per-module option overrides

addpath('tests');
T = test_analysis();                 % consistency checks (a few seconds)
```

**What you get** (in `mechanical-analysis/results/` unless `'nosave'`)

| File | Content |
|------|---------|
| `engineering_report.pdf` | About 13 to 15 A4 pages: one section per module, estimated dimensions, actuators, warnings |
| `design_dimensions.csv` | Every estimated dimension for SolidWorks: `group,item,value,unit,basis,status` |
| `results.mat` | The full result struct `R` (all modules) for later phases and scripts |

`R.summary.verdict` is one of three sentences: no feasible design, design sized but over the Phase 1
soft-tissue budget, or design sized and within the budget (still preliminary).

---

## 4. Phase 2 reference: mechanical analysis

### 4.1 Purpose and scope

Phase 2 analyses the kinematics, dynamics, structure, materials, thermal behaviour, fatigue life and
optimisation of the prosthesis, then sizes the components and exports an engineering report. The sizes must come
from anatomy, loads, materials, strength and manufacturability, not from reference dimensions presented as
optimal.

**In scope:** wrist unit, forearm tube, socket shell, shaft and pin sizing, actuator requirements, thermal and
fatigue screening, material choice, dimension table for CAD.

**Out of scope (not yet analysed):** finite element analysis, the hand and finger mechanisms beyond a bending
size estimate, fasteners, bearings and gears (only placeholder volume models), electronics and battery design,
socket fit and pressure distribution (Phase 1), control, cost and certification.

### 4.2 Data flow and module contract

```mermaid
flowchart TD
    P1[phase1_report.json] --> C[config]
    C --> K[kinematics]
    C --> D[dynamics]
    K --> D
    D --> S[structural]
    S --> M[materials]
    D --> T[thermal]
    S --> T
    D --> F[fatigue]
    S --> F
    K --> O[optimization]
    D --> O
    S --> O
    M --> O
    T --> O
    F --> O
    O --> G[generate_report]
    G --> PDF[engineering_report.pdf]
    O --> CSV[design_dimensions.csv]
```

| File | Signature | Role |
|------|-----------|------|
| `config.m` | `cfg = config([file], ['quiet'])` | Reads the Phase 1 export, flattens parameters to SI, derives design limits, defines requirements, factors, environment, candidate materials, readiness warnings |
| `kinematics.m` | `K = kinematics(cfg)` | DOF, forward and inverse kinematics, workspace, joint limits, motion requirements |
| `dynamics.m` | `D = dynamics(cfg, K [, opt])` | Mass, CoM, inertia, socket loads against budgets, joint torque and power, grip, section loads |
| `structural.m` | `S = structural(cfg, D [, opt])` | Stress, strain, deflection, bending, torsion, shear, buckling; sizes tube, shaft, pin, socket per material |
| `materials.m` | `Mt = materials(cfg, S [, opt])` | Property indices, ratings, weighted ranking and selection |
| `thermal.m` | `Th = thermal(cfg, D, S [, opt])` | Heat sources, conduction, convection, radiation, temperature profile, socket heat and skin temperature |
| `fatigue.m` | `F = fatigue(cfg, D, S [, opt])` | S-N curves, Goodman, Miner, safety factor, required diameters, reliability |
| `optimization.m` | `Opt = optimization(cfg, K, D, S, Mt, Th, F [, opt])` | Actuator ratios, tube diameter and materials, hand sizing, mass check, dimension table |
| `generate_report.m` | `pdf = generate_report(R [, outdir])` | PDF engineering report |
| `main.m` | `R = main([file] [, flags] [, ovr])` | Runs the pipeline, summary, verdict, saves files |
| `test_analysis.m` | `T = test_analysis([file] [, 'verbose'])` | PASS / FAIL / WARN checks |

Every module takes an optional option struct (overrides) and the flag `'quiet'`, returns a struct with its
`warnings` (cell array of text), and never writes files. Only `main` and `generate_report` write to disk.

### 4.3 Inputs

**A. Biological constraints (from Phase 1).** Loaded by `config.m` from the JSON export; each parameter keeps its
unit and evidence status in `cfg.bio`, `cfg.bio_unit` and `cfg.bio_status` (field name = parameter id with `.`
replaced by `_`).

- Limb and anatomical dimensions (residual limb, upper arm, forearm, wrist, hand, finger)
- Joint movement limits (shoulder, elbow, forearm rotation, wrist)
- Tissue loading limits and contact pressure guideline
- Temperature constraints (skin limit, socket heat budget)
- Load budget: mass as a function of CoM distance, maximum pull, maximum moment
- Reference arm components (mass, position from the socket centre) and the lifting scenario

**B. Mechanical requirements (in `config.m`, section B).** Values marked `from_phase1` come from the export;
the rest are placeholders to be decided.

| Requirement | Default | Status |
|-------------|---------|--------|
| Amputation level | transradial (own elbow kept) | placeholder |
| Joints | wrist rotation on, wrist flexion **off**, grip on | placeholder |
| Maximum payload | from Phase 1 scenario | from_phase1 |
| Arm mass estimate and CoM | from Phase 1 scenario | from_phase1 |
| Grip aperture, close time, friction, grip safety factor | 100 mm, 1.0 s, 0.5, 2.0 | placeholder |
| Lift cycles per day, service years | 500, 3 years | placeholder |
| Safety factors (static, fatigue, buckling) | 2.0, 1.5, 3.0 | placeholder |
| Minimum wall, minimum fillet | 1.5 mm, 0.5 mm | placeholder |
| Ambient temperature range, socket humidity | 0 to 40 C, from Phase 1 | placeholder / from_phase1 |
| Candidate materials | Al 6061-T6, Al 7075-T6, Ti-6Al-4V, PA12 (MJF/SLS) | background (verify) |

### 4.4 Conventions

- Units are SI inside the code (m, kg, N, N*m, Pa, K or C as labelled). Reports and the CSV show mm and g.
- Positions along the arm are measured from the **socket centre**, positive distal (Phase 1 convention).
- Kinematic frame: origin at the shoulder, x forward, y left, z up, arm hanging along -z.
- Joint signs: shoulder and elbow flexion positive; **wrist rotation negative = pronation**; **wrist flexion
  negative = flexion, positive = extension** (the signs of the Phase 1 limits).
- Load cases: arm **horizontal** for bending and shear, arm **hanging** for axial pull.
- `NaN` in `cfg.bio` means missing in Phase 1; modules stop with an explicit error when a required value is `NaN`.

### 4.5 Module reference

**Kinematics.** Five-joint chain: shoulder flexion, shoulder abduction, elbow flexion (own limb) and wrist
rotation, wrist flexion (prosthesis), built from homogeneous transforms. The workspace is a Monte Carlo sample
(20 000 points, fixed seed) with joint limits applied independently, so its convex-hull volume is an upper bound.
Inverse kinematics is position only: damped least squares with joint clamping and multi-start. Joint speed limits
become motion requirements with an acceleration time of 0.25 s (placeholder). Also reports the room available
distal to the socket (intact forearm length minus residual limb length).

**Dynamics.** Point-mass components give total mass, CoM and inertia (parallel-axis theorem). Socket loads:
pull = dynamic factor x weight; peak moment = dynamic factor x static moment + inertial moment from the Phase 1
swing acceleration; both are compared with the Phase 1 budgets together with the mass limit at the CoM.
Wrist joint torque = dynamic factor x gravity torque + inertia x acceleration; power, reduction ratio, motor
torque, electrical power and heat follow from efficiencies and a motor speed (placeholders). Grip power is force
times closing speed. Section loads (shear, bending, axial, torsion) at the socket, wrist and grip point feed the
structural module. The static moment must reproduce the Phase 1 peak moment; `test_analysis` checks this.

**Structural.** For every candidate material: forearm tube with fixed outer diameter (intact wrist diameter minus
2 x 4 mm cover) and wall thickness searched in 0.1 mm steps until all criteria pass: minimum wall, von Mises
strength with a stress concentration factor and the static safety factor, Euler buckling, local shell buckling
(knockdown factor), grip-point deflection and twist limits. Also sizes the wrist rotation shaft (bending +
torque, von Mises), the flexion pin (bending, torque, double shear) and the socket shell (hoop stress from the
interface pressure). Reports which criterion governs. With the Phase 1 loads the minimum wall usually governs.

**Materials.** Beam indices sqrt(E)/rho and sigma_y^(2/3)/rho, fatigue strength per density, thermal conductivity,
rating words converted to scores (excellent 4, good 3, moderate or fair 2, poor 1), process score. Weighted
min-max score; infeasible materials are never selected. Weights are placeholders.

**Thermal.** Heat sources: actuator losses (average = duty x peak) at the wrist module and electronics losses in
the socket. Steady-state wrist node with convection and linearised radiation plus a fin along the tube towards
the socket; heat reaching the socket (electronics + conduction) is compared with the Phase 1 socket heat budget
and converted to skin temperature with the Phase 1 sensitivity. Checks surface temperature at maximum ambient,
electronics temperature, burst temperature and the maximum duty. Superposition on the Phase 1 baseline; heat
flowing from the skin into the arm is ignored (conservative for the skin).

**Fatigue.** S-N line through (10^3 cycles, 0.9 Su) and (N_f, corrected fatigue strength); Marin-type factors for
surface, size and reliability; fatigue notch factor; Goodman mean-stress correction; Miner damage over a load
spectrum; safety factor at the service cycles. Loading: tube bending 0 to maximum with torsion reversed; shaft
bending and torsion fully reversed; pin bending 0 to maximum. Gives the shaft and pin diameters required for the
target safety factor and the lightest material per component. Materials without fatigue data (PA12) get an
**estimated** curve, flagged in every table.

**Optimisation.** (1) Reduction ratio of each wrist joint and the grip drive that minimises motor + gearbox mass
(placeholder torque-density models). (2) Tube outer diameter grid x one material per part (tube, shaft, pin,
socket) by enumeration, objective = structural mass + complexity penalty per extra material, constraints = static
and fatigue safety factors, thermal pass, corrosion and wear scores, actuator packaging; structural, fatigue and
thermal are re-run at every diameter. (3) Finger link thickness from the grip force (static and fatigue), palm
and finger dimensions from anatomy. (4) Mass roll-up against the Phase 1 budget, with the largest hand mass and
largest payload that fit. (5) Packaging checks and the dimension table.

**Report and tests.** `generate_report` draws A4 pages with base MATLAB graphics. `test_analysis` compares each
module with independent calculations (forward kinematics of known poses, inverse-kinematics round trip,
parallel-axis inertia, static moment, tube stress, numerical double integration of deflection, thermal energy
balance, S-N properties, Miner damage, scaling laws, budget roll-ups).

### 4.6 Reading the results

- `R.summary.verdict` and the cover page of the PDF give the headline.
- Budget ratios above 1 mean the design does not fit the Phase 1 soft-tissue budget; see
  `R.Opt.budget.max_hand_mass_kg` and `max_payload_kg` for what would fit.
- A **minimum-wall-governed** tube means the loads are low and mass is driven by manufacturability, not strength.
- `WARN` lines in `test_analysis` are design outcomes or Phase 1 consistency notes, not necessarily bugs.
  `FAIL` lines indicate a code or model error.

### 4.7 Evidence status vocabulary

| Status | Meaning |
|--------|---------|
| `literature` | Taken from a cited source |
| `background` | Typical handbook value recalled from general knowledge: **verify** |
| `assumed` | Modelling assumption or placeholder constant |
| `user_supplied` | Entered by the designer; only range-checked in Phase 1 |
| `computed` | Derived from other values |
| `scenario` | Defined by the lifting scenario |
| `simulated` | Result of a Phase 1 simulation |
| `missing` | Not available (`NaN`) |
| `from_phase1` | Section B value copied from the Phase 1 export |
| `placeholder` | Section B or option value to be decided |
| `estimate` | Output of a placeholder model (reports and CSV) |
| `check` | Output that needs confirmation by the design team |

Anything `assumed`, `background`, `computed`, `placeholder`, `estimate` or `missing` is provisional.

### 4.8 Placeholder registry

The values below are defaults that change the results. Change them in the file shown, or override at run time
with the option struct (for example `structural(cfg, D, struct('Kt', 1.5))`).

| File | Option | Default | Meaning |
|------|--------|---------|---------|
| `config.m` | `design.sf_static / sf_fatigue / sf_buckling` | 2.0 / 1.5 / 3.0 | Required safety factors |
| `config.m` | `design.min_wall_m` | 1.5 mm | Minimum manufacturable wall |
| `config.m` | `req.lift_cycles_per_day`, `service_years` | 500, 3 | Cyclic loading |
| `config.m` | `req.grip_*` | 100 mm, 1.0 s, mu 0.5, SF 2.0 | Grip requirements |
| `kinematics.m` | acceleration time | 0.25 s | Joint acceleration = speed / time |
| `dynamics.m` | `payload_offset_m` | 0.03 m | Payload centre off the forearm axis |
| `dynamics.m` | `eta_gear`, `eta_motor`, `duty` | 0.7, 0.8, 0.10 | Efficiencies and fraction of time at peak power |
| `dynamics.m` | `motor_speed_rad_s` | 6000 rpm | Motor speed at peak joint speed |
| `structural.m` | `cover_m`, `Kt` | 4 mm, 2.0 | Cosmetic cover per side, stress concentration |
| `structural.m` | `push_force_N`, `K_euler`, `shell_knockdown` | 50 N, 2.0, 0.4 | Buckling inputs |
| `structural.m` | `defl_limit_m`, `twist_limit_deg` | 2 mm, 1.0 deg | Stiffness limits |
| `materials.m` | `weights` | mass 0.30, stiffness 0.15, strength, fatigue, corrosion, wear 0.10 each, thermal 0.05, process 0.10 | Ranking weights |
| `thermal.m` | `h_conv_W_m2K`, `emissivity` | 8, 0.8 | Surface heat transfer |
| `thermal.m` | `touch_limit_c`, `electronics_max_c` | 43 C, 45 C | Temperature limits |
| `thermal.m` | `quiescent_W`, `loss_fraction` | 0.3 W, 0.15 | Electronics heat |
| `fatigue.m` | `Kf_q`, `kb`, `reliability` | 0.8, 0.9, 0.99 | Notch sensitivity, size factor, reliability |
| `fatigue.m` | `ka_machined / ka_additive` | 0.8 / 0.6 | Surface factors |
| `fatigue.m` | `polymer_fatigue_ratio` | 0.25 at 10^7 cycles | Estimate used when no fatigue data exist |
| `fatigue.m` | `spectrum` | `[1 1]` | One block at maximum load (conservative) |
| `optimization.m` | `motor_torque_density_Nm_m3`, `gear_torque_density_Nm_m3` | 1e3, 5e4 | Placeholder actuator size models |
| `optimization.m` | `complexity_penalty_kg` | 3 g | Cost of each extra material |
| `optimization.m` | `min_corrosion_score`, `min_wear_score_shaft` | 2, 2 | Material screening |
| `optimization.m` | `hand_mass_kg` | Phase 1 reference | Hand and electronics are not designed here |

### 4.9 Verification

| Item | Status |
|------|--------|
| Syntax and execution in MATLAB (`main`, `test_analysis`) | Pending first run |
| Static moment reproduces the Phase 1 peak moment | Checked by `test_analysis` (soft check) |
| Independent calculations for kinematics, inertia, stress, deflection, thermal balance, S-N, Miner | Implemented in `test_analysis` |
| Comparison with FEA or hand calculations of a reference design | Not done |
| Material data against supplier datasheets or MMPDS | Not done |

Keep a validation log here as runs are done:

| Date | MATLAB release | Commit | `test_analysis` (pass / fail / warn) | Notes |
|------|----------------|--------|--------------------------------------|-------|
| _to fill_ | _to fill_ | _to fill_ | _to fill_ | |

### 4.10 Known limitations and open issues

1. The Phase 1 reference arm and payload exceed the Phase 1 soft-tissue budget (Section 5). The optimised arm may
   still exceed it because the hand (0.45 kg reference) and electronics are not designed here.
2. The Phase 1 wrist position (0.10 m from the socket centre) differs from the anatomical estimate (about 0.19 m if
   the socket centre is mid residual limb). Confirm the socket reference point and update the scenario.
3. Wrist flexion is disabled by default; with it off, the flexion actuator and pin loads are absent.
4. PA12 fatigue behaviour is an estimate; material data are handbook-style values awaiting verification.
5. Motor and gearbox sizes come from torque-density models, not from a catalogue.
6. The workspace hull ignores coupling between joint limits (upper bound).
7. Thermal results use the Phase 1 skin baseline at nominal ambient; hot-ambient skin temperature is not modelled.
8. No FEA, no stress concentration geometry, no fastener, bearing or gear analysis, no wear model.

---

## 5. Phase 1 handoff: what Phase 2 received

Values read from the Phase 1 export of 2026-12-08 (schema 1.0). Re-read `phase1_report.md` after any new export.

| Item | Value | Consequence |
|------|-------|-------------|
| Reference arm mass | 1.05 kg | Exceeds the mass budget at its own CoM (about 0.9 kg) |
| Required payload | 0.5 kg | Phase 1 reports a payload capacity of 0 kg for the reference arm (slip-limited) |
| Peak moment of the scenario | 2.09 N*m | Above the moment budget (about 1.42 N*m) |
| Socket heat budget | about 0.89 W | Electronics inside the socket must stay below it |
| Skin temperature in the socket | 34.42 C against a 35 C limit | Margin about 0.6 K |
| Attachment | pin lock | Defines the budgets; changing it needs a new Phase 1 run |

**Implication.** The structural design is not the bottleneck: the loads are low and the minimum wall governs.
The bottleneck is the biological budget. A feasible arm needs a lighter hand and electronics, mass moved
proximally, a lower payload, or a different attachment, all of which are Phase 1 decisions.

---

## 6. Interface contract for later phases

**Files produced by Phase 2** (all in `mechanical-analysis/results/`):

| File | Consumer | Contract |
|------|----------|----------|
| `design_dimensions.csv` | SolidWorks (CAD) | Columns `group,item,value,unit,basis,status`; lengths in mm, masses in g; `status` as in Section 4.7 |
| `engineering_report.pdf` | Design review | Human-readable record with warnings and assumptions |
| `results.mat` | Scripts, later phases | Variable `R`: `cfg, K, D, S, Mt, Th, F, Opt, warnings, summary, timing` |

**Stable fields of `R` for scripts** (names will not change without a changelog entry):

```matlab
R.summary.verdict            R.summary.within_budget       R.summary.arm_mass_optimized_kg
R.Opt.design                 % materials, tube OD and wall, shaft, pin, socket sizes, masses
R.Opt.dimensions             % struct array: group, item, value, unit, basis, status
R.Opt.actuators              % torque, speed, ratio, motor and gearbox sizes, mass per actuator
R.Opt.budget                 % reference, optimized, max_hand_mass_kg, max_payload_kg
R.F.hybrid                   % lightest fatigue-safe material per component
```

**Handoff checklist before CAD**

- [ ] Phase 1 budget issue resolved or accepted (payload, hand mass, attachment).
- [ ] Wrist position and socket reference point confirmed.
- [ ] Wrist flexion DOF decision made (enable in `config.m` if required).
- [ ] Material properties checked against supplier datasheets; PA12 fatigue data measured or sourced.
- [ ] Real motors and gearboxes chosen; actuator pockets in the dimension table updated.
- [ ] Hand, fingers, electronics and battery designed or specified (masses replace the Phase 1 reference).
- [ ] `test_analysis` passes with no `FAIL`; remaining `WARN` lines explained.
- [ ] Placeholder registry (Section 4.8) reviewed; every changed default recorded in the changelog.

**Handoff to Phase 3.** Before building anything that touches a person, see Section 10. The physical prototype
needs its own test plan, risk analysis and material and electrical safety review.

---

## 7. Extending the project

| Task | Where |
|------|-------|
| Add a candidate material | Append a `make_material(...)` line in `config.m`; every module and the report pick it up |
| Enable wrist flexion | `config.m`, joint `wrist_flexion`, change `enabled` to `true` |
| Change the payload or scenario | Re-export Phase 1; do not edit `cfg.req` copies of Phase 1 values |
| Try a different duty or efficiency | `main(struct('dynamics', struct('duty', 0.3)))` |
| Load spectrum for fatigue | `main(struct('fatigue', struct('spectrum', [0.7 0.5; 0.25 0.8; 0.05 1.0])))` (fraction, load scale) |
| Add an analysis module | New file in `analysis/`, a step in `main.m`, a page in `generate_report.m`, a group in `test_analysis.m` |
| Add a phase | New top-level folder, new section in this README, new rows in Sections 1 and 6 |

Rules for changes: keep SI units, keep the `quiet` flag and `warnings` field, tag every new assumption in the
placeholder registry, and add a test for each new calculation.

---

## 8. Troubleshooting

| Symptom | Cause and fix |
|---------|---------------|
| `Phase 1 report not found` | Put `phase1_report.json` in `mechanical-analysis/phase1/` or pass its path to `main` |
| `Step "..." failed` | The message names the module and line; run that module alone with its inputs |
| `Not enough input arguments` in `generate_report` | It needs `R`; call `R = main();` or `generate_report(R)` |
| Report is split into many PDFs | MATLAB older than R2020a (no `exportgraphics`) |
| Table columns misaligned in the report | System has no fixed-width font mapped to `FixedWidth` |
| Many `WARN` lines in `test_analysis` | Expected while the Phase 1 budget issue is open; read the detail text |
| No feasible design | Relax `min_corrosion_score` or `min_wear_score_shaft`, check thermal and fatigue pages |
| Only one wrist joint in the results | Wrist flexion is disabled by default |

---

## 9. Roadmap

- [x] Phase 1 export (schema 1.0) and loader
- [x] Phase 2 code complete (11 files)
- [ ] First validation run and validation log (Section 4.9)
- [ ] Resolve the Phase 1 budget issue (payload, hand mass, attachment)
- [ ] Verify material data; measure PA12 fatigue
- [ ] Catalogue actuators; replace placeholder size models
- [ ] Hand and finger design; electronics and battery specification
- [ ] FEA of the critical parts (shaft, pin, tube joints)
- [ ] SolidWorks model and assembly from `design_dimensions.csv`
- [ ] Phase 3 test plan and prototype

---

## 10. Safety, intended use and disclaimer

This repository is for **research and education**. It is not a medical device, has not been reviewed by any
regulator, and its results must not be used to make, fit or use a prosthesis on a person. All numbers are
preliminary estimates built on documented placeholders. A physical device that contacts a person needs, at a
minimum, risk management, biocompatibility assessment of skin-contact materials, electrical and battery safety
review, mechanical testing and clinical oversight by qualified professionals (see the standards listed in
[references.md](references.md), which are given for orientation, not as a compliance claim).

---

## 11. Conventions, versioning and changelog

- **Code:** MATLAB, English identifiers and comments, SI units, one module per file, no global state.
- **Commits:** imperative subject, one logical change; record changed defaults in the changelog.
- **Versions:** `MAJOR.MINOR.PATCH`. MAJOR when the `R` contract (Section 6) changes, MINOR for new analyses,
  PATCH for fixes. Tag releases `vX.Y.Z`.

| Version | Date | Changes |
|---------|------|---------|
| 0.1.0 | 2026-12-11 | Phase 2 complete: 7 analysis modules, `main`, `config`, `generate_report`, `test_analysis`; documentation, licence, references |

---

## 12. Citation, licence and references

- Cite as: *Bio-Adaptive Mechatronic Prosthetic Arm, Phase 2 mechanical analysis*, version 0.1.0, 2026.
  Author and URL: _to fill_.
- Licence: see [LICENSE.md](LICENSE.md) (MIT for the software and documentation).
- Sources, standards and data to verify: see [references.md](references.md).