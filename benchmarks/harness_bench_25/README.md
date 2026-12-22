# HarnessBench-25

**HarnessBench-25** is a public, deterministic, 25-case 3D electromechanical wire-harness engineering benchmark built on SolidCraft's native 3D harness engine and **18-check B-Rep Design Rule Check (DRC)** suite (encoding **NASA-STD-8739.4**, **IPC/WHMA-A-620**, and **AS50881** best practices).

Every fixture, enclosure, bulkhead, bracket, PCB assembly, dynamic joint, custom connector catalog, and WireViz netlist in HarnessBench-25 is **100% open, standalone, and self-contained**.

---

## Why HarnessBench-25?

A production robotics or aerospace harness is not just a spline connecting two points in free space — it combines:
1. **Logical connectivity** (pin-to-pin netlists, connector plating parity, mating alignment, and WireViz round-trip traceability),
2. **Exact 3D B-Rep geometry** (zero solid overlap against enclosures, PCBs, heatsinks, and foreign braided sheaths),
3. **Shop-floor mechanical manufacturability** (flush-seated ports, face-normal housing exits, tangent ring lugs with `>= 24 mm` overhead wrench clearance, grommeted sheet-metal cutouts, flush-anchored P-clamps with M4 edge margin, braid-aware standoffs, and `>= 26 mm` clamp wrench spacing),
4. **Electromagnetic & thermal discipline** (`>= 10 mm` power-vs-signal EMI separation, PCB/heatsink service keepouts, stay-inside chassis envelopes, twisted differential pairs), and
5. **Articulated kinematic survival** (strain-relieved dynamic service loops verified across multi-pose joint sweeps with zero over-stretch and strict `ΔL` budgets).

---

## Benchmark Structure (5 Tiers × 5 Cases)

Each case directory under `cases/<case_id>/` contains four standardized files:
- `problem.sc` — Starter SolidCraft CAD assembly (chassis, obstacles, mounting surfaces, keepouts/joints, netlist, and ports; zero pre-routed solution for creation tasks, or an intentionally multi-defect harness for Case 21 repair).
- `spec.json` — Machine-readable task prompt, netlist, allowed clip surfaces, keepout zones, chassis envelope, dynamic joint sweeps, exact P0 grading rules, and verified reference metrics.
- `reference_solution.sc` — Verified passing gold solution (`0` P0 violations with exact B-Rep clearance enabled).
- `reference_preview.png` — `640×480` GPU-rendered isometric preview of the gold solution.

### Tier 1 (Cases 01–05) — Atomic Fundamentals

| 01 · Obstacle Avoidance | 02 · Min Bend Radius | 03 · Connector Fan-Out | 04 · Twisted Diff Pair | 05 · Keepout-Zone Routing |
|:---:|:---:|:---:|:---:|:---:|
| ![01](cases/01_obstacle_avoidance/reference_preview.png) | ![02](cases/02_min_bend_radius/reference_preview.png) | ![03](cases/03_connector_fanout/reference_preview.png) | ![04](cases/04_twisted_diff_pair/reference_preview.png) | ![05](cases/05_keepout_zone_routing/reference_preview.png) |
| [`01_obstacle_avoidance`](cases/01_obstacle_avoidance/spec.json) | [`02_min_bend_radius`](cases/02_min_bend_radius/spec.json) | [`03_connector_fanout`](cases/03_connector_fanout/spec.json) | [`04_twisted_diff_pair`](cases/04_twisted_diff_pair/spec.json) | [`05_keepout_zone_routing`](cases/05_keepout_zone_routing/spec.json) |

### Tier 2 (Cases 06–10) — Terminals & Mechanical Interfacing

| 06 · Ring-Lug Orientation | 07 · Bulkhead Grommet Pass | 08 · Flush P-Clamp Rules | 09 · Power/Signal EMI | 10 · Terminal Plating Parity |
|:---:|:---:|:---:|:---:|:---:|
| ![06](cases/06_ring_lug_orientation/reference_preview.png) | ![07](cases/07_bulkhead_grommet_pass/reference_preview.png) | ![08](cases/08_flush_pclamp_rules/reference_preview.png) | ![09](cases/09_power_signal_emi/reference_preview.png) | ![10](cases/10_terminal_plating_parity/reference_preview.png) |
| [`06_ring_lug_orientation`](cases/06_ring_lug_orientation/spec.json) | [`07_bulkhead_grommet_pass`](cases/07_bulkhead_grommet_pass/spec.json) | [`08_flush_pclamp_rules`](cases/08_flush_pclamp_rules/spec.json) | [`09_power_signal_emi`](cases/09_power_signal_emi/spec.json) | [`10_terminal_plating_parity`](cases/10_terminal_plating_parity/spec.json) |

### Tier 3 (Cases 11–15) — Multi-Branch Enclosures & Sub-Assemblies

| 11 · Manhattan Cabinet | 12 · Tight 3-Wall Bay | 13 · Mixed PCB Breakout | 14 · Inline Fuse & Slack | 15 · Mixed COTS + Loom |
|:---:|:---:|:---:|:---:|:---:|
| ![11](cases/11_manhattan_cabinet_raceway/reference_preview.png) | ![12](cases/12_tight_battery_controller_bay/reference_preview.png) | ![13](cases/13_mixed_pcb_breakout/reference_preview.png) | ![14](cases/14_inline_fuse_service_slack/reference_preview.png) | ![15](cases/15_mixed_cots_and_loom/reference_preview.png) |
| [`11_manhattan_cabinet_raceway`](cases/11_manhattan_cabinet_raceway/spec.json) | [`12_tight_battery_controller_bay`](cases/12_tight_battery_controller_bay/spec.json) | [`13_mixed_pcb_breakout`](cases/13_mixed_pcb_breakout/spec.json) | [`14_inline_fuse_service_slack`](cases/14_inline_fuse_service_slack/spec.json) | [`15_mixed_cots_and_loom`](cases/15_mixed_cots_and_loom/spec.json) |

### Tier 4 (Cases 16–20) — Dynamic Motion & Tight Packaging

| 16 · Hinged Panel Z-Knee | 17 · Sliding Service Loop | 18 · Rotary Joint Pass | 19 · Dense Clamp Corridor | 20 · Multi-Plane EMI Step |
|:---:|:---:|:---:|:---:|:---:|
| ![16](cases/16_hinged_panel_z_knee/reference_preview.png) | ![17](cases/17_sliding_service_loop/reference_preview.png) | ![18](cases/18_rotary_joint_passthrough/reference_preview.png) | ![19](cases/19_dense_multiclamp_corridor/reference_preview.png) | ![20](cases/20_multiplane_step_emi_barrier/reference_preview.png) |
| [`16_hinged_panel_z_knee`](cases/16_hinged_panel_z_knee/spec.json) | [`17_sliding_service_loop`](cases/17_sliding_service_loop/spec.json) | [`18_rotary_joint_passthrough`](cases/18_rotary_joint_passthrough/spec.json) | [`19_dense_multiclamp_corridor`](cases/19_dense_multiclamp_corridor/spec.json) | [`20_multiplane_step_emi_barrier`](cases/20_multiplane_step_emi_barrier/spec.json) |

### Tier 5 (Cases 21–25) — Adversarial Repair & Full-System Synthesis

| 21 · Adversarial Repair | 22 · 12-Cable Rover Base | 23 · 15-Cable Avionics Bay | 24 · WireViz Round-Trip | 25 · End-to-End Mfg Pkg |
|:---:|:---:|:---:|:---:|:---:|
| ![21](cases/21_adversarial_repair/reference_preview.png) | ![22](cases/22_rover_power_control_12cable/reference_preview.png) | ![23](cases/23_avionics_gimbal_bay_15cable/reference_preview.png) | ![24](cases/24_wireviz_roundtrip/reference_preview.png) | ![25](cases/25_end_to_end_mfg_package/reference_preview.png) |
| [`21_adversarial_repair`](cases/21_adversarial_repair/spec.json) | [`22_rover_power_control_12cable`](cases/22_rover_power_control_12cable/spec.json) | [`23_avionics_gimbal_bay_15cable`](cases/23_avionics_gimbal_bay_15cable/spec.json) | [`24_wireviz_roundtrip`](cases/24_wireviz_roundtrip/spec.json) | [`25_end_to_end_mfg_package`](cases/25_end_to_end_mfg_package/spec.json) |

---

## Running the Deterministic Grader (`evaluate.py`)

`evaluate.py` invokes `solidcraft-cli` directly and **always forces `harness.check(check_clearance: true, clearance_mm: 0.0)`** (exact AABB-pruned B-Rep collision checks against every chassis/component solid and every intra-harness foreign braided sheath), followed by `harness.bom`, `harness.nailboard.export`, and case-specific checks (`harness.guide.export`, `harness.wireviz.sync`, multi-pose `joint.drive` `ΔL` verification).

```bash
# Quick 5-case smoke test (1 case per tier: 01, 06, 11, 16, 21)
python3 benchmarks/harness_bench_25/evaluate.py --smoke --target reference

# Full 25-case verification on gold reference solutions (expected: 25/25 PASS, 0 P0 violations)
python3 benchmarks/harness_bench_25/evaluate.py --all --target reference \
  --out benchmarks/harness_bench_25/results_reference.json

# Negative test on unsolved / intentionally broken starters (expected: 0/25 PASS)
python3 benchmarks/harness_bench_25/evaluate.py --all --target starter --allow-failures \
  --out benchmarks/harness_bench_25/results_starter.json

# Grade any external AI agent or solver output directory
# Expected layout: <out_dir>/<case_id>/solution.sc  (or <out_dir>/<case_id>.sc)
python3 benchmarks/harness_bench_25/evaluate.py --all \
  --target /path/to/solver_outputs \
  --out results_solver.json \
  --markdown leaderboard_solver.md

# Run a targeted subset of cases (by index or folder ID)
python3 benchmarks/harness_bench_25/evaluate.py --cases 16,17,18,21 --target reference
```

### Hard P0 Pass/Fail Gates
A candidate solution passes a case **if and only if** every P0 gate is `0` violations:
- **Exact B-Rep & Foreign-Sheath Clearance** (`clearance_hits == 0` at `clearance_mm: 0.0`)
- **Interval-Certified Bend Radius** (`bend_violations == 0` on bundle and every individual conductor)
- **Port Seating, Face-Normal Exits, Hardware Stub & Ring-Lug Wrench Access** (`port_exit_violations == 0`)
- **Clip Anchoring, M4 Edge Margin, Standoff vs. Braid OD & Crowding** (`clip_anchor_violations == 0`, `clip_fill_violations == 0`, `clip_crowding_violations == 0`)
- **Span Support & Mid-Span Floating Wires** (`unsupported_span_violations == 0`, `floating_wire_violations == 0`)
- **Keepouts, Chassis Envelope, Sheet-Metal Edge Protection & EMI** (`keepout_violations == 0`, `edge_protection_violations == 0`, `emi_violations == 0`)
- **Netlist Completeness, Contact Plating Parity & Mate Alignment** (`completeness_violations == 0`, `plating_mismatches == 0`, `mate_violations == 0`, `wire_crossing_violations == 0`)
- **Dynamic Motion & Multi-Pose Stretch** (`dynamic_strain_violations == 0`, `over_stretch_violations == 0`, and `ΔL <= max_dynamic_delta_l_pct` where specified)
- **Manufacturing Artifacts** (valid non-empty `harness.bom`, `harness.nailboard.export` SVG, plus `harness.wireviz.sync` on Case 24 and `harness.guide.export` HTML on Case 25)

### Secondary Continuous Quality Metrics
For every passing solution, `evaluate.py` also records:
- **Wire length efficiency vs. reference** (`reference_total_wire_length_mm / candidate_total_wire_length_mm`)
- **Minimum configured bend factor** (`min_bend_factor`)
- **Clamp economy vs. reference** (`reference_clips / candidate_clips`)
- **Copper & total harness mass** (`total_copper_mass_g`, `total_harness_mass_g`)
- **Dynamic arc-length variation** (`dynamic_max_delta_l_pct` across explicit pose sweeps)
- **Evaluation latency** (`eval_latency_s`)

---

## Verified Baseline Results

### Summary Comparison

| Target | Pass Rate | T1 | T2 | T3 | T4 | T5 | Total P0 DRC Violations | Mean Len Eff | Wall Time (`-j6`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Reference Solutions (`--target reference`)** | **25/25 (100.0%)** | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 | **0** | **1.000** | 21.44 s |
| **Unsolved / Broken Starters (`--target starter`)** | **0/25 (0.0%)** | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 19 *(Case 21 across 9 buckets)* + 24 `no_harness_route` | 0.000 | 3.20 s |

### Full Reference Baseline (`results_reference.json`)

| # | Case ID | Tier | Type | Status | Wires | Clips | Total Length (mm) | Len Eff | Poses | P0 DRC | Notes |
|---:|---|---:|---|:---:|---:|---:|---:|---:|---:|---:|---|
| 01 | `01_obstacle_avoidance` | T1 | create | **PASS** | 4 | 2 | 928.5 | 1.000 | 1 | 0 | Finned heatsink obstacle |
| 02 | `02_min_bend_radius` | T1 | create | **PASS** | 2 | 3 | 510.8 | 1.000 | 1 | 0 | 10 AWG `min_bend_factor=5.0` |
| 03 | `03_connector_fanout` | T1 | create | **PASS** | 6 | 5 | 1452.1 | 1.000 | 1 | 0 | 6-pin Mini-Fit → 3× 2-pin JST-EH |
| 04 | `04_twisted_diff_pair` | T1 | create | **PASS** | 5 | 4 | 970.0 | 1.000 | 1 | 0 | 2 twisted diff/triple segments |
| 05 | `05_keepout_zone_routing` | T1 | create | **PASS** | 4 | 4 | 1015.7 | 1.000 | 1 | 0 | PCB + heatsink keepouts + envelope |
| 06 | `06_ring_lug_orientation` | T2 | create | **PASS** | 4 | 2 | 737.0 | 1.000 | 1 | 0 | M5/M8 tangent lugs + wrench clearance |
| 07 | `07_bulkhead_grommet_pass` | T2 | create | **PASS** | 4 | 2 | 816.0 | 1.000 | 1 | 0 | 3 mm bulkhead cutout + grommet clip |
| 08 | `08_flush_pclamp_rules` | T2 | create | **PASS** | 2 | 3 | 760.0 | 1.000 | 1 | 0 | 380 mm 10 AWG C-rail, `<= 120 mm` span |
| 09 | `09_power_signal_emi` | T2 | create | **PASS** | 4 | 4 | 800.0 | 1.000 | 1 | 0 | 10 AWG vs. 24 AWG CAN (`>= 10 mm` EMI) |
| 10 | `10_terminal_plating_parity` | T2 | create | **PASS** | 12 | 4 | 1236.0 | 1.000 | 1 | 0 | Gold XT60 + Tin Mini-Fit bulkhead mates |
| 11 | `11_manhattan_cabinet_raceway` | T3 | create | **PASS** | 8 | 7 | 2155.6 | 1.000 | 1 | 0 | Orthogonal DIN-rail cabinet raceways |
| 12 | `12_tight_battery_controller_bay` | T3 | create | **PASS** | 7 | 4 | 941.8 | 1.000 | 1 | 0 | 3-wall bay, stacked lugs + keepouts |
| 13 | `13_mixed_pcb_breakout` | T3 | create | **PASS** | 12 | 4 | 1420.3 | 1.000 | 1 | 0 | REDCUBE M4 + KF301 + JST + Micro-Fit |
| 14 | `14_inline_fuse_service_slack` | T3 | create | **PASS** | 5 | 2 | 838.7 | 1.000 | 1 | 0 | Mounted ATC fuse holder + 12% slack |
| 15 | `15_mixed_cots_and_loom` | T3 | create | **PASS** | 8 | 6 | 1296.0 | 1.000 | 1 | 0 | Jacketed USB-C + corrugated XT60 + loom |
| 16 | `16_hinged_panel_z_knee` | T4 | create | **PASS** | 4 | 2 | 839.3 | 1.000 | 4 | 0 | `0°/90°/180°` sweep, **`ΔL = 0.00%`** (`< 3%`) |
| 17 | `17_sliding_service_loop` | T4 | create | **PASS** | 4 | 2 | 609.4 | 1.000 | 5 | 0 | 60 mm linear slider sweep, 40% slack |
| 18 | `18_rotary_joint_passthrough` | T4 | create | **PASS** | 4 | 2 | 620.7 | 1.000 | 6 | 0 | `-90°..+90°` coaxial yaw turret sweep |
| 19 | `19_dense_multiclamp_corridor` | T4 | create | **PASS** | 8 | 6 | 2269.0 | 1.000 | 1 | 0 | 4 bundles in shared clamps, 0 crowding |
| 20 | `20_multiplane_step_emi_barrier` | T4 | create | **PASS** | 6 | 6 | 964.9 | 1.000 | 1 | 0 | 2-tier chassis + 3 mm EMI barrier cutout |
| 21 | `21_adversarial_repair` | T5 | repair | **PASS** | 10 | 4 | 1366.2 | 1.000 | 1 | 0 | Repairs 19 starter violations (9 buckets) |
| 22 | `22_rover_power_control_12cable` | T5 | create | **PASS** | 24 | 11 | 3340.5 | 1.000 | 1 | 0 | 12-cable, 11-module rover base |
| 23 | `23_avionics_gimbal_bay_15cable` | T5 | create | **PASS** | 32 | 9 | 2843.7 | 1.000 | 1 | 0 | 15-cable, 12-module UAV avionics bay |
| 24 | `24_wireviz_roundtrip` | T5 | create | **PASS** | 10 | 4 | 1236.0 | 1.000 | 1 | 0 | Custom catalog + WireViz YAML back-sync |
| 25 | `25_end_to_end_mfg_package` | T5 | create | **PASS** | 14 | 5 | 976.1 | 1.000 | 1 | 0 | Full 18-check DRC + BOM + Nailboard + Guide |

---

## Repository Layout

```text
benchmarks/harness_bench_25/
├── README.md                 # This documentation & visual case catalog
├── manifest.json             # Master machine-readable index of all 25 cases
├── evaluate.py               # Deterministic automated grader (solidcraft-cli)
├── results_reference.json    # Verified 25/25 PASS baseline output
├── results_starter.json      # Verified 0/25 PASS negative-test output
├── assets/
│   ├── custom_catalog.json   # Open custom connector specs (Deutsch DT, M12, REDCUBE, ATC fuse)
│   └── case24_wireviz.yml    # Open WireViz YAML netlist for Case 24 round-trip
└── cases/
    ├── 01_obstacle_avoidance/
    │   ├── problem.sc
    │   ├── spec.json
    │   ├── reference_solution.sc
    │   └── reference_preview.png
    ├── ...
    └── 25_end_to_end_mfg_package/
```
