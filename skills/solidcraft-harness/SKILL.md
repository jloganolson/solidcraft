---
name: solidcraft-harness
description: Use when creating, routing, editing, or validating 3D wiring and cable harnesses in SolidCraft through its MCP server (`harness.*` commands: ports, clips, routes, auto-route, clip suggestion, WireViz sync, DRC, BOM, nailboard, build guide). Encodes aerospace/robotics best practices (NASA-STD-8739.4, IPC/WHMA-A-620, AS50881) so harnesses never float mid-air, block PCBs/heatsinks, cross bare sheet metal, or miss netlist wires.
---

# SolidCraft Wiring & Cable Harnesses

## Overview
A production robotics wire harness is **logical connectivity + physically supported 3D geometry + deterministic DRC + human-eye serviceability**. Never hand-type floating `Branch` waypoints and stop just because B-Rep clearance is `0.0 mm³` — a wire floating 40 mm above a heatsink or hanging outside the chassis floor can have zero B-Rep collisions and still be an unbuildable failure.

Follow **Option A (Aerospace / Mobile Robotics Best Practice)**:
- Hug chassis walls, decks, and trays with **smooth, natural large-radius sweeps** (`R >= 5–10× OD` for heavy power cable; never force stiff `8/10 AWG` into artificial tight 90° kinks).
- Clamp static runs every `<= 150 mm` (`<= 120 mm` for `<= 10 AWG` heavy copper) onto real backed frame faces with verified M4 edge margin.
- Keep PCBs, terminal studs, fasteners, and ESC/compute heatsinks 100% unobstructed.
- Separate sensitive signal bundles (`CAN`, `USB`, `Ethernet`, `Hall`, `TDM`) from `<= 12 AWG` high-current switching/battery leads (`>= 10 mm` parallel gap, or cross at ~90°).
- Protect every thin sheet-metal cutout crossing with a rubber grommet / edge-guard clip or corrugated conduit.

---

## Stage 1 — Plan Before Placing a Single Wire
1. **Verify 100% netlist & hardware completeness FIRST:**
   - Cross-check the BOM / schematic / WireViz YAML against placed 3D components. Every connector, inline fuse holder, WAGO/splice block, motor lead, and bulkhead port in scope MUST exist as a real 3D body + `HarnessPort` BEFORE routing.
   - Check `PORTS.json` / `kicad_ports.json` (`harness.library.list`) for exact pin pitches, `connector_id`, `pad_normal`, `exit_dir`, and `plating` (never mix Tin ↔ Gold!).
2. **Define explicit Keepout & Envelope Zones:**
   - **Chassis stay-inside envelope (`keep_inside_bounds` / `keep_inside`):** Every wire must stay strictly inside the chassis floor/shell perimeter (away from wheels, casters, and outer panels).
   - **PCB service keepouts (`keepout_zones`):** Reserve `>= 25 mm` clear volume above every PCB (`XG-BASE-PDB-V2`, etc.) so boards can be probed and swapped without fighting looms.
   - **Thermal keepouts (`keepout_zones`):** Reserve `>= 25 mm` above heatsinks (ESC / VESC / compute fans) — never arch signal or silicone wire over hot fins.
3. **Partition at mechanical disconnect planes:**
   - Split harnesses cleanly at bulkheads, blind-mate dock connectors, and service-panel interfaces so most whips are 1:1 point-to-point cables (`$8–$35` MOQ=1 fab) instead of monolithic spiderwebs.

---

## Stage 2 — Programmatic Creation Workflow
1. **Load/set logical netlist:** `harness.netlist.set` or `harness.wireviz.import`.
2. **Place all `HarnessPort`s with exact `connector_id` and `pad_normal`:**
   - Ring lugs (`TangentToPad`): `exit_dir` MUST lie in the stud pad plane (perpendicular to `pad_normal`) with `>= 24 mm` overhead socket-wrench clearance along `+pad_normal`.
   - Plugs/headers (`FixedAxial`): `exit_dir` MUST match `pad_normal` with straight `stub_length >= max(0.5 * OD, 8 mm)` and `mating_clearance` for finger unplug.
   - Place physical terminal boots on **both** `BATT+` and `BATT-` high-current studs (never leave bare live bolts beside signal wires).
   - Mount inline fuse holders and WAGO splices physically onto chassis brackets/holders — never leave a splice hanging in mid-air.
3. **Route using `harness.route.auto` (do NOT guess mid-air coordinates):**
   - Pass `keep_inside_bounds` (or `keep_inside`), `keepout_zones` (PCB + heatsink + wheel zones), `wall_bodies`, `wall_hug_weight: 0.8..1.2`, `wall_hug_band_mm: 20.0`, `smooth_natural: true`, `avoid_existing_harnesses: true`, and `emi_avoid_mm: 10.0`.
   - Route heavy power trunks (`<= 12 AWG`) first on their dedicated wall/floor corridor (e.g., parallel stacked in a multi-slot printed comb clip along the battery wall), then route sensitive signals (`CAN`, `USB`, `Hall`, `E-Stop`) on a separated perimeter lane.
4. **Place clamps programmatically with `harness.clips.suggest`:**
   - Run `harness.clips.suggest {"harness": ..., "max_span_mm": 130, "max_wire_standoff_mm": 22, "min_edge_margin_mm": 3.5}` to find backed structural faces with verified M4 hole margins automatically.
   - Apply (`apply: true`) or add custom printed multi-slot combs/perimeter channels where `unresolved_spans` indicates no nearby flat plate.
   - Add explicit grommet/edge-guard clips wherever a wire passes through a thin sheet-metal cutout.

---

## Stage 3 — Programmatic Validation (`harness.check` — Zero Tolerance)
Run `harness.check` with **all robotics checks enabled** (pass the same `keepout_zones` and `keep_inside_bounds` used in creation, plus `sweep_joints` for any moving mechanism!):
- `bend_violations == 0` (exact interval-certified `R_min` on both bundle and individual wires)
- `clearance_hits == 0` (`0.0 mm³` overlap, `>= 2.0 mm` clearance)
- `port_exit_violations == 0` (straight stubs, tangent ring lugs, socket-wrench access, AWG/OD crimp cavity fit, unplug clearance)
- `clip_anchor_violations == 0` (zero floating clips, zero edge overhangs, zero floating breakouts)
- `unsupported_span_violations == 0` (`<= 150 mm` static, `<= 120 mm` for `<= 10 AWG`)
- `floating_wire_violations == 0` (zero static mid-spans floating `> 25 mm` off structure for `> 60 mm`)
- `keepout_violations == 0` (zero PCB/heatsink intrusions, zero outside-chassis escapes)
- `edge_protection_violations == 0` (zero unprotected plunges through sharp sheet-metal cutouts)
- `emi_violations == 0` (zero `<= 12 AWG` power parallel `< 10 mm` beside sensitive signals for `> 50 mm`)
- `completeness_violations == 0` (100% of scoped netlist wires routed and ports placed)
- `plating_mismatches == 0` and `mate_violations == 0` (zero Tin↔Gold mixing, zero illegal double-crimps)

---

## Stage 4 — Agentic Visual Critic Sign-Off (Mandatory 6-View Check)
Programmatic DRC cannot verify every human-craft detail. Before declaring a harness done, capture and inspect **6 mandatory camera angles** (both solid-sheath and peeled-sheath modes):
1. **Full 3/4 Overview** — verify nothing hangs outside the chassis footprint, near wheels/casters, or through bare cutouts.
2. **PCB Top-Down Close-Up** — verify zero wires arch over components, test points, or mounting screws.
3. **Heavy Power / Contactor / Fuse Macro** — verify parallel stacked lanes, flat ring lugs, overhead socket access, and boots on **both** battery terminals (`BATT+` and `BATT-`).
4. **Service Bay / Inline Hardware Macro** — verify switches, WAGO splices, and inline fuse holders are physically mounted (not dangling) and leads are captured.
5. **ESC / Heatsink / Motor Lead Macro** — verify zero wires hover over cooling fins and motor phase/Hall leads clear rotating/fork geometry.
6. **Top Deck / Cover Interface Macro** — verify no loose leads cross open decks where a lid or hand could pinch them, and no ugly sheath butt-seam gaps exist.

## Stage 5 — Manufacturing & Mechanical CAD Back-Sync
- Export BOM (`harness.bom`), 1:1 nailboard (`harness.nailboard.export`), and build guide (`harness.guide.export`).
- Sync exact 3D cut lengths back to WireViz (`harness.wireviz.sync`).
- Push every `mounting_holes` coordinate from `harness.check` (P-clamp M4 holes, comb mounts, grommet cutouts) back into the sheet-metal/printed part `.sc` files before ordering fab metal!
