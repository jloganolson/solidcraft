---
name: solidcraft-harness
description: Use when creating, routing, editing, or validating 3D wiring and cable harnesses in SolidCraft through its MCP server (`harness.*` commands: ports, clips, routes, auto-route, relax, clip suggestion, custom connector catalog, WireViz sync, DRC, BOM, nailboard, build guide). Encodes aerospace/robotics best practices (NASA-STD-8739.4, IPC/WHMA-A-620, AS50881) so harnesses never float mid-air, block PCBs/heatsinks, cross bare sheet metal, exit housing walls at skewed angles, or miss netlist wires.
---

# SolidCraft Wiring & Cable Harnesses

## Overview
A production robotics wire harness is **logical connectivity + physically supported 3D geometry + deterministic DRC + human-eye serviceability**. Never hand-type floating `Branch` waypoints and stop just because B-Rep clearance is `0.0 mm³` — a wire floating 40 mm above a heatsink or hanging outside the chassis floor can have zero B-Rep collisions and still be an unbuildable failure.

Follow **Aerospace / Mobile Robotics Best Practice**:
- Hug chassis walls, decks, and trays with **smooth, natural large-radius sweeps** (`R >= 5–10× OD` for heavy power cable; never force stiff `8/10 AWG` into artificial tight 90° kinks).
- Clamp static runs every `<= 150 mm` (`<= 120 mm` for `<= 10 AWG` heavy copper) onto real backed frame faces using the **right restraint `clip_kind`** for the substrate and wire gauge (never blanket every light signal or 3D-printed wall with bolted M4 P-clamps).
- Keep PCBs, terminal studs, fasteners, and ESC/compute heatsinks 100% unobstructed.
- Separate sensitive signal bundles (`CAN`, `USB`, `Ethernet`, `Hall`, `TDM`) from `<= 12 AWG` high-current switching/battery leads (`>= 10 mm` parallel gap, or cross at ~90°).
- Protect every thin sheet-metal cutout crossing with a rubber grommet / edge-guard clip or corrugated conduit.
- Never represent inline fuse holders, terminal boots, or junction blocks as crude 6-face boxes — model real multi-feature enclosures with face-normal strain-relief wire exits.

---

## Stage 1 — Plan Before Placing a Single Wire
1. **Verify 100% netlist, connector catalog, & hardware completeness FIRST:**
   - Cross-check the BOM / schematic / WireViz YAML against placed 3D components. Every connector, inline fuse holder, splice block, motor lead, and bulkhead port in scope MUST exist as a real multi-feature 3D body + `HarnessPort` BEFORE routing.
   - Load any project-specific connectors (Deutsch DT, Amphenol, M12, custom headers) using `harness.library.load` so their exact AWG/OD crimp windows, plating, and clearances are enforced automatically.
   - Check `harness.library.list` (and any `PORTS.json` / `kicad_ports.json`) for exact pin pitches, `connector_id`, `pad_normal`, `exit_dir`, and `plating` (never mix Tin ↔ Gold!).
2. **Define explicit Keepout & Envelope Zones:**
   - **Chassis stay-inside envelope (`keep_inside_bounds` / `keep_inside`):** Every wire must stay strictly inside the chassis floor/shell perimeter (away from wheels, casters, and outer panels).
   - **PCB service keepouts (`keepout_zones`):** Reserve `>= 25 mm` clear volume above every PCB so boards can be probed and swapped without fighting looms.
   - **Thermal keepouts (`keepout_zones`):** Reserve `>= 25 mm` above heatsinks (ESC / motor driver / compute fans) — never arch signal or silicone wire over hot fins.
3. **Backbone-First Topology & Placement-Before-Routing (Eliminate Spaghetti Before Sweeping):**
   - **Declare trunk highways FIRST:** On every bulkhead, deck, or wall, sketch clean orthogonal horizontal/vertical trunk corridors before placing individual wires or clips — never route independent point-to-point diagonals across open walls.
   - **Placement-before-routing (ratsnest check):** Place inline fuse holders, splices, and relays on the *same side* of major vertical/horizontal trunks as their source/load ports, grouped into one serviceable bank. Never place a fuse east of a heavy battery trunk if its feed originates west of that trunk.
   - **Consolidate into shared multi-wire clamps:** Prefer one shared multi-wire P-clamp or aligned comb row over multiple lone single-wire clamps bolted at clashing diagonal angles.
4. **Partition at mechanical disconnect planes:**
   - Split harnesses cleanly at bulkheads, blind-mate dock connectors, and service-panel interfaces so most whips are 1:1 point-to-point cables instead of monolithic spiderwebs.

---

## Stage 2 — Programmatic Creation Workflow
1. **Load custom connectors & logical netlist:** `harness.library.load` (if needed) + `harness.netlist.set` or `harness.wireviz.import`.
2. **Place all `HarnessPort`s flush on real solid faces with exact `connector_id` and `pad_normal`:**
   - **Universal Port Seating (`port_floating`):** Every port MUST sit flush on its real mating solid — RingLug bottom face flush on the stud shoulder (`<= 1.0 mm`, never perched up on a bare threaded stud shaft), and Molex/JST/KF301/XT60/WAGO/Barrel/Fuse ports seated on their physical connector/header/bulkhead face (`<= 2.5 mm`).
   - **Planar Face-Normal Exit (`port_exit_not_face_normal`):** Non-RingLug ports on planar housing/bulkhead faces MUST exit aligned with the face outward normal (`<= 12°`) — never stab a wire out of a flat side wall at a 30°–50° diagonal. (Right-angle PCB headers sitting on a board plane and exiting horizontally at `~90°` are handled cleanly.)
   - **Universal Hardware Exit Extent (`wire_exits_side_of_housing`):** SolidCraft couples every port's straight wire stub to the full axial length of its 3D hardware solid (single- or multi-wire stacked ring-lug barrel + heat-shrink sleeve, Molex/JST housing, DC barrel, or grommet boot) — leave clean room along `exit_dir` so wires never bend inside or clip out of any termination body.
   - Ring lugs (`TangentToPad`): `exit_dir` MUST lie in the stud pad plane (perpendicular to `pad_normal`) with `>= 24 mm` overhead socket-wrench clearance along `+pad_normal`.
   - Plugs/headers (`FixedAxial`): `exit_dir` MUST match `pad_normal` with straight `stub_length >= max(0.5 * OD, 8 mm)` and `mating_clearance` for finger unplug.
   - Place contoured terminal boots on **both** `BATT+` and `BATT-` high-current studs (never leave bare live bolts beside signal wires).
   - Mount inline fuse holders and splices physically onto chassis brackets/holders — never leave a splice hanging in mid-air.
3. **Route using `harness.route.auto` + `harness.route.relax` (do NOT hand-tweak coordinates first):**
   - Pass `keep_inside_bounds` (or `keep_inside`), `keepout_zones` (PCB + heatsink + wheel zones), `wall_bodies`, `wall_hug_weight: 0.8..1.2`, `wall_hug_band_mm: 20.0`, `trunk_attract_weight: 0.35..0.8` (pulls same-class wires onto existing trunk highways instead of scattering lone diagonals), `smooth_natural: true`, `avoid_existing_harnesses: true`, and `emi_avoid_mm: 10.0`.
   - Route heavy power trunks (`<= 12 AWG`) first on their dedicated wall/floor corridor (e.g., orthogonal vertical/horizontal lanes along the battery wall), then route sensitive signals (`CAN`, `USB`, `Hall`, `E-Stop`) on a separated perimeter lane.
   - Run **`harness.route.relax`** (`{"harness": ..., "apply": true}`) immediately after routing to deterministically auto-clock RingLug `exit_dir`s tangent to `pad_normal` toward their first branch/clip and iteratively smooth waypoints/branch tangents until bend violations drop to zero.
4. **Choose the right restraint `clip_kind` and place clamps with `harness.clips.suggest`:**
   Every `harness.clip.create` / `harness.clip.edit` accepts `clip_kind` (default `"p_clamp"`) and optional `standoff_mm`. Match the restraint to the **wire gauge, dynamic load, and mounting substrate** — do NOT bolt M4 P-clamps everywhere:

   | `clip_kind` | Physical Hardware | When to Use | `mounting_holes` & Fab Output | Crowding Clearance |
   |---|---|---|---|---|
   | `p_clamp` *(default)* | Cushioned Adel / McMaster `3225T` bolted M4 P-clamp | Heavy power (`<= 10–12 AWG`), hot/high-vibration runs, and dynamic strain relief (`is_strain_relief: true`) on metal structure | `Ø4.5 mm` M4 bolt hole + lateral ear edge-margin check (`1` bolted clamp) | `>= 26 mm` (7 mm socket wrench) |
   | `printed_saddle` | Integral 3D-printed ASA/PETG-CF U-cradle + zip-tie tunnel | **ALL 3D-printed walls/trays/combs (`P1S_*`, printed brackets)** — NEVER bolt M4 P-clamps into 2–4 mm plastic! | `0` bolt holes (feature built directly into printed part; zero M4 hardware/insert tax) | `>= 11 mm` |
   | `fir_tree` | Push-mount `Ø6.5 mm` fir-tree cable tie (e.g. `T50RFT6` `0.7–3.0/6.0 mm` grip, or `T50RFT6LG` long-stem `3.0–7.0 mm` grip for thick `4.75 mm` plates) | Light `>= 18 AWG` signals or medium `16–18 AWG` aux power on sheet metal — **especially thick plates `> 2.0 mm`** (`3.43 mm` steel / `4.75 mm` Al) where narrow slots violate laser cut-width | Single `Ø6.5 mm` snap-in hole (`0` bolts, `0` nuts, **`>= 5.5 mm` center-to-edge margin** → `>= 2.25 mm` metal wall) | `>= 14 mm` |
   | `zip_tie_bridge` | Laser-cut dual-slot zip-tie bridge (`4.5 × 2.0 mm` slots — **thin sheet `<= 2.0 mm` / `14–18 ga` ONLY!**) | Light `>= 18 AWG` signal runs on thin laser-cut sheet metal `<= 2.0 mm` (zero fastener hardware; `> 2.05 mm` triggers a `zip_tie_bridge_thick_plate` DFM advisory — use `fir_tree` instead!) | `0` round bolt holes; emits `slot_size_mm: [4.5, 2.0]` dual-slot metadata | `>= 12 mm` |
   | `grommet` | Heyco / EPDM snap-in passthrough bushing | **Every thin sheet-metal bulkhead cutout crossing** — directly satisfies `edge_protection_violations` regardless of `normal_offset` | Exact panel bore `ceil(actual_od + 3.0) mm` | `>= max(actual_od + 8, 12) mm` |

   - Run `harness.clips.suggest {"harness": ..., "max_span_mm": 130, "max_wire_standoff_mm": 22, "min_edge_margin_mm": 3.5, "snap_orthogonal": true, "merge_within_mm": 28, "printed_bodies": [...]}` — it automatically recommends `printed_saddle` on printed plastic bodies (`printed_bodies` or `P1S_*`/`printed`/`comb`/`tophat`/`holddown`), `zip_tie_bridge` for static `>= 18 AWG` signal-only runs on thin metal (`<= 2.05 mm`), `fir_tree` for static `>= 18 AWG` runs on thicker metal (`> 2.05 mm`, enforcing `>= 5.5 mm` center-to-edge margin), and `p_clamp` for `<= 16 AWG` / heavy power / dynamic `is_strain_relief` runs (each suggestion returns `clip_kind` + `hole_diameter_mm`).
   - Apply (`apply: true`) or add custom `printed_saddle` multi-slot combs/perimeter channels where `unresolved_spans` indicates no nearby flat plate.
   - Always pass `clip_kind: "grommet"` wherever a wire passes through a thin sheet-metal cutout (never leave a cutout grommet classified as a bolted `p_clamp`).
   - Do **not** put `<= 10 AWG` heavy power or `is_strain_relief: true` dynamic anchors on `fir_tree` or `zip_tie_bridge`, and do **not** put `zip_tie_bridge` on metal plates thicker than `2.0 mm` — `harness.check` flags these in `restraint_advisories`.

---

## Stage 3 — Programmatic Validation (`harness.check` — Zero Tolerance, NEVER Disable Clearance)
- **HARD RULE — NEVER pass `check_clearance: false`!** SolidCraft's `harness.check` runs a **Universal All-Pairs 21/21 OCCT B-Rep Solid Interference Gate** (`clearance_mm: 0.0` default, AABB-pruned + Rayon-parallel) across **ALL harness solids** (`wire_*`, `sheath_*`, `sheath_cuff_*`, `clip_*`, `clip_*_strap/_cushion/_standoff`, `port_*`/`_nut`/`_sleeve`/`_boot*`) against **ALL non-harness chassis/component solids** AND **against each other** (`vol >= 0.25 mm³`, reporting `all_pairs_brep_collisions` and per-`pair_class` `brep_collision_counts`). Only strictly localized, topology-verified mating contacts (e.g. `FirTree`/`Grommet` stem in its own `owner_body`, `<= 1.5 mm³` flush clip skin seating, `<= 1.0 mm³` own-clip wrap, `<= 4.0 mm` shared-node sheath butt joint, `<= 5.0 mm` shared-branch transition) are exempted — **OWN-SHEATH WIRE PIERCING IS NEVER EXEMPTED** (both `:sheath_*` and `:sheath_cuff_*` are true hollow annular tubes: owned wires staying inside the bore have `0.0 mm³` intersection; piercing the wall or escaping outside `r_outer` fails P0 `wire_pierces_own_sheath`!). ANY `wire_pierces_own_sheath`, `own_clip_bite > 1.0 mm³`, foreign `clip_strap × wire`, foreign `port × wire`, mid-span `sheath × sheath`, `wire × wire` B-Rep overlap, or `> 1.5 mm³` chassis penetration FAILS P0. Turning `check_clearance` off blinds you to real solid collisions.
- **HARD RULE — Full BOM Mounted-Component Completeness:** `completeness_violations == 0` only verifies wires declared inside the netlist. Always cross-check **every electronic/sensor component physically mounted in the assembly** (including off-the-shelf USB-C / Ethernet / camera patch cables, e.g. depth camera → compute) so no mounted hardware is left unmodeled or uncabled.
- Run `harness.check` with **all 23 robotics & physics checks enabled** (pass the same `keepout_zones` and `keep_inside_bounds` used in creation, plus `sweep_joints` for any moving mechanism!):
- `bend_violations == 0` (exact interval-certified `R_min` on both bundle and individual wires)
- **`hairpin_junction_violations == 0`** (Hard P0: zero inter-segment hairpin / back-fold turns `> 104.5°` / `t_in · t_out < -0.25` at shared `Branch`/`Waypoint`/`Clip` nodes, checked on raw segment tangents before `CornerFillet` smoothing)
- **`unrestrained_breakout_violations == 0`** (Hard P0: zero sharp `> 75°` turns at non-clip `Branch` nodes lacking a capturing `HarnessClip` within `45 mm` along either incident segment or a port within `35 mm`; `60°–75°` unrestrained turns emit a `port_strain_advisories` warning)
- **`sheath_inflation_violations == 0`** (Hard P0: swept `:sheath_<seg_id>` outer radius must stay `<= effective_covered_radius_mm * 1.45 + 1.5 mm`, blocking wide connector pin fan-outs from ballooning trunk sleeves into step cliffs)
- **`wire_overlap_violations == 0`** (Hard P0: zero bare wire-to-wire physical interpenetration beyond `stub_length + 6 mm` from shared ports — catches both distinct segments crossing out of a shared port and untwisted intra-segment pin-swap X-crossings)
- **`clearance_hits == 0` (`all_pairs_brep_collisions == 0`, `brep_collision_counts` empty):** Universal 21/21 OCCT B-Rep solid interference gate across ALL wires + sheaths + clips + zip-tie straps + port hardware vs. ALL chassis/component solids AND against each other (`vol >= 0.25 mm³`; zero `own_clip_bite > 1.0 mm³`, zero foreign `clip_strap × wire`, zero foreign `port × wire`, zero mid-span `sheath × sheath`, zero `wire × wire` B-Rep overlaps, zero blanket `shares_node` or `own_port_stud_contacts` leaks!)
- `port_exit_violations == 0` (universal `port_floating` seating on all lugs/Molex/JST/barrels/fuses, `port_exit_not_face_normal` planar wall exit alignment, `wire_exits_side_of_housing` straight hardware exit, tangent ring lugs, socket-wrench access, AWG/OD crimp cavity fit, unplug clearance)
- **`clip_anchor_violations == 0`** (zero floating clips, zero edge overhangs, zero **`clip_footprint_overhang`** base overhangs on narrow rails, zero **`clip_axis_tilted`** surface clips tilted `> 6.9°` / `|axis · n| > 0.12`, zero floating breakouts, **AND zero `standoff_too_small` clips** where `normal_offset < min_clip_standoff_mm(clip_kind, effective_covered_od_mm)` incl. `+1.0 mm` cradle floor on `printed_saddle`)
- `unsupported_span_violations == 0` (`<= 150 mm` static, `<= 120 mm` for `<= 10 AWG`; satisfied by all 5 valid `clip_kind`s)
- `floating_wire_violations == 0` (zero static mid-spans floating `> 25 mm` off structure for `> 60 mm`)
- `keepout_violations == 0` (zero PCB/heatsink intrusions, zero outside-chassis escapes)
- `edge_protection_violations == 0` (zero unprotected plunges through sharp sheet-metal cutouts; `clip_kind: "grommet"` satisfies this directly)
- `emi_violations == 0` (zero `<= 12 AWG` power parallel `< 10 mm` beside sensitive signals for `> 50 mm`)
- `completeness_violations == 0` (100% of scoped netlist wires routed and ports placed)
- `plating_mismatches == 0` and `mate_violations == 0` (zero Tin↔Gold mixing, zero illegal double-crimps)
- **`wire_crossing_violations == 0`** (zero unbundled non-shared segments colliding or X-crossing within `< 1.5 mm` on panels or in mid-air)
- **`clip_crowding_violations == 0`** (scales by `clip_kind`: `26 mm` wrench clearance for `p_clamp`, `14 mm` for `fir_tree`, `12 mm` for `zip_tie_bridge`, `11 mm` for `printed_saddle`, `max(actual_od + 8, 12) mm` for `grommet` — merge parallel runs into shared clamps instead!)
- **Port pull-out strain (`port_strain_advisories`) & `3 G` bump-shock vibration physics (`vibration_sag_advisories`, `max_bump_sag_3g_mm`, `min_natural_freq_hz`):** Keep the first clip within `<= 120 mm` of every connector on wires `> 120 mm` (`<= 80 mm` if the wire bends `> 60°` first — critical for unlatched `2.54 mm` DuPont / `JST-PH` headers), and keep static unsupported spans stiff enough that Euler-Bernoulli `3 G` shock sag stays `max_bump_sag_3g_mm <= 6.0 mm` and fundamental transverse resonance stays `min_natural_freq_hz >= 15.0 Hz`.
- **Restraint economy & advisories (`bolted_p_clamps`, `clip_kind_counts`, `restraint_advisories`):** Inspect `bolted_p_clamps` vs total clips and confirm `restraint_advisories` is empty (no `<= 10 AWG` heavy power or `is_strain_relief` anchors on `fir_tree`/`zip_tie_bridge`, and zero bolted M4 `p_clamp`s on 3D-printed walls).

---

## Stage 4 — Agentic Visual & Shop-Floor Technician Critic Sign-Off (Mandatory Unscoped Audit)
Programmatic DRC cannot verify every human-craft detail — and a narrowly-scoped Critic prompt can miss real bugs. Every independent Naive Hardware Critic MUST run:
1. **Unscoped `harness.check(check_clearance: true)`** AND unscoped `inspect.interference(bodies=ALL wires+sheaths, against=ALL non-harness bodies)` — NEVER scope B-Rep interference to only "newly added parts"!
2. **Mounted-Component BOM Audit** — list every PCB, sensor, camera, motor, contactor, fuse, and switch mounted in the assembly and confirm its 3D body AND cable/connector are present (or explicitly deferred by ECO).
3. **6 Mandatory Camera Angles (Solid + Peeled Sheath) with Shop-Floor Technician Neatness Rubric** (*"if you were bolting these clamps with a 7 mm socket wrench and dressing stiff 8 AWG silicone cables by hand, would this panel look clean and be pleasant to assemble?"*):
- **Shop-Floor Neatness Checks:** Zero unbundled diagonal X-crossings on flat bulkheads, zero crowded lone P-clamps bolted at conflicting odd angles, inline fuses grouped in an accessible serviceable bank, parallel runs consolidated into aligned horizontal/vertical shared clamps, and zero unnecessary S-curve detours.
1. **Full 3/4 Overview** — verify nothing hangs outside the chassis footprint, near wheels/casters, or through bare cutouts.
2. **PCB Top-Down Close-Up** — verify zero wires arch over components, test points, or mounting screws.
3. **Heavy Power / Contactor / Fuse Macro** — verify parallel stacked lanes, flat ring lugs (including stacked multi-wire sleeves), overhead socket access, and contoured boots on **both** battery terminals (`BATT+` and `BATT-`).
4. **Service Bay / Inline Hardware Macro** — verify switches, splices, and inline fuse holders are real multi-feature mounted parts (not dangling or abstract boxes) with clean face-normal parallel wire exits.
5. **ESC / Heatsink / Motor Lead Macro** — verify zero wires hover over cooling fins and motor phase/Hall leads clear rotating/fork geometry.
6. **Top Deck / Cover Interface Macro** — verify no loose leads cross open decks where a lid or hand could pinch them, and no ugly sheath butt-seam gaps exist.

## Stage 5 — Manufacturing & Mechanical CAD Back-Sync
- Export BOM (`harness.bom`), 1:1 nailboard (`harness.nailboard.export`), and build guide (`harness.guide.export`).
- Sync exact 3D cut lengths back to WireViz (`harness.wireviz.sync`).
- Push every `mounting_holes` coordinate from `harness.check` back into the sheet-metal/printed part `.sc` files by `clip_kind` before ordering fab metal: `Ø4.5 mm` M4 holes for `p_clamp`, `Ø6.5 mm` snap holes for `fir_tree`, `4.5 × 2.0 mm` dual slots (`slot_size_mm`) for `zip_tie_bridge`, exact `ceil(actual_od + 3.0) mm` bores for `grommet`, and integral molded saddles (`0` bolt holes) for `printed_saddle`!
