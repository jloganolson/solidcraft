# Native 3D Wire & Cable Harness Engine

This fork adds a **native, deterministic 3D wire & cable harness engine** to SolidCraft (CLI, MCP server, and headless batch workflows — experimental fork, no desktop GUI dialogs yet), designed for robotics, industrial machinery, and aerospace-grade harnesses following **IPC/WHMA-A-620**, **NASA-STD-8739.4**, and **AS50881**.

Unlike ad-hoc spline tubes, every harness in this engine combines:

1. **Logical Netlist + Pin-to-Pin Wire Graph** (`harness.netlist.set` or bi-directional comment-preserving **WireViz YAML** import/sync)
2. **Exact Physical 3D Geometry** — individual color-coded IEC wires with true circle-packed cross-sections, peelable PET/loom sheathing with heat-shrink end cuffs, realistic 3D connector housings, stacked bolted ring-lug hardware (eye + washer + hex nut + tapered heat-shrink sleeve), and chassis-seated P-clamp collars
3. **18-Check Deterministic B-Rep & Electrical DRC** (`harness.check`) — interval-certified bend radius (bundle + individual wires), fast AABB-pruned exact B-Rep solid clearance against all chassis/component solids **plus intra-harness foreign-sheath collision detection**, universal port seating (`port_floating`), planar face-normal exit alignment (`port_exit_not_face_normal`), straight hardware exit extent (`wire_exits_side_of_housing`), tangent ring lugs + overhead wrench access, crimp AWG/OD cavity limits, clip anchoring, edge margins, **and clip standoff vs. routed bundle+braid outer radius (`standoff_too_small`)**, unsupported span spacing, mid-span floating-wire detection, keepout & chassis-envelope containment, sheet-metal cutout edge protection, power-vs-signal EMI proximity, plating parity, multi-pose kinematic joint sweeps (`sweep_joints`), **unbundled wire-to-wire X-crossing detection (`wire_crossing_violations`)**, and **adjacent P-clamp bolt/wrench crowding detection (`clip_crowding_violations`)**
4. **Deterministic Auto-Routing, Relaxation & Clamp Placement** (`harness.route.auto` with same-class `trunk_attract_weight`, `harness.route.relax`, `harness.clips.suggest` with orthogonal axis snapping & shared multi-wire clamp clustering)
5. **Extensible Runtime Connector Catalog** (`harness.library.list`, `harness.library.load`)
6. **Manufacturing Deliverables** — structured BOM + From-To cut list (`harness.bom`), 1:1 collision-free 2D nailboard drawings with automatic dense-cluster label repulsion and leader lines (`harness.nailboard.export` → SVG / DXF / PDF / PNG), and step-by-step builder guides (`harness.guide.export` → HTML / Markdown)
7. **Bundled AI Agentic Workflow** (`skills/solidcraft-harness/SKILL.md`) pairing the deterministic Rust engine with a structured 5-stage visual-critic workflow over MCP.

---

## Command Reference (`harness.*`)

| Command | Purpose |
|---|---|
| `harness.library.list` | List all built-in (20+ robotics families) and custom runtime connector definitions, plus optional `PORTS.json`. |
| `harness.library.load` | Load project-local custom connector specs from JSON (`path` and/or inline `connectors` array) with AWG/OD crimp windows, plating, exit mode, and clearances. |
| `harness.netlist.set` / `get` | Author or inspect the document's logical netlist (connectors, cables, pin-to-pin connections, direct mates) in native JSON. |
| `harness.wireviz.import` / `sync` | Import WireViz `.yml` netlists and sync exact 3D arc + slack cut lengths back into YAML without disturbing comments. |
| `harness.port.create` / `edit` / `delete` / `list` | Place connector C-Points (`FixedAxial` plugs/headers/barrels/grommets or `TangentToPad` bolted ring lugs) anchored to real solid faces or coordinates. |
| `harness.clip.create` / `edit` / `delete` | Place routing R-Points / P-clamps / strain-relief anchors with aperture OD limits and structural face offsets. |
| `harness.route.create` / `edit` / `delete` | Build and edit branching 3D spline harness trees with individual multi-wire sweeps, peelable PET/loom coverings (`solid` / `translucent` / `peeled` / `hidden`), and per-segment lay modes (`auto` / `parallel` / `twisted` / `braided`). |
| `harness.route.auto` | Obstacle-aware 3D auto-router honoring `keep_inside_bounds`, `keepout_zones`, `wall_bodies` hugging, `trunk_attract_weight` same-class highway bundling, `avoid_existing_harnesses`, and `emi_avoid_mm` power-vs-signal separation. |
| `harness.route.relax` | Deterministic post-route solver that auto-clocks `TangentToPad` ring lugs toward their first branch/clip and iteratively relaxes waypoints, branch tangents, and branch offsets until bend violations reach zero (`apply: false` supported for dry-run previews). |
| `harness.clips.suggest` | Automatically discover backed structural frame faces with verified M4 edge margins along unsupported spans, snap bulkhead axes orthogonally (`snap_orthogonal`), cluster parallel spans into shared multi-wire clamps (`merge_within_mm`), and optionally place P-clamps (`apply: true`). |
| `harness.check` | Run the full 18-check deterministic electrical + B-Rep mechanical + harness self-hygiene + kinematic joint-sweep DRC suite and emit frame mounting-hole coordinates. |
| `harness.bom` | Export exact 3D cut-length wire lists, spool rollups, connector/terminal BOMs, and harness copper + total mass (JSON / CSV). |
| `harness.nailboard.export` | Flatten 3D harness trees to collision-free 1:1 2D nailboards with bend compensation, dense-cluster label repulsion + leader lines, calibration scale bar, From-To table, and title block (SVG / DXF / PDF / PNG). |
| `harness.guide.export` | Generate a complete naive-builder HTML or Markdown fabrication & chassis installation guide with step-by-step checklist and M4 clamp drill table. |

---

## The 18 Deterministic DRC Checks (`harness.check`)

1. **Exact Bend Radius (`bend_violations`)** — interval-certified minimum curvature radius `R_min >= max(k_bend * OD, floor)` on both bundle centerlines and every individual packed conductor.
2. **Clip Aperture Fill (`clip_fill_violations`)** — bundle OD including outer covering must fit inside every clip's `max_bundle_od`.
3. **Dynamic Strain Relief (`dynamic_strain_violations`)** — moving (`is_dynamic: true`) segments must be bracketed by `is_strain_relief: true` clips on both sides.
4. **Contact Plating Parity (`plating_mismatches`)** — forbids Tin↔Gold contact mixing across mated pairs.
5. **Connector Mate Alignment & Double-Crimp (`mate_violations`)** — verifies direct mates are co-located, opposing-axis, and free of illegal single-cavity double-crimps.
6. **Universal Port Seating (`port_floating`)** — RingLug bottom eyes must sit flush (`<= 1.0 mm`) on real terminal pads (never perched up on a bare threaded stud shaft); plugs, headers, barrels, and inline fuse ports must seat on real solid geometry (`<= 2.5 mm`).
7. **Planar Face-Normal Exit Alignment (`port_exit_not_face_normal`)** — non-RingLug ports seated on planar housing/bulkhead faces must exit within `<= 12°` of the face outward normal (catches skewed diagonal side-wall stabs while allowing `~90°` right-angle PCB headers).
8. **Universal Straight Hardware Exit Extent (`wire_exits_side_of_housing`)** — spline straight stubs are coupled to each port's 3D hardware length (ring-lug barrel + tapered sleeve, Molex/JST housing, barrel plug, grommet boot) and verified to stay within `<= 12°` of `exit_dir` across the hardware exit zone.
9. **Ring-Lug Tangent Exit & Wrench Access (`ring_lug_non_tangent_exit`, `ring_lug_bolt_access_blocked`)** — enforces flat tangent exits on bolted studs and `>= 24 mm` unobstructed overhead socket-wrench clearance along `+pad_normal`.
10. **Crimp Contact AWG & Jacket OD Cavity (`crimp_awg_mismatch`, `wire_od_exceeds_cavity`)** — checks every wire against its built-in or user-loaded connector family's approved crimp contact specs.
11. **Fast Exact B-Rep Solid & Foreign-Sheath Clearance (`clearance_hits`)** — uses AABB-pruned exact solidcore B-Rep interference (`clearance_mm: 0.0` default, or `inspect.clearance` when `clearance_mm > 0`) to prove `0.0 mm³` overlap across **all wires and all sheaths** vs. every non-harness chassis/PCB/mechanical solid, **and** verifies no individual wire pierces a braided/conduit sheath belonging to another segment.
12. **Clip Structural Anchoring, Edge Margin & Standoff (`clip_anchor_violations`)** — catches floating clips, overhanging sheet-metal edges, unsupported mid-air breakouts, **and undersized clip standoffs (`standoff_too_small`) where `normal_offset < routed_outer_radius` (including braid wall)**, while reporting exact M4 mounting hole coordinates.
13. **Unsupported Span & Mid-Span Floating Wires (`unsupported_span_violations`, `floating_wire_violations`)** — enforces `<= 150 mm` clamp spacing (`<= 120 mm` for `<= 10 AWG`) and catches static mid-spans floating `> 25 mm` off structure.
14. **Keepout Zones, Chassis Envelope, Edge Protection & EMI (`keepout_violations`, `edge_protection_violations`, `emi_violations`)** — protects PCB/heatsink service volumes, keeps wires inside outer shell bounds, requires grommets/conduit at thin sheet-metal cutouts, and separates `<= 12 AWG` power from sensitive signal cables (`>= 10 mm`).
15. **Netlist Completeness & Dynamic Joint Sweeps (`completeness_violations`, `over_stretch_violations`)** — verifies 100% of scoped netlist connections are routed and sweeps articulated assembly joints (`sweep_joints`) to prove zero over-stretch or interference across the full range of motion.
16. **Unbundled Wire Crossing & Self-Collision (`wire_crossing_violations`)** — checks exact 3D segment-to-segment distance across all non-incident, non-clip-sharing harness segments (`min_wire_crossing_gap_mm`, default `1.5 mm`), catching physically impossible coplanar bulkhead X-crossings and wire-through-wire jumps.
17. **Adjacent P-Clamp Crowding & Wrench Clearance (`clip_crowding_violations`)** — enforces realistic M4 bolt/socket-driver spacing between adjacent clamps (`min_clip_spacing_mm`, default `26.0 mm` on the same mounting plane/body), prompting consolidation into shared multi-wire clamps instead of tightly crowded lone clamps.
18. **Clip Standoff vs. Bundle+Braid Outer Radius (`standoff_too_small`)** — enforces `clip.normal_offset >= (bundle_od + 2 * covering_wall) / 2` so surface-mounted P-clamps never sink covered trunks into bulkhead walls or rails.

---

## Custom Connector Catalog (`harness.library.load`)

Add project-specific connectors (Deutsch DT, Amphenol AT, M12 circular, Harting, etc.) without recompiling by loading a JSON file at the start of any batch script or MCP session:

```json
{
  "connectors": [
    {
      "id": "deutsch_dt06_4s",
      "family": "TE Deutsch DT06-4S Sealed 4-Pin Plug",
      "gender": "plug",
      "exit_mode": "fixed_axial",
      "default_plating": "nickel",
      "min_stub_mm": 14.0,
      "mating_clearance_mm": 28.0,
      "mating_ids": ["deutsch_dt04_4p"],
      "crimp_contacts": [
        { "mpn": "0462-201-16141", "awg_min": 16, "awg_max": 20, "max_od_mm": 3.4, "plating": "nickel" }
      ]
    }
  ]
}
```

Then invoke:

```json
{ "command": "harness.library.load", "params": { "path": "examples/harness/sample_connectors.json" } }
```

All custom entries immediately appear in `harness.library.list`, auto-populate `stub_length` / `plating` / `terminal_mpn` in `harness.port.create`, and enforce their AWG & jacket OD limits in `harness.check`.

---

## Verified Examples

Three self-contained, open-source examples live under [`examples/harness/`](../examples/harness/):

1. **`examples/harness/rover_power_box.json`** — Complete 24 V rover power distribution enclosure (battery studs → main fuse → disconnect switch → contactor → dual motor driver & compute board) demonstrating stacked multi-wire ring lugs, Molex/JST plugs, `harness.route.auto`, `harness.route.relax`, `harness.clips.suggest`, peelable PET sheathing, `0`-violation 15-check DRC, 1:1 nailboard SVG, and HTML build guide.
2. **`examples/harness/robot_arm_hinge.json`** — Dynamic 2-link articulated robot arm joint with a flexing S-loop sensor/motor loom verified across a 6-pose kinematic `sweep_joints` DRC pass with dual strain-relief clamps.
3. **`examples/harness/wireviz_custom_catalog.json`** (with `sample_wireviz.yml` and `sample_connectors.json`) — End-to-end WireViz YAML import + custom runtime connector catalog (`harness.library.load`) + DRC + length back-sync + nailboard & guide export.

Run any example headlessly:

```sh
solidcraft-cli run examples/harness/rover_power_box.json
```

---

## AI Agent Workflow (MCP)

Bundle the included agent skill [`skills/solidcraft-harness/SKILL.md`](../skills/solidcraft-harness/SKILL.md) with your MCP client (`solidcraft-cli mcp`) to enforce the full 5-stage engineering workflow:

1. **Plan, Backbone Topology & Placement-Before-Routing** (declare trunk highways, group inline fuses on the matching feed/load side to avoid ratsnest crossings, keepouts, stay-inside bounds, real multi-feature enclosures)
2. **Programmatic Authoring** (`harness.library.load` → `harness.port.create` → `harness.route.auto` with `trunk_attract_weight` → `harness.route.relax` → `harness.clips.suggest` with orthogonal snapping & shared-clamp merging)
3. **Zero-Tolerance 18-Check DRC** (`harness.check` — NEVER disable `check_clearance`)
4. **6-View Shop-Floor Technician Visual Critic Review** (solid + peeled sheath views + zoomed port macros + fastener/clamp ergonomics)
5. **Manufacturing Export & Mechanical Back-Sync** (BOM, 1:1 nailboard, HTML guide, WireViz length sync, and M4 clamp drill holes).
