//! Typed parameter contracts and structured JSON output schemas for `harness.*` commands
//! (`cmd/harness.rs`).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::types::{FeatureCommon, feature_common};

/// Connector metadata accepted on `harness.port.create` / `harness.port.edit`.
#[derive(Clone, Debug, Default, Deserialize, Serialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ConnectorMetaParam {
    /// Human-readable connector description.
    #[serde(default)]
    pub connector_type: Option<String>,
    /// Gender / subtype (`"female"`, `"male"`, `"M8 Ring"`).
    #[serde(default)]
    pub subtype: Option<String>,
    /// Manufacturer name.
    #[serde(default)]
    pub manufacturer: Option<String>,
    /// Manufacturer part number.
    #[serde(default)]
    pub mpn: Option<String>,
    /// Crimp terminal MPN.
    #[serde(default)]
    pub terminal_mpn: Option<String>,
    /// Pin / cavity count.
    #[serde(default)]
    pub pincount: Option<u32>,
    /// Pin labels in 1-based order.
    #[serde(default)]
    pub pinlabels: Option<Vec<String>>,
    /// Housing color code.
    #[serde(default)]
    pub color: Option<String>,
    /// Contact plating (`"tin"`, `"gold"`, `"silver"`, `"nickel"`).
    #[serde(default)]
    pub plating: Option<String>,
    /// Engineering notes.
    #[serde(default)]
    pub notes: Option<String>,
}

/// Parameters for `harness.port.create`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessPortCreateParams {
    /// Logical connector refdes matching WireViz `connectors.<key>`, e.g. `"J_BAY_BMI_BASE"`.
    pub refdes: String,
    /// Persistent geometric anchor (`{point: [x,y,z]}`, `{face: [x,y,z], body?}`, `{origin: true}`, or `[x,y,z]`).
    pub anchor: Value,
    /// Optional explicit body name owning the port.
    #[serde(default)]
    pub body: Option<String>,
    /// Optional occurrence id or path if the port rides on a moving occurrence.
    #[serde(default)]
    pub occurrence: Option<Value>,
    /// Optional explicit occurrence id path.
    #[serde(default)]
    pub occurrence_path: Option<Vec<u64>>,
    /// Wire exit direction (`"X"`, `"-Z"`, or `[dx, dy, dz]`).
    #[serde(default)]
    pub exit_dir: Option<Value>,
    /// Flip resolved face/axis exit direction.
    #[serde(default)]
    pub flip_exit: Option<bool>,
    /// Straight strain-relief stub length expression (default `"12 mm"`).
    #[serde(default)]
    pub stub_length: Option<Value>,
    /// Internal strip + housing engagement allowance expression (default `"10 mm"`).
    #[serde(default)]
    pub internal_length: Option<Value>,
    /// Optional plug-in / mating clearance expression.
    #[serde(default)]
    pub mating_clearance: Option<Value>,
    /// Optional built-in connector library ID (auto-populates safe stub/clearance/plating defaults).
    #[serde(default)]
    pub connector_id: Option<String>,
    /// Optional mounting/mating pad unit normal (`"Z"`, `"-Y"`, or `[nx, ny, nz]`).
    #[serde(default)]
    pub pad_normal: Option<Value>,
    /// Optional pin-row unit direction orthogonal to `exit_dir` (for rotated `FixedAxial` headers).
    #[serde(default)]
    pub row_dir: Option<Value>,
    /// Connector catalog and electrical metadata.
    #[serde(default)]
    pub meta: Option<ConnectorMetaParam>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}

/// Parameters for `harness.port.edit`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessPortEditParams {
    /// Port refdes to edit.
    #[serde(default)]
    pub refdes: Option<String>,
    /// Port feature id to edit.
    #[serde(default)]
    pub feature: Option<u64>,
    /// Updated anchor.
    #[serde(default)]
    pub anchor: Option<Value>,
    /// Updated owner body.
    #[serde(default)]
    pub body: Option<String>,
    /// Updated occurrence id or path.
    #[serde(default)]
    pub occurrence: Option<Value>,
    /// Updated occurrence id path.
    #[serde(default)]
    pub occurrence_path: Option<Vec<u64>>,
    /// Updated exit direction.
    #[serde(default)]
    pub exit_dir: Option<Value>,
    /// Updated flip_exit flag.
    #[serde(default)]
    pub flip_exit: Option<bool>,
    /// Updated stub length expression.
    #[serde(default)]
    pub stub_length: Option<Value>,
    /// Updated internal length expression.
    #[serde(default)]
    pub internal_length: Option<Value>,
    /// Updated mating clearance expression.
    #[serde(default)]
    pub mating_clearance: Option<Value>,
    /// Updated built-in connector library ID (pass `null` or `""` to clear).
    #[serde(default)]
    pub connector_id: Option<Value>,
    /// Updated mounting/mating pad normal (pass `null` to clear).
    #[serde(default)]
    pub pad_normal: Option<Value>,
    /// Updated pin-row unit direction orthogonal to `exit_dir` (pass `null` to clear).
    #[serde(default)]
    pub row_dir: Option<Value>,
    /// Updated connector metadata.
    #[serde(default)]
    pub meta: Option<ConnectorMetaParam>,
}

/// Parameters for `harness.port.delete`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessPortDeleteParams {
    /// Port refdes to delete.
    #[serde(default)]
    pub refdes: Option<String>,
    /// Port feature id to delete.
    #[serde(default)]
    pub feature: Option<u64>,
}

/// Parameters for `harness.port.list`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessPortListParams {
    /// Optional component id filter.
    #[serde(default)]
    pub component: Option<u64>,
}

/// Result of `harness.port.create` / `harness.port.edit`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessPortResult {
    pub feature_id: u64,
    pub refdes: String,
    pub occurrence_path: Vec<u64>,
    pub world_origin: [f64; 3],
    pub world_exit_dir: [f64; 3],
    pub stub_length_mm: f64,
    pub internal_length_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub connector_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub world_pad_normal: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub world_row_dir: Option<[f64; 3]>,
    pub bound_wires: usize,
}

/// Result of `harness.port.list`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessPortListResult {
    pub ports: Vec<HarnessPortResult>,
}

/// Parameters for `harness.clip.create`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessClipCreateParams {
    /// Unique clip tag, e.g. `"CLIP_SPINE_LOWER"`.
    pub tag: String,
    /// Persistent geometric anchor.
    pub anchor: Value,
    /// Optional owner body name.
    #[serde(default)]
    pub body: Option<String>,
    /// Optional occurrence id.
    #[serde(default)]
    pub occurrence: Option<Value>,
    /// Optional occurrence path.
    #[serde(default)]
    pub occurrence_path: Option<Vec<u64>>,
    /// Pass-through axis direction.
    #[serde(default)]
    pub axis: Option<Value>,
    /// Straight pass-through length expression (default `"0 mm"`).
    #[serde(default)]
    pub pass_length: Option<Value>,
    /// Maximum bundle OD allowed inside this clip (default `"20 mm"`).
    #[serde(default)]
    pub max_bundle_od: Option<Value>,
    /// Offset along surface normal (default `"0 mm"`).
    #[serde(default)]
    pub normal_offset: Option<Value>,
    /// True if clip clamps the bundle for mechanical strain relief.
    #[serde(default)]
    pub is_strain_relief: Option<bool>,
    /// Optional zone label.
    #[serde(default)]
    pub zone: Option<String>,
    /// Physical restraint hardware kind (`"p_clamp"` default | `"printed_saddle"` | `"fir_tree"` | `"zip_tie_bridge"` | `"grommet"`).
    #[serde(default)]
    pub clip_kind: Option<String>,
    /// Optional explicit standoff height from mounting surface to clamp ear / base in mm.
    #[serde(default)]
    pub standoff_mm: Option<f64>,
    /// P-clamp catalog center distance in mm. Null restores nominal sizing on edit.
    #[serde(default)]
    pub catalog_c_mm: Option<f64>,
    /// Driver radius in mm. Null restores the washer minimum on edit.
    #[serde(default)]
    pub driver_radius_mm: Option<f64>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}

/// Parameters for `harness.clip.edit`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessClipEditParams {
    #[serde(default)]
    pub tag: Option<String>,
    #[serde(default)]
    pub feature: Option<u64>,
    #[serde(default)]
    pub anchor: Option<Value>,
    #[serde(default)]
    pub body: Option<String>,
    #[serde(default)]
    pub occurrence: Option<Value>,
    #[serde(default)]
    pub occurrence_path: Option<Vec<u64>>,
    #[serde(default)]
    pub axis: Option<Value>,
    #[serde(default)]
    pub pass_length: Option<Value>,
    #[serde(default)]
    pub max_bundle_od: Option<Value>,
    #[serde(default)]
    pub normal_offset: Option<Value>,
    #[serde(default)]
    pub is_strain_relief: Option<bool>,
    #[serde(default)]
    pub zone: Option<String>,
    /// Physical restraint hardware kind (`"p_clamp"` | `"printed_saddle"` | `"fir_tree"` | `"zip_tie_bridge"` | `"grommet"`).
    #[serde(default)]
    pub clip_kind: Option<String>,
    /// Optional explicit standoff height from mounting surface to clamp ear / base in mm.
    #[serde(default)]
    pub standoff_mm: Option<f64>,
    /// P-clamp catalog center distance in mm. Null restores nominal sizing on edit.
    #[serde(default)]
    pub catalog_c_mm: Option<f64>,
    /// Driver radius in mm. Null restores the washer minimum on edit.
    #[serde(default)]
    pub driver_radius_mm: Option<f64>,
}

/// Parameters for `harness.clip.delete`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessClipDeleteParams {
    #[serde(default)]
    pub tag: Option<String>,
    #[serde(default)]
    pub feature: Option<u64>,
}

/// Result of `harness.clip.create` / `harness.clip.edit`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessClipResult {
    pub feature_id: u64,
    pub tag: String,
    pub occurrence_path: Vec<u64>,
    pub world_origin: [f64; 3],
    pub world_axis: Option<[f64; 3]>,
    pub max_bundle_od_mm: f64,
    pub is_strain_relief: bool,
    pub clip_kind: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub standoff_mm: Option<f64>,
    /// P-clamp catalog center distance in mm. Null restores nominal sizing on edit.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub catalog_c_mm: Option<f64>,
    /// Driver radius in mm. Null restores the washer minimum on edit.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub driver_radius_mm: Option<f64>,
}

/// Parameters for `harness.route.create`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessRouteCreateParams {
    /// Harness name, e.g. `"H_SPINE_UMBILICAL"`.
    pub name: String,
    /// Graph nodes (`[{id, kind: "port"|"clip"|"branch"|"waypoint", ...}]`).
    pub nodes: Vec<Value>,
    /// Bundle segments (`[{id, from, to, clips?, waypoints?, covering?, slack_percent?, is_dynamic?, min_bend_factor?, ...}]`).
    pub segments: Vec<Value>,
    /// Optional subset of WireViz cable IDs to route on this harness.
    #[serde(default)]
    pub netlist_filter: Option<Vec<String>>,
    /// Optional large-bundle packing factor override.
    #[serde(default)]
    pub packing_factor: Option<Value>,
    /// Wire simulation mode (`"individual"` default when netlist has wires, or `"bundle"`).
    #[serde(default)]
    pub wire_mode: Option<String>,
    /// Outer sheathing display mode (`"solid"`, `"translucent"`, `"peeled"`, `"hidden"`).
    #[serde(default)]
    pub sheath_mode: Option<String>,
    /// Sheathing end-retraction distance in mm when `sheath_mode == "peeled"` (default `50 mm`).
    #[serde(default)]
    pub sheath_peel_mm: Option<Value>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}

/// Parameters for `harness.route.edit`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessRouteEditParams {
    /// Harness route name or feature ID.
    pub harness: Value,
    /// Move a branch or waypoint node (`{id, position}`).
    #[serde(default)]
    pub move_node: Option<Value>,
    /// Update segment covering (`{segment, covering}`).
    #[serde(default)]
    pub set_covering: Option<Value>,
    /// Update segment slack percentage (`{segment, slack_percent}`).
    #[serde(default)]
    pub set_slack: Option<Value>,
    /// Toggle dynamic flag on a segment (`{segment, is_dynamic}`).
    #[serde(default)]
    pub set_dynamic: Option<Value>,
    /// Replace interior clips on a segment (`{segment, clips: [tag, ...]}`).
    #[serde(default)]
    pub set_clips: Option<Value>,
    /// Replace interior waypoints on a segment (`{segment, waypoints: [[x,y,z], ...]}`).
    #[serde(default)]
    pub set_waypoints: Option<Value>,
    /// Update min bend factor on a segment (`{segment, min_bend_factor}`).
    #[serde(default)]
    pub set_min_bend_factor: Option<Value>,
    /// Update conductor lay mode on a segment (`{segment, lay_mode: "auto"|"parallel"|"twisted"|"braided"}`).
    #[serde(default)]
    pub set_lay_mode: Option<Value>,
    /// Switch wire simulation mode (`"individual"` | `"bundle"`).
    #[serde(default)]
    pub wire_mode: Option<String>,
    /// Switch outer sheathing display mode (`"solid"` | `"translucent"` | `"peeled"` | `"hidden"`).
    #[serde(default)]
    pub sheath_mode: Option<String>,
    /// Update sheathing end-retraction distance in mm when `sheath_mode == "peeled"`.
    #[serde(default)]
    pub sheath_peel_mm: Option<Value>,
    /// Replace full node list.
    #[serde(default)]
    pub nodes: Option<Vec<Value>>,
    /// Replace full segment list.
    #[serde(default)]
    pub segments: Option<Vec<Value>>,
    /// Update netlist filter.
    #[serde(default)]
    pub netlist_filter: Option<Vec<String>>,
}

/// Parameters for `harness.route.delete`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessRouteDeleteParams {
    /// Harness route name or feature ID.
    pub harness: Value,
}

/// Axis-aligned 3D keepout or stay-inside envelope zone (mm).
#[derive(Clone, Debug, Deserialize, Serialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct KeepoutZoneParam {
    /// Human-readable label (e.g. `"PCB_PDB_TOP_SERVICE"`, `"MOTOR_DRIVER_HEATSINK"`, `"CHASSIS_FLOOR"`).
    pub name: String,
    /// Minimum corner `[x, y, z]` (mm).
    pub min: [f64; 3],
    /// Maximum corner `[x, y, z]` (mm).
    pub max: [f64; 3],
    /// Optional engineering rationale shown in violation messages.
    #[serde(default)]
    pub reason: Option<String>,
}

/// Parameters for `harness.route.auto` (shell- & obstacle-aware wall-hugging 3D pathfinder).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessRouteAutoParams {
    /// Optional existing harness route name or feature ID (routes all or selected `segments` of this harness).
    #[serde(default)]
    pub harness: Option<Value>,
    /// Optional subset of segment IDs when `harness` is given (default: all segments in `harness`).
    #[serde(default)]
    pub segments: Option<Vec<String>>,
    /// Single-segment planning mode: start port refdes or `[x, y, z]` point.
    #[serde(default)]
    pub from: Option<Value>,
    /// Single-segment planning mode: end port refdes or `[x, y, z]` point.
    #[serde(default)]
    pub to: Option<Value>,
    /// Optional mandatory clip tags or `[x, y, z]` checkpoints to pass through in order.
    #[serde(default)]
    pub via_clips: Option<Vec<String>>,
    /// Optional solid outer envelope body names that the cable must remain strictly INSIDE (with wall clearance).
    #[serde(default)]
    pub keep_inside: Option<Vec<String>>,
    /// Optional stay-inside bounding box envelope (e.g. chassis floor perimeter).
    #[serde(default)]
    pub keep_inside_bounds: Option<KeepoutZoneParam>,
    /// Optional 3D keepout boxes (e.g. above PCBs, above ESC heatsinks) to stay strictly outside.
    #[serde(default)]
    pub keepout_zones: Option<Vec<KeepoutZoneParam>>,
    /// Optional explicit obstacle body names to avoid (default: all non-harness solid bodies not in `keep_inside`).
    #[serde(default)]
    pub avoid_bodies: Option<Vec<String>>,
    /// Optional structural wall/tray/deck body names to hug neatly (default: all non-harness bodies).
    #[serde(default)]
    pub wall_bodies: Option<Vec<String>>,
    /// Treat already-routed harness segments from other harnesses (or sibling segments) as obstacles (default `false`).
    #[serde(default)]
    pub avoid_existing_harnesses: Option<bool>,
    /// Extra EMI clearance (mm) added around `<= 12 AWG` high-power segments when auto-routing sensitive signals (default `10.0`).
    #[serde(default)]
    pub emi_avoid_mm: Option<f64>,
    /// Minimum clearance from obstacle solids & outer shell walls in mm (default `3.0`).
    #[serde(default)]
    pub clearance_mm: Option<f64>,
    /// Optional override for bundle OD in single-segment mode (mm, default `8.0`).
    #[serde(default)]
    pub bundle_od_mm: Option<f64>,
    /// Optional search grid step in mm (`3..35`, default auto from span).
    #[serde(default)]
    pub grid_step_mm: Option<f64>,
    /// Wall-hugging preference weight (`0.0..2.0`, default `0.45`).
    #[serde(default)]
    pub wall_hug_weight: Option<f64>,
    /// Target offset band from walls/floors/trays in mm (default `22.0`).
    #[serde(default)]
    pub wall_hug_band_mm: Option<f64>,
    /// Turn penalty in equivalent mm to favor clean rectilinear runs (default `16.0`).
    #[serde(default)]
    pub turn_penalty_mm: Option<f64>,
    /// Apply Option-A contour-hugging natural sweep smoothing instead of sharp 90° staircases (default `true`).
    #[serde(default)]
    pub smooth_natural: Option<bool>,
    /// Pull compatible same-class wires onto existing trunk highways (`0.0..2.0`, default `0.35`, `0.0` disables).
    #[serde(default)]
    pub trunk_attract_weight: Option<f64>,
    /// Target bundling band around existing same-class trunk corridors in mm (default `24.0`).
    #[serde(default)]
    pub trunk_attract_band_mm: Option<f64>,
    /// When `harness` is provided and `apply` is true (default `true`), write computed waypoints directly into the route and rebuild.
    #[serde(default)]
    pub apply: Option<bool>,
}

/// Parameters for `harness.clips.suggest` (automatic B-Rep structural clamp placement on long or floating spans).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessClipsSuggestParams {
    /// Harness route name or feature ID.
    pub harness: Value,
    /// Maximum allowed unsupported span before proposing a structural P-clamp (mm, default `130.0`).
    #[serde(default)]
    pub max_span_mm: Option<f64>,
    /// Maximum allowed static mid-span standoff from structure before proposing a wall/floor clamp (mm, default `22.0`).
    #[serde(default)]
    pub max_wire_standoff_mm: Option<f64>,
    /// Minimum solid sheet-metal edge margin around M4 bolt holes (mm, default `3.5`).
    #[serde(default)]
    pub min_edge_margin_mm: Option<f64>,
    /// Maximum search distance from wire sample to structural face (mm, default `45.0`).
    #[serde(default)]
    pub max_search_mm: Option<f64>,
    /// Optional tag prefix for suggested clips (default `"CL_AUTO"`).
    #[serde(default)]
    pub tag_prefix: Option<String>,
    /// Snap suggested bulkhead clamp axes within 22° to crisp orthogonal `0°`/`90°` directions (default `true`).
    #[serde(default)]
    pub snap_orthogonal: Option<bool>,
    /// Cluster nearby parallel candidate clamps on the same structural body within this distance (mm, default `28.0`) into one shared multi-wire clamp (`0.0` disables).
    #[serde(default)]
    pub merge_within_mm: Option<f64>,
    /// Optional body names known to be 3D-printed plastic (suggests `printed_saddle` instead of bolted `p_clamp`; bodies starting with `P1S_` or containing `printed`/`comb` are also auto-detected).
    #[serde(default)]
    pub printed_bodies: Option<Vec<String>>,
    /// When true, create the suggested `HarnessClip` features and attach them to their segments automatically (default `false`).
    #[serde(default)]
    pub apply: Option<bool>,
}

/// One suggested structural wire-restraint station returned by `harness.clips.suggest`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct SuggestedClipStation {
    pub tag: String,
    pub segment_id: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub shared_segments: Vec<String>,
    pub clip_kind: String,
    pub hole_diameter_mm: f64,
    pub reason: String,
    pub frame_body: String,
    pub clip_xyz_mm: [f64; 3],
    pub surface_point_mm: [f64; 3],
    pub hole_xyz_mm: [f64; 3],
    pub surface_normal: [f64; 3],
    pub axis: [f64; 3],
    pub max_bundle_od_mm: f64,
    pub wire_shift_mm: f64,
}

/// Result of `harness.clips.suggest`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessClipsSuggestResult {
    pub harness: String,
    pub applied: bool,
    pub suggestions: Vec<SuggestedClipStation>,
    pub unresolved_spans: Vec<String>,
}

/// One auto-routed segment summary returned by `harness.route.auto`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct AutoRoutedSegmentSummary {
    pub segment_id: String,
    pub waypoints: Vec<[f64; 3]>,
    pub estimated_length_mm: f64,
    pub wall_hugged_fraction: f64,
    pub expanded_nodes: usize,
    pub grid_step_mm: f64,
}

/// Result of `harness.route.auto`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessRouteAutoResult {
    pub harness: Option<String>,
    pub applied: bool,
    pub routed_segments: Vec<AutoRoutedSegmentSummary>,
    pub clearance_hits: usize,
    pub bend_violations: usize,
    pub drc_ok: Option<bool>,
}

/// Summary of one evaluated harness segment.
#[derive(Debug, Serialize, JsonSchema)]
pub struct SegmentSummary {
    pub id: String,
    pub from: String,
    pub to: String,
    pub arc_length_mm: f64,
    pub bundle_od_mm: f64,
    pub wire_count: usize,
    pub min_bend_radius_mm: Option<f64>,
    pub required_bend_radius_mm: f64,
    pub is_dynamic: bool,
}

/// Result of `harness.route.create` / `harness.route.edit`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessRouteResult {
    pub feature_id: u64,
    pub name: String,
    pub wire_mode: String,
    pub sheath_mode: String,
    pub bodies: Vec<String>,
    pub sheath_bodies: Vec<String>,
    pub total_bundle_length_mm: f64,
    pub routed_wires: usize,
    pub swept_wires: usize,
    pub segments: Vec<SegmentSummary>,
}

/// Result of `harness.*.delete`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessDeleteResult {
    pub deleted_feature_id: u64,
    pub name: String,
}

/// Parameters for `harness.wireviz.import`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessWirevizImportParams {
    /// Path to a WireViz `.yml` / `.yaml` file.
    pub path: String,
    /// `"update"` (default, merge by key) or `"replace"` (overwrite existing netlist).
    #[serde(default)]
    pub merge_mode: Option<String>,
}

/// Result of `harness.wireviz.import`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessWirevizImportResult {
    pub connectors_imported: usize,
    pub cables_imported: usize,
    pub wires_imported: usize,
    pub mates_imported: usize,
    pub matched_ports: usize,
    pub unmatched_refdes: Vec<String>,
}

/// Parameters for `harness.wireviz.sync`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessWirevizSyncParams {
    /// Path to the WireViz `.yml` / `.yaml` file.
    pub path: String,
    /// Optional harness name or feature ID (default: all evaluated harnesses).
    #[serde(default)]
    pub harness: Option<Value>,
    /// Write patched cut lengths back to `path` preserving all comments/formatting.
    #[serde(default)]
    pub write_lengths: Option<bool>,
    /// Preview diffs only without writing (overrides `write_lengths` when true).
    #[serde(default)]
    pub dry_run: Option<bool>,
    /// Round cut lengths up to this increment in mm (default `5.0`).
    #[serde(default)]
    pub round_up_mm: Option<f64>,
    /// Optional slack percentage override applied when computing cut lengths.
    #[serde(default)]
    pub slack_percent: Option<f64>,
}

/// One cable length diff reported by `harness.wireviz.sync`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct WirevizDiffEntry {
    pub cable: String,
    pub old_length_m: Option<f64>,
    pub measured_3d_m: f64,
    pub cut_length_m: f64,
    pub delta_mm: f64,
}

/// Result of `harness.wireviz.sync`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessWirevizSyncResult {
    pub path: String,
    pub diffs: Vec<WirevizDiffEntry>,
    pub written: bool,
}

/// One joint sweep range for dynamic harness DRC.
#[derive(Clone, Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct JointSweepSpec {
    /// Joint id or name.
    pub joint: Value,
    /// Start coordinate value (degrees or mm).
    pub from: f64,
    /// End coordinate value (degrees or mm).
    pub to: f64,
    /// Step size (> 0).
    pub step: f64,
}

/// Parameters for `harness.check`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessCheckParams {
    /// Optional harness name or feature ID (default: check all harnesses).
    #[serde(default)]
    pub harness: Option<Value>,
    /// Minimum required clearance to chassis bodies in mm (default `2.0`).
    #[serde(default)]
    pub clearance_mm: Option<f64>,
    /// Optional joint sweeps to re-evaluate the harness across moving poses.
    #[serde(default)]
    pub sweep_joints: Option<Vec<JointSweepSpec>>,
    /// Check certified minimum bend radius (default `true`).
    #[serde(default)]
    pub check_bend_radius: Option<bool>,
    /// Check clip aperture fill (default `true`).
    #[serde(default)]
    pub check_clip_fill: Option<bool>,
    /// Check strain-relief clamps bracketing dynamic segments (default `true`).
    #[serde(default)]
    pub check_strain_relief: Option<bool>,
    /// Check Tin↔Gold plating parity across mated connectors (default `true`).
    #[serde(default)]
    pub check_plating_parity: Option<bool>,
    /// Check physical co-location of mated connectors (default `true`).
    #[serde(default)]
    pub check_mates: Option<bool>,
    /// Check exact B-Rep clearance against non-harness chassis bodies (default `true`).
    #[serde(default)]
    pub check_clearance: Option<bool>,
    /// Check straight port exit run & cramped 90° branch turns behind connectors (default `true`).
    #[serde(default)]
    pub check_port_exit: Option<bool>,
    /// Check maximum unsupported static cable span without a frame clamp (default `true`).
    #[serde(default)]
    pub check_unsupported_spans: Option<bool>,
    /// Maximum allowed unsupported cable span without a clamp in mm (default `150.0`, `120.0` for `<= 10 AWG`).
    #[serde(default)]
    pub max_unsupported_span_mm: Option<f64>,
    /// Check exact B-Rep clip-to-frame anchoring (catches floating clips & sheet-metal edge/cutout overhangs; default `true`).
    #[serde(default)]
    pub check_clip_anchoring: Option<bool>,
    /// Extra reach beyond `max_bundle_od / 2` allowed from clip centerline to frame face in mm (default `12.0`).
    #[serde(default)]
    pub clip_anchor_reach_mm: Option<f64>,
    /// Minimum solid sheet-metal edge margin around M4 P-clamp bolt holes in mm (default `3.5`).
    #[serde(default)]
    pub min_hole_edge_margin_mm: Option<f64>,
    /// Check static mid-span floating wire standoff off structure (default `true`).
    #[serde(default)]
    pub check_floating_wires: Option<bool>,
    /// Maximum allowed static mid-span standoff from nearest solid structure (mm, default `25.0`).
    #[serde(default)]
    pub max_wire_standoff_mm: Option<f64>,
    /// Continuous floating run length before flagging `floating_wire_violations` (mm, default `60.0`).
    #[serde(default)]
    pub max_floating_run_mm: Option<f64>,
    /// Optional 3D keepout boxes (e.g. above PCBs, above ESC heatsinks) that wires must not intrude into.
    #[serde(default)]
    pub keepout_zones: Option<Vec<KeepoutZoneParam>>,
    /// Optional stay-inside bounding box envelope (e.g. chassis floor perimeter).
    #[serde(default)]
    pub keep_inside_bounds: Option<KeepoutZoneParam>,
    /// Check wires crossing close to thin sheet-metal cutout edges without grommet/edge protection (default `true`).
    #[serde(default)]
    pub check_edge_protection: Option<bool>,
    /// Check parallel EMI proximity between `<= 12 AWG` high-current power and sensitive signal bundles (default `true`).
    #[serde(default)]
    pub check_emi: Option<bool>,
    /// Minimum required parallel separation between power and signal bundles (mm, default `10.0`).
    #[serde(default)]
    pub min_emi_gap_mm: Option<f64>,
    /// Check netlist-to-3D completeness (every scoped netlist wire routed & connector placed; default `true`).
    #[serde(default)]
    pub check_completeness: Option<bool>,
    /// Check unbundled non-shared harness segments colliding or crossing too closely (default `true`).
    #[serde(default)]
    pub check_wire_crossings: Option<bool>,
    /// Minimum surface-to-surface clearance between non-shared harness segments in mm (default `1.5`).
    #[serde(default)]
    pub min_wire_crossing_gap_mm: Option<f64>,
    /// Check minimum bolt/wrench spacing between adjacent P-clamps (default `true`).
    #[serde(default)]
    pub check_clip_crowding: Option<bool>,
    /// Minimum center-to-center spacing between adjacent P-clamps on the same structural surface in mm (default `26.0`).
    #[serde(default)]
    pub min_clip_spacing_mm: Option<f64>,
    /// Check inter-segment hairpin / back-fold turns (`> 104.5°`, `t_in · t_out < -0.25`) at shared junctions (default `true`).
    #[serde(default)]
    pub check_hairpin_junctions: Option<bool>,
    /// Check breakout springback retention (`> 75°` P0 / `60°–75°` advisory) and port pull-out strain (default `true`).
    #[serde(default)]
    pub check_breakout_retention: Option<bool>,
    /// Check Euler-Bernoulli `3 G` bump-shock deflection and natural frequency on static spans (default `true`).
    #[serde(default)]
    pub check_vibration_physics: Option<bool>,
    /// Check swept `:sheath_*` outer radius against `effective_covered_radius_mm * 1.45 + 1.5 mm` (default `true`).
    #[serde(default)]
    pub check_sheath_inflation: Option<bool>,
    /// Check bare individual wire-to-wire physical overlaps and shared-port / pin-swap crossovers (default `true`).
    #[serde(default)]
    pub check_wire_overlaps: Option<bool>,
}

/// Coverage of one collision or distance query in one pose.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessClearancePass {
    pub route: String,
    pub pose: Option<String>,
    pub pass: String,
    /// No pair exists for this pass (for example, a single wire in free space).
    pub vacuous: bool,
    pub raw_overlaps: usize,
    pub exempted_overlaps: usize,
    pub sheaths_checked: usize,
    pub sheaths_skipped: Vec<String>,
    pub complete: bool,
    pub truncated: bool,
    pub skipped_pairs: usize,
    pub budget_exceeded: bool,
    pub pairs_not_checked: usize,
    pub pairs_candidate: Option<usize>,
    pub pairs_excluded: Option<usize>,
    pub pairs_cleared: Option<usize>,
    pub pairs_intersected: Option<usize>,
    pub pairs_checked: Option<usize>,
    pub unchecked: Vec<Value>,
    pub ms: Option<f64>,
}

/// A disabled check has no coverage. Incomplete requested checks also fail DRC.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessClearanceCoverage {
    pub enabled: bool,
    pub complete: bool,
    pub omitted_bodies: Vec<String>,
    /// Meshes proved clear of the harness for clearance only. No tool or service access claim.
    pub disjoint_mesh_bodies: Vec<String>,
    pub passes: Vec<HarnessClearancePass>,
}

/// Result of `harness.check`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessCheckResult {
    pub ok: bool,
    pub poses_checked: usize,
    pub bend_violations: Vec<Value>,
    pub clip_fill_violations: Vec<Value>,
    pub dynamic_strain_violations: Vec<Value>,
    pub plating_mismatches: Vec<Value>,
    pub mate_violations: Vec<Value>,
    pub over_stretch_violations: Vec<Value>,
    pub clearance_hits: Vec<Value>,
    pub clearance_coverage: HarnessClearanceCoverage,
    pub timings_ms: std::collections::BTreeMap<String, f64>,
    pub all_pairs_brep_collisions: usize,
    pub brep_collision_counts: std::collections::BTreeMap<String, usize>,
    pub port_exit_violations: Vec<Value>,
    pub unsupported_span_violations: Vec<Value>,
    pub clip_anchor_violations: Vec<Value>,
    pub floating_wire_violations: Vec<Value>,
    pub keepout_violations: Vec<Value>,
    pub edge_protection_violations: Vec<Value>,
    pub emi_violations: Vec<Value>,
    pub completeness_violations: Vec<Value>,
    pub wire_crossing_violations: Vec<Value>,
    pub clip_crowding_violations: Vec<Value>,
    pub hairpin_junction_violations: Vec<Value>,
    pub unrestrained_breakout_violations: Vec<Value>,
    pub sheath_inflation_violations: Vec<Value>,
    pub sheath_failures: Vec<Value>,
    pub wire_failures: Vec<Value>,
    pub wire_overlap_violations: Vec<Value>,
    pub port_strain_advisories: Vec<Value>,
    pub vibration_sag_advisories: Vec<Value>,
    pub max_bump_sag_3g_mm: f64,
    pub min_natural_freq_hz: Option<f64>,
    pub mounting_holes: Vec<Value>,
    pub bolted_p_clamps: usize,
    pub clip_kind_counts: std::collections::BTreeMap<String, usize>,
    pub restraint_advisories: Vec<Value>,
}

/// Parameters for `harness.bom`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessBomParams {
    /// Optional harness name or feature ID (default: first/all harnesses).
    #[serde(default)]
    pub harness: Option<Value>,
    /// Optional output path (`.csv` writes factory From-To wire list CSV; `.json` writes full BOM JSON).
    #[serde(default)]
    pub path: Option<String>,
    /// Include crimp terminal columns/summary (default `true`).
    #[serde(default)]
    pub include_terminals: Option<bool>,
    /// Round cut lengths up to this increment in mm (default `5.0`).
    #[serde(default)]
    pub round_up_mm: Option<f64>,
}

/// Result of `harness.bom`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessBomResult {
    /// Exact segment order used for each connection, including cyclic graphs.
    pub routed_wires: Vec<Value>,
    pub harness_name: String,
    pub wires: Vec<Value>,
    pub wire_spools: Vec<Value>,
    pub connectors: Vec<Value>,
    pub coverings: Vec<Value>,
    pub total_copper_mass_g: f64,
    pub total_harness_mass_g: f64,
    pub path: Option<String>,
}

/// Parameters for `harness.nailboard.export`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessNailboardExportParams {
    /// Harness name or feature ID.
    pub harness: Value,
    /// Output file path ending in `.svg`, `.dxf`, `.pdf`, or `.png`.
    pub path: String,
    /// Scale factor (default `1.0` for 1:1 factory nailboard).
    #[serde(default)]
    pub scale: Option<f64>,
    /// Sheet preset (`"auto"`, `"A3"`, `"A2"`, `"A1"`, `"A0"`; default `"auto"`).
    #[serde(default)]
    pub sheet_size: Option<String>,
    /// Include connector BOM / pinout table (default `true`).
    #[serde(default)]
    pub include_pinout_tables: Option<bool>,
    /// Include From-To wire cut-list table (default `true`).
    #[serde(default)]
    pub include_wire_table: Option<bool>,
    /// Include IPC/WHMA-A-620 Class 2 manufacturing notes box (default `true`).
    #[serde(default)]
    pub include_shop_notes: Option<bool>,
    /// Fold long trunks onto the target sheet with rounded bends (default `false`).
    #[serde(default)]
    pub fold_to_sheet: Option<bool>,
    /// Raster DPI for `.png` export (25..=600, default `150`).
    #[serde(default)]
    pub dpi: Option<u32>,
    /// Cut-length round-up increment in mm (default `10.0`, matching `harness.bom` & `harness.guide.export`).
    #[serde(default)]
    pub round_up_mm: Option<f64>,
}

/// Result of `harness.nailboard.export`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessNailboardExportResult {
    pub path: String,
    pub format: String,
    pub sheet_mm: [f64; 2],
    pub scale: f64,
    pub branch_count: usize,
    pub folded: bool,
    pub collisions_resolved: u32,
    pub bytes: usize,
}

/// Parameters for `harness.guide.export` (step-by-step naive builder's guide).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessGuideExportParams {
    /// Harness name or feature ID.
    pub harness: Value,
    /// Output file path ending in `.md` or `.html`.
    pub path: String,
    /// Optional companion 1:1 nailboard filename to reference in Step 1.
    #[serde(default)]
    pub nailboard_file: Option<String>,
    /// Optional moving-joint descriptions for Step 7 full-stroke verification.
    #[serde(default)]
    pub moving_joints: Option<Vec<String>>,
    /// Optional extra robot-specific installation notes.
    #[serde(default)]
    pub extra_notes: Option<Vec<String>>,
    /// Round cut lengths up to this increment in mm (default `5.0`).
    #[serde(default)]
    pub round_up_mm: Option<f64>,
}

/// Result of `harness.guide.export`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessGuideExportResult {
    pub path: String,
    pub format: String,
    pub wire_count: usize,
    pub connector_count: usize,
    pub bytes: usize,
}

/// Parameters for `harness.netlist.set` (native JSON netlist authoring inside `.sc`, zero YAML required).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessNetlistSetParams {
    /// `"update"` (default, merge into existing netlist) or `"replace"` (overwrite existing netlist).
    #[serde(default)]
    pub merge_mode: Option<String>,
    /// Optional harness metadata `{title?, pn?, revision?, notes?}`.
    #[serde(default)]
    pub metadata: Option<Value>,
    /// Optional connectors map `{REFDES: {connector_type|type?, subtype?, manufacturer?, mpn?, terminal_mpn?, pincount?, pinlabels?, color?, plating?, notes?}}` or array `[{refdes, ...}]`.
    #[serde(default)]
    pub connectors: Option<Value>,
    /// Optional cables map `{CABLE_ID: {gauge?, wirecount?, colors?, insulation?, shield?, cable_type|type?, mpn?, length_m?, notes?}}` or array `[{id, ...}]`.
    #[serde(default)]
    pub cables: Option<Value>,
    /// Optional pin-to-pin connections: `[{from: "J1:1", cable: "W1:1", to: "J2:1"}]` or `[{from_refdes, from_pin|from_pins, cable_id, wire_index|wires, to_refdes, to_pin|to_pins}]`.
    #[serde(default)]
    pub connections: Option<Vec<Value>>,
    /// Optional direct connector mates: `[{a: "J1", b: "J2", a_pins?: [1,2], b_pins?: [1,2]}]` (or `a_refdes`/`b_refdes`).
    #[serde(default)]
    pub mates: Option<Vec<Value>>,
}

/// Result of `harness.netlist.set`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessNetlistSetResult {
    pub connectors_total: usize,
    pub cables_total: usize,
    pub connections_total: usize,
    pub mates_total: usize,
    pub matched_ports: usize,
    pub unmatched_refdes: Vec<String>,
}

/// Parameters for `harness.netlist.get`.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessNetlistGetParams {}

/// Result of `harness.netlist.get`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessNetlistGetResult {
    pub metadata: Value,
    pub connectors: Value,
    pub cables: Value,
    pub connections: Vec<Value>,
    pub mates: Vec<Value>,
}

/// Parameters for `harness.library.list`.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessLibraryListParams {
    /// Optional case-insensitive substring filter over connector `id` / `family`.
    #[serde(default)]
    pub filter: Option<String>,
    /// Optional path to an external part-side port manifest (`PORTS.json` / `kicad_ports.json`).
    #[serde(default)]
    pub part_ports_path: Option<String>,
}

/// Result of `harness.library.list`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessLibraryListResult {
    pub connectors: Vec<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_ports: Option<Value>,
}

/// Parameters for `harness.library.load` (load project-local custom connector entries from JSON or inline array).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessLibraryLoadParams {
    /// Optional path to a JSON file containing `[...]` or `{"connectors": [...]}` of custom connector specs.
    #[serde(default)]
    pub path: Option<String>,
    /// Optional inline array of custom connector specs `{id, family, gender, exit_mode?, default_plating?, min_stub_mm?, mating_clearance_mm?, wrench_clearance_mm?, mating_ids?, crimp_contacts: [{mpn, awg_min, awg_max, max_od_mm, plating?}]}`.
    #[serde(default)]
    pub connectors: Option<Vec<Value>>,
    /// If `true`, clears previously loaded custom connectors before loading (built-in catalog is always retained unless overridden by ID).
    #[serde(default)]
    pub replace: Option<bool>,
}

/// Result of `harness.library.load`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessLibraryLoadResult {
    pub loaded: usize,
    pub total_custom: usize,
    pub total_connectors: usize,
    pub ids: Vec<String>,
}

/// Parameters for `harness.route.relax` (deterministic auto-clocking of RingLugs + iterative bend-violation relaxation).
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct HarnessRouteRelaxParams {
    /// Harness route name or feature ID.
    pub harness: Value,
    /// Apply changes to the document (`true`, default) or run read-only dry-run preview (`false`).
    #[serde(default)]
    pub apply: Option<bool>,
    /// Auto-clock `TangentToPad` (RingLug) `exit_dir` vectors perpendicular to `pad_normal` toward their first branch/clip (`true`, default).
    #[serde(default)]
    pub auto_clock_lugs: Option<bool>,
    /// Iteratively relax sharp waypoints, branch tangents, and branch node offsets to eliminate bend violations (`true`, default).
    #[serde(default)]
    pub relax_nodes: Option<bool>,
    /// Maximum greedy relaxation iterations (default `8`, clamped `1..=25`).
    #[serde(default)]
    pub max_iterations: Option<usize>,
    /// Maximum total displacement of any branch node or waypoint from its starting coordinate in mm (default `18.0`, clamped `0.0..=80.0`).
    #[serde(default)]
    pub max_node_shift_mm: Option<f64>,
    /// Minimum clearance from non-harness solid geometry when shifting nodes/waypoints (default `2.0` mm).
    #[serde(default)]
    pub clearance_mm: Option<f64>,
}

/// Result of `harness.route.relax`.
#[derive(Debug, Serialize, JsonSchema)]
pub struct HarnessRouteRelaxResult {
    pub harness: String,
    pub applied: bool,
    pub iterations: usize,
    pub bends_before: usize,
    pub bends_after: usize,
    pub wire_bends_before: usize,
    pub wire_bends_after: usize,
    pub lugs_clocked: Vec<Value>,
    pub nodes_adjusted: Vec<Value>,
    pub waypoints_adjusted: Vec<Value>,
}
