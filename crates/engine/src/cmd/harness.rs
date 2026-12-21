//! Parametric 3D wiring & cable harness commands (`harness.*`):
//! - `harness.port.{create, edit, delete, list}` (connector C-Points)
//! - `harness.clip.{create, edit, delete}` (routing R-Points / strain-relief clamps)
//! - `harness.route.{create, edit, delete}` (branching 3D spline trees & B-Rep sweeps)
//! - `harness.wireviz.{import, sync}` (bi-directional comment-preserving WireViz YAML bridge)
//! - `harness.check` (certified bend radius, clip fill, strain relief, plating parity, mate
//!   alignment, static B-Rep clearance, and kinematic joint-sweep DRC across moving poses)
//! - `harness.bom` (structured BOM + factory From-To wire cut-list CSV/JSON)
//! - `harness.nailboard.export` (1:1 collision-free 2D nailboard to SVG, DXF, PDF, PNG)
//! - `harness.guide.export` (step-by-step naive builder's Markdown/HTML build & install guide)

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use serde_json::{Value, json};
use solidcraft_doc::construct::GeoRef;
use solidcraft_doc::harness::{
    ConnectorMeta, ContactPlating, CoveringKind, CoveringSpec, EvaluatedHarnessRoute, HarnessClipSpec, HarnessPortSpec, HarnessRouteSpec,
    RouteNodeKind, RouteNodeSpec, RoutePoint, RouteSegmentSpec, SheathDisplayMode, WireLayMode, WireRenderMode,
};
use solidcraft_doc::{Dir, Expr, FeatureKind, Position};
use solidcraft_feature_harness::auto_route::{AutoRouteRequest, ObstacleField, auto_route_segment};
use solidcraft_feature_harness::build_guide::{BuildGuideContext, generate_build_guide_html, generate_build_guide_markdown};
use solidcraft_feature_harness::connector_library::{
    CustomConnectorSpec, PortExitMode, all_connectors, register_custom_connectors, resolve_connector,
};
use solidcraft_feature_harness::drc::{
    ClearanceHit, ClipAnchorViolation, ClipMountingHole, ClipPlacementRef, DrcOptions, DrcReport, EdgeProtectionViolation, FloatingWireViolation,
    KeepoutZone, PortExitViolation, check_clip_crowding, check_dynamic_overstretch, check_keepouts_and_envelope, check_netlist_completeness,
    is_ring_lug_connector, ring_lug_expected_stud_axis, run_drc, sample_segment_polyline, segment_min_awg,
};
use solidcraft_feature_harness::spline_graph::{ResolvedNodeKind, project_point_onto_plane, unit_dir};
use solidcraft_feature_harness::wire_packing::check_individual_wire_bends;
use solidcraft_feature_harness::nailboard::{NailboardOptions, flatten_harness};
use solidcraft_feature_harness::nailboard_scene::{NailboardSceneOptions, SheetPreset, build_nailboard_scene};
use solidcraft_feature_harness::netlist::{
    BomSegmentInput, ConnectorMate, HarnessBom, HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection, build_harness_bom,
    format_from_to_csv,
};
use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};
use solidcraft_geom::Vec3Geom;
use solidcraft_geom::paper::NoPictures;
use solidcraft_io::paper::{PdfOptions, PngColour, PngOptions, paper_dxf, paper_pdf, paper_png, paper_svg};
use solidcraft_io::wireviz::{MAX_WIREVIZ_BYTES, parse_wireviz_yaml, sync_wireviz_lengths};
use solidcraft_kernel::api::record::{Vec2, Vec3};
use solidcraft_sketch::TextStyle;

use super::CommandSpec;
use crate::params::bad;
use crate::schema::harness::{
    AutoRoutedSegmentSummary, ConnectorMetaParam, HarnessBomParams, HarnessBomResult, HarnessCheckParams, HarnessCheckResult,
    HarnessClipCreateParams, HarnessClipDeleteParams, HarnessClipEditParams, HarnessClipResult, HarnessClipsSuggestParams,
    HarnessClipsSuggestResult, HarnessDeleteResult, HarnessGuideExportParams, HarnessGuideExportResult, HarnessLibraryListParams,
    HarnessLibraryListResult, HarnessLibraryLoadParams, HarnessLibraryLoadResult, HarnessNailboardExportParams, HarnessNailboardExportResult,
    HarnessNetlistGetParams, HarnessNetlistGetResult, HarnessNetlistSetParams, HarnessNetlistSetResult, HarnessPortCreateParams,
    HarnessPortDeleteParams, HarnessPortEditParams, HarnessPortListParams, HarnessPortListResult, HarnessPortResult, HarnessRouteAutoParams,
    HarnessRouteAutoResult, HarnessRouteCreateParams, HarnessRouteDeleteParams, HarnessRouteEditParams, HarnessRouteRelaxParams,
    HarnessRouteRelaxResult, HarnessRouteResult, HarnessWirevizImportParams, HarnessWirevizImportResult, HarnessWirevizSyncParams,
    HarnessWirevizSyncResult, KeepoutZoneParam, SegmentSummary, SuggestedClipStation, WirevizDiffEntry,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

const PORT_CREATE_CONTRACT: TypedContract<HarnessPortCreateParams> = TypedContract::new();
const PORT_EDIT_CONTRACT: TypedContract<HarnessPortEditParams> = TypedContract::new();
const PORT_DELETE_CONTRACT: TypedContract<HarnessPortDeleteParams> = TypedContract::new();
const PORT_LIST_CONTRACT: TypedContract<HarnessPortListParams> = TypedContract::new();
const CLIP_CREATE_CONTRACT: TypedContract<HarnessClipCreateParams> = TypedContract::new();
const CLIP_EDIT_CONTRACT: TypedContract<HarnessClipEditParams> = TypedContract::new();
const CLIP_DELETE_CONTRACT: TypedContract<HarnessClipDeleteParams> = TypedContract::new();
const ROUTE_CREATE_CONTRACT: TypedContract<HarnessRouteCreateParams> = TypedContract::new();
const ROUTE_EDIT_CONTRACT: TypedContract<HarnessRouteEditParams> = TypedContract::new();
const ROUTE_DELETE_CONTRACT: TypedContract<HarnessRouteDeleteParams> = TypedContract::new();
const ROUTE_AUTO_CONTRACT: TypedContract<HarnessRouteAutoParams> = TypedContract::new();
const ROUTE_RELAX_CONTRACT: TypedContract<HarnessRouteRelaxParams> = TypedContract::new();
const CLIPS_SUGGEST_CONTRACT: TypedContract<HarnessClipsSuggestParams> = TypedContract::new();
const WIREVIZ_IMPORT_CONTRACT: TypedContract<HarnessWirevizImportParams> = TypedContract::new();
const WIREVIZ_SYNC_CONTRACT: TypedContract<HarnessWirevizSyncParams> = TypedContract::new();
const CHECK_CONTRACT: TypedContract<HarnessCheckParams> = TypedContract::new();
const BOM_CONTRACT: TypedContract<HarnessBomParams> = TypedContract::new();
const NAILBOARD_CONTRACT: TypedContract<HarnessNailboardExportParams> = TypedContract::new();
const GUIDE_CONTRACT: TypedContract<HarnessGuideExportParams> = TypedContract::new();
const NETLIST_SET_CONTRACT: TypedContract<HarnessNetlistSetParams> = TypedContract::new();
const NETLIST_GET_CONTRACT: TypedContract<HarnessNetlistGetParams> = TypedContract::new();
const LIBRARY_LIST_CONTRACT: TypedContract<HarnessLibraryListParams> = TypedContract::new();
const LIBRARY_LOAD_CONTRACT: TypedContract<HarnessLibraryLoadParams> = TypedContract::new();

const MAX_PATH_BYTES: usize = 4096;
const MAX_SWEEP_STEPS: usize = 500;

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("harness.port.create", "Create Harness Port", crate::checked!("harness.port.create", port_create))
        .icon("joint")
        .contract(&PORT_CREATE_CONTRACT)
        .output(output_schema_for::<HarnessPortResult>)
        .params("refdes: string; anchor: {point:[x,y,z]}|{face:[x,y,z],body?}|[x,y,z]; exit_dir?: X|Y|Z|[dx,dy,dz]; flip_exit?: bool; connector_id?: string; pad_normal?: X|Y|Z|[nx,ny,nz]; stub_length?: expr; internal_length?: expr; mating_clearance?: expr; occurrence?: id|name; occurrence_path?: [id]; meta?: {connector_type, subtype, manufacturer, mpn, terminal_mpn, pincount, pinlabels, color, plating, notes} → {feature_id, refdes, occurrence_path, world_origin, world_exit_dir, stub_length_mm, internal_length_mm, connector_id?, world_pad_normal?, bound_wires}"),
    CommandSpec::new("harness.port.edit", "Edit Harness Port", crate::checked!("harness.port.edit", port_edit))
        .icon("edit")
        .contract(&PORT_EDIT_CONTRACT)
        .output(output_schema_for::<HarnessPortResult>)
        .params("refdes?: string; feature?: id; anchor?; exit_dir?; flip_exit?; connector_id?; pad_normal?; stub_length?; internal_length?; mating_clearance?; meta? → updated port"),
    CommandSpec::new("harness.port.delete", "Delete Harness Port", crate::checked!("harness.port.delete", port_delete))
        .icon("delete")
        .contract(&PORT_DELETE_CONTRACT)
        .output(output_schema_for::<HarnessDeleteResult>)
        .params("refdes?: string; feature?: id → {deleted_feature_id, name}"),
    CommandSpec::new("harness.port.list", "List Harness Ports", crate::checked!("harness.port.list", port_list))
        .icon("list")
        .noundo()
        .read_only()
        .contract(&PORT_LIST_CONTRACT)
        .output(output_schema_for::<HarnessPortListResult>)
        .params("component?: id → {ports: [...]}"),
    CommandSpec::new("harness.clip.create", "Create Harness Clip", crate::checked!("harness.clip.create", clip_create))
        .icon("point")
        .contract(&CLIP_CREATE_CONTRACT)
        .output(output_schema_for::<HarnessClipResult>)
        .params("tag: string; anchor: {point:[x,y,z]}|{face:[x,y,z],body?}|[x,y,z]; axis?: X|Y|Z|[dx,dy,dz]; pass_length?: expr; max_bundle_od?: expr; normal_offset?: expr; is_strain_relief?: bool; zone?: string; occurrence?: id|name; occurrence_path?: [id] → {feature_id, tag, occurrence_path, world_origin, world_axis, max_bundle_od_mm, is_strain_relief}"),
    CommandSpec::new("harness.clip.edit", "Edit Harness Clip", crate::checked!("harness.clip.edit", clip_edit))
        .icon("edit")
        .contract(&CLIP_EDIT_CONTRACT)
        .output(output_schema_for::<HarnessClipResult>)
        .params("tag?: string; feature?: id; anchor?; axis?; pass_length?; max_bundle_od?; normal_offset?; is_strain_relief?; zone? → updated clip"),
    CommandSpec::new("harness.clip.delete", "Delete Harness Clip", crate::checked!("harness.clip.delete", clip_delete))
        .icon("delete")
        .contract(&CLIP_DELETE_CONTRACT)
        .output(output_schema_for::<HarnessDeleteResult>)
        .params("tag?: string; feature?: id → {deleted_feature_id, name}"),
    CommandSpec::new("harness.route.create", "Create Harness Route", crate::checked!("harness.route.create", route_create))
        .icon("pipe")
        .contract(&ROUTE_CREATE_CONTRACT)
        .output(output_schema_for::<HarnessRouteResult>)
        .params("name: string; nodes: [{id, kind: port|clip|branch|waypoint, refdes?, tag?, position?, tangent?, occurrence_path?}]; segments: [{id, from, to, clips?, waypoints?, covering?, lay_mode?: auto|parallel|twisted|braided, slack_percent?, extra_length?, is_dynamic?, min_bend_factor?, min_bend_radius_floor?, fallback_od?}]; wire_mode?: individual|bundle; sheath_mode?: solid|translucent|peeled|hidden; sheath_peel_mm?: expr; netlist_filter?: [cable_id]; packing_factor?: expr → {feature_id, name, wire_mode, sheath_mode, bodies, sheath_bodies, total_bundle_length_mm, routed_wires, swept_wires, segments}"),
    CommandSpec::new("harness.route.edit", "Edit Harness Route", crate::checked!("harness.route.edit", route_edit))
        .icon("spline")
        .contract(&ROUTE_EDIT_CONTRACT)
        .output(output_schema_for::<HarnessRouteResult>)
        .params("harness: name|feature_id; wire_mode?: individual|bundle; sheath_mode?: solid|translucent|peeled|hidden; sheath_peel_mm?: expr; set_lay_mode?: {segment, lay_mode}; move_node?: {id, position}; set_covering?: {segment, covering}; set_slack?: {segment, slack_percent}; set_dynamic?: {segment, is_dynamic}; set_clips?: {segment, clips}; set_waypoints?: {segment, waypoints}; set_min_bend_factor?: {segment, min_bend_factor} → updated route"),
    CommandSpec::new("harness.route.delete", "Delete Harness Route", crate::checked!("harness.route.delete", route_delete))
        .icon("delete")
        .contract(&ROUTE_DELETE_CONTRACT)
        .output(output_schema_for::<HarnessDeleteResult>)
        .params("harness: name|feature_id → {deleted_feature_id, name}"),
    CommandSpec::new("harness.route.auto", "Auto-Route Harness Around Shells & Obstacles", crate::checked!("harness.route.auto", route_auto))
        .icon("spline")
        .contract(&ROUTE_AUTO_CONTRACT)
        .output(output_schema_for::<HarnessRouteAutoResult>)
        .params("harness?: name|feature_id; segments?: [segment_id]; from?: port_refdes|[x,y,z]; to?: port_refdes|[x,y,z]; via_clips?: [tag]; keep_inside?: [outer_shell_volume_bodies]; keep_inside_bounds?: {name,min,max}; keepout_zones?: [{name,min,max,reason?}]; avoid_bodies?: [body_names]; wall_bodies?: [body_names]; avoid_existing_harnesses?: bool; emi_avoid_mm?: num; smooth_natural?: bool; clearance_mm?: num; bundle_od_mm?: num; grid_step_mm?: num; wall_hug_weight?: num; wall_hug_band_mm?: num; turn_penalty_mm?: num; apply?: bool → {harness, applied, routed_segments, clearance_hits, bend_violations, drc_ok}"),
    CommandSpec::new("harness.route.relax", "Auto-Clock Lugs & Relax Bend Violations", crate::checked!("harness.route.relax", route_relax))
        .icon("spline")
        .contract(&ROUTE_RELAX_CONTRACT)
        .output(output_schema_for::<HarnessRouteRelaxResult>)
        .params("harness: name|feature_id; apply?: bool (default true); auto_clock_lugs?: bool (default true); relax_nodes?: bool (default true); max_iterations?: int (default 8); max_node_shift_mm?: num (default 18.0); clearance_mm?: num (default 2.0) → {harness, applied, iterations, bends_before, bends_after, wire_bends_before, wire_bends_after, lugs_clocked, nodes_adjusted, waypoints_adjusted}"),
    CommandSpec::new("harness.clips.suggest", "Suggest / Place Structural P-Clamps", crate::checked!("harness.clips.suggest", clips_suggest))
        .icon("point")
        .contract(&CLIPS_SUGGEST_CONTRACT)
        .output(output_schema_for::<HarnessClipsSuggestResult>)
        .params("harness: name|feature_id; max_span_mm?: num; max_wire_standoff_mm?: num; min_edge_margin_mm?: num; max_search_mm?: num; tag_prefix?: string; apply?: bool → {harness, applied, suggestions, unresolved_spans}"),
    CommandSpec::new("harness.netlist.set", "Set Harness Netlist", crate::checked!("harness.netlist.set", netlist_set))
        .icon("edit")
        .contract(&NETLIST_SET_CONTRACT)
        .output(output_schema_for::<HarnessNetlistSetResult>)
        .params("merge_mode?: update|replace; metadata?: {title?, pn?, revision?, notes?}; connectors?: {REFDES: {...}} | [{refdes, ...}]; cables?: {CABLE_ID: {gauge?, wirecount?, colors?, shield?, type?, mpn?, length_m?, notes?}} | [{id, ...}]; connections?: [{from: \"J1:1\", cable: \"W1:1\", to: \"J2:1\"} | {from_refdes, from_pin|from_pins, cable_id, wire_index|wires, to_refdes, to_pin|to_pins}]; mates?: [{a, b, a_pins?, b_pins?}] → {connectors_total, cables_total, connections_total, mates_total, matched_ports, unmatched_refdes}"),
    CommandSpec::new("harness.netlist.get", "Get Harness Netlist", crate::checked!("harness.netlist.get", netlist_get))
        .icon("list")
        .noundo()
        .read_only()
        .contract(&NETLIST_GET_CONTRACT)
        .output(output_schema_for::<HarnessNetlistGetResult>)
        .params("→ {metadata, connectors, cables, connections, mates}"),
    CommandSpec::new("harness.wireviz.import", "Import WireViz Netlist", crate::checked!("harness.wireviz.import", wireviz_import))
        .icon("import")
        .contract(&WIREVIZ_IMPORT_CONTRACT)
        .output(output_schema_for::<HarnessWirevizImportResult>)
        .params("path: .yml|.yaml file; merge_mode?: update|replace → {connectors_imported, cables_imported, wires_imported, mates_imported, matched_ports, unmatched_refdes}"),
    CommandSpec::new("harness.wireviz.sync", "Sync Cut Lengths to WireViz", crate::checked!("harness.wireviz.sync", wireviz_sync))
        .icon("export")
        .noundo()
        .read_only()
        .contract(&WIREVIZ_SYNC_CONTRACT)
        .output(output_schema_for::<HarnessWirevizSyncResult>)
        .params("path: .yml|.yaml file; harness?: name|id; write_lengths?: bool; dry_run?: bool; round_up_mm?: number; slack_percent?: number → {path, diffs, written}"),
    CommandSpec::new("harness.check", "Check Harness DRC", crate::checked!("harness.check", harness_check))
        .icon("interference")
        .noundo()
        .read_only()
        .contract(&CHECK_CONTRACT)
        .output(output_schema_for::<HarnessCheckResult>)
        .params("harness?: name|id; clearance_mm?: number; sweep_joints?: [{joint, from, to, step}]; check_bend_radius?: bool; check_clip_fill?: bool; check_strain_relief?: bool; check_plating_parity?: bool; check_mates?: bool; check_clearance?: bool → {ok, poses_checked, bend_violations, clip_fill_violations, dynamic_strain_violations, plating_mismatches, mate_violations, over_stretch_violations, clearance_hits}"),
    CommandSpec::new("harness.bom", "Harness BOM & From-To List", crate::checked!("harness.bom", harness_bom))
        .icon("bom")
        .noundo()
        .read_only()
        .contract(&BOM_CONTRACT)
        .output(output_schema_for::<HarnessBomResult>)
        .params("harness?: name|id; path?: .csv|.json; include_terminals?: bool; round_up_mm?: number → {harness_name, wires, wire_spools, connectors, coverings, total_copper_mass_g, total_harness_mass_g, path}"),
    CommandSpec::new("harness.nailboard.export", "Export 1:1 Nailboard", crate::checked!("harness.nailboard.export", nailboard_export))
        .icon("export")
        .noundo()
        .read_only()
        .contract(&NAILBOARD_CONTRACT)
        .output(output_schema_for::<HarnessNailboardExportResult>)
        .params("harness: name|id; path: .svg|.dxf|.pdf|.png; scale?: number (default 1.0); sheet_size?: auto|A3|A2|A1|A0; include_pinout_tables?: bool; include_wire_table?: bool; include_shop_notes?: bool; fold_to_sheet?: bool; dpi?: number → {path, format, sheet_mm, scale, branch_count, folded, collisions_resolved, bytes}"),
    CommandSpec::new("harness.guide.export", "Export Step-by-Step Build Guide", crate::checked!("harness.guide.export", guide_export))
        .icon("drawing_note")
        .noundo()
        .read_only()
        .contract(&GUIDE_CONTRACT)
        .output(output_schema_for::<HarnessGuideExportResult>)
        .params("harness: name|id; path: .md|.html; nailboard_file?: string; moving_joints?: [string]; extra_notes?: [string]; round_up_mm?: number → {path, format, wire_count, connector_count, bytes}"),
    CommandSpec::new("harness.library.list", "List Standard Connector & Part-Port Library", crate::checked!("harness.library.list", library_list))
        .icon("list")
        .noundo()
        .read_only()
        .contract(&LIBRARY_LIST_CONTRACT)
        .output(output_schema_for::<HarnessLibraryListResult>)
        .params("filter?: string; part_ports_path?: path to PORTS.json/kicad_ports.json → {connectors: [...], part_ports?}"),
    CommandSpec::new("harness.library.load", "Load Custom Project Connector Catalog", crate::checked!("harness.library.load", library_load))
        .icon("import")
        .noundo()
        .contract(&LIBRARY_LOAD_CONTRACT)
        .output(output_schema_for::<HarnessLibraryLoadResult>)
        .params("path?: path to connectors.json; connectors?: [{id, family, gender, exit_mode?, default_plating?, min_stub_mm?, mating_clearance_mm?, wrench_clearance_mm?, mating_ids?, crimp_contacts: [...]}]; replace?: bool → {loaded, total_custom, total_connectors, ids}"),
];

// ============================================================================
// Parsing Helpers (Zero panics, hostile-input safe)
// ============================================================================

fn vec3_val(v: &Value) -> Option<Vec3> {
    let arr = v.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    let x = arr[0].as_f64()?;
    let y = arr[1].as_f64()?;
    let z = arr[2].as_f64()?;
    (x.is_finite() && y.is_finite() && z.is_finite()).then_some(Vec3::new(x, y, z))
}

fn parse_expr_val(cmd: &str, field: &str, v: &Value) -> Result<Expr> {
    match v {
        Value::String(s) if !s.trim().is_empty() && s.len() <= 256 => Ok(Expr::new(s.trim())),
        Value::Number(n) => {
            let f = n.as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, format!("`{field}` must be finite")))?;
            Ok(Expr::new(format!("{f}")))
        }
        _ => Err(bad(cmd, format!("`{field}` must be a number or expression string"))),
    }
}

fn parse_dir_val(cmd: &str, field: &str, v: &Value) -> Result<Dir> {
    let dir = super::features::axis_dir_form(v).map_err(|_| bad(cmd, format!("`{field}` must be X, Y, Z, -X, -Y, -Z, or a non-zero [x, y, z]")))?;
    Ok(Dir(dir))
}

fn parse_anchor(cmd: &str, v: &Value, body_override: Option<String>) -> Result<(GeoRef, Option<String>)> {
    // Allow shorthand `[x, y, z]` as a point anchor.
    if let Some(p) = vec3_val(v) {
        return Ok((GeoRef::Point { p }, body_override));
    }
    let Some(obj) = v.as_object() else {
        return Err(bad(cmd, "`anchor` must be [x,y,z] or an object with `point`, `face`, `edge`, `construct_point`, or `origin`"));
    };
    let explicit_body = obj.get("body").and_then(Value::as_str).map(str::to_string).or(body_override);
    if let Some(pv) = obj.get("point") {
        let p = vec3_val(pv).ok_or_else(|| bad(cmd, "`anchor.point` must be [x, y, z]"))?;
        return Ok((GeoRef::Point { p }, explicit_body));
    }
    if let Some(fv) = obj.get("face") {
        let at = vec3_val(fv).ok_or_else(|| bad(cmd, "`anchor.face` must be [x, y, z]"))?;
        let name = obj.get("name").and_then(Value::as_str).map(str::to_string);
        return Ok((GeoRef::Face { at, name }, explicit_body));
    }
    if let Some(ev) = obj.get("edge") {
        let at = vec3_val(ev).ok_or_else(|| bad(cmd, "`anchor.edge` must be [x, y, z]"))?;
        let name = obj.get("name").and_then(Value::as_str).map(str::to_string);
        return Ok((GeoRef::Edge { at, name }, explicit_body));
    }
    if let Some(cp) = obj.get("construct_point").and_then(Value::as_str) {
        return Ok((GeoRef::ConstructPoint { name: cp.into() }, explicit_body));
    }
    if obj.get("origin").and_then(Value::as_bool) == Some(true) {
        return Ok((GeoRef::Origin, explicit_body));
    }
    // Also accept native serialized `GeoRef` (`{"type": ...}`).
    if let Ok(g) = serde_json::from_value::<GeoRef>(v.clone()) {
        return Ok((g, explicit_body));
    }
    Err(bad(cmd, "`anchor` must specify `point`, `face`, `edge`, `construct_point`, `origin`, or a valid GeoRef"))
}

fn parse_occurrence_path(s: &Session, cmd: &str, occ: &Option<Value>, occ_path: &Option<Vec<u64>>) -> Result<Vec<u64>> {
    if let Some(path) = occ_path {
        return Ok(path.clone());
    }
    let Some(v) = occ else { return Ok(Vec::new()) };
    if v.is_null() {
        return Ok(Vec::new());
    }
    if let Some(id) = v.as_u64() {
        return Ok(vec![id]);
    }
    if let Some(name) = v.as_str() {
        if let Some(o) = s.doc.occurrences.iter().find(|o| o.name == name) {
            return Ok(vec![o.id]);
        }
        if let Some(c) = s.doc.components.iter().find(|c| c.name == name)
            && let Some(o) = s.doc.occurrences.iter().find(|o| o.component == c.id)
        {
            return Ok(vec![o.id]);
        }
        return Err(bad(cmd, format!("unknown occurrence or component `{name}`")));
    }
    Err(bad(cmd, "`occurrence` must be an occurrence id or name"))
}

fn apply_meta_param(dst: &mut ConnectorMeta, src: &ConnectorMetaParam) {
    if let Some(ref v) = src.connector_type {
        dst.connector_type = v.clone();
    }
    if let Some(ref v) = src.subtype {
        dst.subtype = Some(v.clone());
    }
    if let Some(ref v) = src.manufacturer {
        dst.manufacturer = v.clone();
    }
    if let Some(ref v) = src.mpn {
        dst.mpn = v.clone();
    }
    if let Some(ref v) = src.terminal_mpn {
        dst.terminal_mpn = Some(v.clone());
    }
    if let Some(n) = src.pincount {
        dst.pincount = n;
    }
    if let Some(ref pl) = src.pinlabels {
        dst.pinlabels = pl.clone();
    }
    if let Some(ref col) = src.color {
        dst.color = Some(col.clone());
    }
    if let Some(ref p) = src.plating {
        dst.plating = ContactPlating::parse(p);
    }
    if let Some(ref n) = src.notes {
        dst.notes = n.clone();
    }
}

fn parse_route_point(cmd: &str, v: &Value) -> Result<RoutePoint> {
    if let Some(p) = vec3_val(v) {
        return Ok(RoutePoint::Position { pos: Position(p) });
    }
    if let Some(obj) = v.as_object() {
        if let Some(pv) = obj.get("point")
            && let Some(p) = vec3_val(pv)
        {
            return Ok(RoutePoint::Position { pos: Position(p) });
        }
        if let Some(av) = obj.get("anchor") {
            let (anchor, _) = parse_anchor(cmd, av, None)?;
            let offset = obj.get("offset").and_then(vec3_val).map(Position);
            return Ok(RoutePoint::Geo { anchor, offset });
        }
    }
    Err(bad(cmd, "route point must be [x, y, z] or {anchor, offset?}"))
}

fn parse_covering(cmd: &str, v: &Value) -> Result<Option<CoveringSpec>> {
    if v.is_null() {
        return Ok(None);
    }
    let Some(obj) = v.as_object() else {
        return Err(bad(cmd, "`covering` must be an object with `kind`"));
    };
    let kind_str = obj.get("kind").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`covering.kind` is required"))?;
    let kind = match kind_str.to_ascii_lowercase().as_str() {
        "pet_braid" | "braid" | "pet" => CoveringKind::PetBraid,
        "corrugated_loom" | "loom" | "conduit" => CoveringKind::CorrugatedLoom,
        "heatshrink" | "heat_shrink" => CoveringKind::Heatshrink,
        "tape" | "kapton" => CoveringKind::Tape,
        "pvc_sleeve" | "pvc" => CoveringKind::PvcSleeve,
        "custom" => CoveringKind::Custom,
        _ => return Err(bad(cmd, format!("unknown covering kind `{kind_str}`"))),
    };
    let wall_mm = obj.get("wall_mm").and_then(Value::as_f64).filter(|w| w.is_finite() && *w >= 0.0);
    let color = obj.get("color").and_then(Value::as_str).map(str::to_string);
    let mpn = obj.get("mpn").and_then(Value::as_str).map(str::to_string);
    Ok(Some(CoveringSpec { kind, wall_mm, color, mpn }))
}

fn parse_route_nodes(cmd: &str, raw_nodes: &[Value]) -> Result<Vec<RouteNodeSpec>> {
    if raw_nodes.is_empty() || raw_nodes.len() > 256 {
        return Err(bad(cmd, "`nodes` must contain between 1 and 256 entries"));
    }
    let mut out = Vec::with_capacity(raw_nodes.len());
    let mut seen_ids = BTreeSet::new();
    for v in raw_nodes {
        let Some(obj) = v.as_object() else {
            return Err(bad(cmd, "each node must be an object"));
        };
        let id = obj
            .get("id")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| bad(cmd, "each node needs a non-empty `id`"))?;
        if !seen_ids.insert(id.to_string()) {
            return Err(bad(cmd, format!("duplicate node id `{id}`")));
        }
        let kind_str =
            obj.get("kind").and_then(Value::as_str).ok_or_else(|| bad(cmd, format!("node `{id}` missing `kind` (port|clip|branch|waypoint)")))?;
        let occ_path: Vec<u64> =
            obj.get("occurrence_path").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_u64).collect()).unwrap_or_default();
        let kind = match kind_str.to_ascii_lowercase().as_str() {
            "port" => {
                let refdes = obj.get("refdes").and_then(Value::as_str).ok_or_else(|| bad(cmd, format!("port node `{id}` requires `refdes`")))?;
                RouteNodeKind::Port { refdes: refdes.to_string(), feature: None, occurrence_path: occ_path }
            }
            "clip" => {
                let tag = obj.get("tag").and_then(Value::as_str).ok_or_else(|| bad(cmd, format!("clip node `{id}` requires `tag`")))?;
                RouteNodeKind::Clip { tag: tag.to_string(), feature: None, occurrence_path: occ_path }
            }
            "branch" => {
                let pv = obj.get("position").ok_or_else(|| bad(cmd, format!("branch node `{id}` requires `position`")))?;
                let position = parse_route_point(cmd, pv)?;
                let tangent = match obj.get("tangent") {
                    None | Some(Value::Null) => None,
                    Some(tv) => Some(parse_dir_val(cmd, "tangent", tv)?),
                };
                RouteNodeKind::Branch { position, tangent }
            }
            "waypoint" => {
                let pv = obj.get("position").ok_or_else(|| bad(cmd, format!("waypoint node `{id}` requires `position`")))?;
                let position = parse_route_point(cmd, pv)?;
                RouteNodeKind::Waypoint { position }
            }
            _ => return Err(bad(cmd, format!("unknown node kind `{kind_str}` (expected port|clip|branch|waypoint)"))),
        };
        out.push(RouteNodeSpec { id: id.to_string(), kind });
    }
    Ok(out)
}

fn parse_wire_mode(cmd: &str, raw: &str) -> Result<WireRenderMode> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "individual" | "wires" | "physical" => Ok(WireRenderMode::Individual),
        "bundle" | "legacy" | "tube" => Ok(WireRenderMode::Bundle),
        other => Err(bad(cmd, format!("unknown `wire_mode` `{other}` (expected individual or bundle)"))),
    }
}

fn parse_sheath_mode(cmd: &str, raw: &str) -> Result<SheathDisplayMode> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "solid" | "opaque" => Ok(SheathDisplayMode::Solid),
        "translucent" | "xray" | "x-ray" | "transparent" => Ok(SheathDisplayMode::Translucent),
        "peeled" | "retracted" | "cutaway" => Ok(SheathDisplayMode::Peeled),
        "hidden" | "none" | "bare" => Ok(SheathDisplayMode::Hidden),
        other => Err(bad(cmd, format!("unknown `sheath_mode` `{other}` (expected solid, translucent, peeled, or hidden)"))),
    }
}

fn parse_lay_mode(cmd: &str, raw: &str) -> Result<WireLayMode> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "auto" => Ok(WireLayMode::Auto),
        "parallel" | "straight" => Ok(WireLayMode::Parallel),
        "twisted" | "helical" => Ok(WireLayMode::Twisted),
        "braided" | "woven" | "braid" => Ok(WireLayMode::Braided),
        other => Err(bad(cmd, format!("unknown `lay_mode` `{other}` (expected auto, parallel, twisted, or braided)"))),
    }
}

fn parse_route_segments(cmd: &str, raw_segs: &[Value]) -> Result<Vec<RouteSegmentSpec>> {
    if raw_segs.is_empty() || raw_segs.len() > 256 {
        return Err(bad(cmd, "`segments` must contain between 1 and 256 entries"));
    }
    let mut out = Vec::with_capacity(raw_segs.len());
    let mut seen_ids = BTreeSet::new();
    for v in raw_segs {
        let Some(obj) = v.as_object() else {
            return Err(bad(cmd, "each segment must be an object"));
        };
        let id = obj
            .get("id")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| bad(cmd, "each segment needs a non-empty `id`"))?;
        if !seen_ids.insert(id.to_string()) {
            return Err(bad(cmd, format!("duplicate segment id `{id}`")));
        }
        let from = obj.get("from").and_then(Value::as_str).ok_or_else(|| bad(cmd, format!("segment `{id}` requires `from`")))?;
        let to = obj.get("to").and_then(Value::as_str).ok_or_else(|| bad(cmd, format!("segment `{id}` requires `to`")))?;
        let clips: Vec<String> =
            obj.get("clips").and_then(Value::as_array).map(|a| a.iter().filter_map(|x| x.as_str().map(str::to_string)).collect()).unwrap_or_default();
        let mut waypoints = Vec::new();
        if let Some(wps) = obj.get("waypoints").and_then(Value::as_array) {
            for wp in wps {
                waypoints.push(parse_route_point(cmd, wp)?);
            }
        }
        let covering = match obj.get("covering") {
            None | Some(Value::Null) => None,
            Some(cv) => parse_covering(cmd, cv)?,
        };
        let slack_percent = match obj.get("slack_percent") {
            None | Some(Value::Null) => Expr::new("5"),
            Some(sv) => parse_expr_val(cmd, "slack_percent", sv)?,
        };
        let extra_length = match obj.get("extra_length") {
            None | Some(Value::Null) => Expr::new("0 mm"),
            Some(ev) => parse_expr_val(cmd, "extra_length", ev)?,
        };
        let is_dynamic = obj.get("is_dynamic").and_then(Value::as_bool).unwrap_or(false);
        let min_bend_factor = match obj.get("min_bend_factor") {
            None | Some(Value::Null) => Expr::new(if is_dynamic { "8" } else { "6" }),
            Some(mv) => parse_expr_val(cmd, "min_bend_factor", mv)?,
        };
        let min_bend_radius_floor = match obj.get("min_bend_radius_floor") {
            None | Some(Value::Null) => None,
            Some(fv) => Some(parse_expr_val(cmd, "min_bend_radius_floor", fv)?),
        };
        let fallback_od = match obj.get("fallback_od") {
            None | Some(Value::Null) => None,
            Some(ov) => Some(parse_expr_val(cmd, "fallback_od", ov)?),
        };
        let lay_mode = match obj.get("lay_mode") {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) => Some(parse_lay_mode(cmd, s)?),
            Some(_) => return Err(bad(cmd, "`lay_mode` must be a string (auto|parallel|twisted|braided)")),
        };
        out.push(RouteSegmentSpec {
            id: id.to_string(),
            from: from.to_string(),
            to: to.to_string(),
            clips,
            waypoints,
            covering,
            slack_percent,
            extra_length,
            min_bend_factor,
            min_bend_radius_floor,
            fallback_od,
            is_dynamic,
            lay_mode,
        });
    }
    Ok(out)
}

fn capture_anchor_face_name(s: &Session, anchor: GeoRef, body: Option<&str>) -> GeoRef {
    match anchor {
        GeoRef::Face { at, name: None } => {
            let st = s.model.state();
            let captured = body
                .and_then(|b| st.body(b))
                .and_then(|mb| solidcraft_doc::naming::face_name_at_body(mb, at))
                .or_else(|| solidcraft_doc::naming::face_names_at(&st, &[at]).into_iter().next().filter(|n| !n.is_empty()));
            GeoRef::Face { at, name: captured }
        }
        other => other,
    }
}

fn feature_error_detail(s: &Session, fid: u64) -> Option<String> {
    s.model.results.iter().find(|r| r.id == fid).and_then(|r| r.error.as_ref().map(ToString::to_string))
}

fn find_route(s: &Session, cmd: &str, harness: Option<&Value>) -> Result<Vec<EvaluatedHarnessRoute>> {
    let st = s.model.state();
    match harness {
        None | Some(Value::Null) => {
            let routes: Vec<EvaluatedHarnessRoute> = st.harness_routes.values().cloned().collect();
            if routes.is_empty() {
                if let Some(f) = s.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::HarnessRoute { .. }))
                    && let Some(err) = feature_error_detail(s, f.id)
                {
                    return Err(bad(cmd, format!("harness route `{}` failed to evaluate: {err}", f.name)));
                }
                return Err(bad(cmd, "no evaluated harness routes in the design"));
            }
            Ok(routes)
        }
        Some(v) => {
            if let Some(id) = v.as_u64() {
                if let Some(r) = st.harness_routes.get(&id) {
                    return Ok(vec![r.clone()]);
                }
                if let Some(err) = feature_error_detail(s, id) {
                    return Err(bad(cmd, format!("harness route {id} failed to evaluate: {err}")));
                }
                return Err(bad(cmd, format!("no harness route with feature id {id}")));
            }
            if let Some(name) = v.as_str() {
                if let Some(r) = st.harness_routes.values().find(|r| r.name == name) {
                    return Ok(vec![r.clone()]);
                }
                if let Some(f) =
                    s.doc.features.iter().find(|f| matches!(&f.kind, FeatureKind::HarnessRoute { spec } if spec.name == name || f.name == name))
                    && let Some(err) = feature_error_detail(s, f.id)
                {
                    return Err(bad(cmd, format!("harness route `{name}` failed to evaluate: {err}")));
                }
                return Err(bad(cmd, format!("no harness route named `{name}`")));
            }
            Err(bad(cmd, "`harness` must be a harness name or feature id"))
        }
    }
}

fn find_route_feature_id(s: &Session, cmd: &str, harness: &Value) -> Result<u64> {
    if let Some(id) = harness.as_u64() {
        if s.doc.features.iter().any(|f| f.id == id && matches!(f.kind, FeatureKind::HarnessRoute { .. })) {
            return Ok(id);
        }
        return Err(bad(cmd, format!("no harness route feature with id {id}")));
    }
    if let Some(name) = harness.as_str() {
        if let Some(f) = s.doc.features.iter().find(|f| match &f.kind {
            FeatureKind::HarnessRoute { spec } => spec.name == name || f.name == name,
            _ => false,
        }) {
            return Ok(f.id);
        }
        return Err(bad(cmd, format!("no harness route named `{name}`")));
    }
    Err(bad(cmd, "`harness` must be a harness name or feature id"))
}

fn build_bom_for_route(s: &Session, route: &EvaluatedHarnessRoute, round_up_mm: f64, slack_override_pct: Option<f64>) -> HarnessBom {
    let st = s.model.state();
    let mut port_internal = BTreeMap::new();
    for p in st.harness_ports.values() {
        port_internal.insert(p.refdes.clone(), p.internal_length_mm);
    }
    let seg_inputs: Vec<BomSegmentInput> = route
        .segments
        .iter()
        .map(|seg| BomSegmentInput {
            segment_id: seg.id.clone(),
            arc_length_mm: seg.arc_length_mm,
            slack_fraction: slack_override_pct.map_or(seg.slack_fraction, |pct| (pct / 100.0).max(0.0)),
            extra_length_mm: seg.extra_length_mm,
            core_od_mm: seg.sizing.core_od_mm,
            bundle_od_mm: seg.sizing.bundle_od_mm,
            covering: seg.covering.clone(),
        })
        .collect();
    build_harness_bom(&route.name, &s.doc.harness_netlist, &route.routed_wires, &seg_inputs, &port_internal, round_up_mm)
}

fn route_result_json(cmd: &str, route: &EvaluatedHarnessRoute) -> Result<Value> {
    let total_len: f64 = route.segments.iter().map(|seg| seg.arc_length_mm).sum();
    let segments: Vec<SegmentSummary> = route
        .segments
        .iter()
        .map(|seg| SegmentSummary {
            id: seg.id.clone(),
            from: seg.from_node.clone(),
            to: seg.to_node.clone(),
            arc_length_mm: seg.arc_length_mm,
            bundle_od_mm: seg.sizing.bundle_od_mm,
            wire_count: seg.sizing.wire_count,
            min_bend_radius_mm: seg.bend_cert.min_radius_mm.is_finite().then_some(seg.bend_cert.min_radius_mm),
            required_bend_radius_mm: seg.required_bend_radius_mm,
            is_dynamic: seg.is_dynamic,
        })
        .collect();
    let wire_mode_str = match route.wire_mode {
        WireRenderMode::Individual => "individual",
        WireRenderMode::Bundle => "bundle",
    };
    let sheath_mode_str = match route.sheath_mode {
        SheathDisplayMode::Solid => "solid",
        SheathDisplayMode::Translucent => "translucent",
        SheathDisplayMode::Peeled => "peeled",
        SheathDisplayMode::Hidden => "hidden",
    };
    let swept_wires = route.bodies.iter().filter(|b| b.contains(":wire_")).count();
    let res = HarnessRouteResult {
        feature_id: route.feature_id,
        name: route.name.clone(),
        wire_mode: wire_mode_str.to_string(),
        sheath_mode: sheath_mode_str.to_string(),
        bodies: route.bodies.clone(),
        sheath_bodies: route.sheath_bodies.clone(),
        total_bundle_length_mm: total_len,
        routed_wires: route.routed_wires.len(),
        swept_wires,
        segments,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Port Commands
// ============================================================================

fn port_create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.port.create";
    let req: HarnessPortCreateParams = crate::schema::read(cmd, p)?;
    let refdes = req.refdes.trim().to_string();
    if refdes.is_empty() {
        return Err(bad(cmd, "`refdes` must not be empty"));
    }
    let (raw_anchor, body) = parse_anchor(cmd, &req.anchor, req.body)?;
    let anchor = capture_anchor_face_name(s, raw_anchor, body.as_deref());
    let occurrence_path = parse_occurrence_path(s, cmd, &req.occurrence, &req.occurrence_path)?;
    let exit_dir = match &req.exit_dir {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_dir_val(cmd, "exit_dir", v)?),
    };
    let pad_normal = match &req.pad_normal {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_dir_val(cmd, "pad_normal", v)?),
    };

    let connector_id = match req.connector_id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(cid) => {
            let entry = resolve_connector(cid)
                .ok_or_else(|| bad(cmd, format!("unknown `connector_id` `{cid}` — call `harness.library.list` to see valid library IDs")))?;
            Some(entry.id)
        }
        None => None,
    };
    let lib_entry = connector_id.as_deref().and_then(resolve_connector);

    let stub_length = match &req.stub_length {
        None | Some(Value::Null) => match lib_entry.as_ref() {
            Some(e) => Expr::new(format!("{} mm", e.min_stub_mm)),
            None => Expr::new("12 mm"),
        },
        Some(v) => parse_expr_val(cmd, "stub_length", v)?,
    };
    let internal_length = match &req.internal_length {
        None | Some(Value::Null) => Expr::new("10 mm"),
        Some(v) => parse_expr_val(cmd, "internal_length", v)?,
    };
    let mating_clearance = match &req.mating_clearance {
        None | Some(Value::Null) => lib_entry.as_ref().filter(|e| e.mating_clearance_mm > 0.0).map(|e| Expr::new(format!("{} mm", e.mating_clearance_mm))),
        Some(v) => Some(parse_expr_val(cmd, "mating_clearance", v)?),
    };
    let mut meta = ConnectorMeta::default();
    if let Some(ref mp) = req.meta {
        apply_meta_param(&mut meta, mp);
    }
    if let Some(ref e) = lib_entry {
        if meta.connector_type.is_empty() {
            meta.connector_type = e.family.clone();
        }
        if meta.plating.is_none() {
            meta.plating = Some(e.default_plating);
        }
        if meta.terminal_mpn.is_none() {
            meta.terminal_mpn = e.default_terminal_mpn().map(str::to_string);
        }
    }

    let spec = HarnessPortSpec {
        refdes: refdes.clone(),
        anchor,
        body,
        occurrence_path,
        exit_dir,
        flip_exit: req.flip_exit.unwrap_or(false),
        stub_length,
        internal_length,
        mating_clearance,
        connector_id,
        pad_normal,
        meta: meta.clone(),
    };

    // Sync explicit or library-derived connector metadata into the document's netlist so DRC/BOM immediately sees it.
    if req.meta.is_some() || lib_entry.is_some() {
        let entry = s
            .doc_mut()
            .harness_netlist
            .connectors
            .entry(refdes.clone())
            .or_insert_with(|| solidcraft_doc::harness::LogicalConnector { refdes: refdes.clone(), meta: ConnectorMeta::default() });
        if let Some(ref mp) = req.meta {
            apply_meta_param(&mut entry.meta, mp);
        }
        if let Some(ref e) = lib_entry {
            if entry.meta.connector_type.is_empty() {
                entry.meta.connector_type = e.family.to_string();
            }
            if entry.meta.plating.is_none() {
                entry.meta.plating = Some(e.default_plating);
            }
            if entry.meta.terminal_mpn.is_none() {
                entry.meta.terminal_mpn = e.default_terminal_mpn().map(str::to_string);
            }
        }
    }

    let added = super::features::add_feature_local(s, p, FeatureKind::HarnessPort { spec: Box::new(spec) })?;
    let fid = added.get("feature").and_then(Value::as_u64).ok_or_else(|| EngineError::Internal(cmd.into(), "missing feature id".into()))?;
    let st = s.model.state();
    let eval = st.harness_ports.get(&fid).ok_or_else(|| bad(cmd, format!("harness port `{refdes}` did not evaluate")))?;
    let res = HarnessPortResult {
        feature_id: eval.feature_id,
        refdes: eval.refdes.clone(),
        occurrence_path: eval.occurrence_path.clone(),
        world_origin: [eval.world_origin.x, eval.world_origin.y, eval.world_origin.z],
        world_exit_dir: [eval.world_exit_dir.x, eval.world_exit_dir.y, eval.world_exit_dir.z],
        stub_length_mm: eval.stub_length_mm,
        internal_length_mm: eval.internal_length_mm,
        connector_id: eval.connector_id.clone(),
        world_pad_normal: eval.world_pad_normal.map(|n| [n.x, n.y, n.z]),
        bound_wires: s.doc.harness_netlist.bound_wire_count(&eval.refdes),
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn port_edit(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.port.edit";
    let req: HarnessPortEditParams = crate::schema::read(cmd, p)?;
    let fid = if let Some(id) = req.feature {
        id
    } else if let Some(ref refdes) = req.refdes {
        s.doc
            .features
            .iter()
            .find_map(|f| match &f.kind {
                FeatureKind::HarnessPort { spec } if spec.refdes == *refdes => Some(f.id),
                _ => None,
            })
            .ok_or_else(|| bad(cmd, format!("unknown harness port `{refdes}`")))?
    } else {
        return Err(bad(cmd, "specify `refdes` or `feature`"));
    };

    let new_occ = if req.occurrence.is_some() || req.occurrence_path.is_some() {
        Some(parse_occurrence_path(s, cmd, &req.occurrence, &req.occurrence_path)?)
    } else {
        None
    };

    let new_anchor = match &req.anchor {
        Some(av) => {
            let (raw, b) = parse_anchor(cmd, av, req.body.clone())?;
            let eff_body = b.as_deref().or(req.body.as_deref());
            Some((capture_anchor_face_name(s, raw, eff_body), b))
        }
        None => None,
    };

    let new_connector_id: Option<Option<String>> = match &req.connector_id {
        None => None,
        Some(Value::Null) => Some(None),
        Some(Value::String(raw)) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                Some(None)
            } else {
                let e = resolve_connector(trimmed)
                    .ok_or_else(|| bad(cmd, format!("unknown `connector_id` `{trimmed}` — call `harness.library.list` to see valid library IDs")))?;
                Some(Some(e.id))
            }
        }
        Some(_) => return Err(bad(cmd, "`connector_id` must be a string or null")),
    };
    let lib_entry = new_connector_id.as_ref().and_then(|opt| opt.as_deref()).and_then(resolve_connector);

    let updated_refdes = {
        let feat = s.doc_mut().feature_mut(fid).ok_or_else(|| bad(cmd, format!("unknown feature {fid}")))?;
        let FeatureKind::HarnessPort { spec } = &mut feat.kind else {
            return Err(bad(cmd, format!("feature {fid} is not a harness port")));
        };
        if let Some((anchor, body)) = new_anchor {
            spec.anchor = anchor;
            if body.is_some() {
                spec.body = body;
            }
        } else if let Some(b) = req.body {
            spec.body = Some(b);
        }
        if let Some(occ) = new_occ {
            spec.occurrence_path = occ;
        }
        if let Some(ref ev) = req.exit_dir {
            spec.exit_dir = if ev.is_null() { None } else { Some(parse_dir_val(cmd, "exit_dir", ev)?) };
        }
        if let Some(ref pv) = req.pad_normal {
            spec.pad_normal = if pv.is_null() { None } else { Some(parse_dir_val(cmd, "pad_normal", pv)?) };
        }
        if let Some(flip) = req.flip_exit {
            spec.flip_exit = flip;
        }
        if let Some(ref sv) = req.stub_length {
            spec.stub_length = parse_expr_val(cmd, "stub_length", sv)?;
        }
        if let Some(ref iv) = req.internal_length {
            spec.internal_length = parse_expr_val(cmd, "internal_length", iv)?;
        }
        if let Some(ref mv) = req.mating_clearance {
            spec.mating_clearance = if mv.is_null() { None } else { Some(parse_expr_val(cmd, "mating_clearance", mv)?) };
        }
        if let Some(cid_opt) = new_connector_id {
            spec.connector_id = cid_opt;
        }
        if let Some(ref mp) = req.meta {
            apply_meta_param(&mut spec.meta, mp);
        }
        if let Some(ref e) = lib_entry {
            if spec.meta.connector_type.is_empty() {
                spec.meta.connector_type = e.family.to_string();
            }
            if spec.meta.plating.is_none() {
                spec.meta.plating = Some(e.default_plating);
            }
            if spec.meta.terminal_mpn.is_none() {
                spec.meta.terminal_mpn = e.default_terminal_mpn().map(str::to_string);
            }
            if req.mating_clearance.is_none() && spec.mating_clearance.is_none() && e.mating_clearance_mm > 0.0 {
                spec.mating_clearance = Some(Expr::new(format!("{} mm", e.mating_clearance_mm)));
            }
        }
        spec.refdes.clone()
    };
    if req.meta.is_some() || lib_entry.is_some() {
        let entry = s
            .doc_mut()
            .harness_netlist
            .connectors
            .entry(updated_refdes.clone())
            .or_insert_with(|| solidcraft_doc::harness::LogicalConnector { refdes: updated_refdes.clone(), meta: ConnectorMeta::default() });
        if let Some(ref mp) = req.meta {
            apply_meta_param(&mut entry.meta, mp);
        }
        if let Some(ref e) = lib_entry {
            if entry.meta.connector_type.is_empty() {
                entry.meta.connector_type = e.family.to_string();
            }
            if entry.meta.plating.is_none() {
                entry.meta.plating = Some(e.default_plating);
            }
            if entry.meta.terminal_mpn.is_none() {
                entry.meta.terminal_mpn = e.default_terminal_mpn().map(str::to_string);
            }
        }
    }

    s.refresh();
    let st = s.model.state();
    let eval = st.harness_ports.get(&fid).ok_or_else(|| bad(cmd, "harness port did not evaluate after edit"))?;
    let res = HarnessPortResult {
        feature_id: eval.feature_id,
        refdes: eval.refdes.clone(),
        occurrence_path: eval.occurrence_path.clone(),
        world_origin: [eval.world_origin.x, eval.world_origin.y, eval.world_origin.z],
        world_exit_dir: [eval.world_exit_dir.x, eval.world_exit_dir.y, eval.world_exit_dir.z],
        stub_length_mm: eval.stub_length_mm,
        internal_length_mm: eval.internal_length_mm,
        connector_id: eval.connector_id.clone(),
        world_pad_normal: eval.world_pad_normal.map(|n| [n.x, n.y, n.z]),
        bound_wires: s.doc.harness_netlist.bound_wire_count(&eval.refdes),
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn port_delete(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.port.delete";
    let req: HarnessPortDeleteParams = crate::schema::read(cmd, p)?;
    let (fid, name) = if let Some(id) = req.feature {
        let f = s
            .doc
            .features
            .iter()
            .find(|f| f.id == id && matches!(f.kind, FeatureKind::HarnessPort { .. }))
            .ok_or_else(|| bad(cmd, format!("unknown harness port feature {id}")))?;
        (f.id, f.name.clone())
    } else if let Some(ref refdes) = req.refdes {
        let f = s
            .doc
            .features
            .iter()
            .find(|f| matches!(&f.kind, FeatureKind::HarnessPort { spec } if spec.refdes == *refdes))
            .ok_or_else(|| bad(cmd, format!("unknown harness port `{refdes}`")))?;
        (f.id, refdes.clone())
    } else {
        return Err(bad(cmd, "specify `refdes` or `feature`"));
    };
    s.doc_mut().features.retain(|f| f.id != fid);
    s.refresh();
    serde_json::to_value(HarnessDeleteResult { deleted_feature_id: fid, name }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn port_list(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.port.list";
    let req: HarnessPortListParams = crate::schema::read(cmd, p)?;
    let st = s.model.state();
    let ports: Vec<HarnessPortResult> = st
        .harness_ports
        .values()
        .filter(|pt| req.component.is_none_or(|c| pt.component == c))
        .map(|eval| HarnessPortResult {
            feature_id: eval.feature_id,
            refdes: eval.refdes.clone(),
            occurrence_path: eval.occurrence_path.clone(),
            world_origin: [eval.world_origin.x, eval.world_origin.y, eval.world_origin.z],
            world_exit_dir: [eval.world_exit_dir.x, eval.world_exit_dir.y, eval.world_exit_dir.z],
            stub_length_mm: eval.stub_length_mm,
            internal_length_mm: eval.internal_length_mm,
            connector_id: eval.connector_id.clone(),
            world_pad_normal: eval.world_pad_normal.map(|n| [n.x, n.y, n.z]),
            bound_wires: s.doc.harness_netlist.bound_wire_count(&eval.refdes),
        })
        .collect();
    serde_json::to_value(HarnessPortListResult { ports }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Clip Commands
// ============================================================================

fn clip_create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.clip.create";
    let req: HarnessClipCreateParams = crate::schema::read(cmd, p)?;
    let tag = req.tag.trim().to_string();
    if tag.is_empty() {
        return Err(bad(cmd, "`tag` must not be empty"));
    }
    let (raw_anchor, body) = parse_anchor(cmd, &req.anchor, req.body)?;
    let anchor = capture_anchor_face_name(s, raw_anchor, body.as_deref());
    let occurrence_path = parse_occurrence_path(s, cmd, &req.occurrence, &req.occurrence_path)?;
    let axis = match &req.axis {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_dir_val(cmd, "axis", v)?),
    };
    let pass_length = match &req.pass_length {
        None | Some(Value::Null) => Expr::new("0 mm"),
        Some(v) => parse_expr_val(cmd, "pass_length", v)?,
    };
    let max_bundle_od = match &req.max_bundle_od {
        None | Some(Value::Null) => Expr::new("20 mm"),
        Some(v) => parse_expr_val(cmd, "max_bundle_od", v)?,
    };
    let normal_offset = match &req.normal_offset {
        None | Some(Value::Null) => Expr::new("0 mm"),
        Some(v) => parse_expr_val(cmd, "normal_offset", v)?,
    };

    let spec = HarnessClipSpec {
        tag: tag.clone(),
        anchor,
        body,
        occurrence_path,
        axis,
        pass_length,
        max_bundle_od,
        normal_offset,
        is_strain_relief: req.is_strain_relief.unwrap_or(false),
        zone: req.zone,
    };

    let added = super::features::add_feature_local(s, p, FeatureKind::HarnessClip { spec: Box::new(spec) })?;
    let fid = added.get("feature").and_then(Value::as_u64).ok_or_else(|| EngineError::Internal(cmd.into(), "missing feature id".into()))?;
    let st = s.model.state();
    let eval = st.harness_clips.get(&fid).ok_or_else(|| bad(cmd, format!("harness clip `{tag}` did not evaluate")))?;
    let res = HarnessClipResult {
        feature_id: eval.feature_id,
        tag: eval.tag.clone(),
        occurrence_path: eval.occurrence_path.clone(),
        world_origin: [eval.world_origin.x, eval.world_origin.y, eval.world_origin.z],
        world_axis: eval.world_axis.map(|a| [a.x, a.y, a.z]),
        max_bundle_od_mm: eval.max_bundle_od_mm,
        is_strain_relief: eval.is_strain_relief,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn clip_edit(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.clip.edit";
    let req: HarnessClipEditParams = crate::schema::read(cmd, p)?;
    let fid = if let Some(id) = req.feature {
        id
    } else if let Some(ref tag) = req.tag {
        s.doc
            .features
            .iter()
            .find_map(|f| match &f.kind {
                FeatureKind::HarnessClip { spec } if spec.tag == *tag => Some(f.id),
                _ => None,
            })
            .ok_or_else(|| bad(cmd, format!("unknown harness clip `{tag}`")))?
    } else {
        return Err(bad(cmd, "specify `tag` or `feature`"));
    };

    let new_occ = if req.occurrence.is_some() || req.occurrence_path.is_some() {
        Some(parse_occurrence_path(s, cmd, &req.occurrence, &req.occurrence_path)?)
    } else {
        None
    };

    let new_anchor = match &req.anchor {
        Some(av) => {
            let (raw, b) = parse_anchor(cmd, av, req.body.clone())?;
            let eff_body = b.as_deref().or(req.body.as_deref());
            Some((capture_anchor_face_name(s, raw, eff_body), b))
        }
        None => None,
    };

    {
        let feat = s.doc_mut().feature_mut(fid).ok_or_else(|| bad(cmd, format!("unknown feature {fid}")))?;
        let FeatureKind::HarnessClip { spec } = &mut feat.kind else {
            return Err(bad(cmd, format!("feature {fid} is not a harness clip")));
        };
        if let Some((anchor, body)) = new_anchor {
            spec.anchor = anchor;
            if body.is_some() {
                spec.body = body;
            }
        } else if let Some(b) = req.body {
            spec.body = Some(b);
        }
        if let Some(occ) = new_occ {
            spec.occurrence_path = occ;
        }
        if let Some(ref av) = req.axis {
            spec.axis = if av.is_null() { None } else { Some(parse_dir_val(cmd, "axis", av)?) };
        }
        if let Some(ref pv) = req.pass_length {
            spec.pass_length = parse_expr_val(cmd, "pass_length", pv)?;
        }
        if let Some(ref mv) = req.max_bundle_od {
            spec.max_bundle_od = parse_expr_val(cmd, "max_bundle_od", mv)?;
        }
        if let Some(ref nv) = req.normal_offset {
            spec.normal_offset = parse_expr_val(cmd, "normal_offset", nv)?;
        }
        if let Some(sr) = req.is_strain_relief {
            spec.is_strain_relief = sr;
        }
        if let Some(z) = req.zone {
            spec.zone = Some(z);
        }
    }

    s.refresh();
    let st = s.model.state();
    let eval = st.harness_clips.get(&fid).ok_or_else(|| bad(cmd, "harness clip did not evaluate after edit"))?;
    let res = HarnessClipResult {
        feature_id: eval.feature_id,
        tag: eval.tag.clone(),
        occurrence_path: eval.occurrence_path.clone(),
        world_origin: [eval.world_origin.x, eval.world_origin.y, eval.world_origin.z],
        world_axis: eval.world_axis.map(|a| [a.x, a.y, a.z]),
        max_bundle_od_mm: eval.max_bundle_od_mm,
        is_strain_relief: eval.is_strain_relief,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn clip_delete(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.clip.delete";
    let req: HarnessClipDeleteParams = crate::schema::read(cmd, p)?;
    let (fid, name) = if let Some(id) = req.feature {
        let f = s
            .doc
            .features
            .iter()
            .find(|f| f.id == id && matches!(f.kind, FeatureKind::HarnessClip { .. }))
            .ok_or_else(|| bad(cmd, format!("unknown harness clip feature {id}")))?;
        (f.id, f.name.clone())
    } else if let Some(ref tag) = req.tag {
        let f = s
            .doc
            .features
            .iter()
            .find(|f| matches!(&f.kind, FeatureKind::HarnessClip { spec } if spec.tag == *tag))
            .ok_or_else(|| bad(cmd, format!("unknown harness clip `{tag}`")))?;
        (f.id, tag.clone())
    } else {
        return Err(bad(cmd, "specify `tag` or `feature`"));
    };
    s.doc_mut().features.retain(|f| f.id != fid);
    s.refresh();
    serde_json::to_value(HarnessDeleteResult { deleted_feature_id: fid, name }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Route Commands
// ============================================================================

fn route_create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.route.create";
    let req: HarnessRouteCreateParams = crate::schema::read(cmd, p)?;
    let name = req.name.trim().to_string();
    if name.is_empty() {
        return Err(bad(cmd, "`name` must not be empty"));
    }
    let nodes = parse_route_nodes(cmd, &req.nodes)?;
    let segments = parse_route_segments(cmd, &req.segments)?;
    let packing_factor = match &req.packing_factor {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_expr_val(cmd, "packing_factor", v)?),
    };
    let wire_mode = match req.wire_mode.as_deref() {
        None => None,
        Some(raw) => Some(parse_wire_mode(cmd, raw)?),
    };
    let sheath_mode = match req.sheath_mode.as_deref() {
        None => None,
        Some(raw) => Some(parse_sheath_mode(cmd, raw)?),
    };
    let sheath_peel_mm = match &req.sheath_peel_mm {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_expr_val(cmd, "sheath_peel_mm", v)?),
    };
    let spec = HarnessRouteSpec {
        name: name.clone(),
        nodes,
        segments,
        netlist_filter: req.netlist_filter,
        packing_factor,
        wire_mode,
        sheath_mode,
        sheath_peel_mm,
    };

    let added = super::features::add_feature_local(s, p, FeatureKind::HarnessRoute { spec: Box::new(spec) })?;
    let fid = added.get("feature").and_then(Value::as_u64).ok_or_else(|| EngineError::Internal(cmd.into(), "missing feature id".into()))?;
    let st = s.model.state();
    let eval = st.harness_routes.get(&fid).ok_or_else(|| bad(cmd, format!("harness route `{name}` did not evaluate")))?;
    route_result_json(cmd, eval)
}

fn route_edit(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.route.edit";
    let req: HarnessRouteEditParams = crate::schema::read(cmd, p)?;
    let fid = find_route_feature_id(s, cmd, &req.harness)?;

    let parsed_nodes = match &req.nodes {
        Some(raw) => Some(parse_route_nodes(cmd, raw)?),
        None => None,
    };
    let parsed_segs = match &req.segments {
        Some(raw) => Some(parse_route_segments(cmd, raw)?),
        None => None,
    };

    {
        let feat = s.doc_mut().feature_mut(fid).ok_or_else(|| bad(cmd, format!("unknown feature {fid}")))?;
        let FeatureKind::HarnessRoute { spec } = &mut feat.kind else {
            return Err(bad(cmd, format!("feature {fid} is not a harness route")));
        };
        if let Some(nodes) = parsed_nodes {
            spec.nodes = nodes;
        }
        if let Some(segs) = parsed_segs {
            spec.segments = segs;
        }
        if let Some(nf) = req.netlist_filter {
            spec.netlist_filter = Some(nf);
        }
        if let Some(ref mv) = req.move_node {
            let id = mv.get("id").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`move_node.id` is required"))?;
            let pv = mv.get("position").ok_or_else(|| bad(cmd, "`move_node.position` is required"))?;
            let rp = parse_route_point(cmd, pv)?;
            let node = spec.nodes.iter_mut().find(|n| n.id == id).ok_or_else(|| bad(cmd, format!("unknown node `{id}`")))?;
            match &mut node.kind {
                RouteNodeKind::Branch { position, .. } | RouteNodeKind::Waypoint { position } => *position = rp,
                _ => return Err(bad(cmd, format!("node `{id}` is a port/clip; edit its port/clip feature instead"))),
            }
        }
        if let Some(ref cv) = req.set_covering {
            let sid = cv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_covering.segment` is required"))?;
            let cov = match cv.get("covering") {
                None | Some(Value::Null) => None,
                Some(v) => parse_covering(cmd, v)?,
            };
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.covering = cov;
        }
        if let Some(ref sv) = req.set_slack {
            let sid = sv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_slack.segment` is required"))?;
            let val = sv.get("slack_percent").ok_or_else(|| bad(cmd, "`set_slack.slack_percent` is required"))?;
            let expr = parse_expr_val(cmd, "slack_percent", val)?;
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.slack_percent = expr;
        }
        if let Some(ref dv) = req.set_dynamic {
            let sid = dv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_dynamic.segment` is required"))?;
            let flag = dv.get("is_dynamic").and_then(Value::as_bool).ok_or_else(|| bad(cmd, "`set_dynamic.is_dynamic` must be bool"))?;
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.is_dynamic = flag;
        }
        if let Some(ref clv) = req.set_clips {
            let sid = clv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_clips.segment` is required"))?;
            let clips: Vec<String> = clv
                .get("clips")
                .and_then(Value::as_array)
                .ok_or_else(|| bad(cmd, "`set_clips.clips` must be an array of clip tags"))?
                .iter()
                .filter_map(|x| x.as_str().map(str::to_string))
                .collect();
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.clips = clips;
        }
        if let Some(ref wpv) = req.set_waypoints {
            let sid = wpv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_waypoints.segment` is required"))?;
            let arr = wpv.get("waypoints").and_then(Value::as_array).ok_or_else(|| bad(cmd, "`set_waypoints.waypoints` must be an array"))?;
            let mut wps = Vec::with_capacity(arr.len());
            for wp in arr {
                wps.push(parse_route_point(cmd, wp)?);
            }
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.waypoints = wps;
        }
        if let Some(ref mbv) = req.set_min_bend_factor {
            let sid = mbv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_min_bend_factor.segment` is required"))?;
            let val = mbv.get("min_bend_factor").ok_or_else(|| bad(cmd, "`set_min_bend_factor.min_bend_factor` is required"))?;
            let expr = parse_expr_val(cmd, "min_bend_factor", val)?;
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.min_bend_factor = expr;
        }
        if let Some(ref lmv) = req.set_lay_mode {
            let sid = lmv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_lay_mode.segment` is required"))?;
            let val = lmv.get("lay_mode").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_lay_mode.lay_mode` is required"))?;
            let lm = parse_lay_mode(cmd, val)?;
            let seg = spec.segments.iter_mut().find(|x| x.id == sid).ok_or_else(|| bad(cmd, format!("unknown segment `{sid}`")))?;
            seg.lay_mode = Some(lm);
        }
        if let Some(ref wm) = req.wire_mode {
            spec.wire_mode = Some(parse_wire_mode(cmd, wm)?);
        }
        if let Some(ref sm) = req.sheath_mode {
            spec.sheath_mode = Some(parse_sheath_mode(cmd, sm)?);
        }
        if let Some(ref sp) = req.sheath_peel_mm {
            spec.sheath_peel_mm = if sp.is_null() { None } else { Some(parse_expr_val(cmd, "sheath_peel_mm", sp)?) };
        }
    }

    // If the edited route references any clips or ports created later in the timeline, move the
    // route feature after the last referenced port/clip so timeline evaluation always sees them.
    {
        let (needed_ports, needed_clips): (BTreeSet<String>, BTreeSet<String>) = s
            .doc
            .features
            .iter()
            .find(|f| f.id == fid)
            .and_then(|f| match &f.kind {
                FeatureKind::HarnessRoute { spec } => {
                    let mut ps = BTreeSet::new();
                    let mut cs = BTreeSet::new();
                    for n in &spec.nodes {
                        match &n.kind {
                            RouteNodeKind::Port { refdes, .. } => {
                                ps.insert(refdes.clone());
                            }
                            RouteNodeKind::Clip { tag, .. } => {
                                cs.insert(tag.clone());
                            }
                            _ => {}
                        }
                    }
                    for seg in &spec.segments {
                        for tag in &seg.clips {
                            cs.insert(tag.clone());
                        }
                    }
                    Some((ps, cs))
                }
                _ => None,
            })
            .unwrap_or_default();

        let cur_idx = s.doc.features.iter().position(|f| f.id == fid);
        let max_dep_idx = s
            .doc
            .features
            .iter()
            .enumerate()
            .filter_map(|(idx, f)| match &f.kind {
                FeatureKind::HarnessPort { spec } if needed_ports.contains(&spec.refdes) => Some(idx),
                FeatureKind::HarnessClip { spec } if needed_clips.contains(&spec.tag) => Some(idx),
                _ => None,
            })
            .max();
        if let (Some(ci), Some(mi)) = (cur_idx, max_dep_idx)
            && ci < mi
        {
            let doc = s.doc_mut();
            let feat = doc.features.remove(ci);
            doc.features.insert(mi, feat);
        }
    }

    s.refresh();
    let st = s.model.state();
    let eval = st.harness_routes.get(&fid).ok_or_else(|| {
        let detail = feature_error_detail(s, fid).unwrap_or_else(|| "unknown error".into());
        bad(cmd, format!("harness route did not evaluate after edit: {detail}"))
    })?;
    route_result_json(cmd, eval)
}

fn route_delete(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.route.delete";
    let req: HarnessRouteDeleteParams = crate::schema::read(cmd, p)?;
    let fid = find_route_feature_id(s, cmd, &req.harness)?;
    let name = s.doc.features.iter().find(|f| f.id == fid).map(|f| f.name.clone()).unwrap_or_default();
    s.doc_mut().features.retain(|f| f.id != fid);
    s.refresh();
    serde_json::to_value(HarnessDeleteResult { deleted_feature_id: fid, name }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

struct BrepBodyEntry<'a> {
    body: &'a solidcraft_kernel::Body,
    bounds: solidcraft_geom::Aabb3,
}

impl BrepBodyEntry<'_> {
    fn near_bounds(&self, pt: Vec3, margin: f64) -> bool {
        pt.x >= self.bounds.min.x - margin
            && pt.x <= self.bounds.max.x + margin
            && pt.y >= self.bounds.min.y - margin
            && pt.y <= self.bounds.max.y + margin
            && pt.z >= self.bounds.min.z - margin
            && pt.z <= self.bounds.max.z + margin
    }
}

/// Exact B-Rep obstacle & wall-distance query adapter for `harness.route.auto`.
struct BrepObstacleField<'a> {
    obstacles: Vec<BrepBodyEntry<'a>>,
    keep_inside: Vec<BrepBodyEntry<'a>>,
    walls: Vec<BrepBodyEntry<'a>>,
    wall_search_cap_mm: f64,
    exempt_zones: Vec<(Vec3, f64)>,
}

impl ObstacleField for BrepObstacleField<'_> {
    fn is_free(&mut self, pt: Vec3, required_radius_mm: f64) -> bool {
        let in_exempt = self.exempt_zones.iter().any(|&(c, r)| c.distance(pt) <= r);
        for env in &self.keep_inside {
            if !env.near_bounds(pt, 0.0) || !env.body.contains(pt) {
                return false;
            }
            if !in_exempt && env.body.face_and_dist_at(pt, required_radius_mm).is_some() {
                return false;
            }
        }
        for obs in &self.obstacles {
            if !obs.near_bounds(pt, required_radius_mm) {
                continue;
            }
            if obs.body.contains(pt) {
                return false;
            }
            if !in_exempt && obs.body.face_and_dist_at(pt, required_radius_mm).is_some() {
                return false;
            }
        }
        true
    }

    fn wall_distance_mm(&mut self, pt: Vec3) -> f64 {
        let mut best = f64::INFINITY;
        for w in &self.walls {
            let reach = best.min(self.wall_search_cap_mm);
            if !w.near_bounds(pt, reach) {
                continue;
            }
            if let Some((d, _)) = w.body.face_and_dist_at(pt, reach)
                && d < best
            {
                best = d;
            }
        }
        best
    }
}

fn keepout_param_to_aabb(p: &KeepoutZoneParam) -> (Vec3, Vec3) {
    (
        Vec3::new(p.min[0].min(p.max[0]), p.min[1].min(p.max[1]), p.min[2].min(p.max[2])),
        Vec3::new(p.min[0].max(p.max[0]), p.min[1].max(p.max[1]), p.min[2].max(p.max[2])),
    )
}

fn keepout_param_to_zone(p: &KeepoutZoneParam) -> KeepoutZone {
    KeepoutZone {
        name: p.name.clone(),
        min: [p.min[0].min(p.max[0]), p.min[1].min(p.max[1]), p.min[2].min(p.max[2])],
        max: [p.min[0].max(p.max[0]), p.min[1].max(p.max[1]), p.min[2].max(p.max[2])],
        reason: p.reason.clone(),
    }
}

fn route_auto(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.route.auto";
    let req: HarnessRouteAutoParams = crate::schema::read(cmd, p)?;
    let clearance_mm = req.clearance_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(3.0);
    let wall_hug_weight = req.wall_hug_weight.filter(|x| x.is_finite()).unwrap_or(0.45).clamp(0.0, 2.0);
    let wall_hug_band_mm = req.wall_hug_band_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(22.0);
    let turn_penalty_mm = req.turn_penalty_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(16.0);
    let grid_step_mm = req.grid_step_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(0.0);
    let smooth_natural = req.smooth_natural.unwrap_or(true);
    let avoid_existing_harnesses = req.avoid_existing_harnesses.unwrap_or(false);
    let emi_avoid_mm = req.emi_avoid_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(10.0);
    let trunk_attract_weight = req.trunk_attract_weight.filter(|x| x.is_finite()).unwrap_or(0.35).clamp(0.0, 2.0);
    let trunk_attract_band_mm = req.trunk_attract_band_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(24.0);
    let keepout_aabbs: Vec<(Vec3, Vec3)> = req.keepout_zones.as_ref().map_or_else(Vec::new, |zs| zs.iter().map(keepout_param_to_aabb).collect());
    let keep_inside_aabb: Option<(Vec3, Vec3)> = req.keep_inside_bounds.as_ref().map(keepout_param_to_aabb);
    let apply = req.apply.unwrap_or(true);

    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<String> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.clone());
        }
    }

    let keep_inside_set: BTreeSet<String> = req.keep_inside.clone().unwrap_or_default().into_iter().collect();
    let explicit_avoid: Option<BTreeSet<String>> = req.avoid_bodies.clone().map(|v| v.into_iter().collect());
    let explicit_walls: Option<BTreeSet<String>> = req.wall_bodies.clone().map(|v| v.into_iter().collect());

    let mut obstacles = Vec::new();
    let mut keep_inside = Vec::new();
    let mut walls = Vec::new();
    let mut scene_min = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut scene_max = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);

    for mb in &ws.bodies {
        if mb.body.is_mesh() {
            continue;
        }
        let is_harness_body = all_harness_bodies.contains(&mb.name);
        if is_harness_body && !avoid_existing_harnesses {
            continue;
        }
        let Ok(bounds) = mb.body.exact_bounds() else { continue };
        if !bounds.min.is_finite() || !bounds.max.is_finite() || bounds.is_empty() {
            continue;
        }
        if !is_harness_body {
            scene_min = Vec3::new(scene_min.x.min(bounds.min.x), scene_min.y.min(bounds.min.y), scene_min.z.min(bounds.min.z));
            scene_max = Vec3::new(scene_max.x.max(bounds.max.x), scene_max.y.max(bounds.max.y), scene_max.z.max(bounds.max.z));
        }

        if keep_inside_set.contains(&mb.name) {
            keep_inside.push(BrepBodyEntry { body: &mb.body, bounds });
        } else if is_harness_body || explicit_avoid.as_ref().is_none_or(|set| set.contains(&mb.name)) {
            obstacles.push(BrepBodyEntry { body: &mb.body, bounds });
        }
        if !is_harness_body && explicit_walls.as_ref().is_none_or(|set| set.contains(&mb.name)) {
            walls.push(BrepBodyEntry { body: &mb.body, bounds });
        }
    }

    // Mode 1: Route an existing HarnessRoute (all or selected segments).
    if let Some(ref h_ref) = req.harness {
        let fid = find_route_feature_id(s, cmd, h_ref)?;
        let eval_route = ws.harness_routes.get(&fid).cloned().ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;
        let filter_segs: Option<BTreeSet<String>> = req.segments.clone().map(|v| v.into_iter().collect());

        let mut planned: Vec<(String, Vec<[f64; 3]>, f64, f64, usize, f64)> = Vec::new();

        for seg in &eval_route.segments {
            if filter_segs.as_ref().is_some_and(|set| !set.contains(&seg.id)) {
                continue;
            }
            let from_node = eval_route.nodes.get(&seg.from_node).ok_or_else(|| bad(cmd, format!("unknown node `{}`", seg.from_node)))?;
            let to_node = eval_route.nodes.get(&seg.to_node).ok_or_else(|| bad(cmd, format!("unknown node `{}`", seg.to_node)))?;

            let (start_exit_dir, start_stub_mm) = match &from_node.kind {
                solidcraft_feature_harness::spline_graph::ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => {
                    (Some(*exit_dir), *stub_length_mm)
                }
                _ => (None, 0.0),
            };
            let (end_exit_dir, end_stub_mm) = match &to_node.kind {
                solidcraft_feature_harness::spline_graph::ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => {
                    (Some(*exit_dir), *stub_length_mm)
                }
                _ => (None, 0.0),
            };

            let mut via_pts = Vec::new();
            for cs in &seg.clip_stations {
                if let Some(c) = ws.harness_clips.values().find(|c| c.tag == cs.tag) {
                    via_pts.push(c.world_origin);
                }
            }
            if let Some(ref extra_clips) = req.via_clips {
                for tag in extra_clips {
                    if let Some(c) = ws.harness_clips.values().find(|c| c.tag == *tag)
                        && !via_pts.iter().any(|p| p.distance(c.world_origin) < 1.0)
                    {
                        via_pts.push(c.world_origin);
                    }
                }
            }

            let pad = 60.0_f64;
            let mut bmin = Vec3::new(
                from_node.position.x.min(to_node.position.x) - pad,
                from_node.position.y.min(to_node.position.y) - pad,
                from_node.position.z.min(to_node.position.z) - pad,
            );
            let mut bmax = Vec3::new(
                from_node.position.x.max(to_node.position.x) + pad,
                from_node.position.y.max(to_node.position.y) + pad,
                from_node.position.z.max(to_node.position.z) + pad,
            );
            if scene_min.is_finite() && scene_max.is_finite() {
                bmin = Vec3::new(bmin.x.min(scene_min.x - 25.0), bmin.y.min(scene_min.y - 25.0), bmin.z.min(scene_min.z - 25.0));
                bmax = Vec3::new(bmax.x.max(scene_max.x + 25.0), bmax.y.max(scene_max.y + 25.0), bmax.z.max(scene_max.z + 25.0));
            }

            let bundle_od = seg.sizing.bundle_od_mm.max(2.0);
            let mut exempt_zones = vec![
                (from_node.position, start_stub_mm.max(6.0) + bundle_od * 0.5 + 3.0),
                (to_node.position, end_stub_mm.max(6.0) + bundle_od * 0.5 + 3.0),
            ];
            for vp in &via_pts {
                exempt_zones.push((*vp, bundle_od * 0.5 + 8.0));
            }

            let mut field = BrepObstacleField {
                obstacles: obstacles.iter().map(|e| BrepBodyEntry { body: e.body, bounds: e.bounds }).collect(),
                keep_inside: keep_inside.iter().map(|e| BrepBodyEntry { body: e.body, bounds: e.bounds }).collect(),
                walls: walls.iter().map(|e| BrepBodyEntry { body: e.body, bounds: e.bounds }).collect(),
                wall_search_cap_mm: wall_hug_band_mm + 45.0,
                exempt_zones,
            };

            // If routing a sensitive signal segment (`>= 22 AWG`), add EMI keepout boxes around
            // `<= 12 AWG` high-power segments in this harness when `emi_avoid_mm > 0`.
            // Simultaneously collect same-EMI-class sibling trunk centerline samples so compatible
            // wires naturally merge onto shared raceway highways when `trunk_attract_weight > 0`.
            let mut seg_keepouts = keepout_aabbs.clone();
            let mut trunk_attract_points: Vec<Vec3> = Vec::new();
            let seg_wires: Vec<_> = eval_route.routed_wires.iter().filter(|rw| rw.segment_ids.contains(&seg.id)).cloned().collect();
            let seg_is_signal = segment_min_awg(&seg_wires).is_some_and(|awg| awg >= 22);
            let seg_is_power = segment_min_awg(&seg_wires).is_some_and(|awg| awg <= 12);
            for other_seg in &eval_route.segments {
                if other_seg.id == seg.id {
                    continue;
                }
                let other_wires: Vec<_> = eval_route.routed_wires.iter().filter(|rw| rw.segment_ids.contains(&other_seg.id)).cloned().collect();
                let other_is_power = segment_min_awg(&other_wires).is_some_and(|awg| awg <= 12);
                let other_is_signal = segment_min_awg(&other_wires).is_some_and(|awg| awg >= 22);
                if emi_avoid_mm > 0.0 && seg_is_signal && other_is_power {
                    let pad = other_seg.sizing.bundle_od_mm * 0.5 + emi_avoid_mm * 0.5;
                    for (pt, _, _) in sample_segment_polyline(other_seg, 24.0) {
                        if pt.distance(from_node.position) < 25.0 || pt.distance(to_node.position) < 25.0 {
                            continue;
                        }
                        seg_keepouts.push((
                            Vec3::new(pt.x - pad, pt.y - pad, pt.z - pad),
                            Vec3::new(pt.x + pad, pt.y + pad, pt.z + pad),
                        ));
                    }
                } else if trunk_attract_weight > 0.0
                    && other_seg.arc_length_mm >= 40.0
                    && !(seg_is_signal && other_is_power)
                    && !(seg_is_power && other_is_signal)
                    && (other_seg.covering.is_some() || !other_seg.clip_stations.is_empty())
                {
                    for (pt, _, _) in sample_segment_polyline(other_seg, 20.0) {
                        trunk_attract_points.push(pt);
                    }
                }
            }

            let auto_req = AutoRouteRequest {
                start: from_node.position,
                start_exit_dir,
                start_stub_mm,
                end: to_node.position,
                end_exit_dir,
                end_stub_mm,
                via_points: via_pts,
                bundle_od_mm: bundle_od,
                clearance_mm,
                min_bend_factor: (seg.required_bend_radius_mm / bundle_od).clamp(2.0, 12.0),
                grid_step_mm,
                bounds_min: bmin,
                bounds_max: bmax,
                wall_hug_weight,
                wall_hug_band_mm,
                turn_penalty_mm,
                keepout_zones: seg_keepouts,
                keep_inside_bounds: keep_inside_aabb,
                smooth_natural,
                trunk_attract_points,
                trunk_attract_weight,
                trunk_attract_band_mm,
                ..Default::default()
            };
            let res = auto_route_segment(&auto_req, &mut field).map_err(|e| bad(cmd, format!("segment `{}`: {e}", seg.id)))?;
            let wps: Vec<[f64; 3]> = res.waypoints.iter().map(|w| [w.x, w.y, w.z]).collect();
            planned.push((seg.id.clone(), wps, res.estimated_length_mm, res.wall_hugged_fraction, res.expanded_nodes, res.grid_step_mm));
        }

        let harness_name = eval_route.name.clone();
        if apply && !planned.is_empty() {
            if let Some(feat) = s.doc_mut().feature_mut(fid)
                && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
            {
                for (sid, wps, ..) in &planned {
                    if let Some(seg) = spec.segments.iter_mut().find(|x| x.id == *sid) {
                        seg.waypoints = wps.iter().map(|&p| RoutePoint::Position { pos: Position(Vec3::new(p[0], p[1], p[2])) }).collect();
                    }
                }
            }
            s.refresh();
        }

        let (clearance_hits, bend_violations, drc_ok) = if apply {
            let chk = harness_check(s, &json!({ "harness": harness_name, "clearance_mm": clearance_mm, "check_clearance": true }))?;
            let ch = chk.get("clearance_hits").and_then(Value::as_array).map_or(0, Vec::len);
            let bv = chk.get("bend_violations").and_then(Value::as_array).map_or(0, Vec::len);
            let ok = chk.get("ok").and_then(Value::as_bool);
            (ch, bv, ok)
        } else {
            (0, 0, None)
        };

        let routed_segments = planned
            .into_iter()
            .map(|(segment_id, waypoints, estimated_length_mm, wall_hugged_fraction, expanded_nodes, grid_step_mm)| AutoRoutedSegmentSummary {
                segment_id,
                waypoints,
                estimated_length_mm,
                wall_hugged_fraction,
                expanded_nodes,
                grid_step_mm,
            })
            .collect();

        return serde_json::to_value(HarnessRouteAutoResult {
            harness: Some(harness_name),
            applied: apply,
            routed_segments,
            clearance_hits,
            bend_violations,
            drc_ok,
        })
        .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()));
    }

    // Mode 2: Single-segment planning (`from` -> `to`) returning clean obstacle-free waypoints.
    let from_val = req.from.as_ref().ok_or_else(|| bad(cmd, "specify either `harness` or both `from` and `to`"))?;
    let to_val = req.to.as_ref().ok_or_else(|| bad(cmd, "specify either `harness` or both `from` and `to`"))?;

    let resolve_end = |v: &Value| -> Result<(Vec3, Option<Vec3>, f64)> {
        if let Some(refdes) = v.as_str() {
            let port = ws.harness_ports.values().find(|p| p.refdes == refdes).ok_or_else(|| bad(cmd, format!("unknown harness port `{refdes}`")))?;
            return Ok((port.world_origin, Some(port.world_exit_dir), port.stub_length_mm));
        }
        let pt = parse_point3(Some(v)).ok_or_else(|| bad(cmd, "`from`/`to` must be a port refdes string or `[x, y, z]`"))?;
        Ok((pt, None, 0.0))
    };

    let (start, start_exit_dir, start_stub_mm) = resolve_end(from_val)?;
    let (end, end_exit_dir, end_stub_mm) = resolve_end(to_val)?;
    let mut via_pts = Vec::new();
    for tag in req.via_clips.unwrap_or_default() {
        let clip = ws.harness_clips.values().find(|c| c.tag == tag).ok_or_else(|| bad(cmd, format!("unknown harness clip `{tag}`")))?;
        via_pts.push(clip.world_origin);
    }

    let bundle_od_mm = req.bundle_od_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(8.0);
    let pad = 60.0_f64;
    let mut bmin = Vec3::new(start.x.min(end.x) - pad, start.y.min(end.y) - pad, start.z.min(end.z) - pad);
    let mut bmax = Vec3::new(start.x.max(end.x) + pad, start.y.max(end.y) + pad, start.z.max(end.z) + pad);
    if scene_min.is_finite() && scene_max.is_finite() {
        bmin = Vec3::new(bmin.x.min(scene_min.x - 25.0), bmin.y.min(scene_min.y - 25.0), bmin.z.min(scene_min.z - 25.0));
        bmax = Vec3::new(bmax.x.max(scene_max.x + 25.0), bmax.y.max(scene_max.y + 25.0), bmax.z.max(scene_max.z + 25.0));
    }

    let mut exempt_zones = vec![(start, start_stub_mm.max(6.0) + bundle_od_mm * 0.5 + 3.0), (end, end_stub_mm.max(6.0) + bundle_od_mm * 0.5 + 3.0)];
    for vp in &via_pts {
        exempt_zones.push((*vp, bundle_od_mm * 0.5 + 8.0));
    }

    let mut field = BrepObstacleField { obstacles, keep_inside, walls, wall_search_cap_mm: wall_hug_band_mm + 45.0, exempt_zones };

    let auto_req = AutoRouteRequest {
        start,
        start_exit_dir,
        start_stub_mm,
        end,
        end_exit_dir,
        end_stub_mm,
        via_points: via_pts,
        bundle_od_mm,
        clearance_mm,
        grid_step_mm,
        bounds_min: bmin,
        bounds_max: bmax,
        wall_hug_weight,
        wall_hug_band_mm,
        turn_penalty_mm,
        keepout_zones: keepout_aabbs,
        keep_inside_bounds: keep_inside_aabb,
        smooth_natural,
        ..Default::default()
    };
    let res = auto_route_segment(&auto_req, &mut field).map_err(|e| bad(cmd, e.to_string()))?;
    let summary = AutoRoutedSegmentSummary {
        segment_id: "planned".into(),
        waypoints: res.waypoints.iter().map(|w| [w.x, w.y, w.z]).collect(),
        estimated_length_mm: res.estimated_length_mm,
        wall_hugged_fraction: res.wall_hugged_fraction,
        expanded_nodes: res.expanded_nodes,
        grid_step_mm: res.grid_step_mm,
    };
    serde_json::to_value(HarnessRouteAutoResult {
        harness: None,
        applied: false,
        routed_segments: vec![summary],
        clearance_hits: 0,
        bend_violations: 0,
        drc_ok: None,
    })
    .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Automatic Structural Clamp Suggestion / Placement (`harness.clips.suggest`)
// ============================================================================

fn clips_suggest(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.clips.suggest";
    let req: HarnessClipsSuggestParams = crate::schema::read(cmd, p)?;
    let max_span_mm = req.max_span_mm.filter(|x| x.is_finite() && *x > 20.0).unwrap_or(130.0);
    let max_wire_standoff_mm = req.max_wire_standoff_mm.filter(|x| x.is_finite() && *x > 4.0).unwrap_or(22.0);
    let min_edge_margin_mm = req.min_edge_margin_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(3.5);
    let max_search_mm = req.max_search_mm.filter(|x| x.is_finite() && *x > 6.0).unwrap_or(45.0);
    let tag_prefix = req.tag_prefix.as_deref().filter(|t| !t.trim().is_empty()).unwrap_or("CL_AUTO");
    let snap_orthogonal = req.snap_orthogonal.unwrap_or(true);
    let merge_within_mm = req.merge_within_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(28.0);
    let apply = req.apply.unwrap_or(false);

    let fid = find_route_feature_id(s, cmd, &req.harness)?;
    let ws = s.world_state()?;
    let route = ws.harness_routes.get(&fid).cloned().ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;

    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let frame_bodies: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();

    let mut existing_tags: BTreeSet<String> = ws.harness_clips.values().map(|c| c.tag.clone()).collect();
    let mut suggestions: Vec<SuggestedClipStation> = Vec::new();
    let mut unresolved_spans: Vec<String> = Vec::new();
    let mut auto_idx = 1_usize;

    for seg in &route.segments {
        if seg.is_dynamic {
            continue;
        }
        let seg_wires: Vec<_> = route.routed_wires.iter().filter(|rw| rw.segment_ids.contains(&seg.id)).cloned().collect();
        let has_heavy = segment_min_awg(&seg_wires).is_some_and(|awg| awg <= 10);
        let seg_limit = if has_heavy { max_span_mm.min(115.0) } else { max_span_mm };
        let samples = sample_segment_polyline(seg, 10.0);
        if samples.len() < 3 {
            continue;
        }

        // Collect candidate `(arc_s, reason)` stations needing structural support.
        let mut need_stations: Vec<(f64, String)> = Vec::new();
        let mut stations = Vec::with_capacity(seg.clip_stations.len() + 2);
        stations.push(0.0_f64);
        for cs in &seg.clip_stations {
            if cs.arc_length_mm > 0.0 && cs.arc_length_mm < seg.arc_length_mm {
                stations.push(cs.arc_length_mm);
            }
        }
        stations.push(seg.arc_length_mm);
        stations.sort_by(|a, b| a.total_cmp(b));

        for w in stations.windows(2) {
            let span = w[1] - w[0];
            if span > seg_limit + 1e-6 {
                let n_clips = ((span / seg_limit).ceil() as usize).saturating_sub(1).max(1);
                for k in 1..=n_clips {
                    let s_pos = w[0] + span * (k as f64) / ((n_clips + 1) as f64);
                    need_stations.push((s_pos, format!("unsupported_span ({span:.0} mm > {seg_limit:.0} mm)")));
                }
            }
        }

        // Also check worst mid-span floating point on this segment.
        let mut worst_float: Option<(f64, f64)> = None;
        for &(pt, _, arc_s) in &samples {
            if arc_s < 22.0 || arc_s > (seg.arc_length_mm - 22.0).max(0.0) {
                continue;
            }
            let mut d_min = f64::INFINITY;
            for &(_, body, bb) in &frame_bodies {
                let cap = d_min.min(max_search_mm + 20.0);
                if pt.x < bb.min.x - cap || pt.x > bb.max.x + cap || pt.y < bb.min.y - cap || pt.y > bb.max.y + cap || pt.z < bb.min.z - cap || pt.z > bb.max.z + cap {
                    continue;
                }
                if let Some((d, _)) = body.face_and_dist_at(pt, cap)
                    && d < d_min
                {
                    d_min = d;
                }
            }
            if d_min > max_wire_standoff_mm && worst_float.is_none_or(|(_, wd)| d_min > wd) {
                worst_float = Some((arc_s, d_min));
            }
        }
        if let Some((s_f, d_f)) = worst_float
            && !need_stations.iter().any(|(s_prev, _)| (s_prev - s_f).abs() < 45.0)
        {
            need_stations.push((s_f, format!("floating_midspan ({d_f:.1} mm > {max_wire_standoff_mm:.0} mm)")));
        }

        let od = seg.sizing.bundle_od_mm.max(4.0);
        let clip_clear_od = (od + 2.5).ceil().max(6.0);
        let bolt_off = (od * 0.5 + 4.5).clamp(7.0, 12.5);

        for (target_s, reason) in need_stations {
            let Some(&(wire_pt, wire_dir, _)) = samples.iter().min_by(|a, b| (a.2 - target_s).abs().total_cmp(&(b.2 - target_s).abs())) else {
                continue;
            };
            let mut best_face: Option<(&str, Vec3, Vec3, Vec3, f64)> = None;
            for &(fname, fbody, bb) in &frame_bodies {
                let cap = max_search_mm;
                if wire_pt.x < bb.min.x - cap
                    || wire_pt.x > bb.max.x + cap
                    || wire_pt.y < bb.min.y - cap
                    || wire_pt.y > bb.max.y + cap
                    || wire_pt.z < bb.min.z - cap
                    || wire_pt.z > bb.max.z + cap
                {
                    continue;
                }
                let Some((dist, fi)) = fbody.face_and_dist_at(wire_pt, cap) else { continue };
                let Some(solidcraft_kernel::FaceSurface::Plane { point, normal, .. }) = solidcraft_kernel::face_surface(fbody, fi) else {
                    continue;
                };
                let mut n = unit_dir(Vec3::from(normal)).unwrap_or(Vec3::Z);
                let sp = project_point_onto_plane(wire_pt, point, n);
                if (wire_pt - sp).dot(n) < 0.0 {
                    n = n * -1.0;
                }
                if !point_backed_by_body(fbody, sp, n) {
                    continue;
                }
                let lat_hint = n.cross(wire_dir).normalized();
                let (u, v) = plane_basis(n, lat_hint);
                let mut valid_hole: Option<Vec3> = None;
                for &side in &[u, u * -1.0, v, v * -1.0] {
                    let hole = sp + side * bolt_off;
                    if !point_backed_by_body(fbody, hole, n) {
                        continue;
                    }
                    let (mu, mv) = plane_basis(n, Some(side));
                    let margin_ok = [mu, mu * -1.0, mv, mv * -1.0]
                        .iter()
                        .all(|&d| point_backed_by_body(fbody, hole + d * min_edge_margin_mm, n));
                    if margin_ok {
                        valid_hole = Some(hole);
                        break;
                    }
                }
                if let Some(hole_pt) = valid_hole
                    && best_face.is_none_or(|(_, _, _, _, bd)| dist < bd)
                {
                    best_face = Some((fname, sp, n, hole_pt, dist));
                }
            }

            if let Some((fname, sp, n, hole_pt, _)) = best_face {
                let seat_offset = (od * 0.5 + 2.5).clamp(5.0, 12.0);
                let clip_xyz = sp + n * seat_offset;
                let mut tang = (wire_dir - n * wire_dir.dot(n)).normalized().unwrap_or(wire_dir);
                // Snap planar bulkhead clamp axis within 22° to crisp orthogonal world/plane axes
                // so fastener rows align cleanly along horizontal/vertical raceways.
                if snap_orthogonal {
                    let cos_snap = 22.0_f64.to_radians().cos();
                    let mut best_ortho: Option<(Vec3, f64)> = None;
                    for &cand in &[Vec3::X, Vec3::Y, Vec3::Z] {
                        if let Some(proj) = (cand - n * cand.dot(n)).normalized() {
                            let d = tang.dot(proj);
                            if d.abs() >= cos_snap && best_ortho.is_none_or(|(_, bd)| d.abs() > bd) {
                                best_ortho = Some((if d >= 0.0 { proj } else { proj * -1.0 }, d.abs()));
                            }
                        }
                    }
                    if let Some((snapped, _)) = best_ortho {
                        tang = snapped;
                    }
                }
                // Check if this candidate can merge into an already-suggested nearby clamp on the
                // same structural body (creating one shared multi-wire clamp instead of two crowded ones).
                let merged_into_existing = if merge_within_mm > 0.0 {
                    let mut merged = false;
                    for prev in &mut suggestions {
                        if prev.frame_body != fname {
                            continue;
                        }
                        let prev_pt = Vec3::new(prev.clip_xyz_mm[0], prev.clip_xyz_mm[1], prev.clip_xyz_mm[2]);
                        let prev_ax = Vec3::new(prev.axis[0], prev.axis[1], prev.axis[2]);
                        let dist_c = prev_pt.distance(clip_xyz);
                        if dist_c < merge_within_mm && (prev_ax.dot(tang).abs() >= 0.70 || dist_c < 20.0) {
                            if !prev.shared_segments.contains(&seg.id) {
                                if prev.shared_segments.is_empty() {
                                    prev.shared_segments.push(prev.segment_id.clone());
                                }
                                if !prev.shared_segments.contains(&seg.id) {
                                    prev.shared_segments.push(seg.id.clone());
                                }
                            }
                            let combined = (1.2 * (prev.max_bundle_od_mm.powi(2) + clip_clear_od.powi(2)).sqrt()).ceil().min(28.0);
                            prev.max_bundle_od_mm = prev.max_bundle_od_mm.max(combined);
                            prev.reason = format!("{} + shared with {}", prev.reason, seg.id);
                            merged = true;
                            break;
                        }
                    }
                    merged
                } else {
                    false
                };
                if merged_into_existing {
                    continue;
                }
                let mut tag = format!("{tag_prefix}_{auto_idx:02}");
                while existing_tags.contains(&tag) {
                    auto_idx += 1;
                    tag = format!("{tag_prefix}_{auto_idx:02}");
                }
                existing_tags.insert(tag.clone());
                auto_idx += 1;
                suggestions.push(SuggestedClipStation {
                    tag,
                    segment_id: seg.id.clone(),
                    shared_segments: Vec::new(),
                    reason,
                    frame_body: fname.to_string(),
                    clip_xyz_mm: [clip_xyz.x, clip_xyz.y, clip_xyz.z],
                    surface_point_mm: [sp.x, sp.y, sp.z],
                    hole_xyz_mm: [hole_pt.x, hole_pt.y, hole_pt.z],
                    surface_normal: [n.x, n.y, n.z],
                    axis: [tang.x, tang.y, tang.z],
                    max_bundle_od_mm: clip_clear_od,
                    wire_shift_mm: wire_pt.distance(clip_xyz),
                });
            } else {
                unresolved_spans.push(format!(
                    "{} @ [{:.1}, {:.1}, {:.1}] ({reason}): no backed structural face within {max_search_mm:.0} mm — add a printed comb/bracket",
                    seg.id, wire_pt.x, wire_pt.y, wire_pt.z
                ));
            }
        }
    }

    if apply && !suggestions.is_empty() {
        let mut new_clip_fids: Vec<u64> = Vec::with_capacity(suggestions.len());
        for sug in &suggestions {
            let created = clip_create(
                s,
                &json!({
                    "tag": sug.tag,
                    "anchor": { "point": sug.clip_xyz_mm },
                    "body": sug.frame_body,
                    "axis": sug.axis,
                    "max_bundle_od": format!("{:.1} mm", sug.max_bundle_od_mm),
                    "is_strain_relief": true,
                }),
            )?;
            if let Some(cfid) = created.get("feature_id").and_then(Value::as_u64) {
                new_clip_fids.push(cfid);
            }
        }
        // Reorder newly created HarnessClip features immediately before the HarnessRoute in the
        // timeline so clips always evaluate before the route references them!
        if !new_clip_fids.is_empty() {
            let new_set: BTreeSet<u64> = new_clip_fids.iter().copied().collect();
            let feats = &mut s.doc_mut().features;
            let mut extracted = Vec::with_capacity(new_clip_fids.len());
            let mut remaining = Vec::with_capacity(feats.len());
            for f in feats.drain(..) {
                if new_set.contains(&f.id) {
                    extracted.push(f);
                } else {
                    remaining.push(f);
                }
            }
            let insert_at = remaining.iter().position(|f| f.id == fid).unwrap_or(remaining.len());
            let tail = remaining.split_off(insert_at);
            remaining.extend(extracted);
            remaining.extend(tail);
            *feats = remaining;
        }
        if let Some(feat) = s.doc_mut().feature_mut(fid)
            && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
        {
            for sug in &suggestions {
                let target_segs: Vec<&str> = if sug.shared_segments.is_empty() {
                    vec![sug.segment_id.as_str()]
                } else {
                    sug.shared_segments.iter().map(String::as_str).collect()
                };
                for seg_id in target_segs {
                    if let Some(seg) = spec.segments.iter_mut().find(|x| x.id == seg_id)
                        && !seg.clips.contains(&sug.tag)
                    {
                        seg.clips.push(sug.tag.clone());
                        // `spline_graph` visits `clips` before free `waypoints`; clear old free waypoints
                        // on segments receiving auto-placed clips so the spline never backtracks!
                        seg.waypoints.clear();
                    }
                }
            }
        }
        s.refresh();
    }

    serde_json::to_value(HarnessClipsSuggestResult {
        harness: route.name,
        applied: apply,
        suggestions,
        unresolved_spans,
    })
    .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Native JSON Netlist Authoring (`harness.netlist.set`, `harness.netlist.get`)
// ============================================================================

fn parse_pin_list(v: &Value) -> Vec<u32> {
    if let Some(n) = v.as_u64().and_then(|u| u32::try_from(u).ok())
        && n >= 1
    {
        return vec![n];
    }
    if let Some(arr) = v.as_array() {
        return arr.iter().filter_map(|x| x.as_u64().and_then(|u| u32::try_from(u).ok())).filter(|&n| n >= 1).collect();
    }
    Vec::new()
}

fn parse_ref_pin_str(raw: &str) -> Option<(String, u32)> {
    let (lhs, rhs) = raw.split_once(':')?;
    let name = lhs.trim();
    let pin = rhs.trim().parse::<u32>().ok()?;
    if name.is_empty() || pin == 0 {
        return None;
    }
    Some((name.to_string(), pin))
}

fn parse_connector_entry(cmd: &str, refdes: &str, obj: &serde_json::Map<String, Value>) -> Result<LogicalConnector> {
    let mut meta = ConnectorMeta::default();
    if let Some(v) = obj.get("connector_type").or_else(|| obj.get("type")).and_then(Value::as_str) {
        meta.connector_type = v.to_string();
    }
    if let Some(v) = obj.get("subtype").and_then(Value::as_str) {
        meta.subtype = Some(v.to_string());
    }
    if let Some(v) = obj.get("manufacturer").and_then(Value::as_str) {
        meta.manufacturer = v.to_string();
    }
    if let Some(v) = obj.get("mpn").and_then(Value::as_str) {
        meta.mpn = v.to_string();
    }
    if let Some(v) = obj.get("terminal_mpn").and_then(Value::as_str) {
        meta.terminal_mpn = Some(v.to_string());
    }
    if let Some(n) = obj.get("pincount").and_then(Value::as_u64).and_then(|u| u32::try_from(u).ok()) {
        meta.pincount = n;
    }
    if let Some(arr) = obj.get("pinlabels").and_then(Value::as_array) {
        meta.pinlabels = arr.iter().filter_map(|x| x.as_str().map(str::to_string)).collect();
    }
    if let Some(v) = obj.get("color").and_then(Value::as_str) {
        meta.color = Some(v.to_string());
    }
    if let Some(v) = obj.get("plating").and_then(Value::as_str) {
        meta.plating = ContactPlating::parse(v);
        if meta.plating.is_none() {
            return Err(bad(cmd, format!("unknown contact plating `{v}` on connector `{refdes}`")));
        }
    }
    if let Some(v) = obj.get("notes").and_then(Value::as_str) {
        meta.notes = v.to_string();
    }
    if (meta.pincount as usize) < meta.pinlabels.len() {
        meta.pincount = meta.pinlabels.len() as u32;
    }
    Ok(LogicalConnector { refdes: refdes.to_string(), meta })
}

fn parse_cable_entry(cmd: &str, id: &str, obj: &serde_json::Map<String, Value>) -> Result<LogicalCable> {
    let gauge = match obj.get("gauge") {
        Some(Value::String(s)) => WireGauge::parse(s).ok_or_else(|| bad(cmd, format!("invalid gauge `{s}` on cable `{id}`")))?,
        Some(Value::Number(n)) => {
            let s = format!("{n} AWG");
            WireGauge::parse(&s).ok_or_else(|| bad(cmd, format!("invalid gauge `{n}` on cable `{id}`")))?
        }
        None | Some(Value::Null) => WireGauge::Awg(22),
        _ => return Err(bad(cmd, format!("`gauge` on cable `{id}` must be a string or AWG number"))),
    };
    let cable_type = obj.get("cable_type").or_else(|| obj.get("type")).and_then(Value::as_str).unwrap_or("").to_string();
    let insulation = match obj.get("insulation").and_then(Value::as_str) {
        Some(raw) => InsulationType::infer_from_description(raw),
        None => InsulationType::infer_from_description(&cable_type),
    };
    let shield = obj.get("shield").and_then(Value::as_bool).unwrap_or(false);
    let declared_length_m = obj.get("length_m").and_then(Value::as_f64).filter(|x| x.is_finite() && *x >= 0.0);
    let mpn = obj.get("mpn").and_then(Value::as_str).unwrap_or("").to_string();
    let notes = obj.get("notes").and_then(Value::as_str).unwrap_or("").to_string();

    let colors: Vec<String> = obj
        .get("colors")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|x| x.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    let declared_count = obj.get("wirecount").and_then(Value::as_u64).and_then(|u| u32::try_from(u).ok()).unwrap_or(0);
    let wirecount = declared_count.max(colors.len() as u32).max(1);

    let mut wires = Vec::with_capacity(wirecount as usize);
    for idx in 1..=wirecount {
        let color = colors.get((idx - 1) as usize).cloned().unwrap_or_else(|| "BK".to_string());
        wires.push(LogicalWire { index: idx, color, gauge, insulation, od_override_mm: None, shielded: shield });
    }
    Ok(LogicalCable { id: id.to_string(), gauge, insulation, declared_length_m, wirecount, wires, shield, cable_type, mpn, notes })
}

fn netlist_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.netlist.set";
    let req: HarnessNetlistSetParams = crate::schema::read(cmd, p)?;
    let replace = match req.merge_mode.as_deref().map(str::to_ascii_lowercase).as_deref() {
        None | Some("update") => false,
        Some("replace") => true,
        Some(other) => return Err(bad(cmd, format!("unknown `merge_mode` `{other}` (expected update or replace)"))),
    };

    let mut net = HarnessNetlist::default();

    if let Some(ref mv) = req.metadata {
        let obj = mv.as_object().ok_or_else(|| bad(cmd, "`metadata` must be an object"))?;
        if let Some(v) = obj.get("title").and_then(Value::as_str) {
            net.metadata.title = v.to_string();
        }
        if let Some(v) = obj.get("pn").and_then(Value::as_str) {
            net.metadata.pn = v.to_string();
        }
        if let Some(v) = obj.get("revision").and_then(Value::as_str) {
            net.metadata.revision = v.to_string();
        }
        if let Some(v) = obj.get("notes").and_then(Value::as_str) {
            net.metadata.notes = v.to_string();
        }
    }

    if let Some(ref cv) = req.connectors {
        if let Some(map) = cv.as_object() {
            for (refdes, val) in map {
                let obj = val.as_object().ok_or_else(|| bad(cmd, format!("connector `{refdes}` must be an object")))?;
                net.connectors.insert(refdes.clone(), parse_connector_entry(cmd, refdes, obj)?);
            }
        } else if let Some(arr) = cv.as_array() {
            for item in arr {
                let obj = item.as_object().ok_or_else(|| bad(cmd, "each connector entry must be an object"))?;
                let refdes = obj
                    .get("refdes")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| bad(cmd, "connector array item requires non-empty `refdes`"))?;
                net.connectors.insert(refdes.to_string(), parse_connector_entry(cmd, refdes, obj)?);
            }
        } else {
            return Err(bad(cmd, "`connectors` must be an object map or array of connector objects"));
        }
    }

    if let Some(ref cbv) = req.cables {
        if let Some(map) = cbv.as_object() {
            for (cid, val) in map {
                let obj = val.as_object().ok_or_else(|| bad(cmd, format!("cable `{cid}` must be an object")))?;
                net.cables.insert(cid.clone(), parse_cable_entry(cmd, cid, obj)?);
            }
        } else if let Some(arr) = cbv.as_array() {
            for item in arr {
                let obj = item.as_object().ok_or_else(|| bad(cmd, "each cable entry must be an object"))?;
                let cid = obj
                    .get("id")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| bad(cmd, "cable array item requires non-empty `id`"))?;
                net.cables.insert(cid.to_string(), parse_cable_entry(cmd, cid, obj)?);
            }
        } else {
            return Err(bad(cmd, "`cables` must be an object map or array of cable objects"));
        }
    }

    if let Some(ref conns) = req.connections {
        for item in conns {
            let obj = item.as_object().ok_or_else(|| bad(cmd, "each connection must be an object"))?;
            if let (Some(from_s), Some(to_s)) = (obj.get("from").and_then(Value::as_str), obj.get("to").and_then(Value::as_str)) {
                let (from_refdes, from_pin) =
                    parse_ref_pin_str(from_s).ok_or_else(|| bad(cmd, format!("invalid `from` `{from_s}` (expected \"REFDES:PIN\")")))?;
                let (to_refdes, to_pin) =
                    parse_ref_pin_str(to_s).ok_or_else(|| bad(cmd, format!("invalid `to` `{to_s}` (expected \"REFDES:PIN\")")))?;
                let (cable_id, wire_index) = if let Some(cs) = obj.get("cable").and_then(Value::as_str) {
                    if let Some((cid, w)) = parse_ref_pin_str(cs) {
                        (cid, w)
                    } else {
                        let w = obj.get("wire").or_else(|| obj.get("wire_index")).and_then(Value::as_u64).unwrap_or(1) as u32;
                        (cs.trim().to_string(), w.max(1))
                    }
                } else {
                    return Err(bad(cmd, "connection requires `cable` (e.g. \"W1:1\")"));
                };
                net.connections.push(NetConnection { from_refdes, from_pin, cable_id, wire_index, to_refdes, to_pin });
                continue;
            }
            let from_refdes = obj
                .get("from_refdes")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| bad(cmd, "connection requires `from` or `from_refdes`"))?;
            let to_refdes = obj
                .get("to_refdes")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| bad(cmd, "connection requires `to` or `to_refdes`"))?;
            let cable_id = obj
                .get("cable_id")
                .or_else(|| obj.get("cable"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| bad(cmd, "connection requires `cable_id` or `cable`"))?;
            let from_pins = obj.get("from_pins").or_else(|| obj.get("from_pin")).map(parse_pin_list).unwrap_or_default();
            let to_pins = obj.get("to_pins").or_else(|| obj.get("to_pin")).map(parse_pin_list).unwrap_or_default();
            let wires = obj.get("wires").or_else(|| obj.get("wire_index")).or_else(|| obj.get("wire")).map(parse_pin_list).unwrap_or_default();
            let n = from_pins.len().min(to_pins.len()).min(wires.len());
            if n == 0 {
                return Err(bad(cmd, "connection requires non-empty pin and wire indices (>= 1)"));
            }
            for k in 0..n {
                net.connections.push(NetConnection {
                    from_refdes: from_refdes.to_string(),
                    from_pin: from_pins[k],
                    cable_id: cable_id.to_string(),
                    wire_index: wires[k],
                    to_refdes: to_refdes.to_string(),
                    to_pin: to_pins[k],
                });
            }
        }
    }

    if let Some(ref mates) = req.mates {
        for item in mates {
            let obj = item.as_object().ok_or_else(|| bad(cmd, "each mate entry must be an object"))?;
            let a_refdes = obj
                .get("a")
                .or_else(|| obj.get("a_refdes"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| bad(cmd, "mate entry requires `a` (or `a_refdes`)"))?
                .to_string();
            let b_refdes = obj
                .get("b")
                .or_else(|| obj.get("b_refdes"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .ok_or_else(|| bad(cmd, "mate entry requires `b` (or `b_refdes`)"))?
                .to_string();
            let a_pins = obj.get("a_pins").map(parse_pin_list).unwrap_or_default();
            let b_pins = obj.get("b_pins").map(parse_pin_list).unwrap_or_default();
            net.mates.push(ConnectorMate { a_refdes, a_pins, b_refdes, b_pins });
        }
    }

    s.doc_mut().harness_netlist.merge(net, replace);
    s.refresh();

    let st = s.model.state();
    let placed_refdes: BTreeSet<&str> = st.harness_ports.values().map(|pt| pt.refdes.as_str()).collect();
    let mut matched_ports = 0_usize;
    let mut unmatched_refdes = Vec::new();
    for refdes in s.doc.harness_netlist.connectors.keys() {
        if placed_refdes.contains(refdes.as_str()) {
            matched_ports += 1;
        } else {
            unmatched_refdes.push(refdes.clone());
        }
    }

    let res = HarnessNetlistSetResult {
        connectors_total: s.doc.harness_netlist.connectors.len(),
        cables_total: s.doc.harness_netlist.cables.len(),
        connections_total: s.doc.harness_netlist.connections.len(),
        mates_total: s.doc.harness_netlist.mates.len(),
        matched_ports,
        unmatched_refdes,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn netlist_get(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.netlist.get";
    let _req: HarnessNetlistGetParams = crate::schema::read(cmd, p)?;
    let nl = &s.doc.harness_netlist;
    let res = HarnessNetlistGetResult {
        metadata: serde_json::to_value(&nl.metadata).unwrap_or_default(),
        connectors: serde_json::to_value(&nl.connectors).unwrap_or_default(),
        cables: serde_json::to_value(&nl.cables).unwrap_or_default(),
        connections: nl.connections.iter().filter_map(|c| serde_json::to_value(c).ok()).collect(),
        mates: nl.mates.iter().filter_map(|m| serde_json::to_value(m).ok()).collect(),
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// WireViz Import & Comment-Preserving Sync
// ============================================================================

fn wireviz_import(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.wireviz.import";
    let req: HarnessWirevizImportParams = crate::schema::read(cmd, p)?;
    if req.path.trim().is_empty() || req.path.len() > MAX_PATH_BYTES {
        return Err(bad(cmd, "`path` must be a valid WireViz YAML path"));
    }
    solidcraft_io::vfs::check(&req.path).map_err(|e| EngineError::Other(e.to_string()))?;
    let text = solidcraft_io::vfs::read_to_string(&req.path, MAX_WIREVIZ_BYTES).map_err(|e| bad(cmd, format!("reading `{}`: {e}", req.path)))?;
    let netlist = parse_wireviz_yaml(&text).map_err(|e| bad(cmd, format!("parsing WireViz YAML: {e}")))?;

    let replace = match req.merge_mode.as_deref().map(str::to_ascii_lowercase).as_deref() {
        None | Some("update") => false,
        Some("replace") => true,
        Some(other) => return Err(bad(cmd, format!("unknown `merge_mode` `{other}` (expected update or replace)"))),
    };

    let connectors_imported = netlist.connectors.len();
    let cables_imported = netlist.cables.len();
    let wires_imported = netlist.connections.len();
    let mates_imported = netlist.mates.len();

    s.doc_mut().harness_netlist.merge(netlist, replace);
    s.refresh();

    let st = s.model.state();
    let placed_refdes: BTreeSet<&str> = st.harness_ports.values().map(|pt| pt.refdes.as_str()).collect();
    let mut matched_ports = 0_usize;
    let mut unmatched_refdes = Vec::new();
    for refdes in s.doc.harness_netlist.connectors.keys() {
        if placed_refdes.contains(refdes.as_str()) {
            matched_ports += 1;
        } else {
            unmatched_refdes.push(refdes.clone());
        }
    }

    let res = HarnessWirevizImportResult { connectors_imported, cables_imported, wires_imported, mates_imported, matched_ports, unmatched_refdes };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn wireviz_sync(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.wireviz.sync";
    let req: HarnessWirevizSyncParams = crate::schema::read(cmd, p)?;
    if req.path.trim().is_empty() || req.path.len() > MAX_PATH_BYTES {
        return Err(bad(cmd, "`path` must be a valid WireViz YAML path"));
    }
    solidcraft_io::vfs::check(&req.path).map_err(|e| EngineError::Other(e.to_string()))?;
    let yaml_text = solidcraft_io::vfs::read_to_string(&req.path, MAX_WIREVIZ_BYTES).map_err(|e| bad(cmd, format!("reading `{}`: {e}", req.path)))?;

    let round_inc = req.round_up_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(5.0);
    let routes = find_route(s, cmd, req.harness.as_ref())?;
    let mut cut_map: BTreeMap<String, f64> = BTreeMap::new();
    let mut meas_map: BTreeMap<String, f64> = BTreeMap::new();
    for route in &routes {
        let bom = build_bom_for_route(s, route, round_inc, req.slack_percent);
        for (cid, len_m) in bom.cable_cut_lengths_m {
            cut_map.entry(cid).and_modify(|v| *v = v.max(len_m)).or_insert(len_m);
        }
        for (cid, len_m) in bom.cable_measured_3d_m {
            meas_map.entry(cid).and_modify(|v| *v = v.max(len_m)).or_insert(len_m);
        }
    }

    let (patched, diffs) = sync_wireviz_lengths(&yaml_text, &cut_map, &meas_map);
    let should_write = req.write_lengths.unwrap_or(false) && !req.dry_run.unwrap_or(false);
    if should_write {
        solidcraft_io::write_atomic(Path::new(&req.path), patched.as_bytes(), false).map_err(|e| EngineError::Other(e.to_string()))?;
    }

    let out_diffs: Vec<WirevizDiffEntry> = diffs
        .into_iter()
        .map(|d| WirevizDiffEntry {
            cable: d.cable,
            old_length_m: d.old_length_m,
            measured_3d_m: d.measured_3d_m,
            cut_length_m: d.cut_length_m,
            delta_mm: d.delta_mm,
        })
        .collect();
    serde_json::to_value(HarnessWirevizSyncResult { path: req.path, diffs: out_diffs, written: should_write })
        .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// DRC & Kinematic Joint-Sweep Check (`harness.check`)
// ============================================================================

fn parse_point3(v: Option<&Value>) -> Option<Vec3> {
    let arr = v?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    let (x, y, z) = (arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?);
    (x.is_finite() && y.is_finite() && z.is_finite()).then_some(Vec3::new(x, y, z))
}

fn in_contact_zone(zones: &[(Vec3, f64)], pt: Vec3) -> bool {
    zones.iter().any(|&(c, r)| c.distance(pt) <= r)
}

fn check_route_clearance(s: &mut Session, route: &EvaluatedHarnessRoute, clearance_mm: f64, pose_label: Option<&str>) -> Result<Vec<ClearanceHit>> {
    let ws = s.world_state()?;
    let all_harness_bodies: BTreeSet<&str> = route.bodies.iter().map(String::as_str).collect();
    let seg_bodies: Vec<String> = if route.segment_bodies.is_empty() {
        route.bodies.clone()
    } else {
        route.segment_bodies.clone()
    };
    let other_bodies: Vec<String> =
        ws.bodies.iter().map(|b| b.name.as_str()).filter(|n| !all_harness_bodies.contains(*n)).map(str::to_string).collect();
    if seg_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut hits = Vec::new();
    let get_str = |v: &Value, k: &str| v.get(k).and_then(Value::as_str).unwrap_or_default().to_string();

    if !other_bodies.is_empty() {
        if clearance_mm <= 1e-6 {
            // Fast exact B-Rep interference with sort-and-sweep AABB + boundary pruning and Rayon parallelism.
            let reply = super::interference::interference(s, &json!({ "bodies": seg_bodies, "against": other_bodies }))?;
            for o in reply.get("interferences").and_then(Value::as_array).into_iter().flatten() {
                let a = get_str(o, "a");
                let b = get_str(o, "b");
                let (hb, ob) = if all_harness_bodies.contains(a.as_str()) { (a, b) } else { (b, a) };
                let vol = o.get("volume_mm3").and_then(Value::as_f64).unwrap_or(f64::INFINITY);
                let center = parse_point3(o.get("center"));
                // Only excuse microscopic tangential seating (< 1.5 mm³) directly at a port face or clip collar;
                // any real solid penetration — even into an owning chassis/PCB body — is always reported!
                if vol < 1.5 && center.is_some_and(|c| in_contact_zone(&route.contact_zones, c)) {
                    continue;
                }
                hits.push(ClearanceHit {
                    harness_body: hb,
                    other_body: ob,
                    pose: pose_label.map(str::to_string),
                    distance_mm: 0.0,
                    required_clearance_mm: clearance_mm,
                    overlap: true,
                    volume_mm3: vol.is_finite().then_some(vol),
                    point: center.map(|c| [c.x, c.y, c.z]),
                });
            }
        } else {
            // Pass `bodies` + `against` directly so `inspect.clearance` prunes by AABB + mesh BVH
            // instead of materializing an O(N*M) explicit pairs list.
            let reply = super::clearance::clearance(
                s,
                &json!({ "bodies": seg_bodies, "against": other_bodies, "clearance": clearance_mm }),
            )?;
            for o in reply.get("overlaps").and_then(Value::as_array).into_iter().flatten() {
                let a = get_str(o, "a");
                let b = get_str(o, "b");
                let (hb, ob) = if all_harness_bodies.contains(a.as_str()) { (a, b) } else { (b, a) };
                let vol = o.get("volume_mm3").and_then(Value::as_f64).unwrap_or(f64::INFINITY);
                let center = parse_point3(o.get("center"));
                if vol < 1.5 && center.is_some_and(|c| in_contact_zone(&route.contact_zones, c)) {
                    continue;
                }
                hits.push(ClearanceHit {
                    harness_body: hb,
                    other_body: ob,
                    pose: pose_label.map(str::to_string),
                    distance_mm: 0.0,
                    required_clearance_mm: clearance_mm,
                    overlap: true,
                    volume_mm3: vol.is_finite().then_some(vol),
                    point: center.map(|c| [c.x, c.y, c.z]),
                });
            }
            for n in reply.get("near").and_then(Value::as_array).into_iter().flatten() {
                if let Some(d) = n.get("distance_mm").and_then(Value::as_f64)
                    && d < clearance_mm
                {
                    let a = get_str(n, "a");
                    let b = get_str(n, "b");
                    let (hb, ob) = if all_harness_bodies.contains(a.as_str()) { (a, b) } else { (b, a) };
                    let near_pt = parse_point3(n.get("from")).or_else(|| parse_point3(n.get("to")));
                    if near_pt.is_some_and(|pt| in_contact_zone(&route.contact_zones, pt)) {
                        continue;
                    }
                    hits.push(ClearanceHit {
                        harness_body: hb,
                        other_body: ob,
                        pose: pose_label.map(str::to_string),
                        distance_mm: d,
                        required_clearance_mm: clearance_mm,
                        overlap: false,
                        volume_mm3: None,
                        point: near_pt.map(|p| [p.x, p.y, p.z]),
                    });
                }
            }
        }
    }

    // Intra-harness exact B-Rep foreign-sheath check: every individual wire must NEVER pierce
    // a protective sheath belonging to a segment that the wire does not traverse!
    if !route.sheath_bodies.is_empty() && !route.wires.is_empty() {
        let sheath_prefix = format!("{}:sheath_", route.name);
        let wire_prefix = format!("{}:wire_", route.name);
        let existing_bodies: BTreeSet<&str> = ws.bodies.iter().map(|b| b.name.as_str()).collect();
        let wire_segments: BTreeMap<String, BTreeSet<&str>> = route
            .wires
            .iter()
            .map(|w| {
                let bname = format!("{wire_prefix}{}", w.sanitized_id());
                let segs: BTreeSet<&str> = w.segment_ids.iter().map(String::as_str).collect();
                (bname, segs)
            })
            .filter(|(bname, _)| existing_bodies.contains(bname.as_str()))
            .collect();
        let sheath_list: Vec<(String, String)> = route
            .sheath_bodies
            .iter()
            .filter_map(|sb| {
                let seg_id = sb.strip_prefix(&sheath_prefix)?;
                if existing_bodies.contains(sb.as_str()) { Some((sb.clone(), seg_id.to_string())) } else { None }
            })
            .collect();
        if !sheath_list.is_empty() && !wire_segments.is_empty() {
            let all_wire_names: Vec<String> = wire_segments.keys().cloned().collect();
            let all_sheath_names: Vec<String> = sheath_list.iter().map(|(s, _)| s.clone()).collect();
            let sheath_seg_map: BTreeMap<String, String> = sheath_list.into_iter().collect();
            let seg_endpoints: BTreeMap<&str, (&str, &str)> = route
                .segments
                .iter()
                .map(|seg| (seg.id.as_str(), (seg.from_node.as_str(), seg.to_node.as_str())))
                .collect();
            let reply = super::interference::interference(
                s,
                &json!({ "bodies": all_wire_names, "against": all_sheath_names }),
            )?;
            for o in reply.get("interferences").and_then(Value::as_array).into_iter().flatten() {
                let a = get_str(o, "a");
                let b = get_str(o, "b");
                let (wb, sb) = if wire_segments.contains_key(&a) { (a, b) } else { (b, a) };
                let Some(seg_id) = sheath_seg_map.get(&sb) else { continue };
                let Some(w_segs) = wire_segments.get(&wb) else { continue };
                if w_segs.contains(seg_id.as_str()) {
                    // Wire belongs inside this sheath — expected.
                    continue;
                }
                let vol = o.get("volume_mm3").and_then(Value::as_f64).unwrap_or(0.0);
                if vol < 0.25 {
                    continue;
                }
                let center = parse_point3(o.get("center"));
                // Excuse flush Y-junction collar overlap ONLY when the sheath's segment shares a branch
                // node with one of the wire's own segments AND the overlap center sits at that junction.
                if let (Some(c), Some(&(sa, sb_node))) = (center, seg_endpoints.get(seg_id.as_str())) {
                    let at_shared_branch = w_segs.iter().any(|&ws_id| {
                        seg_endpoints.get(ws_id).is_some_and(|&(wa, wb_node)| {
                            [sa, sb_node].into_iter().any(|shared| {
                                (shared == wa || shared == wb_node)
                                    && route.nodes.get(shared).is_some_and(|n| (n.position - c).length() <= 35.0)
                            })
                        })
                    });
                    if at_shared_branch {
                        continue;
                    }
                }
                hits.push(ClearanceHit {
                    harness_body: wb,
                    other_body: sb,
                    pose: pose_label.map(str::to_string),
                    distance_mm: 0.0,
                    required_clearance_mm: clearance_mm,
                    overlap: true,
                    volume_mm3: Some(vol),
                    point: center.map(|c| [c.x, c.y, c.z]),
                });
            }
        }
    }

    Ok(hits)
}

/// Check whether a 3D point on a mounting surface is solidly backed by `body` (handles thin sheet metal).
fn point_backed_by_body(body: &solidcraft_kernel::Body, q: Vec3, normal: Vec3) -> bool {
    for depth in [0.35_f64, 0.9, 1.8] {
        if body.contains(q - normal * depth) || body.contains(q + normal * depth) {
            return true;
        }
    }
    false
}

/// Choose an orthonormal tangent pair `(u, v)` lying in the plane perpendicular to unit `normal`.
fn plane_basis(normal: Vec3, hint: Option<Vec3>) -> (Vec3, Vec3) {
    let u = hint
        .and_then(|h| (h - normal * h.dot(normal)).normalized())
        .or_else(|| {
            let ref_v = if normal.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
            normal.cross(ref_v).normalized()
        })
        .unwrap_or(Vec3::X);
    let v = normal.cross(u).normalized().unwrap_or(Vec3::Y);
    (u, v)
}

/// Exact B-Rep clip-to-frame anchoring check & automatic M4 mounting-hole extraction.
///
/// Catches both:
/// - `"floating"` clips suspended in mid-air with no structural body within reach, and
/// - `"edge_overhang"` clips whose P-clamp bolt ear overhangs a tapered sheet-metal edge or cutout
///   or violates minimum hole-to-edge solid margin.
fn check_clip_anchoring_and_holes(
    s: &mut Session,
    route: &EvaluatedHarnessRoute,
    extra_reach_mm: f64,
    min_edge_margin_mm: f64,
) -> Result<(Vec<ClipAnchorViolation>, Vec<ClipMountingHole>)> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }

    let frame_bodies: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();

    if frame_bodies.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }

    // Collect every unique clip referenced by `route` along with the largest actual outer OD
    // (including any protective braid/conduit wall thickness!) passing through it.
    let mut clips: BTreeMap<String, (Vec3, Option<Vec3>, f64, f64)> = BTreeMap::new();
    for seg in &route.segments {
        let wall_add = seg.covering.as_ref().map_or(0.0, |c| c.wall_mm.unwrap_or(0.5) * 2.0);
        let seg_od = (seg.sizing.bundle_od_mm + wall_add).max(2.0);
        for cs in &seg.clip_stations {
            if let Some(eval_clip) = ws.harness_clips.values().find(|c| c.tag == cs.tag) {
                clips
                    .entry(cs.tag.clone())
                    .and_modify(|e| e.3 = e.3.max(seg_od))
                    .or_insert((eval_clip.world_origin, eval_clip.world_axis.or(Some(seg.start_tangent)), eval_clip.max_bundle_od_mm, seg_od));
            }
        }
        for nid in [&seg.from_node, &seg.to_node] {
            if let Some(node) = route.nodes.get(nid)
                && let ResolvedNodeKind::Clip { tag, axis, max_bundle_od_mm, .. } = &node.kind
            {
                clips
                    .entry(tag.clone())
                    .and_modify(|e| e.3 = e.3.max(seg_od))
                    .or_insert((node.position, axis.or(Some(seg.start_tangent)), *max_bundle_od_mm, seg_od));
            }
        }
    }

    let mut violations = Vec::new();
    let mut holes = Vec::new();

    for (tag, (clip_pos, clip_axis, max_od, actual_od)) in clips {
        let max_reach = (max_od * 0.5).max(actual_od * 0.5) + extra_reach_mm.max(2.0);
        // Collect ALL candidate frame faces within `max_reach` (sorted nearest-first) so a nearby
        // adjacent component wall/cutout never masks the real solid steel floor right beneath the clamp!
        let mut candidates: Vec<(&str, &solidcraft_kernel::Body, f64, usize)> = Vec::new();
        for &(name, body, bb) in &frame_bodies {
            if clip_pos.x < bb.min.x - max_reach
                || clip_pos.x > bb.max.x + max_reach
                || clip_pos.y < bb.min.y - max_reach
                || clip_pos.y > bb.max.y + max_reach
                || clip_pos.z < bb.min.z - max_reach
                || clip_pos.z > bb.max.z + max_reach
            {
                continue;
            }
            if let Some((d, fi)) = body.face_and_dist_at(clip_pos, max_reach) {
                candidates.push((name, body, d, fi));
            }
        }
        candidates.sort_by(|a, b| a.2.total_cmp(&b.2));

        if candidates.is_empty() {
            // Find closest body within 400 mm purely for diagnostic context.
            let mut diag_body: Option<String> = None;
            let mut diag_dist = f64::INFINITY;
            for &(name, body, bb) in &frame_bodies {
                let cap = diag_dist.min(400.0);
                if clip_pos.x < bb.min.x - cap
                    || clip_pos.x > bb.max.x + cap
                    || clip_pos.y < bb.min.y - cap
                    || clip_pos.y > bb.max.y + cap
                    || clip_pos.z < bb.min.z - cap
                    || clip_pos.z > bb.max.z + cap
                {
                    continue;
                }
                if let Some((d, _)) = body.face_and_dist_at(clip_pos, cap)
                    && d < diag_dist
                {
                    diag_dist = d;
                    diag_body = Some(name.to_string());
                }
            }
            let reported_dist = if diag_dist.is_finite() { diag_dist } else { max_reach + 1.0 };
            violations.push(ClipAnchorViolation {
                clip_tag: tag.clone(),
                kind: "floating".into(),
                distance_to_frame_mm: reported_dist,
                max_reach_mm: max_reach,
                nearest_body: diag_body.clone(),
                clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                bolt_point: None,
                message: format!(
                    "clip `{tag}` is floating {:.1} mm from nearest frame solid{} (max mounting reach {:.1} mm) — bolt clip flush onto a real structural frame/tray surface",
                    reported_dist,
                    diag_body.as_deref().map_or(String::new(), |b| format!(" `{b}`")),
                    max_reach
                ),
            });
            continue;
        }

        let axis_vec = clip_axis.and_then(unit_dir);
        let primary_offset = (actual_od * 0.5 + 4.5).clamp(7.0, 13.0);
        let compact_offset = (actual_od * 0.5 + 3.2).clamp(6.0, 10.5);

        let mut verified_hole: Option<ClipMountingHole> = None;
        let mut first_failure: Option<ClipAnchorViolation> = None;

        for (frame_name, frame_body, dist, fi) in candidates {
            // Resolve exact mounting face surface point & outward normal (toward clip).
            let (surface_pt, normal) = match solidcraft_kernel::face_surface(frame_body, fi) {
                Some(solidcraft_kernel::FaceSurface::Plane { point, normal, .. }) => {
                    let mut n = unit_dir(Vec3::from(normal)).unwrap_or(Vec3::Z);
                    let sp = project_point_onto_plane(clip_pos, point, n);
                    if (clip_pos - sp).dot(n) < 0.0 {
                        n = n * -1.0;
                    }
                    (sp, n)
                }
                Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius, .. }) => {
                    let a = unit_dir(Vec3::from(axis)).unwrap_or(Vec3::Z);
                    let on_axis = origin + a * (clip_pos - origin).dot(a);
                    let n = unit_dir(clip_pos - on_axis).unwrap_or(Vec3::X);
                    (on_axis + n * radius, n)
                }
                _ => {
                    let n = Vec3::Z;
                    (clip_pos - n * dist, n)
                }
            };

            // Pass-through bulkhead grommet (axis parallel to wall normal and clip sits in the bore).
            let is_grommet = axis_vec.is_some_and(|a| a.dot(normal).abs() > 0.85) && dist <= actual_od * 0.5 + 3.5;
            if is_grommet {
                let (u, v) = plane_basis(normal, None);
                let ring_r = (actual_od * 0.5 + 3.5).max(5.5);
                let mut backed_sides = 0_usize;
                for dir in [u, u * -1.0, v, v * -1.0] {
                    if point_backed_by_body(frame_body, surface_pt + dir * ring_r, normal) {
                        backed_sides += 1;
                    }
                }
                if backed_sides >= 2 {
                    verified_hole = Some(ClipMountingHole {
                        clip_tag: tag.clone(),
                        frame_body: frame_name.to_string(),
                        surface_point_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        hole_xyz_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        surface_normal: [normal.x, normal.y, normal.z],
                        clip_offset_mm: dist,
                        hole_diameter_mm: (actual_od + 3.0).ceil(),
                        edge_margin_ok: true,
                    });
                    break;
                }
            }

            // Standard flush-bolted P-clamp: FIRST verify the clamp saddle itself sits over solid frame material
            // (prevents clips hanging past tapered sheet-metal edges or hovering over bulkhead cutout windows!).
            if !point_backed_by_body(frame_body, surface_pt, normal) {
                if first_failure.is_none() {
                    first_failure = Some(ClipAnchorViolation {
                        clip_tag: tag.clone(),
                        kind: "edge_overhang".into(),
                        distance_to_frame_mm: dist,
                        max_reach_mm: max_reach,
                        nearest_body: Some(frame_name.to_string()),
                        clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                        bolt_point: Some([surface_pt.x, surface_pt.y, surface_pt.z]),
                        message: format!(
                            "clip `{tag}` overhangs off the edge/cutout of `{frame_name}` (no solid frame material directly under clamp footprint [{:.1}, {:.1}, {:.1}]) — move clip strictly inside the solid frame face",
                            surface_pt.x, surface_pt.y, surface_pt.z
                        ),
                    });
                }
                continue;
            }

            // Probe lateral mounting ears perpendicular to cable axis for a valid M4 bolt hole with edge margin.
            let lateral_hint = axis_vec.and_then(|a| normal.cross(a).normalized());
            let (u, v) = plane_basis(normal, lateral_hint);
            let mut chosen: Option<(Vec3, bool)> = None;
            let mut fallback_bolt = surface_pt + u * primary_offset;

            for &off in &[primary_offset, compact_offset] {
                for &side in &[u, u * -1.0, v, v * -1.0] {
                    let candidate = surface_pt + side * off;
                    if !point_backed_by_body(frame_body, candidate, normal) {
                        continue;
                    }
                    let margin_ok = if min_edge_margin_mm > 0.0 {
                        let (mu, mv) = plane_basis(normal, Some(side));
                        [mu, mu * -1.0, mv, mv * -1.0]
                            .iter()
                            .all(|&d| point_backed_by_body(frame_body, candidate + d * min_edge_margin_mm, normal))
                    } else {
                        true
                    };
                    if margin_ok {
                        chosen = Some((candidate, true));
                        break;
                    }
                    if chosen.is_none() {
                        chosen = Some((candidate, false));
                        fallback_bolt = candidate;
                    }
                }
                if chosen.is_some_and(|(_, ok)| ok) {
                    break;
                }
            }

            match chosen {
                Some((hole_pt, true)) => {
                    verified_hole = Some(ClipMountingHole {
                        clip_tag: tag.clone(),
                        frame_body: frame_name.to_string(),
                        surface_point_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        hole_xyz_mm: [hole_pt.x, hole_pt.y, hole_pt.z],
                        surface_normal: [normal.x, normal.y, normal.z],
                        clip_offset_mm: dist,
                        hole_diameter_mm: 4.5,
                        edge_margin_ok: true,
                    });
                    break;
                }
                Some((hole_pt, false)) if first_failure.is_none() => {
                    first_failure = Some(ClipAnchorViolation {
                        clip_tag: tag.clone(),
                        kind: "edge_overhang".into(),
                        distance_to_frame_mm: dist,
                        max_reach_mm: max_reach,
                        nearest_body: Some(frame_name.to_string()),
                        clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                        bolt_point: Some([hole_pt.x, hole_pt.y, hole_pt.z]),
                        message: format!(
                            "clip `{tag}` M4 bolt hole on `{frame_name}` at [{:.1}, {:.1}, {:.1}] violates {:.1} mm sheet-metal edge/cutout margin — shift clip inboard onto solid frame material",
                            hole_pt.x, hole_pt.y, hole_pt.z, min_edge_margin_mm
                        ),
                    });
                }
                None if first_failure.is_none() => {
                    first_failure = Some(ClipAnchorViolation {
                        clip_tag: tag.clone(),
                        kind: "edge_overhang".into(),
                        distance_to_frame_mm: dist,
                        max_reach_mm: max_reach,
                        nearest_body: Some(frame_name.to_string()),
                        clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                        bolt_point: Some([fallback_bolt.x, fallback_bolt.y, fallback_bolt.z]),
                        message: format!(
                            "clip `{tag}` overhangs off the edge/cutout of `{frame_name}` (no solid sheet metal beneath P-clamp bolt ear near [{:.1}, {:.1}, {:.1}]) — move clip strictly inside the frame face",
                            fallback_bolt.x, fallback_bolt.y, fallback_bolt.z
                        ),
                    });
                }
                _ => {}
            }
        }

        if let Some(hole) = verified_hole {
            // Verify surface-mounted P-clamps stand off far enough from their mounting face
            // so the swept wire/sheath outer radius cannot sink into the structural wall!
            let min_standoff_mm = actual_od * 0.5 - 0.35;
            if hole.clip_offset_mm >= 1.5 && hole.clip_offset_mm < min_standoff_mm {
                violations.push(ClipAnchorViolation {
                    clip_tag: tag.clone(),
                    kind: "standoff_too_small".into(),
                    distance_to_frame_mm: hole.clip_offset_mm,
                    max_reach_mm: min_standoff_mm,
                    nearest_body: Some(hole.frame_body.clone()),
                    clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                    bolt_point: Some(hole.hole_xyz_mm),
                    message: format!(
                        "clip `{tag}` standoff from `{}` is {:.1} mm < routed outer radius {:.1} mm (OD={:.1} mm incl. braid) — increase clip `normal_offset` so bundle/sheath does not sink into mounting wall",
                        hole.frame_body,
                        hole.clip_offset_mm,
                        actual_od * 0.5,
                        actual_od
                    ),
                });
            }
            holes.push(hole);
        } else if let Some(fail) = first_failure {
            violations.push(fail);
        }
    }

    Ok((violations, holes))
}

/// Exact B-Rep port unplug/withdrawal clearance check for ports specifying `mating_clearance`.
fn check_port_unplug_clearance(
    s: &mut Session,
    route: &EvaluatedHarnessRoute,
    pose_label: Option<&str>,
) -> Result<Vec<PortExitViolation>> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let solids: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();
    if solids.is_empty() {
        return Ok(Vec::new());
    }

    let mut violations = Vec::new();
    for node in route.nodes.values() {
        let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, .. } = &node.kind else { continue };
        let Some(port) = ws.harness_ports.values().find(|p| p.refdes == *refdes) else { continue };
        let Some(req_clear) = port.mating_clearance_mm.filter(|&c| c > 0.5) else { continue };
        let Some(dir) = unit_dir(*exit_dir) else { continue };
        let seg_id = route
            .segments
            .iter()
            .find(|seg| seg.from_node == node.id || seg.to_node == node.id)
            .map_or_else(|| refdes.clone(), |seg| seg.id.clone());

        let start_d = (stub_length_mm * 0.35).clamp(2.5, req_clear * 0.5);
        let steps = ((req_clear - start_d) / 3.0).ceil().max(1.0) as usize;
        'probe: for k in 0..=steps {
            let d = start_d + (req_clear - start_d) * (k as f64) / (steps as f64);
            let pt = node.position + dir * d;
            for &(name, body, bb) in &solids {
                if port.owner_body.as_deref() == Some(name) {
                    continue;
                }
                if pt.x < bb.min.x || pt.x > bb.max.x || pt.y < bb.min.y || pt.y > bb.max.y || pt.z < bb.min.z || pt.z > bb.max.z {
                    continue;
                }
                if body.contains(pt) {
                    violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg_id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "unplug_blocked".into(),
                        actual_mm: d,
                        required_mm: req_clear,
                        turn_angle_deg: None,
                        point: [pt.x, pt.y, pt.z],
                        message: format!(
                            "port `{refdes}` unplug/service clearance blocked by `{name}` at {:.1} mm along exit axis (requires {:.1} mm straight withdrawal clearance)",
                            d, req_clear
                        ),
                    });
                    break 'probe;
                }
            }
        }
    }
    Ok(violations)
}

/// Exact B-Rep port exit-direction & RingLug bolt-wrench clearance verification:
/// 1. Catches `exit_dir` diving back into the port's own mounting solid (`exit_into_owner_body`).
/// 2. For `RingLug` ports, verifies overhead bolt/socket-wrench clearance along `+pad_normal` / `+stud_axis`
///    is not blocked by routed cables (`ring_lug_bolt_access_blocked`).
fn check_port_direction_and_access(
    s: &mut Session,
    route: &EvaluatedHarnessRoute,
    pose_label: Option<&str>,
) -> Result<Vec<PortExitViolation>> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let solids: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();
    let seg_body_set: BTreeSet<&str> = route.segment_bodies.iter().map(String::as_str).collect();
    let seg_solids: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| seg_body_set.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();

    let mut violations = Vec::new();
    for node in route.nodes.values() {
        let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, connector_id, pad_normal, .. } = &node.kind else { continue };
        let Some(dir) = unit_dir(*exit_dir) else { continue };
        let port_opt = ws.harness_ports.values().find(|p| p.refdes == *refdes);
        let seg_id = route
            .segments
            .iter()
            .find(|seg| seg.from_node == node.id || seg.to_node == node.id)
            .map_or_else(|| refdes.clone(), |seg| seg.id.clone());

        // 1. Verify `exit_dir` does not point straight back into the port's own mounting solid.
        if !solids.is_empty() {
            let owner_name = port_opt.and_then(|p| p.owner_body.as_deref());
            let probe_d1 = 3.5_f64.min(stub_length_mm.max(4.0) * 0.5);
            let probe_d2 = 6.0_f64.min(stub_length_mm.max(6.5));
            let p1 = node.position + dir * probe_d1;
            let p2 = node.position + dir * probe_d2;
            for &(name, body, bb) in &solids {
                let is_owner = owner_name == Some(name)
                    || (owner_name.is_none()
                        && node.position.x >= bb.min.x - 1.5
                        && node.position.x <= bb.max.x + 1.5
                        && node.position.y >= bb.min.y - 1.5
                        && node.position.y <= bb.max.y + 1.5
                        && node.position.z >= bb.min.z - 1.5
                        && node.position.z <= bb.max.z + 1.5
                        && (body.contains(node.position) || body.face_and_dist_at(node.position, 1.5).is_some()));
                if !is_owner {
                    continue;
                }
                if body.contains(p1) && body.contains(p2) {
                    violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg_id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "exit_into_owner_body".into(),
                        actual_mm: probe_d1,
                        required_mm: probe_d2,
                        turn_angle_deg: None,
                        point: [p1.x, p1.y, p1.z],
                        message: format!(
                            "port `{refdes}` exit_dir [{:.2}, {:.2}, {:.2}] points directly back into its own mounting body `{name}` — flip `exit_dir` outward into free space",
                            dir.x, dir.y, dir.z
                        ),
                    });
                    break;
                }
            }
        }

        // 2. For RingLug terminals, verify socket-wrench / nut access along `+stud_axis` above the lug pad.
        let meta = port_opt
            .map(|p| p.meta.clone())
            .or_else(|| s.doc.harness_netlist.connectors.get(refdes).map(|c| c.meta.clone()))
            .unwrap_or_default();
        let lib_entry = connector_id.as_deref().and_then(resolve_connector);
        let is_ring = lib_entry
            .as_ref()
            .map_or_else(|| is_ring_lug_connector(&meta), |e| e.exit_mode == PortExitMode::TangentToPad);
        if is_ring && !seg_solids.is_empty() {
            let stud_axis = pad_normal.and_then(unit_dir).or_else(|| ring_lug_expected_stud_axis(&meta));
            if let Some(sa) = stud_axis {
                let wrench_reach = lib_entry.as_ref().map_or(24.0, |e| e.wrench_clearance_mm.max(20.0));
                let probe_r = 4.0_f64;
                let mut d = 10.0_f64;
                'wrench: while d <= wrench_reach + 1e-6 {
                    let q = node.position + sa * d;
                    for &(sname, sbody, bb) in &seg_solids {
                        if q.x < bb.min.x - probe_r
                            || q.x > bb.max.x + probe_r
                            || q.y < bb.min.y - probe_r
                            || q.y > bb.max.y + probe_r
                            || q.z < bb.min.z - probe_r
                            || q.z > bb.max.z + probe_r
                        {
                            continue;
                        }
                        if sbody.contains(q) || sbody.face_and_dist_at(q, probe_r).is_some() {
                            violations.push(PortExitViolation {
                                refdes: refdes.clone(),
                                segment_id: seg_id.clone(),
                                pose: pose_label.map(str::to_string),
                                kind: "ring_lug_bolt_access_blocked".into(),
                                actual_mm: d,
                                required_mm: wrench_reach,
                                turn_angle_deg: None,
                                point: [q.x, q.y, q.z],
                                message: format!(
                                    "ring-lug port `{refdes}` bolt/wrench access along stud axis [{:.0}, {:.0}, {:.0}] is blocked by cable `{sname}` at +{d:.1} mm above the stud pad (requires {wrench_reach:.0} mm overhead wrench clearance)",
                                    sa.x, sa.y, sa.z
                                ),
                            });
                            break 'wrench;
                        }
                    }
                    d += 4.0;
                }
            }
        }

        // 3. Universal Port Seating Check (ALL port families: RingLug, Molex, JST, KF301, XT60/XT90,
        //    WAGO, DC Barrel, Inline Fuses, Motor exits):
        //    - RingLug: ring eye bottom seating face (4 perimeter points around the stud shaft) must
        //      seat flush (`<= 1.0 mm`) on an actual solid terminal pad — catches floating nuts/washers
        //      perched up on a threaded stud shaft (e.g. 1.5 mm above a contactor copper shoulder).
        //    - All other ports: port mating origin (or 1.5 mm inward along `-exit_dir`) must touch a
        //      real solid body (`<= 2.5 mm`) — catches floating Molex/JST/XT60/fuse plugs in mid-air.
        if !solids.is_empty() {
            let min_dist_to_solids = |q: Vec3, reach: f64| -> f64 {
                let mut best = f64::INFINITY;
                for &(_, body, bb) in &solids {
                    let cap = best.min(reach);
                    if q.x < bb.min.x - cap
                        || q.x > bb.max.x + cap
                        || q.y < bb.min.y - cap
                        || q.y > bb.max.y + cap
                        || q.z < bb.min.z - cap
                        || q.z > bb.max.z + cap
                    {
                        continue;
                    }
                    if body.contains(q) {
                        return 0.0;
                    }
                    if let Some((dist, _)) = body.face_and_dist_at(q, cap)
                        && dist < best
                    {
                        best = dist;
                    }
                }
                best
            };

            if is_ring {
                let preferred_stud = pad_normal.and_then(unit_dir).or_else(|| ring_lug_expected_stud_axis(&meta)).unwrap_or(Vec3::Z);
                let stud_n = (preferred_stud - dir * dir.dot(preferred_stud))
                    .normalized()
                    .or_else(|| (Vec3::Z - dir * dir.dot(Vec3::Z)).normalized())
                    .unwrap_or(Vec3::Z);
                let side_u = stud_n.cross(dir).normalized().unwrap_or(Vec3::X);
                // Nominal ring-eye mid-radius & tongue half-thickness (M4..3/8" range).
                let meta_low = format!("{} {} {}", connector_id.as_deref().unwrap_or(""), meta.connector_type, meta.mpn).to_ascii_lowercase();
                let (r_seat, half_t) = if meta_low.contains("3/8") || meta_low.contains("3_8") {
                    (6.8, 0.85)
                } else if meta_low.contains("m8") || meta_low.contains("5/16") {
                    (5.6, 0.75)
                } else if meta_low.contains("m5") {
                    (4.4, 0.65)
                } else {
                    (3.6, 0.60)
                };
                let bottom_center = node.position - stud_n * half_t;
                let probes = [
                    bottom_center + side_u * r_seat,
                    bottom_center - side_u * r_seat,
                    bottom_center - dir * r_seat,
                    bottom_center + dir * r_seat,
                ];
                let mut best_seat_gap = f64::INFINITY;
                for &p in &probes {
                    best_seat_gap = best_seat_gap.min(min_dist_to_solids(p, 8.0));
                }
                let max_ring_gap = 1.0_f64;
                if best_seat_gap > max_ring_gap {
                    let gap_rep = if best_seat_gap.is_finite() { best_seat_gap } else { 8.0 };
                    violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg_id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "port_floating".into(),
                        actual_mm: gap_rep,
                        required_mm: max_ring_gap,
                        turn_angle_deg: None,
                        point: [bottom_center.x, bottom_center.y, bottom_center.z],
                        message: format!(
                            "ring-lug port `{refdes}` bottom seating face floats {gap_rep:.2} mm above nearest terminal pad (max {max_ring_gap:.1} mm) at [{:.1}, {:.1}, {:.1}] — lower/shift port anchor flush onto the stud shoulder",
                            bottom_center.x, bottom_center.y, bottom_center.z
                        ),
                    });
                }
            } else {
                // Probe both the mating center and the 4 mating-collar perimeter points
                // (radius 2.2 mm orthogonal to `exit_dir`) so hollow cylindrical sockets
                // (e.g. 5.5 mm DC barrel jacks or circular M8/M12 receptacles) are measured
                // against their real mating bore/rim rather than empty bore air, while any
                // plug floating > 2.5 mm off its header face still fails cleanly.
                let ref_up = if dir.z.abs() < 0.9 { Vec3::Z } else { Vec3::Y };
                let u_ax = dir.cross(ref_up).normalized().unwrap_or(Vec3::X);
                let v_ax = dir.cross(u_ax).normalized().unwrap_or(Vec3::Y);
                let mut seat_gap = min_dist_to_solids(node.position, 8.0)
                    .min(min_dist_to_solids(node.position - dir * 1.5, 8.0));
                for &probe in &[
                    node.position + u_ax * 2.2,
                    node.position - u_ax * 2.2,
                    node.position + v_ax * 2.2,
                    node.position - v_ax * 2.2,
                ] {
                    seat_gap = seat_gap.min(min_dist_to_solids(probe, 8.0));
                }
                let max_port_gap = 2.5_f64;
                if seat_gap > max_port_gap {
                    let gap_rep = if seat_gap.is_finite() { seat_gap } else { 8.0 };
                    violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg_id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "port_floating".into(),
                        actual_mm: gap_rep,
                        required_mm: max_port_gap,
                        turn_angle_deg: None,
                        point: [node.position.x, node.position.y, node.position.z],
                        message: format!(
                            "port `{refdes}` floats {gap_rep:.2} mm off nearest solid housing/PCB/bulkhead (max {max_port_gap:.1} mm) at [{:.1}, {:.1}, {:.1}] — seat port anchor onto its physical connector face",
                            node.position.x, node.position.y, node.position.z
                        ),
                    });
                } else {
                    // 3b. Universal Planar Face-Normal Alignment Check (non-RingLug ports):
                    //     When a port sits directly on a flat planar housing/bulkhead face (`<= 1.2 mm`),
                    //     its `exit_dir` must align with the face's outward normal (`<= 12°`) rather than
                    //     stabbing out at a skewed diagonal (`12° < angle < 78°`). Right-angle PCB edge
                    //     headers sitting on a horizontal board face while exiting horizontally (`~90°`,
                    //     `>= 78°`) are intentionally exempt so zero false positives occur.
                    let mut best_face: Option<(f64, &solidcraft_kernel::Body, usize)> = None;
                    for &(_, body, bb) in &solids {
                        let reach = 1.2_f64;
                        let q = node.position;
                        if q.x < bb.min.x - reach
                            || q.x > bb.max.x + reach
                            || q.y < bb.min.y - reach
                            || q.y > bb.max.y + reach
                            || q.z < bb.min.z - reach
                            || q.z > bb.max.z + reach
                        {
                            continue;
                        }
                        if let Some((dist, fidx)) = body.face_and_dist_at(q, reach)
                            && best_face.as_ref().is_none_or(|b| dist < b.0)
                        {
                            best_face = Some((dist, body, fidx));
                        }
                    }
                    if let Some((_, fbody, fidx)) = best_face
                        && let Ok(Some(n0_raw)) = fbody.face_normal_at(fidx, node.position)
                        && let Some(n0) = n0_raw.normalized()
                    {
                        // Confirm the seating face is genuinely planar (not a curved fillet or cylindrical bore)
                        // by comparing normals at two tangent offsets (`±0.8 mm`).
                        let t1 = if n0.z.abs() < 0.9 { n0.cross(Vec3::Z) } else { n0.cross(Vec3::X) }.normalized().unwrap_or(Vec3::X);
                        let t2 = n0.cross(t1).normalized().unwrap_or(Vec3::Y);
                        let planar = fbody
                            .face_normal_at(fidx, node.position + t1 * 0.8)
                            .ok()
                            .flatten()
                            .and_then(|v| v.normalized())
                            .is_some_and(|n1| n1.dot(n0) > 0.999)
                            && fbody
                                .face_normal_at(fidx, node.position + t2 * 0.8)
                                .ok()
                                .flatten()
                                .and_then(|v| v.normalized())
                                .is_some_and(|n2| n2.dot(n0) > 0.999);
                        if planar {
                            let dot = dir.dot(n0).clamp(-1.0, 1.0);
                            if dot > 0.0 {
                                let angle_deg = dot.acos().to_degrees();
                                if angle_deg > 12.0 && angle_deg < 78.0 {
                                    violations.push(PortExitViolation {
                                        refdes: refdes.clone(),
                                        segment_id: seg_id.clone(),
                                        pose: pose_label.map(str::to_string),
                                        kind: "port_exit_not_face_normal".into(),
                                        actual_mm: 0.0,
                                        required_mm: 12.0,
                                        turn_angle_deg: Some(angle_deg),
                                        point: [node.position.x, node.position.y, node.position.z],
                                        message: format!(
                                            "port `{refdes}` exit_dir [{:.2}, {:.2}, {:.2}] is skewed {angle_deg:.1}° off its planar mounting face outward normal [{:.2}, {:.2}, {:.2}] (max 12.0°) — align `exit_dir` with the face normal",
                                            dir.x, dir.y, dir.z, n0.x, n0.y, n0.z
                                        ),
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }

        // 4. Universal Wire-vs-Own-Hardware Straight Exit Check (ALL port families):
        //    Verify every incident segment stays collinear with `exit_dir` across the port's
        //    straight hardware exit zone (<= 12.0° angular deviation at `0.85 * stub_length_mm`),
        //    so no wire can bend early inside a Molex/JST/KF301 housing, barrel plug, grommet,
        //    or ring-lug heat-shrink sleeve.
        if *stub_length_mm >= 3.0 {
            let check_s = (*stub_length_mm * 0.85).max(2.5);
            for seg in &route.segments {
                let is_from = seg.from_node == node.id;
                let is_to = seg.to_node == node.id;
                if !is_from && !is_to {
                    continue;
                }
                if seg.arc_length_mm < check_s + 2.0 {
                    continue;
                }
                let samples = sample_segment_polyline(seg, 1.5);
                let target_arc = if is_from { check_s } else { (seg.arc_length_mm - check_s).max(0.0) };
                if let Some(&(pt, tang, _)) = samples.iter().min_by(|a, b| (a.2 - target_arc).abs().total_cmp(&(b.2 - target_arc).abs())) {
                    let eff_t = if is_from { tang } else { tang * -1.0 };
                    let dot = eff_t.dot(dir).clamp(-1.0, 1.0);
                    let dev_deg = dot.acos().to_degrees();
                    if dev_deg > 12.0 {
                        violations.push(PortExitViolation {
                            refdes: refdes.clone(),
                            segment_id: seg.id.clone(),
                            pose: pose_label.map(str::to_string),
                            kind: "wire_exits_side_of_housing".into(),
                            actual_mm: check_s,
                            required_mm: *stub_length_mm,
                            turn_angle_deg: Some(dev_deg),
                            point: [pt.x, pt.y, pt.z],
                            message: format!(
                                "wire/segment `{}` at port `{refdes}` bends {dev_deg:.1}° off exit axis at {check_s:.1} mm (inside the {:.1} mm hardware exit zone) — increase straight clearance or adjust adjacent branch/waypoint",
                                seg.id, stub_length_mm
                            ),
                        });
                    }
                }
            }
        }
    }
    Ok(violations)
}

/// Exact B-Rep check ensuring zero static midair floating breakouts (`> 25 mm` from all solid
/// structure without a P-clamp within `60 mm`). Skipped when the document has zero non-harness solids.
fn check_floating_breakouts(s: &mut Session, route: &EvaluatedHarnessRoute) -> Result<Vec<ClipAnchorViolation>> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let frame_bodies: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();
    if frame_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut clip_positions: Vec<Vec3> = ws.harness_clips.values().map(|c| c.world_origin).collect();
    for node in route.nodes.values() {
        if matches!(node.kind, ResolvedNodeKind::Clip { .. }) {
            clip_positions.push(node.position);
        }
    }

    const MAX_BREAKOUT_STANDOFF_MM: f64 = 25.0;
    const MAX_CLIP_SUPPORT_DIST_MM: f64 = 60.0;

    let mut violations = Vec::new();
    for (nid, node) in &route.nodes {
        if !matches!(node.kind, ResolvedNodeKind::Branch { .. }) {
            continue;
        }
        let incident: Vec<_> = route.segments.iter().filter(|seg| seg.from_node == *nid || seg.to_node == *nid).collect();
        if incident.is_empty() || incident.iter().all(|seg| seg.is_dynamic) {
            continue;
        }
        let pos = node.position;

        // Exempt a degree-2 vertical port-exit bend immediately above a connector (`<= 30 mm` along exit_dir).
        if incident.len() == 2 {
            let is_port_exit_elbow = incident.iter().any(|seg| {
                let other_id = if seg.from_node == *nid { &seg.to_node } else { &seg.from_node };
                route.nodes.get(other_id).is_some_and(|other| {
                    if let ResolvedNodeKind::Port { exit_dir, .. } = &other.kind
                        && let Some(ed) = unit_dir(*exit_dir)
                    {
                        let delta = pos - other.position;
                        let axial = delta.dot(ed);
                        let lateral = (delta - ed * axial).length();
                        axial > 0.0 && axial <= 30.0 && lateral <= 2.5
                    } else {
                        false
                    }
                })
            });
            if is_port_exit_elbow {
                continue;
            }
        }

        // Supported if a P-clamp sits within 60 mm of the breakout node.
        if clip_positions.iter().any(|&cp| cp.distance(pos) <= MAX_CLIP_SUPPORT_DIST_MM + 1e-6) {
            continue;
        }

        let mut nearest_dist = f64::INFINITY;
        let mut nearest_body: Option<String> = None;
        for &(name, body, bb) in &frame_bodies {
            if body.contains(pos) {
                nearest_dist = 0.0;
                nearest_body = Some(name.to_string());
                break;
            }
            let cap = nearest_dist.min(400.0);
            if pos.x < bb.min.x - cap
                || pos.x > bb.max.x + cap
                || pos.y < bb.min.y - cap
                || pos.y > bb.max.y + cap
                || pos.z < bb.min.z - cap
                || pos.z > bb.max.z + cap
            {
                continue;
            }
            if let Some((d, _)) = body.face_and_dist_at(pos, cap)
                && d < nearest_dist
            {
                nearest_dist = d;
                nearest_body = Some(name.to_string());
            }
        }

        if nearest_dist > MAX_BREAKOUT_STANDOFF_MM + 1e-6 {
            let reported_dist = if nearest_dist.is_finite() { nearest_dist } else { MAX_BREAKOUT_STANDOFF_MM + 1.0 };
            violations.push(ClipAnchorViolation {
                clip_tag: nid.clone(),
                kind: "floating_breakout".into(),
                distance_to_frame_mm: reported_dist,
                max_reach_mm: MAX_BREAKOUT_STANDOFF_MM,
                nearest_body: nearest_body.clone(),
                clip_point: [pos.x, pos.y, pos.z],
                bolt_point: None,
                message: format!(
                    "static breakout `{nid}` at [{:.1}, {:.1}, {:.1}] floats {:.1} mm from nearest solid structure{} with no P-clamp within {:.0} mm (max standoff {:.0} mm) — drop the trunk onto a chassis floor/wall corridor or add a bolted P-clamp",
                    pos.x,
                    pos.y,
                    pos.z,
                    reported_dist,
                    nearest_body.as_deref().map_or(String::new(), |b| format!(" `{b}`")),
                    MAX_CLIP_SUPPORT_DIST_MM,
                    MAX_BREAKOUT_STANDOFF_MM
                ),
            });
        }
    }
    Ok(violations)
}

/// Exact B-Rep static mid-span floating-wire check: samples evaluated segment centerlines and flags
/// continuous static runs staying `> max_wire_standoff_mm` from ALL solid structure without a clip.
fn check_floating_wire_spans(
    s: &mut Session,
    route: &EvaluatedHarnessRoute,
    max_wire_standoff_mm: f64,
    max_floating_run_mm: f64,
) -> Result<Vec<FloatingWireViolation>> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let frame_bodies: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();
    if frame_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut clip_positions: Vec<Vec3> = ws.harness_clips.values().map(|c| c.world_origin).collect();
    for node in route.nodes.values() {
        if matches!(node.kind, ResolvedNodeKind::Clip { .. }) {
            clip_positions.push(node.position);
        }
    }

    let mut violations = Vec::new();
    let search_cap = max_wire_standoff_mm + 45.0;
    for seg in &route.segments {
        if seg.is_dynamic {
            continue;
        }
        let samples = sample_segment_polyline(seg, 12.0);
        if samples.len() < 3 {
            continue;
        }
        let start_port_guard = if route.nodes.get(&seg.from_node).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Port { .. })) {
            22.0
        } else {
            0.0
        };
        let end_port_guard = if route.nodes.get(&seg.to_node).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Port { .. })) {
            22.0
        } else {
            0.0
        };

        let mut cur_run = 0.0_f64;
        let mut best_run = 0.0_f64;
        let mut max_standoff = 0.0_f64;
        let mut worst_pt = Vec3::ZERO;
        let mut worst_body: Option<String> = None;
        let mut prev_s = 0.0_f64;

        for &(pt, _, arc_s) in &samples {
            let ds = (arc_s - prev_s).max(0.0);
            prev_s = arc_s;
            if arc_s < start_port_guard || arc_s > (seg.arc_length_mm - end_port_guard).max(0.0) {
                cur_run = 0.0;
                continue;
            }
            if clip_positions.iter().any(|&cp| cp.distance(pt) <= 55.0) {
                cur_run = 0.0;
                continue;
            }
            let mut nearest_d = f64::INFINITY;
            let mut nearest_name: Option<&str> = None;
            for &(name, body, bb) in &frame_bodies {
                let cap = nearest_d.min(search_cap);
                if pt.x < bb.min.x - cap
                    || pt.x > bb.max.x + cap
                    || pt.y < bb.min.y - cap
                    || pt.y > bb.max.y + cap
                    || pt.z < bb.min.z - cap
                    || pt.z > bb.max.z + cap
                {
                    continue;
                }
                if body.contains(pt) {
                    nearest_d = 0.0;
                    nearest_name = Some(name);
                    break;
                }
                if let Some((d, _)) = body.face_and_dist_at(pt, cap)
                    && d < nearest_d
                {
                    nearest_d = d;
                    nearest_name = Some(name);
                }
            }
            let eff_d = if nearest_d.is_finite() { nearest_d } else { search_cap };
            if eff_d > max_wire_standoff_mm + 1e-6 {
                cur_run += ds;
                if cur_run > best_run {
                    best_run = cur_run;
                }
                if eff_d > max_standoff {
                    max_standoff = eff_d;
                    worst_pt = pt;
                    worst_body = nearest_name.map(str::to_string);
                }
            } else {
                cur_run = 0.0;
            }
        }

        if best_run >= max_floating_run_mm - 1e-6 && max_standoff > max_wire_standoff_mm {
            violations.push(FloatingWireViolation {
                segment_id: seg.id.clone(),
                max_standoff_mm: max_standoff,
                floating_run_mm: best_run,
                max_allowed_standoff_mm: max_wire_standoff_mm,
                worst_point: [worst_pt.x, worst_pt.y, worst_pt.z],
                nearest_body: worst_body.clone(),
                message: format!(
                    "static segment `{}` floats {:.1} mm off nearest structure{} for {:.0} mm (max standoff {:.0} mm, max run {:.0} mm) near [{:.1}, {:.1}, {:.1}] — tuck onto wall/floor corridor and add a clamp/comb",
                    seg.id,
                    max_standoff,
                    worst_body.as_deref().map_or(String::new(), |b| format!(" `{b}`")),
                    best_run,
                    max_wire_standoff_mm,
                    max_floating_run_mm,
                    worst_pt.x,
                    worst_pt.y,
                    worst_pt.z
                ),
            });
        }
    }
    Ok(violations)
}

/// Exact B-Rep check catching cables plunging transversely through thin sheet-metal cutout slots
/// (`<= 5 mm` wall thickness, `|tangent · plane_normal| >= 0.50`) without a protective grommet clip.
fn check_sheet_edge_protection(s: &mut Session, route: &EvaluatedHarnessRoute) -> Result<Vec<EdgeProtectionViolation>> {
    let ws = s.world_state()?;
    let mut all_harness_bodies: BTreeSet<&str> = BTreeSet::new();
    for r in ws.harness_routes.values() {
        for b in &r.bodies {
            all_harness_bodies.insert(b.as_str());
        }
    }
    let sheet_bodies: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| !all_harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            let bb = mb.body.exact_bounds().ok()?;
            if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.name.as_str(), &mb.body, bb)) } else { None }
        })
        .collect();
    if sheet_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut clip_positions: Vec<Vec3> = ws.harness_clips.values().map(|c| c.world_origin).collect();
    for node in route.nodes.values() {
        if matches!(node.kind, ResolvedNodeKind::Clip { .. }) {
            clip_positions.push(node.position);
        }
    }

    let mut violations = Vec::new();
    for seg in &route.segments {
        if matches!(seg.covering.as_ref().map(|c| c.kind), Some(CoveringKind::CorrugatedLoom)) {
            continue;
        }
        let r = seg.sizing.bundle_od_mm * 0.5;
        let reach = r + 5.0;
        let samples = sample_segment_polyline(seg, 8.0);
        let mut reported_bodies: BTreeSet<&str> = BTreeSet::new();

        for &(pt, tang, arc_s) in &samples {
            if arc_s < 16.0 || arc_s > (seg.arc_length_mm - 16.0).max(0.0) {
                continue;
            }
            if clip_positions.iter().any(|&cp| cp.distance(pt) <= 26.0) {
                continue;
            }
            for &(name, body, bb) in &sheet_bodies {
                if reported_bodies.contains(name) {
                    continue;
                }
                if pt.x < bb.min.x - reach
                    || pt.x > bb.max.x + reach
                    || pt.y < bb.min.y - reach
                    || pt.y > bb.max.y + reach
                    || pt.z < bb.min.z - reach
                    || pt.z > bb.max.z + reach
                {
                    continue;
                }
                let Some((dist, fi)) = body.face_and_dist_at(pt, reach) else { continue };
                let Some(solidcraft_kernel::FaceSurface::Plane { point, normal, .. }) = solidcraft_kernel::face_surface(body, fi) else {
                    continue;
                };
                let Some(n) = unit_dir(Vec3::from(normal)) else { continue };
                // Only flag transverse plunges through a planar cutout (wire crossing normal to thin plate),
                // never cables resting cleanly parallel to a floor/wall surface.
                if tang.dot(n).abs() < 0.55 {
                    continue;
                }
                let sp = project_point_onto_plane(pt, point, n);
                // Inside a cutout opening: the plane projection `sp` has air (not solid), while the wire is
                // right beside the thin plate's cutout wall (`!body.contains(sp ± 6mm)`).
                let sp_is_cutout_air = !point_backed_by_body(body, sp, n);
                let is_thin_plate = !body.contains(sp + n * 6.5) && !body.contains(sp - n * 6.5);
                let edge_gap = (dist - r).max(0.0);
                if sp_is_cutout_air && is_thin_plate && edge_gap < 4.5 && (pt - sp).length() <= 6.0 {
                    reported_bodies.insert(name);
                    violations.push(EdgeProtectionViolation {
                        segment_id: seg.id.clone(),
                        sheet_body: name.to_string(),
                        clearance_mm: edge_gap,
                        point: [pt.x, pt.y, pt.z],
                        message: format!(
                            "segment `{}` plunges through thin sheet-metal cutout in `{name}` at [{:.1}, {:.1}, {:.1}] ({edge_gap:.1} mm from bare edge) with no protective grommet/edge-guard clip within 26 mm",
                            seg.id, pt.x, pt.y, pt.z
                        ),
                    });
                }
            }
        }
    }
    Ok(violations)
}

fn harness_check(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.check";
    let req: HarnessCheckParams = crate::schema::read(cmd, p)?;
    let clearance_mm = req.clearance_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(0.0);
    let check_clearance = req.check_clearance.unwrap_or(true);
    let check_clip_anchoring = req.check_clip_anchoring.unwrap_or(true);
    let check_floating_wires = req.check_floating_wires.unwrap_or(true);
    let check_edge_protection = req.check_edge_protection.unwrap_or(true);
    let max_wire_standoff_mm = req.max_wire_standoff_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(25.0);
    let max_floating_run_mm = req.max_floating_run_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(60.0);
    let clip_anchor_reach_mm = req.clip_anchor_reach_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(12.0);
    let min_hole_edge_margin_mm = req.min_hole_edge_margin_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(3.5);
    let max_unsupported_span_mm = req.max_unsupported_span_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(150.0);
    let min_emi_gap_mm = req.min_emi_gap_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(10.0);
    let min_wire_crossing_gap_mm = req.min_wire_crossing_gap_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(1.5);
    let min_clip_spacing_mm = req.min_clip_spacing_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(26.0);
    let keepouts: Vec<KeepoutZone> = req.keepout_zones.as_ref().map_or_else(Vec::new, |zs| zs.iter().map(keepout_param_to_zone).collect());
    let keep_inside_env: Option<KeepoutZone> = req.keep_inside_bounds.as_ref().map(keepout_param_to_zone);
    let opts = DrcOptions {
        check_bend_radius: req.check_bend_radius.unwrap_or(true),
        check_clip_fill: req.check_clip_fill.unwrap_or(true),
        check_strain_relief: req.check_strain_relief.unwrap_or(true),
        check_plating_parity: req.check_plating_parity.unwrap_or(true),
        check_mates: req.check_mates.unwrap_or(true),
        check_port_exit: req.check_port_exit.unwrap_or(true),
        check_unsupported_spans: req.check_unsupported_spans.unwrap_or(true),
        check_emi: req.check_emi.unwrap_or(true),
        check_completeness: req.check_completeness.unwrap_or(true),
        check_wire_crossings: req.check_wire_crossings.unwrap_or(true),
        check_clip_crowding: req.check_clip_crowding.unwrap_or(true),
        max_unsupported_span_mm,
        min_emi_gap_mm,
        min_wire_crossing_gap_mm,
        min_clip_spacing_mm,
        ..Default::default()
    };

    let nominal_routes: Vec<EvaluatedHarnessRoute> = find_route(s, cmd, req.harness.as_ref())?;
    let mut aggregate = DrcReport { ok: true, ..Default::default() };
    let mut poses_checked = 1_usize;

    // 1. Static nominal pose check.
    for route in &nominal_routes {
        let mut rep = run_drc(&route.segments, &route.nodes, &s.doc.harness_netlist, opts, None);
        if opts.check_bend_radius && !route.wires.is_empty() {
            rep.bend_violations.extend(check_individual_wire_bends(&route.wires, None));
        }
        if opts.check_completeness {
            let route_filter = s.doc.features.iter().find_map(|f| match &f.kind {
                FeatureKind::HarnessRoute { spec } if f.id == route.feature_id => spec.netlist_filter.as_deref(),
                _ => None,
            });
            rep.completeness_violations.extend(check_netlist_completeness(
                &route.routed_wires,
                &route.nodes,
                &s.doc.harness_netlist,
                route_filter,
            ));
        }
        if !keepouts.is_empty() || keep_inside_env.is_some() {
            rep.keepout_violations.extend(check_keepouts_and_envelope(&route.segments, &keepouts, keep_inside_env.as_ref()));
        }
        if check_clearance {
            rep.clearance_hits.extend(check_route_clearance(s, route, clearance_mm, None)?);
        }
        if opts.check_port_exit {
            rep.port_exit_violations.extend(check_port_unplug_clearance(s, route, None)?);
            rep.port_exit_violations.extend(check_port_direction_and_access(s, route, None)?);
        }
        if check_clip_anchoring {
            let (anchor_v, holes) = check_clip_anchoring_and_holes(s, route, clip_anchor_reach_mm, min_hole_edge_margin_mm)?;
            rep.clip_anchor_violations.extend(anchor_v);
            rep.clip_anchor_violations.extend(check_floating_breakouts(s, route)?);
            rep.mounting_holes.extend(holes);
        }
        if check_floating_wires {
            rep.floating_wire_violations.extend(check_floating_wire_spans(s, route, max_wire_standoff_mm, max_floating_run_mm)?);
        }
        if check_edge_protection {
            rep.edge_protection_violations.extend(check_sheet_edge_protection(s, route)?);
        }
        if opts.check_clip_crowding {
            let ws = s.world_state()?;
            let mut seen_tags: BTreeSet<String> = BTreeSet::new();
            let mut clip_refs: Vec<ClipPlacementRef> = Vec::new();
            for seg in &route.segments {
                for cs in &seg.clip_stations {
                    if seen_tags.insert(cs.tag.clone())
                        && let Some(ec) = ws.harness_clips.values().find(|c| c.tag == cs.tag)
                    {
                        let hole = rep.mounting_holes.iter().find(|h| h.clip_tag == cs.tag);
                        clip_refs.push(ClipPlacementRef {
                            tag: ec.tag.clone(),
                            origin: ec.world_origin,
                            normal: hole.map(|h| Vec3::new(h.surface_normal[0], h.surface_normal[1], h.surface_normal[2])),
                            frame_body: hole.map(|h| h.frame_body.clone()),
                        });
                    }
                }
            }
            for node in route.nodes.values() {
                if let ResolvedNodeKind::Clip { tag, .. } = &node.kind
                    && seen_tags.insert(tag.clone())
                    && let Some(ec) = ws.harness_clips.values().find(|c| c.tag == *tag)
                {
                    let hole = rep.mounting_holes.iter().find(|h| h.clip_tag == *tag);
                    clip_refs.push(ClipPlacementRef {
                        tag: ec.tag.clone(),
                        origin: ec.world_origin,
                        normal: hole.map(|h| Vec3::new(h.surface_normal[0], h.surface_normal[1], h.surface_normal[2])),
                        frame_body: hole.map(|h| h.frame_body.clone()),
                    });
                }
            }
            rep.clip_crowding_violations.extend(check_clip_crowding(&clip_refs, opts.min_clip_spacing_mm));
        }
        rep.recompute_ok();
        aggregate.extend(rep);
    }

    // 2. Kinematic joint-sweep checks on `Session::scratch()` across every requested joint stroke.
    if let Some(sweeps) = &req.sweep_joints {
        for sw in sweeps {
            if !sw.from.is_finite() || !sw.to.is_finite() || !sw.step.is_finite() || sw.step <= 0.0 {
                return Err(bad(cmd, "`sweep_joints` entries require finite `from`, `to`, and `step > 0`"));
            }
            let dir = if sw.to >= sw.from { 1.0 } else { -1.0 };
            let span = (sw.to - sw.from).abs();
            let steps = ((span / sw.step).ceil() as usize).min(MAX_SWEEP_STEPS);
            let joint_label = sw.joint.as_str().map(str::to_string).unwrap_or_else(|| sw.joint.to_string());

            for k in 0..=steps {
                let x = if k == steps { sw.to } else { sw.from + dir * (k as f64) * sw.step };
                let pose_label = format!("{joint_label}={x:.2}");
                let mut scratch = s.scratch();
                scratch.doc_mut().assembly.contact_enabled = false;
                let r = scratch.execute("joint.drive", &json!({"joint": sw.joint, "value": x, "quiet": true}))?;
                if r.get("held").and_then(Value::as_array).is_some_and(|h| !h.is_empty()) {
                    return Err(bad(cmd, format!("joint `{joint_label}` could not be driven to {x}")));
                }
                // Re-evaluate document so ports, clips, and routed splines deform to the driven occurrence pose!
                scratch.refresh();
                poses_checked += 1;

                let posed_routes: Vec<EvaluatedHarnessRoute> = find_route(&scratch, cmd, req.harness.as_ref())?;
                for (nom, posed) in nominal_routes.iter().zip(posed_routes.iter()) {
                    let mut pose_opts = opts;
                    // Static checks (strain relief, plating, static spans) already checked on nominal; avoid duplicate clutter.
                    pose_opts.check_strain_relief = false;
                    pose_opts.check_plating_parity = false;
                    pose_opts.check_unsupported_spans = false;
                    let mut rep = run_drc(&posed.segments, &posed.nodes, &scratch.doc.harness_netlist, pose_opts, Some(&pose_label));
                    if pose_opts.check_bend_radius && !posed.wires.is_empty() {
                        rep.bend_violations.extend(check_individual_wire_bends(&posed.wires, Some(&pose_label)));
                    }
                    rep.over_stretch_violations.extend(check_dynamic_overstretch(&nom.segments, &posed.segments, &pose_label));
                    if check_clearance {
                        rep.clearance_hits.extend(check_route_clearance(&mut scratch, posed, clearance_mm, Some(&pose_label))?);
                    }
                    if opts.check_port_exit {
                        rep.port_exit_violations.extend(check_port_unplug_clearance(&mut scratch, posed, Some(&pose_label))?);
                    }
                    rep.recompute_ok();
                    aggregate.extend(rep);
                }
            }
        }
    }

    let to_vals = |items: Vec<Value>| items;
    let res = HarnessCheckResult {
        ok: aggregate.ok,
        poses_checked,
        bend_violations: to_vals(aggregate.bend_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        clip_fill_violations: to_vals(aggregate.clip_fill_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        dynamic_strain_violations: to_vals(aggregate.dynamic_strain_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        plating_mismatches: to_vals(aggregate.plating_mismatches.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        mate_violations: to_vals(aggregate.mate_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        over_stretch_violations: to_vals(aggregate.over_stretch_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        clearance_hits: to_vals(aggregate.clearance_hits.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        port_exit_violations: to_vals(aggregate.port_exit_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        unsupported_span_violations: to_vals(
            aggregate.unsupported_span_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        ),
        clip_anchor_violations: to_vals(aggregate.clip_anchor_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        floating_wire_violations: to_vals(aggregate.floating_wire_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        keepout_violations: to_vals(aggregate.keepout_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        edge_protection_violations: to_vals(
            aggregate.edge_protection_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        ),
        emi_violations: to_vals(aggregate.emi_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        completeness_violations: to_vals(aggregate.completeness_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        wire_crossing_violations: to_vals(aggregate.wire_crossing_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        clip_crowding_violations: to_vals(aggregate.clip_crowding_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        mounting_holes: to_vals(aggregate.mounting_holes.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// BOM & Factory From-To CSV Export (`harness.bom`)
// ============================================================================

fn harness_bom(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.bom";
    let req: HarnessBomParams = crate::schema::read(cmd, p)?;
    let round_inc = req.round_up_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(5.0);
    let routes = find_route(s, cmd, req.harness.as_ref())?;
    let route = &routes[0];
    let bom = build_bom_for_route(s, route, round_inc, None);

    let out_path = if let Some(ref path) = req.path {
        if path.trim().is_empty() || path.len() > MAX_PATH_BYTES {
            return Err(bad(cmd, "`path` must be a valid .csv or .json file path"));
        }
        solidcraft_io::vfs::check(path).map_err(|e| EngineError::Other(e.to_string()))?;
        let ext = Path::new(path).extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        let bytes = match ext.as_str() {
            "csv" => format_from_to_csv(&bom).into_bytes(),
            "json" => serde_json::to_vec_pretty(&bom).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))?,
            _ => return Err(bad(cmd, "`path` must end in .csv or .json")),
        };
        solidcraft_io::write_atomic(Path::new(path), &bytes, false).map_err(|e| EngineError::Other(e.to_string()))?;
        Some(path.clone())
    } else {
        None
    };

    let res = HarnessBomResult {
        harness_name: bom.harness_name,
        wires: bom.wires.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        wire_spools: bom.wire_spools.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        connectors: bom.connectors.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        coverings: bom.coverings.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        total_copper_mass_g: bom.total_copper_mass_g,
        total_harness_mass_g: bom.total_harness_mass_g,
        path: out_path,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// 1:1 2D Nailboard Export (`harness.nailboard.export`)
// ============================================================================

fn nailboard_export(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.nailboard.export";
    let req: HarnessNailboardExportParams = crate::schema::read(cmd, p)?;
    if req.path.trim().is_empty() || req.path.len() > MAX_PATH_BYTES {
        return Err(bad(cmd, "`path` must be a valid .svg, .dxf, .pdf, or .png file path"));
    }
    let ext = Path::new(&req.path).extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if !matches!(ext.as_str(), "svg" | "dxf" | "pdf" | "png") {
        return Err(bad(cmd, "`path` must end in .svg, .dxf, .pdf, or .png"));
    }
    solidcraft_io::vfs::check(&req.path).map_err(|e| EngineError::Other(e.to_string()))?;

    let scale = req.scale.filter(|x| x.is_finite() && *x > 0.05 && *x <= 10.0).unwrap_or(1.0);
    let sheet_preset = match req.sheet_size.as_deref() {
        None => SheetPreset::Auto,
        Some(raw) => SheetPreset::parse(raw).ok_or_else(|| bad(cmd, format!("unknown `sheet_size` `{raw}` (auto|A3|A2|A1|A0)")))?,
    };
    let fold_to_sheet = req.fold_to_sheet.unwrap_or(false);
    let dpi = f64::from(req.dpi.unwrap_or(150).clamp(25, 600));

    let routes = find_route(s, cmd, Some(&req.harness))?;
    let route = &routes[0];
    let round_up = req.round_up_mm.filter(|x| x.is_finite() && *x > 0.0).unwrap_or(10.0);
    let bom = build_bom_for_route(s, route, round_up, None);

    let mut mpns = BTreeMap::new();
    for (k, c) in &s.doc.harness_netlist.connectors {
        if !c.meta.mpn.is_empty() {
            mpns.insert(k.clone(), c.meta.mpn.clone());
        }
    }
    for pt in s.model.state().harness_ports.values() {
        if !pt.meta.mpn.is_empty() {
            mpns.entry(pt.refdes.clone()).or_insert_with(|| pt.meta.mpn.clone());
        }
    }

    let flat_opts =
        NailboardOptions { max_width_mm: sheet_preset.dimensions_mm().map(|(w, _)| (w - 60.0) / scale), fold_to_sheet, ..Default::default() };
    let flat = flatten_harness(&route.name, &route.segments, &route.nodes, &mpns, flat_opts).map_err(|e| bad(cmd, e.to_string()))?;

    let scene_opts = NailboardSceneOptions {
        scale,
        sheet_size: sheet_preset,
        include_wire_table: req.include_wire_table.unwrap_or(true),
        include_pinout_tables: req.include_pinout_tables.unwrap_or(true),
        include_shop_notes: req.include_shop_notes.unwrap_or(true),
    };

    let text_style = TextStyle::default();
    let mut shaper = |text: &str, at: Vec2, height: f64, angle: f64| {
        solidcraft_sketch::paper_text(text, None, "en", at, height, angle, &text_style).ok().flatten()
    };

    let scene = build_nailboard_scene(&flat, &bom, &s.doc.harness_netlist.metadata, scene_opts, &mut shaper).map_err(|e| bad(cmd, e.to_string()))?;
    let sheet_mm = [scene.size_mm.x, scene.size_mm.y];
    let prepared = scene.prepare().map_err(|e| bad(cmd, e.to_string()))?;

    let bytes: Vec<u8> = match ext.as_str() {
        "svg" => paper_svg(&prepared, &NoPictures, dpi).map_err(|e| bad(cmd, e.to_string()))?.0,
        "dxf" => paper_dxf(&prepared, &|_| 0.45).map_err(|e| bad(cmd, e.to_string()))?.0.into_bytes(),
        "pdf" => {
            let pdf_opts = PdfOptions {
                title: Some(format!("Nailboard - {}", route.name)),
                output_time: None,
                layers: true,
                actual_size: true,
                text: Default::default(),
            };
            paper_pdf(&prepared, &pdf_opts).map_err(|e| bad(cmd, e.to_string()))?.0
        }
        "png" => {
            let mut buf = Vec::new();
            let png_opts = PngOptions { dpi, colour: PngColour::Rgb };
            paper_png(&prepared, png_opts, &NoPictures, &mut buf).map_err(|e| bad(cmd, e.to_string()))?;
            buf
        }
        _ => return Err(bad(cmd, "unsupported nailboard format")),
    };

    let byte_len = bytes.len();
    solidcraft_io::write_atomic(Path::new(&req.path), &bytes, false).map_err(|e| EngineError::Other(e.to_string()))?;

    let res = HarnessNailboardExportResult {
        path: req.path,
        format: ext,
        sheet_mm,
        scale,
        branch_count: flat.segments.len(),
        folded: flat.folded,
        collisions_resolved: flat.collisions_resolved,
        bytes: byte_len,
    };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Naive Builder's Step-by-Step Build & Robot Install Guide (`harness.guide.export`)
// ============================================================================

fn guide_export(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.guide.export";
    let req: HarnessGuideExportParams = crate::schema::read(cmd, p)?;
    if req.path.trim().is_empty() || req.path.len() > MAX_PATH_BYTES {
        return Err(bad(cmd, "`path` must be a valid .md or .html file path"));
    }
    let ext = Path::new(&req.path).extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if !matches!(ext.as_str(), "md" | "html") {
        return Err(bad(cmd, "`path` must end in .md or .html"));
    }
    solidcraft_io::vfs::check(&req.path).map_err(|e| EngineError::Other(e.to_string()))?;

    let round_inc = req.round_up_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(5.0);
    let routes = find_route(s, cmd, Some(&req.harness))?;
    let route = &routes[0];
    let bom = build_bom_for_route(s, route, round_inc, None);

    let flat = flatten_harness(&route.name, &route.segments, &route.nodes, &BTreeMap::new(), NailboardOptions::default()).ok();
    let (_, mounting_holes) = check_clip_anchoring_and_holes(s, route, 12.0, 3.5).unwrap_or_default();
    let ctx = BuildGuideContext {
        nailboard_file: req.nailboard_file,
        moving_joints: req.moving_joints.unwrap_or_default(),
        extra_notes: req.extra_notes.unwrap_or_default(),
        mounting_holes,
    };

    let content = match ext.as_str() {
        "md" => generate_build_guide_markdown(
            &route.name,
            &s.doc.harness_netlist.metadata,
            &s.doc.harness_netlist,
            &bom,
            &route.segments,
            flat.as_ref(),
            &ctx,
        ),
        "html" => generate_build_guide_html(
            &route.name,
            &s.doc.harness_netlist.metadata,
            &s.doc.harness_netlist,
            &bom,
            &route.segments,
            flat.as_ref(),
            &ctx,
        ),
        _ => return Err(bad(cmd, "unsupported guide format")),
    };

    let byte_len = content.len();
    solidcraft_io::write_atomic(Path::new(&req.path), content.as_bytes(), false).map_err(|e| EngineError::Other(e.to_string()))?;

    let res =
        HarnessGuideExportResult { path: req.path, format: ext, wire_count: bom.wires.len(), connector_count: bom.connectors.len(), bytes: byte_len };
    serde_json::to_value(res).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Standard & Custom Connector Library (`harness.library.{list, load}`)
// ============================================================================

fn library_list(_s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.library.list";
    let req: HarnessLibraryListParams = crate::schema::read(cmd, p)?;
    let filter_low = req.filter.as_deref().map(str::trim).filter(|s| !s.is_empty()).map(str::to_ascii_lowercase);

    let connectors: Vec<Value> = all_connectors()
        .into_iter()
        .filter(|entry| {
            filter_low.as_ref().is_none_or(|f| entry.id.to_ascii_lowercase().contains(f) || entry.family.to_ascii_lowercase().contains(f))
        })
        .filter_map(|entry| serde_json::to_value(entry).ok())
        .collect();

    let part_ports = if let Some(ref path) = req.part_ports_path {
        if path.trim().is_empty() || path.len() > MAX_PATH_BYTES {
            return Err(bad(cmd, "`part_ports_path` must be a valid JSON file path"));
        }
        solidcraft_io::vfs::check(path).map_err(|e| EngineError::Other(e.to_string()))?;
        let text = solidcraft_io::vfs::read_to_string(path, MAX_WIREVIZ_BYTES).map_err(|e| bad(cmd, format!("reading `{path}`: {e}")))?;
        let parsed: Value = serde_json::from_str(&text).map_err(|e| bad(cmd, format!("parsing `{path}` as JSON: {e}")))?;
        Some(parsed)
    } else {
        None
    };

    serde_json::to_value(HarnessLibraryListResult { connectors, part_ports }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

fn library_load(_s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.library.load";
    let req: HarnessLibraryLoadParams = crate::schema::read(cmd, p)?;
    let mut specs: Vec<CustomConnectorSpec> = Vec::new();

    if let Some(ref path) = req.path {
        if path.trim().is_empty() || path.len() > MAX_PATH_BYTES {
            return Err(bad(cmd, "`path` must be a valid JSON file path"));
        }
        solidcraft_io::vfs::check(path).map_err(|e| EngineError::Other(e.to_string()))?;
        let text = solidcraft_io::vfs::read_to_string(path, MAX_WIREVIZ_BYTES).map_err(|e| bad(cmd, format!("reading `{path}`: {e}")))?;
        let parsed: Value = serde_json::from_str(&text).map_err(|e| bad(cmd, format!("parsing `{path}` as JSON: {e}")))?;
        let arr = if let Some(a) = parsed.as_array() {
            a.clone()
        } else if let Some(a) = parsed.get("connectors").and_then(Value::as_array) {
            a.clone()
        } else {
            return Err(bad(cmd, format!("`{path}` must contain a JSON array or `{{\"connectors\": [...]}}`")));
        };
        for item in arr {
            let spec: CustomConnectorSpec = serde_json::from_value(item).map_err(|e| bad(cmd, format!("invalid connector spec in `{path}`: {e}")))?;
            specs.push(spec);
        }
    }
    if let Some(inline) = req.connectors {
        for item in inline {
            let spec: CustomConnectorSpec = serde_json::from_value(item).map_err(|e| bad(cmd, format!("invalid inline connector spec: {e}")))?;
            specs.push(spec);
        }
    }
    if specs.is_empty() && req.replace != Some(true) {
        return Err(bad(cmd, "supply `path` and/or `connectors` (or set `replace: true` to clear custom connectors)"));
    }

    let (loaded, total_custom, ids) = register_custom_connectors(specs, req.replace.unwrap_or(false))
        .map_err(|e| bad(cmd, e.to_string()))?;
    let total_connectors = all_connectors().len();
    serde_json::to_value(HarnessLibraryLoadResult { loaded, total_custom, total_connectors, ids })
        .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Deterministic Route Relaxation & Ring-Lug Auto-Clocking (`harness.route.relax`)
// ============================================================================

fn evaluate_route_bend_score(s: &mut Session, fid: u64) -> Result<(usize, usize, f64, Vec<solidcraft_feature_harness::drc::BendViolation>)> {
    let ws = s.world_state()?;
    let route = ws.harness_routes.get(&fid).ok_or_else(|| bad("harness.route.relax", "harness route did not evaluate"))?;
    let opts = DrcOptions {
        check_bend_radius: true,
        check_clip_fill: false,
        check_strain_relief: false,
        check_plating_parity: false,
        check_mates: false,
        check_port_exit: false,
        check_unsupported_spans: false,
        check_emi: false,
        ..DrcOptions::default()
    };
    let rep = run_drc(&route.segments, &route.nodes, &s.doc.harness_netlist, opts, None);
    let wire_bends = check_individual_wire_bends(&route.wires, None);
    let seg_cnt = rep.bend_violations.len();
    let wire_cnt = wire_bends.len();
    let mut all = rep.bend_violations;
    all.extend(wire_bends);
    let worst_margin = all.iter().map(|v| v.actual_radius_mm - v.required_radius_mm).fold(0.0_f64, f64::min);
    Ok((seg_cnt, wire_cnt, worst_margin, all))
}

fn route_relax(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.route.relax";
    let req: HarnessRouteRelaxParams = crate::schema::read(cmd, p)?;
    let fid = find_route_feature_id(s, cmd, &req.harness)?;
    let apply = req.apply.unwrap_or(true);
    let auto_clock = req.auto_clock_lugs.unwrap_or(true);
    let relax_nodes = req.relax_nodes.unwrap_or(true);
    let max_iters = req.max_iterations.unwrap_or(8).clamp(1, 25);
    let max_shift = req.max_node_shift_mm.filter(|x| x.is_finite()).unwrap_or(18.0).clamp(0.0, 80.0);
    let clearance_mm = req.clearance_mm.filter(|x| x.is_finite()).unwrap_or(2.0).clamp(0.0, 20.0);

    // Snapshot original route + all port specs so `apply: false` cleanly restores exact document state.
    let orig_route_spec = s
        .doc
        .features
        .iter()
        .find(|f| f.id == fid)
        .and_then(|f| match &f.kind {
            FeatureKind::HarnessRoute { spec } => Some(spec.clone()),
            _ => None,
        })
        .ok_or_else(|| bad(cmd, "harness route feature not found"))?;
    let harness_name = orig_route_spec.name.clone();
    let orig_ports: Vec<(u64, Box<HarnessPortSpec>)> = s
        .doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::HarnessPort { spec } => Some((f.id, spec.clone())),
            _ => None,
        })
        .collect();

    // Snapshot original branch node & waypoint coordinates so total displacement stays bounded by `max_shift`.
    let mut orig_node_pos: BTreeMap<String, Vec3> = BTreeMap::new();
    let mut orig_seg_wps: BTreeMap<String, Vec<Vec3>> = BTreeMap::new();
    {
        let ws = s.world_state()?;
        let route = ws.harness_routes.get(&fid).ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;
        for (nid, node) in &route.nodes {
            orig_node_pos.insert(nid.clone(), node.position);
        }
        for seg in &orig_route_spec.segments {
            let pts: Vec<Vec3> = seg
                .waypoints
                .iter()
                .filter_map(|wp| match wp {
                    RoutePoint::Position { pos } => Some(pos.0),
                    RoutePoint::Geo { .. } => None,
                })
                .collect();
            orig_seg_wps.insert(seg.id.clone(), pts);
        }
    }

    // Collect non-harness solid bodies for fast B-Rep obstacle checks while shifting waypoints/branches.
    let static_solids: Vec<(solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = {
        let ws = s.world_state()?;
        let mut harness_bodies: BTreeSet<&str> = BTreeSet::new();
        for r in ws.harness_routes.values() {
            for b in &r.bodies {
                harness_bodies.insert(b.as_str());
            }
        }
        ws.bodies
            .iter()
            .filter(|mb| !harness_bodies.contains(mb.name.as_str()) && !mb.body.is_mesh())
            .filter_map(|mb| {
                let bb = mb.body.exact_bounds().ok()?;
                if bb.min.is_finite() && bb.max.is_finite() && !bb.is_empty() { Some((mb.body.clone(), bb)) } else { None }
            })
            .collect()
    };
    let point_is_clear = |q: Vec3, req_clr: f64| -> bool {
        for (body, bb) in &static_solids {
            if q.x < bb.min.x - req_clr
                || q.x > bb.max.x + req_clr
                || q.y < bb.min.y - req_clr
                || q.y > bb.max.y + req_clr
                || q.z < bb.min.z - req_clr
                || q.z > bb.max.z + req_clr
            {
                continue;
            }
            if body.contains(q) {
                return false;
            }
            if req_clr > 0.0 && body.face_and_dist_at(q, req_clr).is_some() {
                return false;
            }
        }
        true
    };

    let (bends_before, wire_bends_before, mut cur_worst_margin, _) = evaluate_route_bend_score(s, fid)?;
    let mut cur_seg_bends = bends_before;
    let mut cur_wire_bends = wire_bends_before;
    let mut lugs_clocked: Vec<Value> = Vec::new();
    let mut nodes_adjusted_map: BTreeMap<String, (Vec3, Vec3, bool)> = BTreeMap::new();
    let mut waypoints_adjusted_map: BTreeMap<String, (usize, usize)> = BTreeMap::new();

    // Phase 1: Auto-Clock TangentToPad (RingLug) ports perpendicular to `pad_normal` toward their first branch/clip.
    if auto_clock {
        let lug_candidates: Vec<(String, Vec3, Vec3, Vec3)> = {
            let ws = s.world_state()?;
            let route = ws.harness_routes.get(&fid).ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;
            let mut out = Vec::new();
            for node in route.nodes.values() {
                let ResolvedNodeKind::Port { refdes, exit_dir, connector_id, pad_normal, .. } = &node.kind else { continue };
                let meta = ws
                    .harness_ports
                    .values()
                    .find(|p| p.refdes == *refdes)
                    .map(|p| p.meta.clone())
                    .or_else(|| s.doc.harness_netlist.connectors.get(refdes).map(|c| c.meta.clone()))
                    .unwrap_or_default();
                let is_ring = connector_id
                    .as_deref()
                    .and_then(resolve_connector)
                    .map_or_else(|| is_ring_lug_connector(&meta), |e| e.exit_mode == PortExitMode::TangentToPad);
                if !is_ring {
                    continue;
                }
                let Some(cur_dir) = unit_dir(*exit_dir) else { continue };
                let pn = pad_normal
                    .and_then(unit_dir)
                    .or_else(|| ring_lug_expected_stud_axis(&meta))
                    .unwrap_or(Vec3::Z);
                // Compute average vector toward the first clip/waypoint/opposite node on incident segments.
                let mut target_sum = Vec3::ZERO;
                let mut count = 0_usize;
                for seg in &route.segments {
                    let target_pt = if seg.from_node == node.id {
                        seg.clip_stations
                            .first()
                            .and_then(|cs| ws.harness_clips.values().find(|c| c.tag == cs.tag).map(|c| c.world_origin))
                            .or_else(|| route.nodes.get(&seg.to_node).map(|n| n.position))
                    } else if seg.to_node == node.id {
                        seg.clip_stations
                            .last()
                            .and_then(|cs| ws.harness_clips.values().find(|c| c.tag == cs.tag).map(|c| c.world_origin))
                            .or_else(|| route.nodes.get(&seg.from_node).map(|n| n.position))
                    } else {
                        None
                    };
                    if let Some(tp) = target_pt {
                        target_sum = target_sum + (tp - node.position);
                        count += 1;
                    }
                }
                if count == 0 {
                    continue;
                }
                let avg_vec = target_sum * (1.0 / (count as f64));
                let proj = avg_vec - pn * avg_vec.dot(pn);
                let Some(cand_dir) = proj.normalized() else { continue };
                let ang_deg = cur_dir.dot(cand_dir).clamp(-1.0, 1.0).acos().to_degrees();
                if ang_deg > 5.0 {
                    // Reject directions that shoot directly into a solid wall outside the lug eye (10..18 mm).
                    let clear_exit = [10.0_f64, 15.0, 20.0].iter().all(|&d| point_is_clear(node.position + cand_dir * d, 0.25));
                    if clear_exit {
                        out.push((refdes.clone(), cur_dir, cand_dir, pn));
                    }
                }
            }
            out
        };

        for (refdes, old_dir, new_dir, pn) in lug_candidates {
            let Some(pfid) = s.doc.features.iter().find_map(|f| match &f.kind {
                FeatureKind::HarnessPort { spec } if spec.refdes == refdes => Some(f.id),
                _ => None,
            }) else {
                continue;
            };
            let prev_port = s.doc.features.iter().find(|f| f.id == pfid).and_then(|f| match &f.kind {
                FeatureKind::HarnessPort { spec } => Some(spec.clone()),
                _ => None,
            });
            let Some(prev_spec) = prev_port else { continue };
            let was_non_tangent = old_dir.dot(pn).abs() > 0.174;
            let ang_deg = old_dir.dot(new_dir).clamp(-1.0, 1.0).acos().to_degrees();
            let new_dir_spec = parse_dir_val(cmd, "exit_dir", &json!([new_dir.x, new_dir.y, new_dir.z]))?;
            if let Some(feat) = s.doc_mut().feature_mut(pfid)
                && let FeatureKind::HarnessPort { spec } = &mut feat.kind
            {
                spec.exit_dir = Some(new_dir_spec);
                spec.flip_exit = false;
            }
            s.refresh();
            let Ok((sb, wb, margin, _)) = evaluate_route_bend_score(s, fid) else {
                if let Some(feat) = s.doc_mut().feature_mut(pfid)
                    && let FeatureKind::HarnessPort { spec } = &mut feat.kind
                {
                    *spec = prev_spec;
                }
                s.refresh();
                continue;
            };
            let improved = was_non_tangent
                || (sb + wb < cur_seg_bends + cur_wire_bends)
                || (sb + wb == cur_seg_bends + cur_wire_bends && margin > cur_worst_margin + 0.25)
                || (ang_deg >= 15.0 && sb + wb <= cur_seg_bends + cur_wire_bends && margin >= cur_worst_margin - 0.5);
            if improved {
                cur_seg_bends = sb;
                cur_wire_bends = wb;
                cur_worst_margin = margin;
                lugs_clocked.push(json!({
                    "refdes": refdes,
                    "old_exit_dir": [old_dir.x, old_dir.y, old_dir.z],
                    "new_exit_dir": [new_dir.x, new_dir.y, new_dir.z],
                    "angle_change_deg": (ang_deg * 10.0).round() / 10.0,
                }));
            } else {
                if let Some(feat) = s.doc_mut().feature_mut(pfid)
                    && let FeatureKind::HarnessPort { spec } = &mut feat.kind
                {
                    *spec = prev_spec;
                }
                s.refresh();
            }
        }
    }

    // Phase 2: Iterative greedy bend-violation relaxation (waypoints + branch tangents + branch node pull-back).
    let mut iterations = 0_usize;
    if relax_nodes {
        for iter_idx in 1..=max_iters {
            if cur_seg_bends + cur_wire_bends == 0 {
                break;
            }
            iterations = iter_idx;
            let mut made_progress = false;

            let (_, _, _, viols) = evaluate_route_bend_score(s, fid)?;
            let bad_seg_ids: BTreeSet<String> = viols.iter().map(|v| v.segment_id.clone()).collect();
            if bad_seg_ids.is_empty() {
                break;
            }

            // 2a. Waypoint de-kinking (prune waypoints crowding a port stub + Laplacian pull toward chord).
            let wp_candidates: Vec<(String, Vec<Vec3>)> = {
                let ws = s.world_state()?;
                let route = ws.harness_routes.get(&fid).ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;
                let cur_spec = s.doc.features.iter().find(|f| f.id == fid).and_then(|f| match &f.kind {
                    FeatureKind::HarnessRoute { spec } => Some(spec.clone()),
                    _ => None,
                });
                let Some(spec) = cur_spec else { break };
                let mut out = Vec::new();
                for seg_spec in &spec.segments {
                    if !bad_seg_ids.contains(&seg_spec.id) || seg_spec.waypoints.is_empty() {
                        continue;
                    }
                    let Some(from_n) = route.nodes.get(&seg_spec.from) else { continue };
                    let Some(to_n) = route.nodes.get(&seg_spec.to) else { continue };
                    let from_stub = match &from_n.kind {
                        ResolvedNodeKind::Port { stub_length_mm, .. } => *stub_length_mm,
                        _ => 0.0,
                    };
                    let to_stub = match &to_n.kind {
                        ResolvedNodeKind::Port { stub_length_mm, .. } => *stub_length_mm,
                        _ => 0.0,
                    };
                    let mut pts: Vec<Vec3> = seg_spec
                        .waypoints
                        .iter()
                        .filter_map(|w| match w {
                            RoutePoint::Position { pos } => Some(pos.0),
                            RoutePoint::Geo { .. } => None,
                        })
                        .collect();
                    if pts.len() != seg_spec.waypoints.len() {
                        continue;
                    }
                    // Drop waypoints sitting dangerously close to a port exit stub.
                    pts.retain(|p| {
                        let ok_from = from_stub <= 0.1 || p.distance(from_n.position) > (from_stub * 1.25).max(12.0);
                        let ok_to = to_stub <= 0.1 || p.distance(to_n.position) > (to_stub * 1.25).max(12.0);
                        ok_from && ok_to
                    });
                    // Apply one Laplacian relaxation step toward neighbors (clamped to `max_shift`).
                    let orig_wps = orig_seg_wps.get(&seg_spec.id);
                    // Candidate 1: drop waypoints crowding a port stub + Laplacian smooth remaining waypoints.
                    let mut relaxed = pts.clone();
                    for i in 0..pts.len() {
                        let prev = if i == 0 { from_n.position } else { pts[i - 1] };
                        let next = if i + 1 == pts.len() { to_n.position } else { pts[i + 1] };
                        let mut cand = pts[i] * 0.55 + prev * 0.225 + next * 0.225;
                        if let Some(orig) = orig_wps.and_then(|v| v.get(i)).copied() {
                            let delta = cand - orig;
                            let dlen = delta.length();
                            if dlen > max_shift && dlen > 1e-6 {
                                cand = orig + delta * (max_shift / dlen);
                            }
                        }
                        if point_is_clear(cand, clearance_mm) {
                            relaxed[i] = cand;
                        }
                    }
                    out.push((seg_spec.id.clone(), relaxed));
                    // Candidate 2: if a kinked waypoint can be pruned while keeping the chord clear of solids, test pruning it too!
                    for drop_idx in 0..pts.len() {
                        let prev = if drop_idx == 0 { from_n.position } else { pts[drop_idx - 1] };
                        let next = if drop_idx + 1 == pts.len() { to_n.position } else { pts[drop_idx + 1] };
                        let chord_clear = [0.2_f64, 0.4, 0.6, 0.8]
                            .iter()
                            .all(|&t| point_is_clear(prev + (next - prev) * t, clearance_mm));
                        if chord_clear {
                            let mut pruned = pts.clone();
                            pruned.remove(drop_idx);
                            out.push((seg_spec.id.clone(), pruned));
                        }
                    }
                }
                out
            };

            for (seg_id, new_wps) in wp_candidates {
                let prev_spec = s.doc.features.iter().find(|f| f.id == fid).and_then(|f| match &f.kind {
                    FeatureKind::HarnessRoute { spec } => Some(spec.clone()),
                    _ => None,
                });
                let Some(prev_spec) = prev_spec else { continue };
                let prev_len = prev_spec.segments.iter().find(|sg| sg.id == seg_id).map_or(0, |sg| sg.waypoints.len());
                if let Some(feat) = s.doc_mut().feature_mut(fid)
                    && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    && let Some(sg) = spec.segments.iter_mut().find(|sg| sg.id == seg_id)
                {
                    sg.waypoints = new_wps.iter().map(|&p| RoutePoint::Position { pos: Position(p) }).collect();
                }
                s.refresh();
                let Ok((sb, wb, margin, _)) = evaluate_route_bend_score(s, fid) else {
                    if let Some(feat) = s.doc_mut().feature_mut(fid)
                        && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    {
                        *spec = prev_spec;
                    }
                    s.refresh();
                    continue;
                };
                if (sb + wb < cur_seg_bends + cur_wire_bends) || (sb + wb == cur_seg_bends + cur_wire_bends && margin > cur_worst_margin + 0.15) {
                    cur_seg_bends = sb;
                    cur_wire_bends = wb;
                    cur_worst_margin = margin;
                    let orig_len = orig_seg_wps.get(&seg_id).map_or(prev_len, Vec::len);
                    waypoints_adjusted_map.insert(seg_id, (orig_len, new_wps.len()));
                    made_progress = true;
                } else {
                    if let Some(feat) = s.doc_mut().feature_mut(fid)
                        && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    {
                        *spec = prev_spec;
                    }
                    s.refresh();
                }
            }

            if cur_seg_bends + cur_wire_bends == 0 {
                break;
            }

            // 2b. Branch node tangent alignment & gentle pull-back along violating port exit rays.
            let branch_moves: Vec<(String, Vec3, Option<Vec3>)> = {
                let ws = s.world_state()?;
                let route = ws.harness_routes.get(&fid).ok_or_else(|| bad(cmd, "harness route did not evaluate"))?;
                let cur_spec = s.doc.features.iter().find(|f| f.id == fid).and_then(|f| match &f.kind {
                    FeatureKind::HarnessRoute { spec } => Some(spec.clone()),
                    _ => None,
                });
                let Some(spec) = cur_spec else { break };
                let mut out = Vec::new();
                for n_spec in &spec.nodes {
                    if !matches!(n_spec.kind, RouteNodeKind::Branch { .. }) {
                        continue;
                    }
                    let incident: Vec<&solidcraft_feature_harness::spline_graph::EvaluatedSegment> =
                        route.segments.iter().filter(|sg| sg.from_node == n_spec.id || sg.to_node == n_spec.id).collect();
                    if !incident.iter().any(|sg| bad_seg_ids.contains(&sg.id)) {
                        continue;
                    }
                    let Some(cur_node) = route.nodes.get(&n_spec.id) else { continue };
                    let Some(orig_pos) = orig_node_pos.get(&n_spec.id).copied() else { continue };

                    // Compute smooth tangent & gentle pull-back away from tight violating port exits.
                    let mut shift = Vec3::ZERO;
                    let mut tan_acc = Vec3::ZERO;
                    for sg in &incident {
                        let is_bad = bad_seg_ids.contains(&sg.id);
                        let other_id = if sg.from_node == n_spec.id { &sg.to_node } else { &sg.from_node };
                        let Some(other) = route.nodes.get(other_id) else { continue };
                        let chord = other.position - cur_node.position;
                        if let Some(cu) = chord.normalized() {
                            let w = if is_bad { 2.0 } else { 1.0 };
                            if sg.to_node == n_spec.id {
                                tan_acc = tan_acc - cu * w;
                            } else {
                                tan_acc = tan_acc + cu * w;
                            }
                        }
                        if is_bad
                            && let ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } = &other.kind
                            && let Some(ed) = unit_dir(*exit_dir)
                        {
                            // Pull branch gently along the port's exit ray to open up the turning radius.
                            let rel = cur_node.position - other.position;
                            let along = rel.dot(ed).max(*stub_length_mm + 16.0);
                            let ray_pt = other.position + ed * (along + 4.5);
                            shift = shift + (ray_pt - cur_node.position) * 0.35 + ed * 2.5;
                        }
                    }
                    let mut cand_pos = cur_node.position + shift;
                    let total_delta = cand_pos - orig_pos;
                    let td_len = total_delta.length();
                    if td_len > max_shift && td_len > 1e-6 {
                        cand_pos = orig_pos + total_delta * (max_shift / td_len);
                    }
                    if !point_is_clear(cand_pos, clearance_mm) {
                        cand_pos = cur_node.position;
                    }
                    let new_tan = tan_acc.normalized();
                    if cand_pos.distance(cur_node.position) > 0.25 || new_tan.is_some() {
                        out.push((n_spec.id.clone(), cand_pos, new_tan));
                    }
                }
                out
            };

            for (nid, cand_pos, cand_tan) in branch_moves {
                let prev_spec = s.doc.features.iter().find(|f| f.id == fid).and_then(|f| match &f.kind {
                    FeatureKind::HarnessRoute { spec } => Some(spec.clone()),
                    _ => None,
                });
                let Some(prev_spec) = prev_spec else { continue };
                let cand_tan_dir = cand_tan.and_then(|t| parse_dir_val(cmd, "tangent", &json!([t.x, t.y, t.z])).ok());
                if let Some(feat) = s.doc_mut().feature_mut(fid)
                    && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    && let Some(ns) = spec.nodes.iter_mut().find(|n| n.id == nid)
                    && let RouteNodeKind::Branch { position, tangent } = &mut ns.kind
                {
                    *position = RoutePoint::Position { pos: Position(cand_pos) };
                    if let Some(td) = cand_tan_dir {
                        *tangent = Some(td);
                    }
                }
                s.refresh();
                let Ok((sb, wb, margin, _)) = evaluate_route_bend_score(s, fid) else {
                    if let Some(feat) = s.doc_mut().feature_mut(fid)
                        && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    {
                        *spec = prev_spec;
                    }
                    s.refresh();
                    continue;
                };
                if (sb + wb < cur_seg_bends + cur_wire_bends) || (sb + wb == cur_seg_bends + cur_wire_bends && margin > cur_worst_margin + 0.15) {
                    cur_seg_bends = sb;
                    cur_wire_bends = wb;
                    cur_worst_margin = margin;
                    let orig_pos = orig_node_pos.get(&nid).copied().unwrap_or(cand_pos);
                    nodes_adjusted_map.insert(nid, (orig_pos, cand_pos, cand_tan.is_some()));
                    made_progress = true;
                } else {
                    if let Some(feat) = s.doc_mut().feature_mut(fid)
                        && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
                    {
                        *spec = prev_spec;
                    }
                    s.refresh();
                }
            }

            if !made_progress {
                break;
            }
        }
    }

    // If `apply == false`, restore exact original route & port specs cleanly.
    if !apply {
        if let Some(feat) = s.doc_mut().feature_mut(fid)
            && let FeatureKind::HarnessRoute { spec } = &mut feat.kind
        {
            *spec = orig_route_spec;
        }
        for (pfid, pspec) in orig_ports {
            if let Some(feat) = s.doc_mut().feature_mut(pfid)
                && let FeatureKind::HarnessPort { spec } = &mut feat.kind
            {
                *spec = pspec;
            }
        }
        s.refresh();
    }

    let nodes_adjusted: Vec<Value> = nodes_adjusted_map
        .into_iter()
        .map(|(id, (old_p, new_p, tan_upd))| {
            json!({
                "id": id,
                "old_position": [old_p.x, old_p.y, old_p.z],
                "new_position": [new_p.x, new_p.y, new_p.z],
                "tangent_updated": tan_upd,
            })
        })
        .collect();
    let waypoints_adjusted: Vec<Value> = waypoints_adjusted_map
        .into_iter()
        .map(|(segment, (before, after))| json!({"segment": segment, "waypoints_before": before, "waypoints_after": after}))
        .collect();

    serde_json::to_value(HarnessRouteRelaxResult {
        harness: harness_name,
        applied: apply,
        iterations,
        bends_before,
        bends_after: cur_seg_bends,
        wire_bends_before,
        wire_bends_after: cur_wire_bends,
        lugs_clocked,
        nodes_adjusted,
        waypoints_adjusted,
    })
    .map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

#[cfg(test)]
#[path = "harness_tests.rs"]
mod tests;
