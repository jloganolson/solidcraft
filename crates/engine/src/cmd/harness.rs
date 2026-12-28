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
    ClipKind, ConnectorMeta, ContactPlating, CoveringKind, CoveringSpec, EvaluatedHarnessRoute, HarnessClipSpec, HarnessPortSpec, HarnessRouteSpec,
    RouteNodeKind, RouteNodeSpec, RoutePoint, RouteSegmentSpec, SheathDisplayMode, SheathFailureReason, WireLayMode, WireRenderMode,
};
use solidcraft_doc::{Dir, Expr, FeatureKind, Position};
use solidcraft_feature_harness::auto_route::{AutoRouteRequest, ObstacleField, auto_route_segment};
use solidcraft_feature_harness::build_guide::{BuildGuideContext, generate_build_guide_html, generate_build_guide_markdown};
use solidcraft_feature_harness::connector_library::{
    CustomConnectorSpec, PortExitMode, all_connectors, register_custom_connectors, resolve_connector,
};
use solidcraft_feature_harness::drc::{
    CLIP_AXIS_MAX_SIN_TILT, ClearanceHit, ClipAnchorViolation, ClipMountingHole, ClipPlacementRef, DrcOptions, DrcReport, EdgeProtectionViolation,
    FloatingWireViolation, KeepoutZone, PortExitViolation, RestraintAdvisory, SheathInflationViolation, ZIP_TIE_BRIDGE_MAX_PLATE_THICKNESS_MM,
    check_bare_wire_overlaps, check_clip_crowding, check_dynamic_overstretch, check_keepouts_and_envelope, check_netlist_completeness,
    check_restraint_suitability, check_zip_tie_bridge_thickness, clip_footprint_lateral_half_width_mm, effective_covered_od_mm,
    effective_covered_radius_mm, fir_tree_effective_edge_margin_mm, is_ring_lug_connector, max_allowed_sheath_radius_mm, min_clip_standoff_mm,
    ring_lug_expected_stud_axis, run_drc, sample_segment_polyline, segment_min_awg,
};
use solidcraft_feature_harness::spline_graph::{CenterlinePiece, ResolvedNodeKind, project_point_onto_plane, unit_dir};
use solidcraft_feature_harness::wire_packing::{EvaluatedWire, check_individual_wire_bends, sanitize_wire_id};
use solidcraft_feature_harness::nailboard::{NailboardOptions, flatten_harness};
use solidcraft_feature_harness::nailboard_scene::{NailboardSceneOptions, SheetPreset, build_nailboard_scene};
use solidcraft_feature_harness::netlist::{
    BomSegmentInput, ConnectorMate, HarnessBom, HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection,
    build_harness_bom_with_wire_lengths, format_from_to_csv,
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
    HarnessClearanceCoverage, HarnessClearancePass, HarnessClipCreateParams, HarnessClipDeleteParams, HarnessClipEditParams, HarnessClipResult,
    HarnessClipsSuggestParams, HarnessClipsSuggestResult, HarnessDeleteResult, HarnessGuideExportParams, HarnessGuideExportResult,
    HarnessLibraryListParams, HarnessLibraryListResult, HarnessLibraryLoadParams, HarnessLibraryLoadResult, HarnessNailboardExportParams,
    HarnessNailboardExportResult, HarnessNetlistGetParams, HarnessNetlistGetResult, HarnessNetlistSetParams, HarnessNetlistSetResult,
    HarnessPortCreateParams, HarnessPortDeleteParams, HarnessPortEditParams, HarnessPortListParams, HarnessPortListResult, HarnessPortResult,
    HarnessRouteAutoParams, HarnessRouteAutoResult, HarnessRouteCreateParams, HarnessRouteDeleteParams, HarnessRouteEditParams,
    HarnessRouteRelaxParams, HarnessRouteRelaxResult, HarnessRouteResult, HarnessWirevizImportParams, HarnessWirevizImportResult,
    HarnessWirevizSyncParams, HarnessWirevizSyncResult, KeepoutZoneParam, SegmentSummary, SuggestedClipStation, WirevizDiffEntry,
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
        .params("refdes: string; anchor: {point:[x,y,z]}|{face:[x,y,z],body?}|[x,y,z]; exit_dir?: X|Y|Z|[dx,dy,dz]; flip_exit?: bool; connector_id?: string; pad_normal?: X|Y|Z|[nx,ny,nz]; row_dir?: X|Y|Z|[rx,ry,rz]; stub_length?: expr; internal_length?: expr; mating_clearance?: expr; occurrence?: id|name; occurrence_path?: [id]; meta?: {connector_type, subtype, manufacturer, mpn, terminal_mpn, pincount, pinlabels, color, plating, notes} → {feature_id, refdes, occurrence_path, world_origin, world_exit_dir, stub_length_mm, internal_length_mm, connector_id?, world_pad_normal?, world_row_dir?, bound_wires}"),
    CommandSpec::new("harness.port.edit", "Edit Harness Port", crate::checked!("harness.port.edit", port_edit))
        .icon("edit")
        .contract(&PORT_EDIT_CONTRACT)
        .output(output_schema_for::<HarnessPortResult>)
        .params("refdes?: string; feature?: id; anchor?; exit_dir?; flip_exit?; connector_id?; pad_normal?; row_dir?; stub_length?; internal_length?; mating_clearance?; meta? → updated port"),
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
        .params("tag: string; anchor: {point:[x,y,z]}|{face:[x,y,z],body?}|[x,y,z]; axis?: X|Y|Z|[dx,dy,dz]; pass_length?: expr; max_bundle_od?: expr; normal_offset?: expr; is_strain_relief?: bool; zone?: string; clip_kind?: p_clamp|printed_saddle|fir_tree|zip_tie_bridge|grommet; standoff_mm?: num; catalog_c_mm?: num; driver_radius_mm?: num; occurrence?: id|name; occurrence_path?: [id] → {feature_id, tag, occurrence_path, world_origin, world_axis, max_bundle_od_mm, is_strain_relief, clip_kind, standoff_mm?, catalog_c_mm?, driver_radius_mm?}"),
    CommandSpec::new("harness.clip.edit", "Edit Harness Clip", crate::checked!("harness.clip.edit", clip_edit))
        .icon("edit")
        .contract(&CLIP_EDIT_CONTRACT)
        .output(output_schema_for::<HarnessClipResult>)
        .params("tag?: string; feature?: id; anchor?; axis?; pass_length?; max_bundle_od?; normal_offset?; is_strain_relief?; zone?; clip_kind?: p_clamp|printed_saddle|fir_tree|zip_tie_bridge|grommet; standoff_mm?: num; catalog_c_mm?: num; driver_radius_mm?: num → updated clip"),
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

fn parse_anchor(s: &Session, cmd: &str, v: &Value, body_override: Option<String>) -> Result<(GeoRef, Option<String>)> {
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
        return Ok((GeoRef::Face { at, name, body: explicit_body.clone().map(Into::into) }, explicit_body));
    }
    if let Some(ev) = obj.get("edge") {
        let at = vec3_val(ev).ok_or_else(|| bad(cmd, "`anchor.edge` must be [x, y, z]"))?;
        let name = obj.get("name").and_then(Value::as_str).map(str::to_string);
        return Ok((GeoRef::Edge { at, name }, explicit_body));
    }
    if let Some(cp_val) = obj.get("construct_point") {
        let fid = if let Some(id) = cp_val.as_u64() {
            s.doc
                .features
                .iter()
                .find(|f| f.id == id && matches!(f.kind, FeatureKind::ConstructionPoint { .. }))
                .map(|f| f.id)
                .ok_or_else(|| bad(cmd, format!("unknown construction point feature `{id}`")))?
        } else if let Some(cp) = cp_val.as_str() {
            s.doc
                .features
                .iter()
                .find(|f| f.name == cp && matches!(f.kind, FeatureKind::ConstructionPoint { .. }))
                .map(|f| f.id)
                .ok_or_else(|| bad(cmd, format!("unknown construction point `{cp}`")))?
        } else {
            return Err(bad(cmd, "`anchor.construct_point` must be a construction point name or feature id"));
        };
        return Ok((GeoRef::ConstructPoint { feature: fid.into() }, explicit_body));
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

fn parse_route_point(s: &Session, cmd: &str, v: &Value) -> Result<RoutePoint> {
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
            let (anchor, _) = parse_anchor(s, cmd, av, None)?;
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

fn parse_route_nodes(s: &Session, cmd: &str, raw_nodes: &[Value]) -> Result<Vec<RouteNodeSpec>> {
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
                let position = parse_route_point(s, cmd, pv)?;
                let tangent = match obj.get("tangent") {
                    None | Some(Value::Null) => None,
                    Some(tv) => Some(parse_dir_val(cmd, "tangent", tv)?),
                };
                RouteNodeKind::Branch { position, tangent }
            }
            "waypoint" => {
                let pv = obj.get("position").ok_or_else(|| bad(cmd, format!("waypoint node `{id}` requires `position`")))?;
                let position = parse_route_point(s, cmd, pv)?;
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

fn parse_route_segments(s: &Session, cmd: &str, raw_segs: &[Value]) -> Result<Vec<RouteSegmentSpec>> {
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
                waypoints.push(parse_route_point(s, cmd, wp)?);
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
        GeoRef::Face { at, name: None, body: face_body } => {
            let st = s.model.state();
            let captured = body
                .or(face_body.as_ref().map(|b| b.0.as_str()))
                .and_then(|b| st.body(b))
                .and_then(|mb| solidcraft_doc::naming::face_name_at_body(mb, at))
                .or_else(|| solidcraft_doc::naming::face_names_at(&st, &[at]).into_iter().next().filter(|n| !n.is_empty()));
            GeoRef::Face { at, name: captured, body: face_body.or_else(|| body.map(Into::into)) }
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
    let mut wire_arc_lengths: BTreeMap<String, f64> = BTreeMap::new();
    for w in &route.wires {
        if w.arc_length_mm.is_finite() && w.arc_length_mm > 0.0 {
            wire_arc_lengths.insert(w.wire_id.clone(), w.arc_length_mm);
        }
    }
    build_harness_bom_with_wire_lengths(&route.name, &s.doc.harness_netlist, &route.routed_wires, &seg_inputs, &port_internal, round_up_mm, &wire_arc_lengths)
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
    let (raw_anchor, body) = parse_anchor(s, cmd, &req.anchor, req.body)?;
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
    let row_dir = match &req.row_dir {
        None | Some(Value::Null) => None,
        Some(v) => Some(parse_dir_val(cmd, "row_dir", v)?),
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
        row_dir,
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
        world_row_dir: eval.world_row_dir.map(|r| [r.x, r.y, r.z]),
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
            let (raw, b) = parse_anchor(s, cmd, av, req.body.clone())?;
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
        if let Some(ref rv) = req.row_dir {
            spec.row_dir = if rv.is_null() { None } else { Some(parse_dir_val(cmd, "row_dir", rv)?) };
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
        world_row_dir: eval.world_row_dir.map(|r| [r.x, r.y, r.z]),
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
            world_row_dir: eval.world_row_dir.map(|r| [r.x, r.y, r.z]),
            bound_wires: s.doc.harness_netlist.bound_wire_count(&eval.refdes),
        })
        .collect();
    serde_json::to_value(HarnessPortListResult { ports }).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))
}

// ============================================================================
// Clip Commands
// ============================================================================

fn check_clamp_dimensions(cmd: &str, kind: ClipKind, catalog: Option<f64>, driver: Option<f64>) -> Result<()> {
    if kind != ClipKind::PClamp && (catalog.is_some() || driver.is_some()) {
        return Err(bad(cmd, "catalog_c_mm and driver_radius_mm require a P-clamp"));
    }
    if catalog.is_some_and(|c| !c.is_finite() || c < 5.0) || driver.is_some_and(|r| !r.is_finite() || r <= 0.0) {
        return Err(bad(cmd, "catalog_c_mm must be finite and at least 5 mm and driver_radius_mm must be finite and positive"));
    }
    Ok(())
}

fn clip_create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.clip.create";
    let req: HarnessClipCreateParams = crate::schema::read(cmd, p)?;
    let tag = req.tag.trim().to_string();
    if tag.is_empty() {
        return Err(bad(cmd, "`tag` must not be empty"));
    }
    let (raw_anchor, body) = parse_anchor(s, cmd, &req.anchor, req.body)?;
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
    let clip_kind = match req.clip_kind.as_deref() {
        None => ClipKind::PClamp,
        Some(raw) => ClipKind::parse_str(raw).ok_or_else(|| {
            bad(cmd, format!("unknown `clip_kind` `{raw}` — expected one of: p_clamp, printed_saddle, fir_tree, zip_tie_bridge, grommet"))
        })?,
    };
    let standoff_mm = match req.standoff_mm {
        Some(v) if !v.is_finite() || v < 0.0 => return Err(bad(cmd, "`standoff_mm` must be a finite non-negative number")),
        other => other,
    };

    check_clamp_dimensions(cmd, clip_kind, req.catalog_c_mm, req.driver_radius_mm)?;
    let spec = HarnessClipSpec {
        catalog_c_mm: req.catalog_c_mm,
        driver_radius_mm: req.driver_radius_mm,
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
        clip_kind,
        standoff_mm,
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
        clip_kind: eval.clip_kind.as_str().to_string(),
        standoff_mm: eval.standoff_mm,
        catalog_c_mm: eval.catalog_c_mm,
        driver_radius_mm: eval.driver_radius_mm,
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
            let (raw, b) = parse_anchor(s, cmd, av, req.body.clone())?;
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
        if let Some(ref raw_kind) = req.clip_kind {
            spec.clip_kind = ClipKind::parse_str(raw_kind).ok_or_else(|| {
                bad(cmd, format!("unknown `clip_kind` `{raw_kind}` — expected one of: p_clamp, printed_saddle, fir_tree, zip_tie_bridge, grommet"))
            })?;
        }
        if p.get("catalog_c_mm").is_some() || spec.clip_kind != ClipKind::PClamp {
            spec.catalog_c_mm = req.catalog_c_mm;
        }
        if p.get("driver_radius_mm").is_some() || spec.clip_kind != ClipKind::PClamp {
            spec.driver_radius_mm = req.driver_radius_mm;
        }
        check_clamp_dimensions(cmd, spec.clip_kind, spec.catalog_c_mm, spec.driver_radius_mm)?;
        if let Some(so) = req.standoff_mm {
            if !so.is_finite() || so < 0.0 {
                return Err(bad(cmd, "`standoff_mm` must be a finite non-negative number"));
            }
            spec.standoff_mm = Some(so);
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
        clip_kind: eval.clip_kind.as_str().to_string(),
        standoff_mm: eval.standoff_mm,
        catalog_c_mm: eval.catalog_c_mm,
        driver_radius_mm: eval.driver_radius_mm,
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
    let nodes = parse_route_nodes(s, cmd, &req.nodes)?;
    let segments = parse_route_segments(s, cmd, &req.segments)?;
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
        Some(raw) => Some(parse_route_nodes(s, cmd, raw)?),
        None => None,
    };
    let parsed_segs = match &req.segments {
        Some(raw) => Some(parse_route_segments(s, cmd, raw)?),
        None => None,
    };

    let parsed_move_node = match &req.move_node {
        Some(mv) => {
            let id = mv.get("id").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`move_node.id` is required"))?.to_string();
            let pv = mv.get("position").ok_or_else(|| bad(cmd, "`move_node.position` is required"))?;
            let rp = parse_route_point(s, cmd, pv)?;
            Some((id, rp))
        }
        None => None,
    };
    let parsed_set_waypoints = match &req.set_waypoints {
        Some(wpv) => {
            let sid = wpv.get("segment").and_then(Value::as_str).ok_or_else(|| bad(cmd, "`set_waypoints.segment` is required"))?.to_string();
            let arr = wpv.get("waypoints").and_then(Value::as_array).ok_or_else(|| bad(cmd, "`set_waypoints.waypoints` must be an array"))?;
            let mut wps = Vec::with_capacity(arr.len());
            for wp in arr {
                wps.push(parse_route_point(s, cmd, wp)?);
            }
            Some((sid, wps))
        }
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
        if let Some((id, rp)) = parsed_move_node {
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
        if let Some((sid, wps)) = parsed_set_waypoints {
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
    let printed_set: BTreeSet<String> = req.printed_bodies.unwrap_or_default().into_iter().collect();
    let is_printed_body = |fname: &str| -> bool {
        if printed_set.contains(fname) {
            return true;
        }
        let low = fname.to_ascii_lowercase();
        low.starts_with("p1s_") || low.contains("printed") || low.contains("comb") || low.contains("tophat") || low.contains("holddown")
    };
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
        let seg_min_awg = segment_min_awg(&seg_wires);
        let has_heavy = seg_min_awg.is_some_and(|awg| awg <= 10);
        let is_light_signal_only = seg_min_awg.is_some_and(|awg| awg >= 18) && !seg.is_dynamic;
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

        let od = effective_covered_od_mm(seg).max(4.0);
        let clip_clear_od = (od + 2.5).ceil().max(6.0);
        let bolt_off = (od * 0.5 + 4.5).clamp(7.0, 12.5);

        for (target_s, reason) in need_stations {
            let Some(&(wire_pt, wire_dir, _)) = samples.iter().min_by(|a, b| (a.2 - target_s).abs().total_cmp(&(b.2 - target_s).abs())) else {
                continue;
            };
            let mut best_face: Option<(&str, Vec3, Vec3, Vec3, ClipKind, f64)> = None;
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
                let printed = is_printed_body(fname);
                let panel_thickness = if !printed && is_light_signal_only { probe_panel_thickness_mm(fbody, sp, n) } else { None };
                let suggested_kind = if printed {
                    ClipKind::PrintedSaddle
                } else if is_light_signal_only {
                    if panel_thickness.is_some_and(|t| t <= ZIP_TIE_BRIDGE_MAX_PLATE_THICKNESS_MM) {
                        ClipKind::ZipTieBridge
                    } else {
                        ClipKind::FirTree
                    }
                } else {
                    ClipKind::PClamp
                };
                let valid_hole: Option<Vec3> = match suggested_kind {
                    ClipKind::PrintedSaddle => Some(sp),
                    ClipKind::FirTree => {
                        let ft_margin = fir_tree_effective_edge_margin_mm(min_edge_margin_mm);
                        let (mu, mv) = plane_basis(n, None);
                        let margin_ok = [mu, mu * -1.0, mv, mv * -1.0]
                            .iter()
                            .all(|&d| point_backed_by_body(fbody, sp + d * ft_margin, n));
                        margin_ok.then_some(sp)
                    }
                    ClipKind::ZipTieBridge => {
                        let lat_hint = n.cross(wire_dir).normalized();
                        let (u, _) = plane_basis(n, lat_hint);
                        let slots_backed =
                            point_backed_by_body(fbody, sp + u * 4.0, n) && point_backed_by_body(fbody, sp - u * 4.0, n);
                        slots_backed.then_some(sp)
                    }
                    ClipKind::Grommet => {
                        let (mu, mv) = plane_basis(n, None);
                        let margin_ok = [mu, mu * -1.0, mv, mv * -1.0]
                            .iter()
                            .all(|&d| point_backed_by_body(fbody, sp + d * min_edge_margin_mm, n));
                        margin_ok.then_some(sp)
                    }
                    ClipKind::PClamp => {
                        let lat_hint = n.cross(wire_dir).normalized();
                        let (u, v) = plane_basis(n, lat_hint);
                        let mut found = None;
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
                                found = Some(hole);
                                break;
                            }
                        }
                        found
                    }
                };
                if let Some(hole_pt) = valid_hole
                    && best_face.is_none_or(|(_, _, _, _, _, bd)| dist < bd)
                {
                    best_face = Some((fname, sp, n, hole_pt, suggested_kind, dist));
                }
            }

            if let Some((fname, sp, n, hole_pt, suggested_kind, _)) = best_face {
                let suggested_hole_d = match suggested_kind {
                    ClipKind::PClamp => 4.5,
                    ClipKind::FirTree => 6.5,
                    ClipKind::PrintedSaddle | ClipKind::ZipTieBridge => 0.0,
                    ClipKind::Grommet => (od + 3.0).ceil(),
                };
                let seat_offset = (od * 0.5 + 2.5).max(min_clip_standoff_mm(suggested_kind, od) + 0.5).clamp(5.0, 14.0);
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
                    clip_kind: suggested_kind.as_str().to_string(),
                    hole_diameter_mm: suggested_hole_d,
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
            let sr = matches!(ClipKind::parse_str(&sug.clip_kind), Some(ClipKind::PClamp | ClipKind::PrintedSaddle));
            let created = clip_create(
                s,
                &json!({
                    "tag": sug.tag,
                    "anchor": { "point": sug.clip_xyz_mm },
                    "body": sug.frame_body,
                    "axis": sug.axis,
                    "max_bundle_od": format!("{:.1} mm", sug.max_bundle_od_mm),
                    "is_strain_relief": sr,
                    "clip_kind": sug.clip_kind,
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

#[derive(Clone, Debug, PartialEq, Eq)]
enum HarnessBodyClass {
    Wire { wire_idx: usize },
    Sheath { seg_id: String },
    SheathCuff { seg_id: String },
    ClipHardware { tag: String, is_strap: bool },
    PortHardware { refdes: String },
    BranchBoot { node_id: String },
    BundleSegment { seg_id: String },
    Other,
}

fn aabbs_overlap(a: &solidcraft_geom::Aabb3, b: &solidcraft_geom::Aabb3) -> bool {
    a.max.x >= b.min.x && b.max.x >= a.min.x && a.max.y >= b.min.y && b.max.y >= a.min.y && a.max.z >= b.min.z && b.max.z >= a.min.z
}

// Each item gets an independent kernel pool. Preserve input order and propagate worker errors.
fn parallel_probes<T: Sync, V: Send>(items: &[T], probe: impl Fn(&T) -> Vec<V> + Sync) -> Result<Vec<V>> {
    let mut out = Vec::new();
    for batch in solidcraft_kernel::map_with_local_pools(items, usize::MAX, |item| Ok(probe(item))) {
        out.extend(batch?);
    }
    Ok(out)
}

/// A sleeve can be hollow. First find a point in the wall, then bisect only the
/// short inside-to-outside bracket. Retain a scan for unexpected radii or trims.
fn outer_wall(expected: f64, limit: f64, inside: impl Fn(f64) -> bool) -> Option<f64> {
    let mut lo = [expected - 0.15, expected - 0.35, expected + 0.1]
        .into_iter()
        .filter(|r| *r > 0.0 && *r < limit)
        .chain((1..=(limit * 4.0) as usize).map(|i| i as f64 * 0.25))
        .find(|&r| inside(r))?;
    while lo < limit {
        let mut hi = (lo + 0.25).min(limit);
        if !inside(hi) {
            for _ in 0..5 {
                let mid = (lo + hi) * 0.5;
                if inside(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return Some(lo);
        }
        lo = hi;
    }
    None
}

type IndexedBody<'a> = (&'a str, &'a solidcraft_kernel::Body, solidcraft_geom::Aabb3);

/// Borrow only the current placed model. Frame probes exclude all harnesses,
/// while route clearance still compares against every other harness.
struct PoseBodyIndex<'a> {
    world: &'a solidcraft_doc::ModelState,
    frames: Vec<IndexedBody<'a>>,
    bounds: BTreeMap<&'a str, solidcraft_geom::Aabb3>,
    padded: BTreeMap<&'a str, solidcraft_geom::Aabb3>,
    disjoint: BTreeSet<&'a str>,
    meshes: Vec<(&'a str, solidcraft_geom::Aabb3)>,
}

impl<'a> PoseBodyIndex<'a> {
    fn new(world: &'a solidcraft_doc::ModelState, clearance_mm: f64) -> Result<Self> {
        let required: BTreeSet<_> = world.harness_routes.values().flat_map(|r| r.bodies.iter().map(String::as_str)).collect();
        let mut index = Self { world, frames: Vec::new(), bounds: BTreeMap::new(), padded: BTreeMap::new(), disjoint: BTreeSet::new(), meshes: Vec::new() };
        let boxes = solidcraft_kernel::map_with_local_pools(&world.bodies, usize::MAX, |mb| Ok(mb.body.exact_bounds().ok()));
        for (mb, result) in world.bodies.iter().zip(boxes) {
            let Some(bb) = result? else { continue };
            if !bb.min.is_finite() || !bb.max.is_finite() || bb.is_empty() {
                continue;
            }
            let name = mb.name.as_str();
            if mb.body.is_mesh() {
                if !required.contains(name) && bb.min.x < bb.max.x && bb.min.y < bb.max.y && bb.min.z < bb.max.z {
                    index.meshes.push((name, bb));
                }
                continue;
            }
            index.bounds.insert(name, bb);
            index.padded.insert(name, bb.inflated(0.25));
            if !required.contains(name) {
                index.frames.push((name, &mb.body, bb));
            }
        }
        // Guard against rounding and touching AABBs. This only proves clearance,
        // never reachability along a longer service or tool corridor.
        let margin = clearance_mm.max(0.25) + 0.01;
        if !required.is_empty() {
            for &(name, bb) in &index.meshes {
                if required.iter().all(|n| index.bounds.get(n).is_some_and(|b| !aabbs_overlap(&b.inflated(margin), &bb))) {
                    index.disjoint.insert(name);
                }
            }
        }
        Ok(index)
    }

    // A disjoint mesh can still cross a service corridor. Clip the entire ray
    // segment against each padded box, including between solid probe stations.
    // A hit proves only that service access cannot be certified.
    fn service_mesh(&self, origin: Vec3, dir: Vec3, start: f64, end: f64, radius: f64) -> Option<(&'a str, f64)> {
        self.meshes.iter().find_map(|&(name, bounds)| {
            let bb = bounds.inflated(radius + 0.01);
            let mut lo = start;
            let mut hi = end;
            for (p, d, min, max) in [
                (origin.x, dir.x, bb.min.x, bb.max.x),
                (origin.y, dir.y, bb.min.y, bb.max.y),
                (origin.z, dir.z, bb.min.z, bb.max.z),
            ] {
                if d == 0.0 {
                    if p < min || p > max {
                        return None;
                    }
                    continue;
                }
                let a = (min - p) / d;
                let b = (max - p) / d;
                lo = lo.max(a.min(b));
                hi = hi.min(a.max(b));
                if lo > hi {
                    return None;
                }
            }
            Some((name, lo))
        })
    }
}

impl HarnessClearanceCoverage {
    fn new(enabled: bool) -> Self {
        Self { enabled, complete: enabled, passes: Vec::new(), omitted_bodies: Vec::new(), disjoint_mesh_bodies: Vec::new() }
    }

    fn omit(&mut self, body: &str) {
        self.complete = false;
        self.disjoint_mesh_bodies.retain(|n| n != body);
        if !self.omitted_bodies.iter().any(|n| n == body) {
            self.omitted_bodies.push(body.to_string());
        }
    }

    fn empty_pass(&mut self, route: &str, pose: Option<&str>, pass: &str) {
        self.passes.push(HarnessClearancePass {
            route: route.into(),
            pose: pose.map(str::to_string),
            pass: pass.into(),
            complete: true,
            vacuous: true,
            raw_overlaps: 0,
            exempted_overlaps: 0,
            sheaths_checked: 0,
            sheaths_skipped: Vec::new(),
            truncated: false,
            skipped_pairs: 0,
            budget_exceeded: false,
            pairs_not_checked: 0,
            pairs_candidate: Some(0),
            pairs_excluded: Some(0),
            pairs_cleared: Some(0),
            pairs_intersected: Some(0),
            pairs_checked: Some(0),
            unchecked: Vec::new(),
            ms: Some(0.0),
        });
    }

    fn finish_overlaps(&mut self, reported: usize) {
        if let Some(p) = self.passes.last_mut() {
            p.exempted_overlaps = p.raw_overlaps.saturating_sub(reported);
        }
    }

    fn record(&mut self, route: &str, pose: Option<&str>, pass: &str, reply: &Value) -> Result<()> {
        // Both inspect commands expose unchecked and truncated. A missing
        // result field must never imply a completed check with zero hits.
        let malformed = || EngineError::Internal("harness.check".into(), format!("missing coverage data in {pass}"));
        let count = |key: &str| reply.get(key)?.as_u64().and_then(|v| usize::try_from(v).ok());
        let flag = |key: &str| reply.get(key).and_then(Value::as_bool).ok_or_else(malformed);
        let unchecked = reply.get("unchecked").and_then(Value::as_array).ok_or_else(malformed)?;
        let truncated = flag("truncated")?;
        let near = pass == "near";
        let (skipped_pairs, pairs_not_checked, budget_exceeded) = if near {
            reply.get("near").and_then(Value::as_array).ok_or_else(malformed)?;
            (0, count("unchecked_count").ok_or_else(malformed)?, false)
        } else {
            reply.get("interferences").and_then(Value::as_array).ok_or_else(malformed)?;
            (count("skipped_pairs").ok_or_else(malformed)?, count("pairs_not_checked").ok_or_else(malformed)?, flag("budget_exceeded")?)
        };
        let complete = unchecked.is_empty() && !truncated && !budget_exceeded && skipped_pairs == 0 && pairs_not_checked == 0;
        self.complete &= complete;
        self.passes.push(HarnessClearancePass {
            route: route.to_string(),
            pose: pose.map(str::to_string),
            pass: pass.to_string(),
            vacuous: false,
            raw_overlaps: reply.get("interferences").and_then(Value::as_array).map_or(0, Vec::len),
            exempted_overlaps: 0,
            sheaths_checked: 0,
            sheaths_skipped: Vec::new(),
            complete,
            truncated,
            skipped_pairs,
            budget_exceeded,
            pairs_not_checked,
            pairs_candidate: count("pairs_candidate"),
            pairs_excluded: count("pairs_excluded"),
            pairs_cleared: count("pairs_cleared"),
            pairs_intersected: count("pairs_intersected"),
            pairs_checked: count("pairs_checked"),
            unchecked: unchecked.clone(),
            ms: reply.get("ms").and_then(Value::as_f64),
        });
        Ok(())
    }
}

/// Universal All-Pairs 21/21 solidcore B-Rep Solid Interference Gate for `harness.check`:
/// - **Pass 1:** ALL harness solids (`wire_*`, `sheath_*`, `clip_*`, `clip_*_strap/_cushion/_standoff`,
///   `port_*`/`_nut`/`_sleeve`, `boot_*`) × ALL non-harness chassis/component bodies (`vol >= 0.25 mm³`),
///   plus optional near-miss clearance `< clearance_mm` on wire/sheath bodies when `clearance_mm > 0`.
/// - **Pass 2:** Intra-harness ALL-PAIRS (`route.bodies × route.bodies`, `vol >= 0.25 mm³`) covering
///   every pair of wires, sheaths, clip bodies, clip straps, and port hardware in one Rayon-parallel
///   AABB-pruned pass, with strictly minimal, topology-verified legitimate-contact exemptions ONLY.
fn check_route_clearance(
    s: &mut Session,
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    clearance_mm: f64,
    pose_label: Option<&str>,
    clip_host_bodies: &BTreeMap<String, String>,
    coverage: &mut HarnessClearanceCoverage,
) -> Result<Vec<ClearanceHit>> {
    const MIN_OVERLAP_VOL_MM3: f64 = 0.25;

    let ws = index.world;
    let existing_non_mesh = &index.padded;

    let all_harness_set: BTreeSet<&str> = route.bodies.iter().map(String::as_str).collect();
    let all_harness_existing: Vec<String> = route
        .bodies
        .iter()
        .filter(|n| existing_non_mesh.contains_key(n.as_str()))
        .cloned()
        .collect();
    let seg_bodies: Vec<String> = if route.segment_bodies.is_empty() {
        all_harness_existing.clone()
    } else {
        route
            .segment_bodies
            .iter()
            .filter(|n| existing_non_mesh.contains_key(n.as_str()))
            .cloned()
            .collect()
    };
    let other_bodies: Vec<String> = ws
        .bodies
        .iter()
        .filter(|b| !all_harness_set.contains(b.name.as_str()) && existing_non_mesh.contains_key(b.name.as_str()))
        .map(|b| b.name.clone())
        .collect();

    let passes_before = coverage.passes.len();
    let mut missing_wires: BTreeSet<String> = BTreeSet::new();
    let mut colliding_sanitized: BTreeSet<String> = BTreeSet::new();
    if matches!(route.wire_mode, WireRenderMode::Individual) {
        let mut san_to_wids: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        let mut routed_counts: BTreeMap<String, usize> = BTreeMap::new();
        for rw in &route.routed_wires {
            let wid = format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index);
            *routed_counts.entry(wid.clone()).or_insert(0) += 1;
            san_to_wids.entry(sanitize_wire_id(&wid)).or_default().insert(wid);
        }
        let mut eval_counts: BTreeMap<&str, usize> = BTreeMap::new();
        for w in &route.wires {
            *eval_counts.entry(w.wire_id.as_str()).or_insert(0) += 1;
            san_to_wids.entry(w.sanitized_id()).or_default().insert(w.wire_id.clone());
            let wb = format!("{}:wire_{}", route.name, w.sanitized_id());
            if !existing_non_mesh.contains_key(wb.as_str()) {
                missing_wires.insert(wb);
            }
        }
        for (san, wids) in &san_to_wids {
            if wids.len() > 1 {
                colliding_sanitized.insert(san.clone());
                missing_wires.insert(format!("{}:wire_{san}", route.name));
            }
        }
        for (wid, count) in &routed_counts {
            let san = sanitize_wire_id(wid);
            let wb = format!("{}:wire_{san}", route.name);
            if *count > 1 || eval_counts.get(wid.as_str()).copied().unwrap_or(0) != 1 || !existing_non_mesh.contains_key(wb.as_str()) {
                missing_wires.insert(wb);
            }
        }
        for (wid, count) in eval_counts {
            if count > 1 {
                missing_wires.insert(format!("{}:wire_{}", route.name, sanitize_wire_id(wid)));
            }
        }
        for wid in route.failed_wires.keys() {
            missing_wires.insert(format!("{}:wire_{}", route.name, sanitize_wire_id(wid)));
        }
    }
    for wb in &missing_wires {
        coverage.omit(wb);
    }

    for name in ws.bodies.iter().map(|b| &b.name).chain(&route.bodies) {
        if index.disjoint.contains(name.as_str()) && !all_harness_set.contains(name.as_str()) {
            if !coverage.omitted_bodies.contains(name) && !coverage.disjoint_mesh_bodies.contains(name) {
                coverage.disjoint_mesh_bodies.push(name.clone());
            }
        } else if !existing_non_mesh.contains_key(name.as_str()) {
            coverage.omit(name);
        }
    }
    if all_harness_existing.is_empty() {
        coverage.complete = false;
        return Ok(Vec::new());
    }

    // Build topology lookup tables for exact body classification and minimal mating exemptions.
    let prefix = format!("{}:", route.name);
    let mut wire_by_sanitized: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, w) in route.wires.iter().enumerate() {
        let san = w.sanitized_id();
        if colliding_sanitized.contains(&san) {
            continue;
        }
        match wire_by_sanitized.entry(san) {
            std::collections::btree_map::Entry::Occupied(entry) => {
                let san_key = entry.remove_entry().0;
                let wb = format!("{}:wire_{san_key}", route.name);
                colliding_sanitized.insert(san_key);
                coverage.omit(&wb);
                missing_wires.insert(wb);
            }
            std::collections::btree_map::Entry::Vacant(entry) => {
                entry.insert(idx);
            }
        }
    }
    let seg_ids: BTreeSet<&str> = route.segments.iter().map(|seg| seg.id.as_str()).collect();
    let seg_endpoints: BTreeMap<&str, (&str, &str)> = route
        .segments
        .iter()
        .map(|seg| (seg.id.as_str(), (seg.from_node.as_str(), seg.to_node.as_str())))
        .collect();
    let node_pos: BTreeMap<&str, Vec3> = route.nodes.iter().map(|(nid, n)| (nid.as_str(), n.position)).collect();
    let branch_pos: BTreeMap<&str, Vec3> = route
        .nodes
        .iter()
        .filter_map(|(nid, n)| matches!(n.kind, ResolvedNodeKind::Branch { .. }).then_some((nid.as_str(), n.position)))
        .collect();

    // Known clip tags & port refdeses sorted longest-first for unambiguous suffix stripping.
    let mut known_clip_tags: Vec<String> = ws.harness_clips.values().map(|c| c.tag.clone()).collect();
    for seg in &route.segments {
        for cs in &seg.clip_stations {
            known_clip_tags.push(cs.tag.clone());
        }
    }
    for node in route.nodes.values() {
        if let ResolvedNodeKind::Clip { tag, .. } = &node.kind {
            known_clip_tags.push(tag.clone());
        }
    }
    known_clip_tags.sort_by(|a, b| b.len().cmp(&a.len()).then_with(|| a.cmp(b)));
    known_clip_tags.dedup();

    let mut known_port_refdes: Vec<String> = ws.harness_ports.values().map(|p| p.refdes.clone()).collect();
    for node in route.nodes.values() {
        if let ResolvedNodeKind::Port { refdes, .. } = &node.kind {
            known_port_refdes.push(refdes.clone());
        }
    }
    known_port_refdes.sort_by(|a, b| b.len().cmp(&a.len()).then_with(|| a.cmp(b)));
    known_port_refdes.dedup();

    // Per-clip metadata: (clip_kind, own_host_body, world_origin).
    let mut clip_meta: BTreeMap<String, (ClipKind, Option<String>, Vec3)> = BTreeMap::new();
    for ec in ws.harness_clips.values() {
        let host = clip_host_bodies.get(&ec.tag).cloned();
        clip_meta.insert(ec.tag.clone(), (ec.clip_kind, host, ec.world_origin));
    }

    // Per-port metadata: (resolved_owner_body, world_origin, stub_length_mm, is_stacked_ring_lug).
    // When a port was created with a point anchor (`owner_body == None`), resolve AT MOST ONE seated
    // host component body (ignoring structural `P1S_*`/`SCS_*` rails/plates so foreign rail collisions
    // still fail P0): prefer the smallest-volume body containing `world_origin - 1.5 * exit_dir`, else
    // the single closest body within `<= 2.5 mm` of `world_origin`.
    let non_harness_bodies: Vec<(&str, &solidcraft_kernel::Body, f64)> = ws
        .bodies
        .iter()
        .filter(|b| !all_harness_set.contains(b.name.as_str()) && !b.body.is_mesh())
        .filter_map(|b| {
            let bb = existing_non_mesh.get(b.name.as_str())?;
            let vol = ((bb.max.x - bb.min.x).max(0.0) * (bb.max.y - bb.min.y).max(0.0) * (bb.max.z - bb.min.z).max(0.0)).max(1.0);
            Some((b.name.as_str(), &b.body, vol))
        })
        .collect();
    let resolve_port_host = |explicit: Option<&str>, origin: Vec3, exit_dir: Vec3| -> Option<String> {
        if let Some(ob) = explicit {
            return Some(ob.to_string());
        }
        let is_structural_rail = |name: &str| name.starts_with("P1S_") || name.starts_with("SCS_");
        let probe_pt = origin - exit_dir.normalized().unwrap_or(Vec3::Z) * 1.5;
        let mut best_contain: Option<(&str, f64)> = None;
        for &(bname, body, vol) in &non_harness_bodies {
            if is_structural_rail(bname) {
                continue;
            }
            if let Some(bb) = existing_non_mesh.get(bname)
                && probe_pt.x >= bb.min.x
                && probe_pt.x <= bb.max.x
                && probe_pt.y >= bb.min.y
                && probe_pt.y <= bb.max.y
                && probe_pt.z >= bb.min.z
                && probe_pt.z <= bb.max.z
                && body.contains(probe_pt)
                && best_contain.is_none_or(|(_, bv)| vol < bv)
            {
                best_contain = Some((bname, vol));
            }
        }
        if let Some((bname, _)) = best_contain {
            return Some(bname.to_string());
        }
        let mut best_near: Option<(&str, f64)> = None;
        for &(bname, body, _) in &non_harness_bodies {
            if is_structural_rail(bname) {
                continue;
            }
            if let Some(bb) = existing_non_mesh.get(bname)
                && origin.x >= bb.min.x - 2.5
                && origin.x <= bb.max.x + 2.5
                && origin.y >= bb.min.y - 2.5
                && origin.y <= bb.max.y + 2.5
                && origin.z >= bb.min.z - 2.5
                && origin.z <= bb.max.z + 2.5
                && let Some((d, _)) = body.face_and_dist_at(origin, 2.5)
                && best_near.is_none_or(|(_, bd)| d < bd)
            {
                best_near = Some((bname, d));
            }
        }
        best_near.map(|(n, _)| n.to_string())
    };

    let mut port_wire_counts: BTreeMap<&str, usize> = BTreeMap::new();
    for w in &route.wires {
        *port_wire_counts.entry(w.from_refdes.as_str()).or_insert(0) += 1;
        *port_wire_counts.entry(w.to_refdes.as_str()).or_insert(0) += 1;
    }
    let mut port_meta: BTreeMap<String, (Option<String>, Vec3, f64, bool)> = BTreeMap::new();
    for ep in ws.harness_ports.values() {
        let is_ring = ep.connector_id.as_deref().is_some_and(|id| id.contains("ring_lug"))
            || is_ring_lug_connector(&ep.meta)
            || (ep.meta.pincount <= 1 && port_wire_counts.get(ep.refdes.as_str()).copied().unwrap_or(0) > 1);
        let resolved_host = resolve_port_host(ep.owner_body.as_deref(), ep.world_origin, ep.world_exit_dir);
        port_meta.insert(ep.refdes.clone(), (resolved_host, ep.world_origin, ep.stub_length_mm.max(0.0), is_ring));
    }
    for node in route.nodes.values() {
        if let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, connector_id, .. } = &node.kind {
            port_meta.entry(refdes.clone()).or_insert_with(|| {
                let is_ring = connector_id.as_deref().is_some_and(|id| id.contains("ring_lug"))
                    || port_wire_counts.get(refdes.as_str()).copied().unwrap_or(0) > 1;
                let resolved_host = resolve_port_host(None, node.position, *exit_dir);
                (resolved_host, node.position, stub_length_mm.max(0.0), is_ring)
            });
        }
    }

    // Explicitly mated bulkhead/inline connector pairs (`===` / `mates`) from the logical netlist.
    let mut mated_ports: BTreeSet<(String, String)> = BTreeSet::new();
    for m in &s.doc.harness_netlist.mates {
        mated_ports.insert((m.a_refdes.clone(), m.b_refdes.clone()));
        mated_ports.insert((m.b_refdes.clone(), m.a_refdes.clone()));
    }

    // Segment -> clip tags & clip -> owned segment IDs / wire -> clip tags / segment sets / branch sets.
    let mut seg_clips: BTreeMap<&str, BTreeSet<String>> = BTreeMap::new();
    let mut clip_owned_segs: BTreeMap<String, BTreeSet<&str>> = BTreeMap::new();
    for seg in &route.segments {
        let entry = seg_clips.entry(seg.id.as_str()).or_default();
        for cs in &seg.clip_stations {
            entry.insert(cs.tag.clone());
            clip_owned_segs.entry(cs.tag.clone()).or_default().insert(seg.id.as_str());
        }
        for nid in [&seg.from_node, &seg.to_node] {
            if let Some(node) = route.nodes.get(nid)
                && let ResolvedNodeKind::Clip { tag, .. } = &node.kind
            {
                entry.insert(tag.clone());
                clip_owned_segs.entry(tag.clone()).or_default().insert(seg.id.as_str());
            }
        }
    }
    let wire_seg_sets: Vec<BTreeSet<&str>> = route
        .wires
        .iter()
        .map(|w| w.segment_ids.iter().map(String::as_str).collect())
        .collect();
    let wire_clips: Vec<BTreeSet<String>> = route
        .wires
        .iter()
        .map(|w| {
            let mut tags = BTreeSet::new();
            for sid in &w.segment_ids {
                if let Some(cs) = seg_clips.get(sid.as_str()) {
                    tags.extend(cs.iter().cloned());
                }
            }
            tags
        })
        .collect();
    let wire_branches: Vec<BTreeSet<&str>> = route
        .wires
        .iter()
        .map(|w| {
            let mut brs = BTreeSet::new();
            for sid in &w.segment_ids {
                if let Some(&(n0, n1)) = seg_endpoints.get(sid.as_str()) {
                    if branch_pos.contains_key(n0) {
                        brs.insert(n0);
                    }
                    if branch_pos.contains_key(n1) {
                        brs.insert(n1);
                    }
                }
            }
            brs
        })
        .collect();

    let classify = |bname: &str| -> HarnessBodyClass {
        let Some(rest) = bname.strip_prefix(&prefix) else {
            return HarnessBodyClass::Other;
        };
        if let Some(wid) = rest.strip_prefix("wire_")
            && let Some(&idx) = wire_by_sanitized.get(wid)
        {
            return HarnessBodyClass::Wire { wire_idx: idx };
        }
        if let Some(rem) = rest.strip_prefix("sheath_cuff_") {
            let sid = rem.strip_suffix("_a").or_else(|| rem.strip_suffix("_b")).unwrap_or(rem);
            return HarnessBodyClass::SheathCuff { seg_id: sid.to_string() };
        }
        if let Some(sid) = rest.strip_prefix("sheath_") {
            return HarnessBodyClass::Sheath { seg_id: sid.to_string() };
        }
        if let Some(rem) = rest.strip_prefix("clip_") {
            let is_strap = rem.ends_with("_strap");
            for tag in &known_clip_tags {
                if rem == tag.as_str()
                    || rem
                        .strip_prefix(tag.as_str())
                        .is_some_and(|suf| matches!(suf, "_strap" | "_cushion" | "_standoff" | "_slots"))
                {
                    return HarnessBodyClass::ClipHardware { tag: tag.clone(), is_strap };
                }
            }
            let stripped = rem
                .strip_suffix("_strap")
                .or_else(|| rem.strip_suffix("_cushion"))
                .or_else(|| rem.strip_suffix("_standoff"))
                .or_else(|| rem.strip_suffix("_slots"))
                .unwrap_or(rem);
            return HarnessBodyClass::ClipHardware { tag: stripped.to_string(), is_strap };
        }
        if let Some(rem) = rest.strip_prefix("port_") {
            for rd in &known_port_refdes {
                if rem == rd.as_str()
                    || rem
                        .strip_prefix(rd.as_str())
                        .is_some_and(|suf| suf.starts_with('_'))
                {
                    return HarnessBodyClass::PortHardware { refdes: rd.clone() };
                }
            }
            let stripped = rem
                .strip_suffix("_sleeve")
                .or_else(|| rem.strip_suffix("_nut"))
                .or_else(|| rem.strip_suffix("_shell"))
                .unwrap_or(rem);
            return HarnessBodyClass::PortHardware { refdes: stripped.to_string() };
        }
        if let Some(nid) = rest.strip_prefix("boot_") {
            return HarnessBodyClass::BranchBoot { node_id: nid.to_string() };
        }
        if seg_ids.contains(rest) {
            return HarnessBodyClass::BundleSegment { seg_id: rest.to_string() };
        }
        HarnessBodyClass::Other
    };

    let body_classes: BTreeMap<&str, HarnessBodyClass> = all_harness_existing
        .iter()
        .map(|n| (n.as_str(), classify(n)))
        .collect();

    let mut hits = Vec::new();
    let get_str = |v: &Value, k: &str| v.get(k).and_then(Value::as_str).unwrap_or_default().to_string();

    // Helper: check Pass 1 exemption & classify `pair_class` for `(harness_body, chassis_body)`.
    let evaluate_pass1_overlap = |hb: &str, ob: &str, vol: f64, center: Option<Vec3>| -> Option<&'static str> {
        if vol < MIN_OVERLAP_VOL_MM3 {
            return None;
        }
        match body_classes.get(hb).unwrap_or(&HarnessBodyClass::Other) {
            HarnessBodyClass::ClipHardware { tag, is_strap } => {
                if let Some((kind, host, _)) = clip_meta.get(tag)
                    && host.as_deref() == Some(ob)
                {
                    if matches!(kind, ClipKind::Grommet) || (matches!(kind, ClipKind::FirTree) && !*is_strap) {
                        return None;
                    }
                    if vol <= 1.5 {
                        return None;
                    }
                }
                Some(if *is_strap { "chassis_x_clip_strap" } else { "chassis_x_clip_body" })
            }
            HarnessBodyClass::PortHardware { refdes } => {
                if port_meta.get(refdes).is_some_and(|(host, _, _, _)| host.as_deref() == Some(ob)) {
                    return None;
                }
                Some("chassis_x_port")
            }
            HarnessBodyClass::Wire { wire_idx } => {
                let w = &route.wires[*wire_idx];
                if vol <= 1.5
                    && let Some(c) = center
                {
                    for refdes in [&w.from_refdes, &w.to_refdes] {
                        if let Some((host, p_orig, stub, _)) = port_meta.get(refdes)
                            && host.as_deref() == Some(ob)
                            && c.distance(*p_orig) <= stub + 3.0
                        {
                            return None;
                        }
                    }
                }
                Some("chassis_x_wire")
            }
            HarnessBodyClass::Sheath { seg_id } | HarnessBodyClass::SheathCuff { seg_id } => {
                if vol <= 1.0
                    && let Some(c) = center
                    && let Some(tags) = seg_clips.get(seg_id.as_str())
                {
                    for tag in tags {
                        if let Some((ClipKind::Grommet, host, c_orig)) = clip_meta.get(tag)
                            && host.as_deref() == Some(ob)
                            && c.distance(*c_orig) <= 10.0
                        {
                            return None;
                        }
                    }
                }
                Some("chassis_x_sheath")
            }
            HarnessBodyClass::BundleSegment { seg_id } => {
                if vol <= 1.5
                    && let Some(c) = center
                    && let Some(&(n0, n1)) = seg_endpoints.get(seg_id.as_str())
                {
                    for nid in [n0, n1] {
                        if let Some(ResolvedNodeKind::Port { refdes, .. }) = route.nodes.get(nid).map(|n| &n.kind)
                            && let Some((host, p_orig, stub, _)) = port_meta.get(refdes)
                            && host.as_deref() == Some(ob)
                            && c.distance(*p_orig) <= stub + 3.0
                        {
                            return None;
                        }
                    }
                }
                Some("chassis_x_segment")
            }
            HarnessBodyClass::BranchBoot { .. } => Some("chassis_x_boot"),
            HarnessBodyClass::Other => Some("chassis_x_harness"),
        }
    };

    // =========================================================================
    // PASS 1: ALL harness solids (`route.bodies`) × ALL non-harness `chassis_bodies`
    // =========================================================================
    if !other_bodies.is_empty() {
        // Pre-exclude unconditionally exempt Pass 1 pairs (AABB-filtered) so solidcore skips them.
        let mut pass1_exclude: Vec<Value> = Vec::new();
        for hb in &all_harness_existing {
            let Some(hbb) = existing_non_mesh.get(hb.as_str()) else { continue };
            let exempt_host: Option<&str> = match body_classes.get(hb.as_str()) {
                Some(HarnessBodyClass::ClipHardware { tag, is_strap }) => clip_meta.get(tag).and_then(|(k, host, _)| {
                    (matches!(k, ClipKind::Grommet) || (matches!(k, ClipKind::FirTree) && !*is_strap))
                        .then_some(host.as_deref())
                        .flatten()
                }),
                Some(HarnessBodyClass::PortHardware { refdes }) => port_meta.get(refdes).and_then(|(host, _, _, _)| host.as_deref()),
                _ => None,
            };
            if let Some(ob) = exempt_host
                && let Some(obb) = existing_non_mesh.get(ob)
                && aabbs_overlap(hbb, obb)
                && pass1_exclude.len() < 9_500
            {
                pass1_exclude.push(json!([hb, ob]));
            }
        }

        let reply = super::interference::interference(
            s,
            &json!({ "bodies": all_harness_existing, "against": other_bodies, "exclude_pairs": pass1_exclude }),
        )?;
        coverage.record(&route.name, pose_label, "chassis", &reply)?;
        for o in reply.get("interferences").and_then(Value::as_array).into_iter().flatten() {
            let a = get_str(o, "a");
            let b = get_str(o, "b");
            let (hb, ob) = if all_harness_set.contains(a.as_str()) { (a, b) } else { (b, a) };
            let vol = o.get("volume_mm3").and_then(Value::as_f64).unwrap_or(f64::INFINITY);
            let center = parse_point3(o.get("center"));
            if let Some(pair_class) = evaluate_pass1_overlap(&hb, &ob, vol, center) {
                hits.push(ClearanceHit {
                    harness_body: hb,
                    other_body: ob,
                    pose: pose_label.map(str::to_string),
                    distance_mm: 0.0,
                    required_clearance_mm: clearance_mm,
                    overlap: true,
                    volume_mm3: vol.is_finite().then_some(vol),
                    point: center.map(|c| [c.x, c.y, c.z]),
                    pair_class: Some(pair_class.to_string()),
                });
            }
        }

        coverage.finish_overlaps(hits.len());

        // When caller requests positive non-zero `clearance_mm`, also check near-misses `< clearance_mm`
        // for swept wire/sheath bodies against chassis bodies (without flagging flush-mounted clip seating).
        if clearance_mm > 1e-6 && !seg_bodies.is_empty() {
            let checked = super::clearance::clearance(
                s,
                &json!({ "bodies": seg_bodies, "against": other_bodies, "clearance": clearance_mm }),
                "harness.check",
                None,
            )?;
            let reply = serde_json::to_value(&checked.reply).map_err(|e| bad("harness.check", e.to_string()))?;
            coverage.record(&route.name, pose_label, "near", &reply)?;
            for n in reply.get("near").and_then(Value::as_array).into_iter().flatten() {
                if let Some(d) = n.get("distance_mm").and_then(Value::as_f64)
                    && d < clearance_mm
                {
                    let a = get_str(n, "a");
                    let b = get_str(n, "b");
                    let (hb, ob) = if all_harness_set.contains(a.as_str()) { (a, b) } else { (b, a) };
                    let near_pt = parse_point3(n.get("from")).or_else(|| parse_point3(n.get("to")));
                    let in_port_zone = near_pt.is_some_and(|pt| in_contact_zone(&route.contact_zones, pt));
                    let in_validated_clip_host_zone = near_pt.is_some_and(|pt| {
                        route.clip_contact_zones.iter().any(|(tag, center, radius)| {
                            pt.distance(*center) <= *radius
                                && clip_host_bodies.get(tag.as_str()).is_some_and(|host| host == ob.as_str())
                        })
                    });
                    if in_port_zone || in_validated_clip_host_zone {
                        continue;
                    }
                    let pair_class = match body_classes.get(hb.as_str()) {
                        Some(HarnessBodyClass::Wire { .. }) => "chassis_x_wire",
                        Some(HarnessBodyClass::Sheath { .. } | HarnessBodyClass::SheathCuff { .. }) => "chassis_x_sheath",
                        _ => "chassis_x_segment",
                    };
                    hits.push(ClearanceHit {
                        harness_body: hb,
                        other_body: ob,
                        pose: pose_label.map(str::to_string),
                        distance_mm: d,
                        required_clearance_mm: clearance_mm,
                        overlap: false,
                        volume_mm3: None,
                        point: near_pt.map(|p| [p.x, p.y, p.z]),
                        pair_class: Some(pair_class.to_string()),
                    });
                }
            }
        }
    } else {
        coverage.empty_pass(&route.name, pose_label, "chassis");
    }
    if clearance_mm > 1e-6 && (other_bodies.is_empty() || seg_bodies.is_empty()) {
        coverage.empty_pass(&route.name, pose_label, "near");
    }

    // =========================================================================
    // PASS 2: Intra-harness ALL-PAIRS (`route.bodies × route.bodies`, `vol >= 0.25 mm³`)
    // =========================================================================
    let prior_hits = hits.len();
    if all_harness_existing.len() >= 2 {
        let is_unconditionally_exempt_pass2 = |ca: &HarnessBodyClass, cb: &HarnessBodyClass| -> bool {
            use HarnessBodyClass::*;
            match (ca, cb) {
                // 1. Same hardware assembly (clip body <-> strap/cushion/standoff, port <-> nut/sleeve/shell, sheath <-> cuff)
                //    or explicitly `mate_with` (`===`) mated connector halves across a bulkhead disconnect.
                (ClipHardware { tag: ta, .. }, ClipHardware { tag: tb, .. }) if ta == tb => true,
                (PortHardware { refdes: ra }, PortHardware { refdes: rb })
                    if ra == rb || mated_ports.contains(&(ra.clone(), rb.clone())) =>
                {
                    true
                }
                (Sheath { seg_id: sa }, SheathCuff { seg_id: sb }) | (SheathCuff { seg_id: sa }, Sheath { seg_id: sb }) if sa == sb => true,
                // NOTE: Own wire <-> own sheath/cuff is NEVER exempted! Both `:sheath_<seg_id>` and
                // `:sheath_cuff_<seg_id>_{a,b}` are true hollow annular tubes (`0.0 mm³` when owned
                // wires stay inside the bore); piercing the wall fails P0 `wire_pierces_own_sheath`!
                // 4. Own port hardware <-> own terminating wire (or legacy BundleSegment terminating at that port).
                (PortHardware { refdes }, Wire { wire_idx }) | (Wire { wire_idx }, PortHardware { refdes })
                    if route.wires[*wire_idx].from_refdes == *refdes || route.wires[*wire_idx].to_refdes == *refdes =>
                {
                    true
                }
                (PortHardware { refdes }, BundleSegment { seg_id }) | (BundleSegment { seg_id }, PortHardware { refdes }) => {
                    seg_endpoints.get(seg_id.as_str()).is_some_and(|&(n0, n1)| {
                        [n0, n1].iter().any(|&nid| {
                            matches!(route.nodes.get(nid).map(|n| &n.kind), Some(ResolvedNodeKind::Port { refdes: r, .. }) if r == refdes)
                        })
                    })
                }
                // Legacy Bundle-mode BranchBoot <-> incident BundleSegment.
                (BranchBoot { node_id }, BundleSegment { seg_id }) | (BundleSegment { seg_id }, BranchBoot { node_id }) => {
                    seg_endpoints.get(seg_id.as_str()).is_some_and(|&(n0, n1)| n0 == node_id || n1 == node_id)
                }
                // 6c. Co-bundled wires of the SAME Twisted/Braided cable sharing a segment.
                (Wire { wire_idx: ia }, Wire { wire_idx: ib }) => {
                    let wa = &route.wires[*ia];
                    let wb = &route.wires[*ib];
                    wa.cable_id == wb.cable_id
                        && matches!(wa.lay_mode, WireLayMode::Twisted | WireLayMode::Braided)
                        && matches!(wb.lay_mode, WireLayMode::Twisted | WireLayMode::Braided)
                        && !wire_seg_sets[*ia].is_disjoint(&wire_seg_sets[*ib])
                }
                _ => false,
            }
        };

        let mut pass2_exclude: Vec<Value> = Vec::new();
        for i in 0..all_harness_existing.len() {
            let a_name = &all_harness_existing[i];
            let Some(abb) = existing_non_mesh.get(a_name.as_str()) else { continue };
            let Some(ca) = body_classes.get(a_name.as_str()) else { continue };
            for b_name in &all_harness_existing[(i + 1)..] {
                let Some(bbb) = existing_non_mesh.get(b_name.as_str()) else { continue };
                if !aabbs_overlap(abb, bbb) {
                    continue;
                }
                let Some(cb) = body_classes.get(b_name.as_str()) else { continue };
                if is_unconditionally_exempt_pass2(ca, cb) && pass2_exclude.len() < 9_500 {
                    pass2_exclude.push(json!([a_name, b_name]));
                }
            }
        }

        let reply = super::interference::interference(
            s,
            &json!({ "bodies": all_harness_existing, "exclude_pairs": pass2_exclude }),
        )?;
        coverage.record(&route.name, pose_label, "internal", &reply)?;
        for o in reply.get("interferences").and_then(Value::as_array).into_iter().flatten() {
            let a = get_str(o, "a");
            let b = get_str(o, "b");
            let vol = o.get("volume_mm3").and_then(Value::as_f64).unwrap_or(0.0);
            if vol < MIN_OVERLAP_VOL_MM3 {
                continue;
            }
            let center = parse_point3(o.get("center"));
            let ca = body_classes.get(a.as_str()).unwrap_or(&HarnessBodyClass::Other);
            let cb = body_classes.get(b.as_str()).unwrap_or(&HarnessBodyClass::Other);
            if is_unconditionally_exempt_pass2(ca, cb) {
                continue;
            }

            use HarnessBodyClass::*;
            let pair_class_opt: Option<&'static str> = match (ca, cb) {
                // 2. ClipHardware × Wire: own clip exempt ONLY if the overlapping wire piece belongs to
                //    a segment owned by `tag` AND vol <= 1.0 mm³; > 1.0 mm³ -> P0 own_clip_bite!
                //    A non-owned returning leg of the same wire NEVER receives the own-clip exemption.
                (ClipHardware { tag, is_strap }, Wire { wire_idx }) | (Wire { wire_idx }, ClipHardware { tag, is_strap }) => {
                    let owns_at_hit = wire_clips.get(*wire_idx).is_some_and(|cs| cs.contains(tag))
                        && route
                            .wires
                            .get(*wire_idx)
                            .is_some_and(|w| clip_owned_segs.get(tag.as_str()).is_some_and(|segs| wire_owns_clip_at_point(w, segs, center)));
                    if owns_at_hit {
                        if vol <= 1.0 { None } else { Some("own_clip_bite") }
                    } else {
                        Some(if *is_strap { "clip_strap_x_wire" } else { "clip_body_x_wire" })
                    }
                }
                // 2b. ClipHardware × Sheath/Cuff: own clip exempt ONLY if vol <= 1.0 mm³; > 1.0 mm³ -> P0 own_clip_bite!
                (ClipHardware { tag, is_strap }, Sheath { seg_id } | SheathCuff { seg_id })
                | (Sheath { seg_id } | SheathCuff { seg_id }, ClipHardware { tag, is_strap }) => {
                    if seg_clips.get(seg_id.as_str()).is_some_and(|cs| cs.contains(tag)) {
                        if vol <= 1.0 { None } else { Some("own_clip_bite") }
                    } else {
                        Some(if *is_strap { "clip_strap_x_sheath" } else { "clip_body_x_sheath" })
                    }
                }
                (ClipHardware { tag, is_strap }, BundleSegment { seg_id }) | (BundleSegment { seg_id }, ClipHardware { tag, is_strap }) => {
                    if seg_clips.get(seg_id.as_str()).is_some_and(|cs| cs.contains(tag)) {
                        if vol <= 1.0 { None } else { Some("own_clip_bite") }
                    } else {
                        Some(if *is_strap { "clip_strap_x_wire" } else { "clip_body_x_wire" })
                    }
                }
                (ClipHardware { is_strap, .. }, PortHardware { .. }) | (PortHardware { .. }, ClipHardware { is_strap, .. }) => {
                    Some(if *is_strap { "clip_strap_x_port" } else { "clip_body_x_port" })
                }
                (ClipHardware { .. }, ClipHardware { .. }) => Some("clip_x_clip"),
                (PortHardware { refdes }, Wire { wire_idx }) | (Wire { wire_idx }, PortHardware { refdes }) => {
                    // Exempt ONLY when wire terminates at a port `rb` explicitly mated (`===`) to `refdes`
                    // AND intersection centroid is strictly within `stub_length(rb) + 3.0 mm` of `rb`.
                    let w = &route.wires[*wire_idx];
                    let mated_stub_contact = center.is_some_and(|c| {
                        [&w.from_refdes, &w.to_refdes].iter().any(|&rb| {
                            mated_ports.contains(&(refdes.clone(), rb.clone()))
                                && port_meta.get(rb).is_some_and(|(_, p_orig, stub, _)| c.distance(*p_orig) <= stub + 3.0)
                        })
                    });
                    if mated_stub_contact { None } else { Some("port_x_wire") }
                }
                (PortHardware { .. }, Sheath { .. } | SheathCuff { .. }) | (Sheath { .. } | SheathCuff { .. }, PortHardware { .. }) => {
                    Some("port_x_sheath")
                }
                (PortHardware { .. }, PortHardware { .. }) => Some("port_x_port"),
                // 3. Wire × Sheath/Cuff:
                //    - Own sheath/cuff: ZERO exemption! Hollow annular bore has 0.0 mm³ when wire
                //      stays cleanly inside; any wall piercing (`vol >= 0.25 mm³`) -> hard P0 `wire_pierces_own_sheath`!
                //    - Foreign sheath/cuff: exempt ONLY when centroid <= 5.0 mm of a shared Branch node.
                (Wire { wire_idx }, Sheath { seg_id } | SheathCuff { seg_id })
                | (Sheath { seg_id } | SheathCuff { seg_id }, Wire { wire_idx }) => {
                    if wire_seg_sets[*wire_idx].contains(seg_id.as_str()) {
                        Some("wire_pierces_own_sheath")
                    } else {
                        let near_shared_branch = center.is_some_and(|c| {
                            seg_endpoints.get(seg_id.as_str()).is_some_and(|&(n0, n1)| {
                                [n0, n1].iter().any(|&nid| {
                                    wire_branches[*wire_idx].contains(nid)
                                        && branch_pos.get(nid).is_some_and(|&bp| c.distance(bp) <= 5.0)
                                })
                            })
                        });
                        if near_shared_branch { None } else { Some("sheath_x_wire") }
                    }
                }
                // 5. Sheath × Sheath: exempt ONLY different segments sharing a node AND centroid <= 4.0 mm of that node!
                (Sheath { seg_id: sa } | SheathCuff { seg_id: sa }, Sheath { seg_id: sb } | SheathCuff { seg_id: sb }) => {
                    let near_shared_node = sa != sb
                        && center.is_some_and(|c| {
                            if let (Some(&(a0, a1)), Some(&(b0, b1))) = (seg_endpoints.get(sa.as_str()), seg_endpoints.get(sb.as_str())) {
                                [a0, a1].iter().any(|&na| {
                                    (na == b0 || na == b1) && node_pos.get(na).is_some_and(|&np| c.distance(np) <= 4.0)
                                })
                            } else {
                                false
                            }
                        });
                    if near_shared_node { None } else { Some("sheath_x_sheath") }
                }
                // 6. Wire × Wire: exempt ONLY for (a) stacked 1-pin RingLug <= stub+3 mm, OR (b) shared Branch <= 5 mm!
                (Wire { wire_idx: ia }, Wire { wire_idx: ib }) => {
                    let wa = &route.wires[*ia];
                    let wb = &route.wires[*ib];
                    let near_stacked_ring_lug = center.is_some_and(|c| {
                        [&wa.from_refdes, &wa.to_refdes].iter().any(|&pa| {
                            (pa == &wb.from_refdes || pa == &wb.to_refdes)
                                && port_meta
                                    .get(pa)
                                    .is_some_and(|(_, p_orig, stub, is_ring)| *is_ring && c.distance(*p_orig) <= stub + 3.0)
                        })
                    });
                    let near_shared_branch = center.is_some_and(|c| {
                        wire_branches[*ia]
                            .intersection(&wire_branches[*ib])
                            .any(|&nid| branch_pos.get(nid).is_some_and(|&bp| c.distance(bp) <= 5.0))
                    });
                    if near_stacked_ring_lug || near_shared_branch { None } else { Some("wire_x_wire") }
                }
                (BundleSegment { seg_id: sa }, BundleSegment { seg_id: sb }) => {
                    let near_shared_node = center.is_some_and(|c| {
                        if let (Some(&(a0, a1)), Some(&(b0, b1))) = (seg_endpoints.get(sa.as_str()), seg_endpoints.get(sb.as_str())) {
                            [a0, a1].iter().any(|&na| {
                                (na == b0 || na == b1) && node_pos.get(na).is_some_and(|&np| c.distance(np) <= 4.0)
                            })
                        } else {
                            false
                        }
                    });
                    if near_shared_node { None } else { Some("wire_x_wire") }
                }
                _ => Some("harness_x_harness"),
            };

            if let Some(pair_class) = pair_class_opt {
                hits.push(ClearanceHit {
                    harness_body: a,
                    other_body: b,
                    pose: pose_label.map(str::to_string),
                    distance_mm: 0.0,
                    required_clearance_mm: clearance_mm,
                    overlap: true,
                    volume_mm3: Some(vol),
                    point: center.map(|c| [c.x, c.y, c.z]),
                    pair_class: Some(pair_class.to_string()),
                });
            }
        }
        coverage.finish_overlaps(hits.len() - prior_hits);
    } else {
        coverage.empty_pass(&route.name, pose_label, "internal");
    }

    // =========================================================================
    // PASS 2b: Companion Radial-Containment Check for Own Sheath
    // Catches the degenerate case where an owned wire bows completely OUTSIDE `r_outer`
    // across the interior of its hollow sheath without touching the wall (`0.0 mm³` B-Rep).
    // =========================================================================
    // A failed sweep or a hidden sleeve can be absent from both the scene and
    // sheath_bodies. Start with the authored coverings so those gaps are visible.
    let sheath_prefix = format!("{}:sheath_", route.name);
    let mut sheaths = route.sheath_bodies.clone();
    if matches!(route.wire_mode, WireRenderMode::Individual) {
        for segment in route.segments.iter().filter(|seg| seg.covering.is_some()) {
            let name = format!("{sheath_prefix}{}", segment.id);
            if !sheaths.contains(&name) {
                sheaths.push(name);
            }
        }
    }
    if !sheaths.is_empty() {
        let seg_by_id: BTreeMap<&str, &solidcraft_feature_harness::spline_graph::EvaluatedSegment> =
            route.segments.iter().map(|seg| (seg.id.as_str(), seg)).collect();
        let body_by_name: BTreeMap<&str, &solidcraft_kernel::Body> =
            ws.bodies.iter().filter(|b| !b.body.is_mesh()).map(|b| (b.name.as_str(), &b.body)).collect();

        // Pre-sample wire centerlines once for radial containment checks.
        let wire_pts_cache: Vec<_> = route
            .wires
            .iter()
            .map(|w| {
                let mut pts = Vec::new();
                for piece in &w.pieces {
                    for k in 0..=8 {
                        let t = f64::from(k) / 8.0;
                        let p = match piece {
                            solidcraft_feature_harness::spline_graph::CenterlinePiece::Line { a, b } => {
                                let va = Vec3::new(a[0], a[1], a[2]);
                                let vb = Vec3::new(b[0], b[1], b[2]);
                                va + (vb - va) * t
                            }
                            solidcraft_feature_harness::spline_graph::CenterlinePiece::CubicBezier { ctrl } => {
                                let u = 1.0 - t;
                                let c0 = Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]);
                                let c1 = Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]);
                                let c2 = Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]);
                                let c3 = Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]);
                                c0 * (u * u * u) + c1 * (3.0 * u * u * t) + c2 * (3.0 * u * t * t) + c3 * (t * t * t)
                            }
                        };
                        pts.push(p);
                    }
                }
                pts
            })
            .collect();
        let results = solidcraft_kernel::map_with_local_pools(&sheaths, usize::MAX, |sb_name| {
            let mut findings = Vec::new();
            let Some(seg_id) = sb_name.strip_prefix(&sheath_prefix) else {
                return Ok(Err(std::borrow::Cow::Borrowed("unknown segment name")));
            };
            let Some(&seg) = seg_by_id.get(seg_id) else {
                return Ok(Err(std::borrow::Cow::Borrowed("missing segment")));
            };
            let Some(&sheath_body) = body_by_name.get(sb_name.as_str()) else {
                let reason = route
                    .sheath_failures
                    .get(seg_id)
                    .map_or(std::borrow::Cow::Borrowed("missing sheath solid"), |r| std::borrow::Cow::Owned(r.detail()));
                return Ok(Err(reason));
            };
            if !route.wires.iter().any(|w| w.segment_ids.iter().any(|sid| sid == seg_id)) {
                return Ok(Err(std::borrow::Cow::Borrowed("no routed wire samples for covering")));
            }
            let samples = sample_segment_polyline(seg, 4.0);
            if samples.len() < 3 {
                return Ok(Err(std::borrow::Cow::Borrowed("too few samples")));
            }
            let scan_max = (max_allowed_sheath_radius_mm(seg) + 12.0).clamp(18.0, 40.0);
            let probe = route.sheath_probes.get(seg_id);
            let seed = probe.map_or_else(|| effective_covered_radius_mm(seg), |p| p.radius_mm);
            let mut r_outer_actual = 0.0_f64;
            let n_samp = samples.len();
            let probe_indices = [n_samp / 2, n_samp / 3, (2 * n_samp) / 3, n_samp / 4, (3 * n_samp) / 4];
            // An asymmetric cut can leave the entire sleeve outside the five
            // nominal stations. Keep those stations as a fallback.
            let nominal = probe_indices.iter().filter_map(|&i| samples.get(i).map(|&(p, t, _)| (p, t)));
            for (mid_pt, mid_tan) in probe.iter().map(|p| (p.center, p.tangent)).chain(nominal) {
                let Some(mid_t) = unit_dir(mid_tan) else { continue };
                let (mu, mv) = plane_basis(mid_t, None);
                for dir in [mu, mu * -1.0, mv, mv * -1.0] {
                    if let Some(radius) = outer_wall(seed, scan_max, |r| sheath_body.contains(mid_pt + dir * r)) {
                        r_outer_actual = r_outer_actual.max(radius);
                    }
                }
                if r_outer_actual > 0.4 {
                    break;
                }
            }
            if r_outer_actual <= 0.4 {
                return Ok(Err(std::borrow::Cow::Borrowed("wall not located")));
            }
            let r_probe = (r_outer_actual - 0.30).max(0.25);
            // Keep strictly interior centerline stations actually enclosed by the trimmed sheath solid.
            let mut stations: Vec<_> = samples
                .iter()
                .filter_map(|&(sp, st, s_mm)| {
                    if s_mm < 2.0 || s_mm > seg.arc_length_mm - 2.0 {
                        return None;
                    }
                    let tu = unit_dir(st)?;
                    let (su, sv) = plane_basis(tu, None);
                    Some((sp, tu, su * r_probe, sv * r_probe))
                })
                .collect();
            if let Some(p) = probe {
                let (u, v) = plane_basis(p.tangent, None);
                stations.push((p.center, p.tangent, u * r_probe, v * r_probe));
            }
            // Batch the first ray through one classifier. On a batch error use
            // the original scalar probe, including all three alternate rays.
            let points: Vec<_> = stations.iter().map(|&(sp, _, u, _)| sp + u).collect();
            let classes = sheath_body.classify_points(&points).ok();
            let interior_stations: Vec<_> = stations
                .iter()
                .enumerate()
                .filter_map(|(i, &(sp, tu, u, v))| {
                    let hit = classes
                        .as_ref()
                        .and_then(|cs| cs.get(i))
                        .map_or_else(|| sheath_body.contains(sp + u), |class| !matches!(class, solidcraft_kernel::PointClass::Outside));
                    (hit || sheath_body.contains(sp - u) || sheath_body.contains(sp + v) || sheath_body.contains(sp - v)).then_some((sp, tu))
                })
                .collect();
            if interior_stations.is_empty() {
                return Ok(Err(std::borrow::Cow::Borrowed("no interior stations")));
            }
            for (w_idx, w) in route.wires.iter().enumerate() {
                if !w.segment_ids.iter().any(|sid| sid == seg_id) {
                    continue;
                }
                let wb_name = format!("{}:wire_{}", route.name, w.sanitized_id());
                let already_flagged = hits.iter().any(|h| {
                    h.pair_class.as_deref() == Some("wire_pierces_own_sheath")
                        && ((h.harness_body == wb_name && h.other_body == *sb_name)
                            || (h.harness_body == *sb_name && h.other_body == wb_name))
                });
                if already_flagged {
                    continue;
                }
                let Some(wpts) = wire_pts_cache.get(w_idx) else {
                    return Ok(Err(std::borrow::Cow::Borrowed("missing wire")));
                };
                if wpts.is_empty() {
                    return Ok(Err(std::borrow::Cow::Borrowed("missing wire samples")));
                }
                let wire_r = (w.od_mm * 0.5).max(0.25);
                for &(sp, tu) in &interior_stations {
                    let mut best_d = f64::INFINITY;
                    let mut best_wp = sp;
                    for &wp in wpts.iter() {
                        let d = sp.distance(wp);
                        if d < best_d {
                            best_d = d;
                            best_wp = wp;
                        }
                    }
                    let rel = best_wp - sp;
                    let ax = rel.dot(tu).abs();
                    let perp = (rel - tu * rel.dot(tu)).length();
                    if ax < 6.0 && perp > r_outer_actual + wire_r + 0.5 {
                        findings.push(ClearanceHit {
                            harness_body: wb_name,
                            other_body: sb_name.clone(),
                            pose: pose_label.map(str::to_string),
                            distance_mm: 0.0,
                            required_clearance_mm: clearance_mm,
                            overlap: true,
                            volume_mm3: None,
                            point: Some([best_wp.x, best_wp.y, best_wp.z]),
                            pair_class: Some("wire_pierces_own_sheath".to_string()),
                        });
                        break;
                    }
                }
            }
            Ok(Ok(findings))
        });
        let pass = coverage.passes.last_mut().ok_or_else(|| EngineError::Other("missing internal clearance pass".into()))?;
        for (name, result) in sheaths.iter().zip(results) {
            match result? {
                Ok(found) => {
                    pass.sheaths_checked += 1;
                    hits.extend(found);
                }
                Err(reason) => {
                    pass.sheaths_skipped.push(format!("{name}: {reason}"));
                    pass.complete = false;
                    coverage.complete = false;
                }
            }
        }
    }

    if !route.failed_sheath_segments.is_empty() {
        let pass = coverage.passes.last_mut().ok_or_else(|| EngineError::Other("missing internal clearance pass".into()))?;
        for seg_id in &route.failed_sheath_segments {
            let prefix_tag = format!("{}:sheath_{seg_id}:", route.name);
            let detail = route
                .sheath_failures
                .get(seg_id)
                .map_or_else(|| "missing required sheath or peeled cuff solid".to_string(), SheathFailureReason::detail);
            let full_entry = format!("{prefix_tag} {detail}");
            if !pass.sheaths_skipped.iter().any(|entry| entry == &full_entry) {
                pass.sheaths_skipped.push(full_entry);
                pass.complete = false;
                coverage.complete = false;
            }
        }
    }

    if !missing_wires.is_empty()
        && let Some(passes_slice) = coverage.passes.get_mut(passes_before..)
    {
        for pass in passes_slice {
            if pass.pass == "chassis" || pass.pass == "internal" || pass.pass == "near" {
                pass.complete = false;
                for wb in &missing_wires {
                    if !pass.unchecked.iter().any(|v| v.as_str() == Some(wb.as_str())) {
                        pass.unchecked.push(Value::String(wb.clone()));
                    }
                }
            }
        }
    }

    Ok(hits)
}

fn eval_piece_at(piece: &CenterlinePiece, t: f64) -> Vec3 {
    match piece {
        CenterlinePiece::Line { a, b } => {
            let va = Vec3::new(a[0], a[1], a[2]);
            let vb = Vec3::new(b[0], b[1], b[2]);
            va + (vb - va) * t
        }
        CenterlinePiece::CubicBezier { ctrl } => {
            let u = 1.0 - t;
            let c0 = Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]);
            let c1 = Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]);
            let c2 = Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]);
            let c3 = Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]);
            c0 * (u * u * u) + c1 * (3.0 * u * u * t) + c2 * (3.0 * u * t * t) + c3 * (t * t * t)
        }
    }
}

/// True iff the wire piece(s) nearest `pt` belong to a segment in `owned_segs`
/// (fail-open to the existing `<= 1.0 mm³` own-clip gate when piece-owner metadata or `pt` is absent).
fn wire_owns_clip_at_point(wire: &EvaluatedWire, owned_segs: &BTreeSet<&str>, pt: Option<Vec3>) -> bool {
    if wire.pieces.is_empty() || wire.piece_segment_ids.is_empty() {
        return true;
    }
    let Some(target) = pt else { return true };
    let mut min_d = f64::INFINITY;
    let mut dists = Vec::with_capacity(wire.pieces.len());
    for piece in &wire.pieces {
        let mut best = f64::INFINITY;
        for t in [0.0_f64, 0.25, 0.5, 0.75, 1.0] {
            best = best.min(eval_piece_at(piece, t).distance(target));
        }
        min_d = min_d.min(best);
        dists.push(best);
    }
    if !min_d.is_finite() {
        return true;
    }
    for (idx, d) in dists.into_iter().enumerate() {
        if d <= min_d + 0.5 {
            let owned = match wire.piece_segment_ids.get(idx) {
                Some(owners) if !owners.is_empty() => owners.iter().any(|sid| owned_segs.contains(sid.as_str())),
                _ => true,
            };
            if owned {
                return true;
            }
        }
    }
    false
}

fn collect_wire_failures(route: &EvaluatedHarnessRoute, pose: Option<&str>, out: &mut Vec<Value>) {
    for (wire_id, reason) in &route.failed_wires {
        let san = sanitize_wire_id(wire_id);
        let mut obj = serde_json::Map::new();
        obj.insert("route".into(), json!(route.name));
        obj.insert("wire_id".into(), json!(wire_id));
        obj.insert("body".into(), json!(format!("{}:wire_{san}", route.name)));
        obj.insert("reason".into(), json!(reason));
        if let Some(p) = pose {
            obj.insert("pose".into(), json!(p));
        }
        out.push(Value::Object(obj));
    }
}

fn collect_sheath_failures(route: &EvaluatedHarnessRoute, pose: Option<&str>, out: &mut Vec<Value>) {
    for seg_id in &route.failed_sheath_segments {
        let mut obj = match route.sheath_failures.get(seg_id) {
            Some(reason) => {
                let mut map = match serde_json::to_value(reason) {
                    Ok(Value::Object(m)) => m,
                    _ => serde_json::Map::new(),
                };
                map.insert("reason".into(), json!(reason.code()));
                map.insert("detail".into(), json!(reason.detail()));
                map
            }
            None => {
                let mut map = serde_json::Map::new();
                map.insert("reason".into(), json!("unknown"));
                map.insert("detail".into(), json!("missing required sheath or peeled cuff solid"));
                map
            }
        };
        obj.insert("route".into(), json!(route.name));
        obj.insert("segment_id".into(), json!(seg_id));
        if let Some(p) = pose {
            obj.insert("pose".into(), json!(p));
        }
        out.push(Value::Object(obj));
    }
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

/// Measure local plate thickness (mm) straight into `body` from `surface_pt` opposite outward `normal`.
/// Returns `None` if `surface_pt` is not backed by solid material, or `Some(thickness_mm)` (capped at `20.0 mm`).
fn probe_panel_thickness_mm(body: &solidcraft_kernel::Body, surface_pt: Vec3, normal: Vec3) -> Option<f64> {
    let inward = if body.contains(surface_pt - normal * 0.25) {
        normal * -1.0
    } else if body.contains(surface_pt + normal * 0.25) {
        normal
    } else {
        return None;
    };
    let mut lo = 0.25_f64;
    let mut hi_opt: Option<f64> = None;
    for &step in &[0.5_f64, 1.0, 1.5, 2.05, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 12.0, 20.0] {
        if body.contains(surface_pt + inward * step) {
            lo = step;
        } else {
            hi_opt = Some(step);
            break;
        }
    }
    let Some(mut hi) = hi_opt else {
        return Some(20.0);
    };
    for _ in 0..8 {
        let mid = 0.5 * (lo + hi);
        if body.contains(surface_pt + inward * mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(0.5 * (lo + hi))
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
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    extra_reach_mm: f64,
    min_edge_margin_mm: f64,
) -> Result<(Vec<ClipAnchorViolation>, Vec<ClipMountingHole>, Vec<RestraintAdvisory>, BTreeMap<String, String>)> {
    let ws = index.world;
    let frame_bodies = index.frames.as_slice();

    let no_frame_context = frame_bodies.is_empty() && !ws.harness_clips.values().any(|clip| clip.owner_body.is_some());
    if no_frame_context && route.failed_sheath_segments.is_empty() {
        return Ok((Vec::new(), Vec::new(), Vec::new(), BTreeMap::new()));
    }

    // Record which clips explicitly specified `axis` (when omitted, `eval_harness_clip` defaults
    // `world_axis` to the face normal, so `clip_axis_tilted` must only fire on explicit axes).
    let explicit_axis_tags: BTreeSet<String> = s
        .doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::HarnessClip { spec } if spec.axis.is_some() => Some(spec.tag.clone()),
            _ => None,
        })
        .collect();

    // Collect every unique clip referenced by `route` along with its `ClipKind`, primary segment ID,
    // explicit axis (if declared), and largest actual swept outer OD (including any protective sheath!).
    let mut clips: BTreeMap<String, (Vec3, Option<Vec3>, Option<Vec3>, f64, f64, ClipKind, String)> = BTreeMap::new();
    let mut clip_owned_segs: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for seg in &route.segments {
        let seg_od = effective_covered_od_mm(seg).max(2.0);
        for cs in &seg.clip_stations {
            clip_owned_segs.entry(cs.tag.clone()).or_default().insert(seg.id.clone());
            if let Some(eval_clip) = ws.harness_clips.values().find(|c| c.tag == cs.tag) {
                let exp_ax = if explicit_axis_tags.contains(&cs.tag) { eval_clip.world_axis } else { None };
                clips
                    .entry(cs.tag.clone())
                    .and_modify(|e| e.4 = e.4.max(seg_od))
                    .or_insert((
                        eval_clip.world_origin,
                        eval_clip.world_axis.or(Some(seg.start_tangent)),
                        exp_ax,
                        eval_clip.max_bundle_od_mm,
                        seg_od,
                        eval_clip.clip_kind,
                        seg.id.clone(),
                    ));
            }
        }
        for nid in [&seg.from_node, &seg.to_node] {
            if let Some(node) = route.nodes.get(nid)
                && let ResolvedNodeKind::Clip { tag, axis, max_bundle_od_mm, .. } = &node.kind
            {
                clip_owned_segs.entry(tag.clone()).or_default().insert(seg.id.clone());
                let kind = ws.harness_clips.values().find(|c| c.tag == *tag).map_or(ClipKind::PClamp, |c| c.clip_kind);
                let exp_ax = if explicit_axis_tags.contains(tag) { *axis } else { None };
                clips
                    .entry(tag.clone())
                    .and_modify(|e| e.4 = e.4.max(seg_od))
                    .or_insert((node.position, axis.or(Some(seg.start_tangent)), exp_ax, *max_bundle_od_mm, seg_od, kind, seg.id.clone()));
            }
        }
    }

    let mut violations = Vec::new();
    let mut holes = Vec::new();
    let mut advisories = Vec::new();
    let mut clip_host_bodies: BTreeMap<String, String> = BTreeMap::new();

    for (tag, (clip_pos, clip_axis, explicit_axis, max_od, actual_od, clip_kind, seg_id)) in clips {
        let failed_segs: Vec<&str> = clip_owned_segs
            .get(&tag)
            .into_iter()
            .flatten()
            .filter(|sid| route.failed_sheath_segments.contains(sid.as_str()))
            .map(String::as_str)
            .collect();
        if !failed_segs.is_empty() {
            let host_name = route
                .clip_mounts
                .get(&tag)
                .and_then(|m| m.frame_body.clone())
                .or_else(|| ws.harness_clips.values().find(|c| c.tag == tag).and_then(|c| c.owner_body.clone()));
            let failed_desc: Vec<String> = failed_segs
                .iter()
                .map(|&sid| match route.sheath_failures.get(sid) {
                    Some(reason) => format!("{sid} ({})", reason.detail()),
                    None => sid.to_string(),
                })
                .collect();
            violations.push(ClipAnchorViolation {
                clip_tag: tag.clone(),
                kind: "missing_sheath".into(),
                distance_to_frame_mm: 0.0,
                max_reach_mm: 0.0,
                nearest_body: host_name,
                clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                bolt_point: None,
                message: format!(
                    "clip `{tag}` ({}) owns covered segment(s) [{}] whose outer sheath solid failed to emit — cannot verify clip anchoring, mounting holes, or host clearance exemptions",
                    clip_kind.as_str(),
                    failed_desc.join(", ")
                ),
            });
            continue;
        }
        if no_frame_context {
            continue;
        }
        let max_reach = (max_od * 0.5).max(actual_od * 0.5) + extra_reach_mm.max(2.0);
        // Validate the very same seat used to construct this route's hardware.
        // Do not search for a better-looking face on a neighbouring component.
        let clip = ws.harness_clips.values().find(|c| c.tag == tag);
        let owner = clip.and_then(|c| c.owner_body.as_deref());
        if clip_kind == ClipKind::PClamp
            && clip.and_then(|c| c.standoff_mm).is_none()
            && route.hardware_bodies.contains(&format!("{}:clip_{tag}_standoff", route.name))
        {
            advisories.push(RestraintAdvisory {
                clip_tag: tag.clone(),
                clip_kind,
                segment_id: seg_id.clone(),
                reason: "unspecified_standoff".into(),
                message: format!("P-clamp `{tag}` generated a spacer without an explicit standoff_mm. Verify the spacer stack before fabrication."),
            });
        }
        let mount = route.clip_mounts.get(&tag);
        let candidates: Vec<_> = frame_bodies
            .iter()
            .filter_map(|&(name, body, _)| {
                let m = mount?;
                if m.frame_body.as_deref() != Some(name) || owner.is_some_and(|wanted| name != wanted) {
                    return None;
                }
                let dist = clip_pos.distance(m.surface_point);
                (dist <= max_reach).then_some((name, body, dist, m))
            })
            .collect();

        if candidates.is_empty() {
            // Find closest body within 400 mm purely for diagnostic context.
            let mut diag_body: Option<String> = None;
            let mut diag_dist = f64::INFINITY;
            for &(name, body, bb) in frame_bodies {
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
                    "clip `{tag}` has no valid mount on its resolved host within reach. Nearest frame solid is {:.1} mm away{} (max reach {:.1} mm)",
                    reported_dist,
                    diag_body.as_deref().map_or(String::new(), |b| format!(" `{b}`")),
                    max_reach
                ),
            });
            continue;
        }

        let axis_vec = clip_axis.and_then(unit_dir);
        let mut verified_hole: Option<ClipMountingHole> = None;
        let mut verified_seated_no_hole: Option<(String, f64, [f64; 3])> = None;
        let mut first_failure: Option<ClipAnchorViolation> = None;

        let mut check_standoff = |frame: &str, dist: f64, bolt: [f64; 3]| {
            // Verify surface-mounted restraints stand off far enough from their mounting face
            // so the swept wire/sheath outer radius cannot sink into the structural wall!
            let min_standoff_mm = min_clip_standoff_mm(clip_kind, actual_od);
            if clip_kind != ClipKind::Grommet && dist + 1e-6 < min_standoff_mm {
                violations.push(ClipAnchorViolation {
                    clip_tag: tag.clone(),
                    kind: "standoff_too_small".into(),
                    distance_to_frame_mm: dist,
                    max_reach_mm: min_standoff_mm,
                    nearest_body: Some(frame.to_string()),
                    clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                    bolt_point: Some(bolt),
                    message: format!(
                        "clip `{tag}` standoff from `{}` is {:.1} mm < required {:.1} mm (effective covered OD={:.1} mm) — increase clip `normal_offset` so bundle/sheath does not sink into mounting wall",
                        frame,
                        dist,
                        min_standoff_mm,
                        actual_od
                    ),
                });
            }
        };

        for (frame_name, frame_body, dist, seat) in candidates {
            let surface_pt = seat.surface_point;
            let normal = seat.surface_normal;

            // Only an actual grommet can issue a through-panel groove cutout.
            if clip_kind == ClipKind::Grommet {
                let alignment = seat.axis.dot(normal).abs();
                let offset = (clip_pos - surface_pt).dot(normal).abs();
                let limit = seat.panel_thickness_mm * 0.5 + 1.0;
                if alignment <= 0.70 || offset > limit {
                    first_failure = Some(ClipAnchorViolation {
                        clip_tag: tag.clone(),
                        kind: "grommet_unseated".into(),
                        distance_to_frame_mm: offset,
                        max_reach_mm: limit,
                        nearest_body: Some(frame_name.to_string()),
                        clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                        bolt_point: None,
                        message: format!(
                            "grommet `{tag}` on `{frame_name}` requires |axis dot normal| > 0.70 and offset <= {limit:.2} mm, got {alignment:.3} and {offset:.2} mm"
                        ),
                    });
                    continue;
                }
                let (u, v) = plane_basis(normal, None);
                let ring_r = (actual_od * 0.5 + 3.5).max(5.5);
                let mut backed_sides = 0_usize;
                for dir in [u, u * -1.0, v, v * -1.0] {
                    if point_backed_by_body(frame_body, surface_pt + dir * ring_r, normal) {
                        backed_sides += 1;
                    }
                }
                let center_backed = point_backed_by_body(frame_body, surface_pt, normal);
                if backed_sides >= 2 || center_backed {
                    verified_hole = Some(ClipMountingHole {
                        clip_tag: tag.clone(),
                        frame_body: frame_name.to_string(),
                        surface_point_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        hole_xyz_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        surface_normal: [normal.x, normal.y, normal.z],
                        clip_offset_mm: dist,
                        hole_diameter_mm: seat.groove_od_mm,
                        edge_margin_ok: true,
                        clip_kind: ClipKind::Grommet,
                        slot_size_mm: None,
                    });
                    break;
                }
                if clip_kind == ClipKind::Grommet {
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
                                "grommet `{tag}` on `{frame_name}` lacks solid panel surround around [{:.1}, {:.1}, {:.1}] — shift grommet onto backed sheet-metal/panel face",
                                surface_pt.x, surface_pt.y, surface_pt.z
                            ),
                        });
                    }
                    continue;
                }
            }

            // All surface-mounted restraints require solid host material directly beneath the saddle footprint.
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

            // Gate 1a (Hard P0): surface-mounted clip pass-through axis must lie parallel to its
            // mounting face (`|axis · normal| <= 0.12`, ~6.9°) so the saddle/clamp cannot skew into or off the rail.
            if let Some(ax) = explicit_axis.and_then(|a| a.normalized()) {
                let sin_tilt = ax.dot(normal).abs().clamp(0.0, 1.0);
                if sin_tilt > CLIP_AXIS_MAX_SIN_TILT {
                    let tilt_deg = sin_tilt.asin().to_degrees();
                    if first_failure.is_none() {
                        first_failure = Some(ClipAnchorViolation {
                            clip_tag: tag.clone(),
                            kind: "clip_axis_tilted".into(),
                            distance_to_frame_mm: tilt_deg,
                            max_reach_mm: CLIP_AXIS_MAX_SIN_TILT.asin().to_degrees(),
                            nearest_body: Some(frame_name.to_string()),
                            clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                            bolt_point: Some([surface_pt.x, surface_pt.y, surface_pt.z]),
                            message: format!(
                                "clip `{tag}` axis [{:.2}, {:.2}, {:.2}] tilts {tilt_deg:.1}° into/out of `{frame_name}` face normal [{:.2}, {:.2}, {:.2}] (|axis·n|={sin_tilt:.3} > {CLIP_AXIS_MAX_SIN_TILT:.2}) — align clip `axis` parallel to the mounting face",
                                ax.x, ax.y, ax.z, normal.x, normal.y, normal.z
                            ),
                        });
                    }
                    continue;
                }
            }

            // Probe both edges and corners of the actual flared foot, just inside the boundary
            // to avoid classifying exact contact on a rail edge as unsupported.
            let saddle = clip_kind == ClipKind::PrintedSaddle;
            let raw_half_w = if saddle { seat.base_half_w_mm } else { clip_footprint_lateral_half_width_mm(clip_kind, actual_od) };
            let probe_half_w = (raw_half_w - if saddle { 0.01 } else { 0.5 }).max(0.0);
            if probe_half_w > 0.25 {
                let (lat, axial) = plane_basis(normal, if saddle { seat.bolt_side_dir } else { axis_vec.and_then(|a| normal.cross(a).normalized()) });
                let u = lat * probe_half_w;
                let v = axial * (seat.base_half_len_mm - 0.01).max(0.0);
                let offsets = [u * -1.0, u, v, v * -1.0, u + v, u - v, v - u, (u + v) * -1.0];
                let mut probes = offsets.iter().take(if saddle { 8 } else { 2 }).map(|delta| surface_pt + *delta);
                if let Some(bad_pt) = probes.find(|&q| !point_backed_by_body(frame_body, q, normal)) {
                    if first_failure.is_none() {
                        first_failure = Some(ClipAnchorViolation {
                            clip_tag: tag.clone(),
                            kind: "clip_footprint_overhang".into(),
                            distance_to_frame_mm: raw_half_w * 2.0,
                            max_reach_mm: probe_half_w * 2.0,
                            nearest_body: Some(frame_name.to_string()),
                            clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                            bolt_point: Some([bad_pt.x, bad_pt.y, bad_pt.z]),
                            message: format!(
                                "clip `{tag}` ({}) base footprint ({:.1} mm wide, ±{probe_half_w:.1} mm probe) overhangs off `{frame_name}` near [{:.1}, {:.1}, {:.1}] — widen host rail/bracket or shift clip inboard",
                                clip_kind.as_str(),
                                raw_half_w * 2.0,
                                bad_pt.x,
                                bad_pt.y,
                                bad_pt.z
                            ),
                        });
                    }
                    continue;
                }
            }

            // Integral 3D-printed saddle: seated flush on printed wall with ZERO metal mounting holes!
            if clip_kind == ClipKind::PrintedSaddle {
                verified_seated_no_hole = Some((frame_name.to_string(), dist, [surface_pt.x, surface_pt.y, surface_pt.z]));
                break;
            }

            // Push-mount Ø6.5 mm fir-tree cable tie: single centered hole directly under saddle (0 bolts, no M4 lateral ear).
            // Enforce >= 5.5 mm center-to-edge margin (>= 2.25 mm solid wall around Ø6.5 mm / r = 3.25 mm hole).
            if clip_kind == ClipKind::FirTree {
                let ft_margin_mm = fir_tree_effective_edge_margin_mm(min_edge_margin_mm);
                let (mu, mv) = plane_basis(normal, None);
                let margin_ok = if ft_margin_mm > 0.0 {
                    [mu, mu * -1.0, mv, mv * -1.0]
                        .iter()
                        .all(|&d| point_backed_by_body(frame_body, surface_pt + d * ft_margin_mm, normal))
                } else {
                    true
                };
                if margin_ok {
                    verified_hole = Some(ClipMountingHole {
                        clip_tag: tag.clone(),
                        frame_body: frame_name.to_string(),
                        surface_point_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        hole_xyz_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        surface_normal: [normal.x, normal.y, normal.z],
                        clip_offset_mm: dist,
                        hole_diameter_mm: 6.5,
                        edge_margin_ok: true,
                        clip_kind: ClipKind::FirTree,
                        slot_size_mm: None,
                    });
                    break;
                }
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
                            "fir-tree tie `{tag}` Ø6.5 mm hole on `{frame_name}` at [{:.1}, {:.1}, {:.1}] violates {:.1} mm center-to-edge margin (>= 2.25 mm wall around Ø6.5 mm hole) — shift inboard",
                            surface_pt.x, surface_pt.y, surface_pt.z, ft_margin_mm
                        ),
                    });
                }
                continue;
            }

            // Sheet-metal dual-slot zip-tie bridge: 2x 4.5x2.0 mm laser slots straddling bundle (0 round bolt holes).
            // DFM: emit advisory if host plate thickness > 2.05 mm (narrow 2.0 mm slots violate laser cut-width on thick metal).
            if clip_kind == ClipKind::ZipTieBridge {
                let lateral_hint = axis_vec.and_then(|a| normal.cross(a).normalized());
                let (u, _) = plane_basis(normal, lateral_hint);
                let slot_half = 4.0_f64;
                let slots_backed =
                    point_backed_by_body(frame_body, surface_pt + u * slot_half, normal) && point_backed_by_body(frame_body, surface_pt - u * slot_half, normal);
                if slots_backed {
                    if let Some(thick_mm) = probe_panel_thickness_mm(frame_body, surface_pt, normal)
                        && let Some(adv) = check_zip_tie_bridge_thickness(&tag, frame_name, &seg_id, thick_mm)
                    {
                        advisories.push(adv);
                    }
                    verified_hole = Some(ClipMountingHole {
                        clip_tag: tag.clone(),
                        frame_body: frame_name.to_string(),
                        surface_point_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        hole_xyz_mm: [surface_pt.x, surface_pt.y, surface_pt.z],
                        surface_normal: [normal.x, normal.y, normal.z],
                        clip_offset_mm: dist,
                        hole_diameter_mm: 0.0,
                        edge_margin_ok: true,
                        clip_kind: ClipKind::ZipTieBridge,
                        slot_size_mm: Some([4.5, 2.0]),
                    });
                    break;
                }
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
                            "zip-tie bridge `{tag}` dual slots on `{frame_name}` at [{:.1}, {:.1}, {:.1}] overhang panel edge — shift inboard",
                            surface_pt.x, surface_pt.y, surface_pt.z
                        ),
                    });
                }
                continue;
            }

            // A stricter margin must reject an unsafe ear, never move the hole
            // to the opposite side while leaving the modeled ear in place.
            let offset = seat.bolt_side_dir.zip(seat.bolt_offset_mm);
            let fallback_bolt = offset.map_or(surface_pt, |(side, off)| surface_pt + side * off);
            let actual_c = seat.bolt_offset_mm.unwrap_or_default();
            if actual_c <= seat.min_bolt_offset_mm {
                // Insufficient ear reach must not mask a second, independent
                // standoff violation on this same seat. Neither grants a hole.
                check_standoff(frame_name, dist, [fallback_bolt.x, fallback_bolt.y, fallback_bolt.z]);
                first_failure = Some(ClipAnchorViolation {
                    clip_tag: tag.clone(),
                    kind: "fastener_envelope".into(),
                    distance_to_frame_mm: actual_c,
                    max_reach_mm: seat.min_bolt_offset_mm,
                    nearest_body: Some(frame_name.to_string()),
                    clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                    bolt_point: Some([fallback_bolt.x, fallback_bolt.y, fallback_bolt.z]),
                    message: format!("P-clamp `{tag}` C={actual_c:.3} mm must exceed {:.3} mm to clear the swept collar, washer and driver (conservative unthinned wall)", seat.min_bolt_offset_mm),
                });
                continue;
            }
            let chosen = offset.and_then(|(side, _)| {
                if !point_backed_by_body(frame_body, fallback_bolt, normal) {
                    return None;
                }
                let (u, v) = plane_basis(normal, Some(side));
                let margin_ok = min_edge_margin_mm <= 0.0
                    || [u, u * -1.0, v, v * -1.0].iter().all(|&d| point_backed_by_body(frame_body, fallback_bolt + d * min_edge_margin_mm, normal));
                Some((fallback_bolt, margin_ok))
            });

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
                        clip_kind: ClipKind::PClamp,
                        slot_size_mm: None,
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
            check_standoff(&hole.frame_body, hole.clip_offset_mm, hole.hole_xyz_mm);
            clip_host_bodies.insert(tag.clone(), hole.frame_body.clone());
            holes.push(hole);
        } else if let Some((frame_body, dist, sp_arr)) = verified_seated_no_hole {
            clip_host_bodies.insert(tag.clone(), frame_body.clone());
            let min_standoff_mm = min_clip_standoff_mm(ClipKind::PrintedSaddle, actual_od);
            if dist + 1e-6 < min_standoff_mm {
                violations.push(ClipAnchorViolation {
                    clip_tag: tag.clone(),
                    kind: "standoff_too_small".into(),
                    distance_to_frame_mm: dist,
                    max_reach_mm: min_standoff_mm,
                    nearest_body: Some(frame_body.clone()),
                    clip_point: [clip_pos.x, clip_pos.y, clip_pos.z],
                    bolt_point: Some(sp_arr),
                    message: format!(
                        "printed saddle `{tag}` standoff from `{frame_body}` is {:.1} mm < required {:.1} mm (covered radius {:.1} mm + 1.0 mm cradle floor; effective covered OD={:.1} mm) — increase clip `normal_offset`",
                        dist,
                        min_standoff_mm,
                        actual_od * 0.5,
                        actual_od
                    ),
                });
            }
        } else if let Some(fail) = first_failure {
            violations.push(fail);
        }
    }

    for failed in &violations {
        clip_host_bodies.remove(&failed.clip_tag);
    }
    Ok((violations, holes, advisories, clip_host_bodies))
}

/// Gate 2 (Hard P0): Measure each swept `:sheath_<seg_id>` solid's actual cross-sectional outer
/// radius via radial `Body::contains` probing along `(u, -u, v, -v)` at the segment midpoint and
/// fail P0 whenever `actual_r > effective_covered_radius_mm(seg) * 1.45 + 1.5 mm`.
fn check_sheath_inflation(s: &mut Session, route: &EvaluatedHarnessRoute) -> Result<Vec<SheathInflationViolation>> {
    if route.sheath_bodies.is_empty() {
        return Ok(Vec::new());
    }
    let ws = s.world_state()?;
    let prefix = format!("{}:sheath_", route.name);
    let seg_map: BTreeMap<&str, &solidcraft_feature_harness::spline_graph::EvaluatedSegment> =
        route.segments.iter().map(|seg| (seg.id.as_str(), seg)).collect();

    parallel_probes(&route.sheath_bodies, |sb_name| {
        let mut violations = Vec::new();
        let Some(seg_id) = sb_name.strip_prefix(&prefix) else { return violations };
        let Some(&seg) = seg_map.get(seg_id) else { return violations };
        let Some(mb) = ws.bodies.iter().find(|b| b.name == *sb_name) else { return violations };

        let expected_r = effective_covered_radius_mm(seg);
        let max_allowed = max_allowed_sheath_radius_mm(seg);

        // Probe the actual swept midpoint, falling back to the authored centerline.
        let samples = sample_segment_polyline(seg, 8.0);
        if samples.is_empty() {
            return violations;
        }
        let mid_idx = samples.len() / 2;
        let probe = route.sheath_probes.get(seg_id);
        let (mid_pt, mid_tan) = probe.map_or((samples[mid_idx].0, samples[mid_idx].1), |p| (p.center, p.tangent));
        let Some(tan_u) = unit_dir(mid_tan) else { return violations };
        let (u, v) = plane_basis(tan_u, None);

        // Probe outward radially from centerline along 4 orthogonal rays to measure the exact
        // outer wall radius of the swept hollow sheath tube (immune to tube curvature & AABB bloat).
        let scan_max = (max_allowed + 18.0).clamp(25.0, 45.0);
        // The sweep plan is a search hint only. Measure all four rays on the actual
        // solid and keep the independent nominal radius for the inflation check.
        let seed = probe.map_or(expected_r, |p| p.radius_mm);
        let measured_r = [u, u * -1.0, v, v * -1.0]
            .into_iter()
            .filter_map(|dir| outer_wall(seed, scan_max, |r| mb.body.contains(mid_pt + dir * r)))
            .fold(0.0_f64, f64::max);

        if measured_r > max_allowed + 1e-6 {
            violations.push(SheathInflationViolation {
                segment_id: seg.id.clone(),
                sheath_body: sb_name.clone(),
                actual_radius_mm: measured_r,
                expected_radius_mm: expected_r,
                max_allowed_radius_mm: max_allowed,
                message: format!(
                    "sheath `{sb_name}` on segment `{}` is over-inflated: swept outer radius {:.2} mm (Ø{:.1} mm) exceeds max {:.2} mm for expected covered radius {:.2} mm (Ø{:.1} mm) — check port pin fan-out or stray wire divergence inside the sleeve",
                    seg.id,
                    measured_r,
                    measured_r * 2.0,
                    max_allowed,
                    expected_r,
                    expected_r * 2.0
                ),
            });
        }
        violations
    })
}

/// Exact B-Rep port unplug/withdrawal clearance check for ports specifying `mating_clearance`.
fn check_port_unplug_clearance(
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    pose_label: Option<&str>,
) -> Result<Vec<PortExitViolation>> {
    let ws = index.world;
    let solids = index.frames.as_slice();
    if solids.is_empty() && index.meshes.is_empty() {
        return Ok(Vec::new());
    }

    parallel_probes(&route.nodes.values().collect::<Vec<_>>(), |&node| {
        let mut violations = Vec::new();
        let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, .. } = &node.kind else { return violations };
        let Some(port) = ws.harness_ports.values().find(|p| p.refdes == *refdes) else { return violations };
        let Some(req_clear) = port.mating_clearance_mm.filter(|&c| c > 0.5) else { return violations };
        let Some(dir) = unit_dir(*exit_dir) else { return violations };
        let seg_id =
            route.segments.iter().find(|seg| seg.from_node == node.id || seg.to_node == node.id).map_or_else(|| refdes.clone(), |seg| seg.id.clone());

        let start_d = (stub_length_mm * 0.35).max(2.5).min(req_clear * 0.5);
        if let Some((name, d)) = index.service_mesh(node.position, dir, 0.0, req_clear, 0.0) {
            let pt = node.position + dir * d;
            violations.push(PortExitViolation {
                refdes: refdes.clone(),
                segment_id: seg_id.clone(),
                pose: pose_label.map(str::to_string),
                kind: "unplug_unverified_mesh".into(),
                actual_mm: d,
                required_mm: req_clear,
                turn_angle_deg: None,
                point: [pt.x, pt.y, pt.z],
                message: format!("port `{refdes}` withdrawal corridor intersects mesh bounds of `{name}` at {d:.2} mm. Verify service access."),
            });
        }
        let steps = ((req_clear - start_d) / 3.0).ceil().max(1.0) as usize;
        'probe: for k in 0..=steps {
            let d = start_d + (req_clear - start_d) * (k as f64) / (steps as f64);
            let pt = node.position + dir * d;
            for &(name, body, bb) in solids {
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
        violations
    })
}

/// Exact B-Rep port exit-direction & RingLug bolt-wrench clearance verification:
/// 1. Catches `exit_dir` diving back into the port's own mounting solid (`exit_into_owner_body`).
/// 2. For `RingLug` ports, verifies overhead bolt/socket-wrench clearance along `+pad_normal` / `+stud_axis`
///    is not blocked by routed cables (`ring_lug_bolt_access_blocked`).
fn check_port_direction_and_access(
    s: &mut Session,
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    pose_label: Option<&str>,
) -> Result<Vec<PortExitViolation>> {
    let ws = index.world;
    let solids = index.frames.as_slice();
    let seg_body_set: BTreeSet<&str> = route.segment_bodies.iter().map(String::as_str).collect();
    let seg_solids: Vec<(&str, &solidcraft_kernel::Body, solidcraft_geom::Aabb3)> = ws
        .bodies
        .iter()
        .filter(|mb| seg_body_set.contains(mb.name.as_str()) && !mb.body.is_mesh())
        .filter_map(|mb| {
            Some((mb.name.as_str(), &mb.body, *index.bounds.get(mb.name.as_str())?))
        })
        .collect();

    parallel_probes(&route.nodes.values().collect::<Vec<_>>(), |&node| {
        let mut violations = Vec::new();
        let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, connector_id, pad_normal, .. } = &node.kind else { return violations };
        let Some(dir) = unit_dir(*exit_dir) else { return violations };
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
            for &(name, body, bb) in solids {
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
                // Account for multi-wire stacked ring lugs offset along `+stud_axis` so the
                // overhead socket-wrench probe starts cleanly above the top stacked lug jacket
                // rather than flagging the port's own stacked tangent wire!
                let mut lug_radii: Vec<f64> = route
                    .wires
                    .iter()
                    .filter(|w| w.from_refdes == *refdes || w.to_refdes == *refdes)
                    .map(|w| (w.od_mm * 0.5).max(0.25))
                    .collect();
                lug_radii.sort_by(|a, b| b.total_cmp(a));
                let stack_top_mm = if lug_radii.len() >= 2 {
                    let mut z_off = 0.0_f64;
                    let mut prev_r = 0.0_f64;
                    for (idx, &wr) in lug_radii.iter().enumerate() {
                        if idx > 0 {
                            z_off += prev_r + wr + 0.45;
                        }
                        prev_r = wr;
                    }
                    z_off + prev_r
                } else {
                    0.0
                };
                let mut d = 10.0_f64.max(stack_top_mm + probe_r + 1.5);
                let eff_wrench_reach = wrench_reach.max(d + 12.0);
                if let Some((name, distance)) = index.service_mesh(node.position, sa, d, eff_wrench_reach, probe_r) {
                    let pt = node.position + sa * distance;
                    violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg_id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "ring_lug_access_unverified_mesh".into(),
                        actual_mm: distance,
                        required_mm: eff_wrench_reach,
                        turn_angle_deg: None,
                        point: [pt.x, pt.y, pt.z],
                        message: format!("port `{refdes}` wrench corridor intersects mesh bounds of `{name}` at {distance:.2} mm. Verify tool access."),
                    });
                }
                'wrench: while d <= eff_wrench_reach + 1e-6 {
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
                for &(_, body, bb) in solids {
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
                    for &(_, body, bb) in solids {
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
        violations
    })
}

/// Exact B-Rep check ensuring zero static midair floating breakouts (`> 25 mm` from all solid
/// structure without a P-clamp within `60 mm`). Skipped when the document has zero non-harness solids.
fn check_floating_breakouts(index: &PoseBodyIndex<'_>, route: &EvaluatedHarnessRoute) -> Result<Vec<ClipAnchorViolation>> {
    let ws = index.world;
    let frame_bodies = index.frames.as_slice();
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

    parallel_probes(&route.nodes.iter().collect::<Vec<_>>(), |&(nid, node)| {
        let mut violations = Vec::new();
        if !matches!(node.kind, ResolvedNodeKind::Branch { .. }) {
            return violations;
        }
        let incident: Vec<_> = route.segments.iter().filter(|seg| seg.from_node == *nid || seg.to_node == *nid).collect();
        if incident.is_empty() || incident.iter().all(|seg| seg.is_dynamic) {
            return violations;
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
                return violations;
            }
        }

        // Supported if a P-clamp sits within 60 mm of the breakout node.
        if clip_positions.iter().any(|&cp| cp.distance(pos) <= MAX_CLIP_SUPPORT_DIST_MM + 1e-6) {
            return violations;
        }

        let mut nearest_dist = f64::INFINITY;
        let mut nearest_body: Option<String> = None;
        for &(name, body, bb) in frame_bodies {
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
        violations
    })
}

/// Exact B-Rep static mid-span floating-wire check: samples evaluated segment centerlines and flags
/// continuous static runs staying `> max_wire_standoff_mm` from ALL solid structure without a clip.
fn check_floating_wire_spans(
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    max_wire_standoff_mm: f64,
    max_floating_run_mm: f64,
) -> Result<Vec<FloatingWireViolation>> {
    let ws = index.world;
    let frame_bodies = index.frames.as_slice();
    if frame_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut clip_positions: Vec<Vec3> = ws.harness_clips.values().map(|c| c.world_origin).collect();
    for node in route.nodes.values() {
        if matches!(node.kind, ResolvedNodeKind::Clip { .. }) {
            clip_positions.push(node.position);
        }
    }

    let search_cap = max_wire_standoff_mm + 45.0;
    parallel_probes(&route.segments, |seg| {
        let mut violations = Vec::new();
        if seg.is_dynamic {
            return violations;
        }
        let samples = sample_segment_polyline(seg, 12.0);
        if samples.len() < 3 {
            return violations;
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
            for &(name, body, bb) in frame_bodies {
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
        violations
    })
}

/// Exact B-Rep check catching cables plunging transversely through thin sheet-metal cutout slots
/// (`<= 5 mm` wall thickness, `|tangent · plane_normal| >= 0.50`) without a protective grommet clip.
fn check_sheet_edge_protection(
    index: &PoseBodyIndex<'_>,
    route: &EvaluatedHarnessRoute,
    verified: &BTreeMap<String, String>,
) -> Result<Vec<EdgeProtectionViolation>> {
    let ws = index.world;
    let sheet_bodies = index.frames.as_slice();
    if sheet_bodies.is_empty() {
        return Ok(Vec::new());
    }

    let mut clip_positions: Vec<(Vec3, f64)> = Vec::new();
    for c in ws.harness_clips.values() {
        if !verified.contains_key(&c.tag) {
            continue;
        }
        let guard_r = if c.clip_kind == ClipKind::Grommet { 35.0 } else { 26.0 };
        clip_positions.push((c.world_origin, guard_r));
        if c.clip_kind == ClipKind::Grommet
            && let Some(sp) = c.world_surface_point
        {
            clip_positions.push((sp, 35.0));
        }
    }
    for node in route.nodes.values() {
        if let ResolvedNodeKind::Clip { tag, .. } = &node.kind
            && verified.contains_key(tag)
        {
            clip_positions.push((node.position, 26.0));
        }
    }

    parallel_probes(&route.segments, |seg| {
        let mut violations = Vec::new();
        if matches!(seg.covering.as_ref().map(|c| c.kind), Some(CoveringKind::CorrugatedLoom)) {
            return violations;
        }
        let r = seg.sizing.bundle_od_mm * 0.5;
        let reach = r + 5.0;
        let samples = sample_segment_polyline(seg, 8.0);
        let mut reported_bodies: BTreeSet<&str> = BTreeSet::new();

        for &(pt, tang, arc_s) in &samples {
            if arc_s < 16.0 || arc_s > (seg.arc_length_mm - 16.0).max(0.0) {
                continue;
            }
            if clip_positions.iter().any(|&(cp, guard_r)| cp.distance(pt) <= guard_r) {
                continue;
            }
            for &(name, body, bb) in sheet_bodies {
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
        violations
    })
}

fn harness_check(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "harness.check";
    let req: HarnessCheckParams = crate::schema::read(cmd, p)?;
    let clearance_mm = req.clearance_mm.filter(|x| x.is_finite() && *x >= 0.0).unwrap_or(0.0);
    let check_clearance = req.check_clearance.unwrap_or(true);
    let check_clip_anchoring = req.check_clip_anchoring.unwrap_or(true);
    let check_floating_wires = req.check_floating_wires.unwrap_or(true);
    let check_edge_protection = req.check_edge_protection.unwrap_or(true);
    let check_sheath_inflation_flag = req.check_sheath_inflation.unwrap_or(true);
    let check_wire_overlaps_flag = req.check_wire_overlaps.unwrap_or(true);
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
        check_hairpin_junctions: req.check_hairpin_junctions.unwrap_or(true),
        check_breakout_retention: req.check_breakout_retention.unwrap_or(true),
        check_vibration_physics: req.check_vibration_physics.unwrap_or(true),
        max_unsupported_span_mm,
        min_emi_gap_mm,
        min_wire_crossing_gap_mm,
        min_clip_spacing_mm,
        ..Default::default()
    };

    let start_check = web_time::Instant::now();
    let mut timings_ms = BTreeMap::<String, f64>::new();
    macro_rules! timed {
        ($key:literal, $body:expr) => {{
            let started = web_time::Instant::now();
            let result = $body;
            *timings_ms.entry($key.into()).or_default() += started.elapsed().as_secs_f64() * 1000.0;
            result
        }};
    }
    let nominal_routes: Vec<EvaluatedHarnessRoute> = find_route(s, cmd, req.harness.as_ref())?;
    let mut aggregate = DrcReport { ok: true, ..Default::default() };
    let mut poses_checked = 1_usize;
    let mut coverage = HarnessClearanceCoverage::new(check_clearance);
    let mut sheath_failures: Vec<Value> = Vec::new();
    let mut wire_failures: Vec<Value> = Vec::new();
    for route in &nominal_routes {
        collect_sheath_failures(route, None, &mut sheath_failures);
        collect_wire_failures(route, None, &mut wire_failures);
    }

    let nominal_world = s.world_state()?;
    let index = timed!("pose_body_index", PoseBodyIndex::new(&nominal_world, clearance_mm))?;
    // 1. Static nominal pose check.
    for route in &nominal_routes {
        let mut rep = timed!("run_drc", run_drc(&route.segments, &route.nodes, &s.doc.harness_netlist, opts, None));
        if opts.check_bend_radius && !route.wires.is_empty() {
            rep.bend_violations.extend(timed!("check_individual_wire_bends", check_individual_wire_bends(&route.wires, None)));
        }
        if opts.check_completeness {
            let route_filter = s.doc.features.iter().find_map(|f| match &f.kind {
                FeatureKind::HarnessRoute { spec } if f.id == route.feature_id => spec.netlist_filter.as_deref(),
                _ => None,
            });
            let comp = timed!(
                "check_netlist_completeness",
                check_netlist_completeness(&route.routed_wires, &route.nodes, &s.doc.harness_netlist, route_filter,)
            );
            if check_clearance {
                for v in &comp {
                    if v.kind == "unrouted_wire" {
                        coverage.omit(&format!("{}:unrouted_{}", route.name, sanitize_wire_id(&v.item_id)));
                    }
                }
            }
            rep.completeness_violations.extend(comp);
        }
        if !keepouts.is_empty() || keep_inside_env.is_some() {
            rep.keepout_violations.extend(check_keepouts_and_envelope(&route.segments, &keepouts, keep_inside_env.as_ref()));
        }
        let mut clip_host_bodies: BTreeMap<String, String> = BTreeMap::new();
        if check_clip_anchoring {
            let (anchor_v, holes, anchor_advisories, hosts) =
                timed!("check_clip_anchoring_and_holes", check_clip_anchoring_and_holes(s, &index, route, clip_anchor_reach_mm, min_hole_edge_margin_mm))?;
            rep.clip_anchor_violations.extend(anchor_v);
            rep.clip_anchor_violations.extend(timed!("check_floating_breakouts", check_floating_breakouts(&index, route))?);
            rep.mounting_holes.extend(holes);
            rep.restraint_advisories.extend(anchor_advisories);
            clip_host_bodies = hosts;
        }
        if check_clearance {
            rep.clearance_hits
                .extend(timed!("check_route_clearance", check_route_clearance(s, &index, route, clearance_mm, None, &clip_host_bodies, &mut coverage))?);
        }
        if opts.check_port_exit {
            rep.port_exit_violations.extend(timed!("check_port_unplug_clearance", check_port_unplug_clearance(&index, route, None))?);
            rep.port_exit_violations.extend(timed!("check_port_direction_and_access", check_port_direction_and_access(s, &index, route, None))?);
        }
        if check_floating_wires {
            rep.floating_wire_violations
                .extend(timed!("check_floating_wire_spans", check_floating_wire_spans(&index, route, max_wire_standoff_mm, max_floating_run_mm))?);
        }
        if check_edge_protection {
            rep.edge_protection_violations.extend(timed!("check_sheet_edge_protection", check_sheet_edge_protection(&index, route, &clip_host_bodies))?);
        }
        if check_sheath_inflation_flag {
            rep.sheath_inflation_violations.extend(timed!("check_sheath_inflation", check_sheath_inflation(s, route))?);
        }
        if check_wire_overlaps_flag && !route.wires.is_empty() {
            rep.wire_overlap_violations
                .extend(timed!("check_bare_wire_overlaps", check_bare_wire_overlaps(&route.wires, &route.segments, &route.nodes)));
        }
        if opts.check_clip_crowding {
            let ws = s.world_state()?;
            let mut seen_tags: BTreeSet<String> = BTreeSet::new();
            let mut clip_refs: Vec<ClipPlacementRef> = Vec::new();
            for seg in &route.segments {
                let seg_od = effective_covered_od_mm(seg).max(2.0);
                for cs in &seg.clip_stations {
                    if seen_tags.insert(cs.tag.clone())
                        && let Some(ec) = ws.harness_clips.values().find(|c| c.tag == cs.tag)
                    {
                        let hole = rep.mounting_holes.iter().find(|h| h.clip_tag == cs.tag);
                        clip_refs.push(ClipPlacementRef {
                            tag: ec.tag.clone(),
                            origin: ec.world_origin,
                            normal: hole
                                .map(|h| Vec3::new(h.surface_normal[0], h.surface_normal[1], h.surface_normal[2]))
                                .or(ec.world_surface_normal),
                            frame_body: hole.map(|h| h.frame_body.clone()).or_else(|| ec.owner_body.clone()),
                            clip_kind: ec.clip_kind,
                            bundle_od_mm: seg_od,
                        });
                    }
                }
            }
            for node in route.nodes.values() {
                if let ResolvedNodeKind::Clip { tag, max_bundle_od_mm, .. } = &node.kind
                    && seen_tags.insert(tag.clone())
                    && let Some(ec) = ws.harness_clips.values().find(|c| c.tag == *tag)
                {
                    let hole = rep.mounting_holes.iter().find(|h| h.clip_tag == *tag);
                    clip_refs.push(ClipPlacementRef {
                        tag: ec.tag.clone(),
                        origin: ec.world_origin,
                        normal: hole
                            .map(|h| Vec3::new(h.surface_normal[0], h.surface_normal[1], h.surface_normal[2]))
                            .or(ec.world_surface_normal),
                        frame_body: hole.map(|h| h.frame_body.clone()).or_else(|| ec.owner_body.clone()),
                        clip_kind: ec.clip_kind,
                        bundle_od_mm: (*max_bundle_od_mm).max(4.0),
                    });
                }
            }
            rep.clip_crowding_violations.extend(timed!("check_clip_crowding", check_clip_crowding(&clip_refs, opts.min_clip_spacing_mm)));
        }
        {
            let ws = s.world_state()?;
            let clip_kinds: BTreeMap<String, ClipKind> = ws.harness_clips.values().map(|c| (c.tag.clone(), c.clip_kind)).collect();
            rep.restraint_advisories
                .extend(timed!("check_restraint_suitability", check_restraint_suitability(&route.segments, &route.routed_wires, &clip_kinds)));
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
                let pose_label = format!("{joint_label}={x:.2} [{poses_checked}]");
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
                if check_clearance && !nominal_routes.iter().map(|r| r.feature_id).eq(posed_routes.iter().map(|r| r.feature_id)) {
                    coverage.complete = false;
                }
                let posed_world = scratch.world_state()?;
                let pose_index = timed!("pose_body_index", PoseBodyIndex::new(&posed_world, clearance_mm))?;
                for (nom, posed) in nominal_routes.iter().zip(posed_routes.iter()) {
                    let mut pose_opts = opts;
                    // Static checks (strain relief, plating, static spans, retention, vibration) already checked on nominal; avoid duplicate clutter.
                    pose_opts.check_strain_relief = false;
                    pose_opts.check_plating_parity = false;
                    pose_opts.check_unsupported_spans = false;
                    pose_opts.check_hairpin_junctions = false;
                    pose_opts.check_breakout_retention = false;
                    pose_opts.check_vibration_physics = false;
                    let mut rep = run_drc(&posed.segments, &posed.nodes, &scratch.doc.harness_netlist, pose_opts, Some(&pose_label));
                    if pose_opts.check_bend_radius && !posed.wires.is_empty() {
                        rep.bend_violations.extend(check_individual_wire_bends(&posed.wires, Some(&pose_label)));
                    }
                    rep.over_stretch_violations.extend(check_dynamic_overstretch(&nom.segments, &posed.segments, &pose_label));
                    let mut pose_hosts = BTreeMap::new();
                    if check_clip_anchoring {
                        let (mut violations, _, _, hosts) = timed!(
                            "check_clip_anchoring_and_holes",
                            check_clip_anchoring_and_holes(&mut scratch, &pose_index, posed, clip_anchor_reach_mm, min_hole_edge_margin_mm)
                        )?;
                        for issue in &mut violations {
                            issue.message = format!("[{pose_label}] {}", issue.message);
                        }
                        rep.clip_anchor_violations.extend(violations);
                        pose_hosts = hosts;
                    }
                    if check_clearance {
                        rep.clearance_hits.extend(timed!(
                            "check_route_clearance",
                            check_route_clearance(&mut scratch, &pose_index, posed, clearance_mm, Some(&pose_label), &pose_hosts, &mut coverage,)
                        )?);
                    }
                    if opts.check_port_exit {
                        rep.port_exit_violations
                            .extend(timed!("check_port_unplug_clearance", check_port_unplug_clearance(&pose_index, posed, Some(&pose_label)))?);
                    }
                    if opts.check_completeness {
                        let posed_filter = scratch.doc.features.iter().find_map(|f| match &f.kind {
                            FeatureKind::HarnessRoute { spec } if f.id == posed.feature_id => spec.netlist_filter.as_deref(),
                            _ => None,
                        });
                        let mut comp = check_netlist_completeness(&posed.routed_wires, &posed.nodes, &scratch.doc.harness_netlist, posed_filter);
                        for v in &mut comp {
                            v.message = format!("[{pose_label}] {}", v.message);
                            if check_clearance && v.kind == "unrouted_wire" {
                                coverage.omit(&format!("{}:unrouted_{}", posed.name, sanitize_wire_id(&v.item_id)));
                            }
                        }
                        rep.completeness_violations.extend(comp);
                    }
                    let mut nom_counts: BTreeMap<String, usize> = BTreeMap::new();
                    for rw in &nom.routed_wires {
                        *nom_counts.entry(format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index)).or_insert(0) += 1;
                    }
                    let mut posed_counts: BTreeMap<String, usize> = BTreeMap::new();
                    for rw in &posed.routed_wires {
                        *posed_counts.entry(format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index)).or_insert(0) += 1;
                    }
                    let all_wids: BTreeSet<&String> = nom_counts.keys().chain(posed_counts.keys()).collect();
                    for wid in all_wids {
                        let nc = nom_counts.get(wid).copied().unwrap_or(0);
                        let pc = posed_counts.get(wid).copied().unwrap_or(0);
                        if nc != pc {
                            let san = sanitize_wire_id(wid);
                            let wb = format!("{}:wire_{san}", posed.name);
                            wire_failures.push(json!({
                                "route": posed.name,
                                "wire_id": wid,
                                "body": wb,
                                "reason": format!("pose routed wire multiplicity mismatch (nominal={nc}, pose={pc})"),
                                "pose": pose_label,
                            }));
                            if check_clearance {
                                coverage.omit(&wb);
                            }
                        }
                    }
                    collect_sheath_failures(posed, Some(&pose_label), &mut sheath_failures);
                    collect_wire_failures(posed, Some(&pose_label), &mut wire_failures);
                    rep.recompute_ok();
                    aggregate.extend(rep);
                }
            }
        }
    }

    let mut clip_kind_counts: BTreeMap<String, usize> = BTreeMap::new();
    for k in [ClipKind::PClamp, ClipKind::PrintedSaddle, ClipKind::FirTree, ClipKind::ZipTieBridge, ClipKind::Grommet] {
        clip_kind_counts.insert(k.as_str().to_string(), 0);
    }
    {
        let ws = s.world_state()?;
        let mut seen_clip_tags: BTreeSet<String> = BTreeSet::new();
        for route in &nominal_routes {
            for seg in &route.segments {
                for cs in &seg.clip_stations {
                    if seen_clip_tags.insert(cs.tag.clone()) {
                        let k = ws.harness_clips.values().find(|c| c.tag == cs.tag).map_or(ClipKind::PClamp, |c| c.clip_kind);
                        *clip_kind_counts.entry(k.as_str().to_string()).or_insert(0) += 1;
                    }
                }
            }
            for node in route.nodes.values() {
                if let ResolvedNodeKind::Clip { tag, .. } = &node.kind
                    && seen_clip_tags.insert(tag.clone())
                {
                    let k = ws.harness_clips.values().find(|c| c.tag == *tag).map_or(ClipKind::PClamp, |c| c.clip_kind);
                    *clip_kind_counts.entry(k.as_str().to_string()).or_insert(0) += 1;
                }
            }
        }
    }
    let bolted_p_clamps = clip_kind_counts.get(ClipKind::PClamp.as_str()).copied().unwrap_or(0);

    let mut brep_collision_counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut all_pairs_brep_collisions = 0_usize;
    for h in &aggregate.clearance_hits {
        if h.overlap {
            all_pairs_brep_collisions += 1;
            let cls = h.pair_class.as_deref().unwrap_or("unknown").to_string();
            *brep_collision_counts.entry(cls).or_insert(0) += 1;
        }
    }

    let to_vals = |items: Vec<Value>| items;
    coverage.complete &= !coverage.passes.is_empty();
    timings_ms.insert("total".into(), start_check.elapsed().as_secs_f64() * 1000.0);
    let res = HarnessCheckResult {
        timings_ms,
        ok: aggregate.ok && (!check_clearance || coverage.complete) && wire_failures.is_empty(),
        clearance_coverage: coverage,
        poses_checked,
        bend_violations: to_vals(aggregate.bend_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        clip_fill_violations: to_vals(aggregate.clip_fill_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        dynamic_strain_violations: to_vals(aggregate.dynamic_strain_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        plating_mismatches: to_vals(aggregate.plating_mismatches.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        mate_violations: to_vals(aggregate.mate_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        over_stretch_violations: to_vals(aggregate.over_stretch_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        clearance_hits: to_vals(aggregate.clearance_hits.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        all_pairs_brep_collisions,
        brep_collision_counts,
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
        hairpin_junction_violations: to_vals(
            aggregate.hairpin_junction_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        ),
        unrestrained_breakout_violations: to_vals(
            aggregate.unrestrained_breakout_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        ),
        sheath_inflation_violations: to_vals(
            aggregate.sheath_inflation_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect(),
        ),
        sheath_failures,
        wire_failures,
        wire_overlap_violations: to_vals(aggregate.wire_overlap_violations.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        port_strain_advisories: to_vals(aggregate.port_strain_advisories.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        vibration_sag_advisories: to_vals(aggregate.vibration_sag_advisories.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
        max_bump_sag_3g_mm: aggregate.max_bump_sag_3g_mm,
        min_natural_freq_hz: aggregate.min_natural_freq_hz,
        mounting_holes: aggregate.mounting_holes.into_iter().map(|hole| {
            let mut value = serde_json::to_value(&hole).map_err(|e| EngineError::Internal(cmd.into(), e.to_string()))?;
            if hole.clip_kind == ClipKind::PClamp {
                let ec = nominal_world.harness_clips.values().find(|c| c.tag == hole.clip_tag);
                value["offset_source"] = json!(if ec.and_then(|c| c.catalog_c_mm).is_some() { "catalog_input" } else { "generic_nominal" });
                value["driver_radius_mm"] = json!(ec.and_then(|c| c.driver_radius_mm).unwrap_or(4.5).max(4.5));
            }
            Ok(value)
        }).collect::<Result<Vec<_>>>()?,
        bolted_p_clamps,
        clip_kind_counts,
        restraint_advisories: to_vals(aggregate.restraint_advisories.into_iter().filter_map(|v| serde_json::to_value(v).ok()).collect()),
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
        routed_wires: route
            .routed_wires
            .iter()
            .map(|wire| {
                json!({
                    "cable_id": wire.connection.cable_id, "wire_index": wire.connection.wire_index,
                    "from_refdes": wire.connection.from_refdes, "to_refdes": wire.connection.to_refdes,
                    "segment_ids": wire.segment_ids
                })
            })
            .collect(),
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
    let world = s.world_state()?;
    let index = PoseBodyIndex::new(&world, 0.0)?;
    let (_, mounting_holes, _, _) = check_clip_anchoring_and_holes(s, &index, route, 12.0, 3.5)?;
    let clip_kinds: BTreeMap<String, ClipKind> = s.model.state().harness_clips.values().map(|c| (c.tag.clone(), c.clip_kind)).collect();
    let ctx = BuildGuideContext {
        nailboard_file: req.nailboard_file,
        moving_joints: req.moving_joints.unwrap_or_default(),
        extra_notes: req.extra_notes.unwrap_or_default(),
        mounting_holes,
        clip_kinds,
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
                        target_sum += tp - node.position;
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
                                tan_acc -= cu * w;
                            } else {
                                tan_acc += cu * w;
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

#[cfg(test)]
mod clip_dfm_tests {
    use serde_json::json;

    use crate::Session;

    fn run(s: &mut Session, cmd: &str, p: serde_json::Value) -> serde_json::Value {
        match s.execute(cmd, &p) {
            Ok(v) => v,
            Err(e) => panic!("{cmd} failed: {e}"),
        }
    }

    fn setup_plate_harness(plate_thickness_mm: f64, clip_kind: &str, clip_y_mm: f64) -> (Session, serde_json::Value) {
        plate_with_length(plate_thickness_mm, clip_kind, clip_y_mm, 220.0)
    }

    fn plate_with_length(plate_thickness_mm: f64, clip_kind: &str, clip_y_mm: f64, length: f64) -> (Session, serde_json::Value) {
        let mut s = Session::new(solidcraft_doc::Document::new("dfm_test"));
        run(
            &mut s,
            "solid.box",
            json!({
                "name": "DeckPlate",
                "body_name": "DeckPlate",
                "corner": [0.0, 0.0, 0.0],
                "length": length,
                "width": 60.0,
                "height": plate_thickness_mm
            }),
        );
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"}
                ],
                "cables": [
                    {"id": "W_SIG", "gauge": "24 AWG", "wirecount": 2, "colors": ["WH", "GN"]}
                ],
                "connections": [
                    {"from": "J_A:1", "cable": "W_SIG:1", "to": "J_B:1"},
                    {"from": "J_A:2", "cable": "W_SIG:2", "to": "J_B:2"}
                ]
            }),
        );
        let z_port = plate_thickness_mm + 8.0;
        run(
            &mut s,
            "harness.port.create",
            json!({"refdes": "J_A", "anchor": {"point": [10.0, clip_y_mm, z_port]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}),
        );
        run(
            &mut s,
            "harness.port.create",
            json!({"refdes": "J_B", "anchor": {"point": [210.0, clip_y_mm, z_port]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}),
        );
        run(
            &mut s,
            "harness.clip.create",
            json!({
                "tag": "CL_MID",
                "anchor": {"face": [110.0, clip_y_mm, plate_thickness_mm], "body": "DeckPlate"},
                "axis": [1.0, 0.0, 0.0],
                "normal_offset": "8 mm",
                "max_bundle_od": "10 mm",
                "clip_kind": clip_kind
            }),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_DFM",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_1", "from": "J_A", "to": "J_B", "clips": ["CL_MID"]}
                ]
            }),
        );
        let chk = run(&mut s, "harness.check", json!({"harness": "H_DFM", "check_clearance": false, "check_port_exit": false}));
        (s, chk)
    }

    #[test]
    fn single_bundle_in_free_space_has_no_required_pairs() {
        let mut s = Session::new(solidcraft_doc::Document::new("free"));
        let route = run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "Solo", "wire_mode": "bundle",
                "nodes": [{"kind":"waypoint", "id":"A", "position":[0,0,0]}, {"kind":"waypoint", "id":"B", "position":[50,0,0]}],
                "segments": [{"id":"wire", "from":"A", "to":"B", "fallback_od":"3 mm"}]
            }),
        );
        assert_eq!(route["bodies"].as_array().unwrap().len(), 1);
        let result = run(&mut s, "harness.check", json!({"clearance_mm":1.0}));
        let coverage = &result["clearance_coverage"];
        assert_eq!(coverage["complete"], true, "{result}");
        let passes = coverage["passes"].as_array().unwrap();
        assert_eq!(passes.len(), 3);
        assert!(passes.iter().all(|p| p["vacuous"] == true));
        assert_eq!(result["ok"], true, "{result}");
    }

    fn clean_plate() -> (Session, serde_json::Value) {
        let (mut s, _) = setup_plate_harness(3.5, "printed_saddle", 30.0);
        // Use one conductor so a pre-existing wire-wire clash cannot explain ok=false.
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [{"refdes":"J_A","pincount":1}, {"refdes":"J_B","pincount":1}],
                "cables": [{"id":"W_SIG","gauge":"24 AWG","wirecount":1,"colors":["WH"]}],
                "connections": [{"from":"J_A:1","cable":"W_SIG:1","to":"J_B:1"}]
            }),
        );
        let options = json!({"check_port_exit":false, "check_floating_wires":false});
        let before = run(&mut s, "harness.check", options.clone());
        assert_eq!(before["ok"], true, "{before}");
        (s, options)
    }

    #[test]
    fn a_hidden_covering_cannot_report_complete_containment() {
        let (mut s, options) = clean_plate();
        run(&mut s, "harness.route.edit", json!({
            "harness":"H_DFM", "wire_mode":"individual", "sheath_mode":"hidden",
            "set_covering":{"segment":"SEG_1","covering":{"kind":"pvc_sleeve","wall_mm":0.5}}
        }));
        let result = run(&mut s, "harness.check", options);
        let coverage = &result["clearance_coverage"];
        assert_eq!(coverage["complete"], false, "{result}");
        assert_eq!(result["ok"], false);
        assert!(coverage["passes"].as_array().unwrap().iter().any(|p|
            p["pass"] == "internal" && p["sheaths_skipped"].to_string().contains("SEG_1")));
    }

    fn mesh_check(x: f64, clearance: f64) -> serde_json::Value {
        mesh_service_check(x, clearance, None)
    }

    fn mesh_service_check(x: f64, clearance: f64, reach: Option<f64>) -> serde_json::Value {
        let (mut s, mut options) = clean_plate();
        if let Some(reach) = reach {
            // With no chassis solids, the mesh alone must prevent a false service pass.
            let mut doc = solidcraft_doc::Document::new("withdrawal");
            doc.harness_netlist = s.doc.harness_netlist.clone();
            s = Session::new(doc);
            run(&mut s, "harness.port.create", json!({
                "refdes":"J_A", "anchor":{"point":[10,30,12]}, "exit_dir":[1,0,0], "mating_clearance":reach
            }));
            run(&mut s, "harness.port.create", json!({
                "refdes":"J_B", "anchor":{"point":[70,30,12]}, "exit_dir":[-1,0,0]
            }));
            run(&mut s, "harness.route.create", json!({
                "name":"Service", "wire_mode":"bundle",
                "nodes":[{"id":"a","kind":"port","refdes":"J_A"},{"id":"b","kind":"port","refdes":"J_B"}],
                "segments":[{"id":"link","from":"a","to":"b"}]
            }));
            options["check_port_exit"] = json!(true);
        }
        let mut doc = (*s.doc).clone();
        doc.add_feature(
            solidcraft_doc::FeatureKind::MeshImport {
                file: "obstruction.stl".into(),
                meshes: vec![solidcraft_doc::MeshData {
                    name: "Obstruction".into(),
                    positions: vec![x, 15.0, 2.0, x + 1.0, 45.0, 2.0, x, 30.0, 25.0].into(),
                    triangles: vec![0, 1, 2].into(),
                    color: None,
                    corner_normals: Default::default(),
                    fan_diagonals: Default::default(),
                }],
            },
            Some("Imported mesh"),
        )
        .unwrap();
        options["clearance_mm"] = json!(clearance);
        run(&mut Session::new(doc), "harness.check", options)
    }

    #[test]
    fn distant_mesh_is_reported_and_positive_clearance_expands_the_query() {
        let far = mesh_check(300.0, 0.0);
        assert_eq!(far["ok"], true, "{far}");
        assert_eq!(far["clearance_coverage"]["disjoint_mesh_bodies"], json!(["Obstruction"]));
        assert_eq!(far["clearance_coverage"]["omitted_bodies"], json!([]));
        let expanded = mesh_check(300.0, 110.0);
        assert_eq!(expanded["clearance_coverage"]["omitted_bodies"], json!(["Obstruction"]));
        assert_eq!(expanded["clearance_coverage"]["complete"], false);
    }

    #[test]
    fn disjoint_mesh_must_also_clear_the_requested_unplug_path() {
        let clear = mesh_service_check(130.0, 0.0, Some(90.0));
        assert_eq!(clear["ok"], true, "{clear}");
        let blocked = mesh_service_check(85.0, 0.0, Some(90.0));
        assert_eq!(blocked["clearance_coverage"]["complete"], true);
        assert_eq!(blocked["clearance_coverage"]["disjoint_mesh_bodies"], json!(["Obstruction"]));
        assert_eq!(blocked["ok"], false);
        assert!(blocked["port_exit_violations"].as_array().unwrap().iter().any(|v| v["kind"] == "unplug_unverified_mesh"));
    }

    #[test]
    fn overlapping_mesh_is_an_omitted_body_and_blocks_ok() {
        let result = mesh_check(60.0, 0.0);
        let coverage = &result["clearance_coverage"];
        assert_eq!(coverage["omitted_bodies"], json!(["Obstruction"]));
        assert_eq!(coverage["complete"], false);
        assert_eq!(result["ok"], false);
    }

    #[test]
    fn open_surface_across_wire_prevents_a_clean_check() {
        let (mut s, options) = clean_plate();
        run(&mut s, "sketch.create", json!({"plane":"XY","name":"Open"}));
        run(&mut s, "sketch.line", json!({"points":[[60,15],[60,45]],"ids":["l1"]}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "surface.extrude", json!({"sketch":"Open","curves":["l1"],"distance":25,"body_name":"Wall"}));
        let result = run(&mut s, "harness.check", options);
        let coverage = &result["clearance_coverage"];
        assert_eq!(coverage["complete"], false, "{coverage}");
        assert!(!coverage["passes"][0]["unchecked"].as_array().unwrap().is_empty());
        assert_eq!(result["ok"], false);
    }

    #[test]
    fn horizontal_grommet_is_never_a_valid_cutout() {
        let (_, result) = setup_plate_harness(3.5, "grommet", 30.0);
        assert_eq!(result["ok"], false);
        assert_eq!(result["mounting_holes"], json!([]));
        assert_eq!(result["clip_anchor_violations"][0]["kind"], "grommet_unseated");
    }

    #[test]
    fn saddle_needs_axial_and_lateral_support() {
        // The center at x=110 is supported, but the end projects beyond x=114.
        for result in [plate_with_length(3.5, "printed_saddle", 30.0, 114.0).1, setup_plate_harness(3.5, "printed_saddle", 5.0).1] {
            assert_eq!(result["clip_anchor_violations"][0]["kind"], "clip_footprint_overhang", "{result}");
        }
    }

    #[test]
    fn hollow_wall_probe_brackets_the_outer_surface() {
        let measured = super::outer_wall(5.0, 24.0, |r| (4.6..5.18).contains(&r)).unwrap();
        assert!((measured - 5.18).abs() < 0.008);
        assert!(super::outer_wall(5.0, 24.0, |_| false).is_none());
    }

    #[test]
    fn closer_vertical_component_cannot_take_a_plate_hole() {
        let (mut s, before) = setup_plate_harness(3.5, "fir_tree", 30.0);
        assert_eq!(before["clearance_coverage"]["enabled"], false);
        assert_eq!(before["clearance_coverage"]["complete"], false);
        // The side of this neighbouring component is 7.5 mm from the clip, the selected floor 8 mm.
        run(
            &mut s,
            "solid.box",
            json!({
                "name":"Adjacent", "body_name":"Adjacent", "corner":[90.0,37.5,3.5],
                "length":40.0, "width":20.0, "height":24.0
            }),
        );
        let check = run(&mut s, "harness.check", json!({"check_port_exit":false}));
        let hole = &check["mounting_holes"][0];
        assert_eq!(hole["frame_body"], "DeckPlate", "{check}");
        assert_eq!(hole["hole_xyz_mm"], json!([110.0, 30.0, 3.5]));
        assert_eq!(hole["surface_normal"], json!([0.0, 0.0, 1.0]));
        let coverage = &check["clearance_coverage"];
        assert_eq!(coverage["enabled"], true);
        assert_eq!(coverage["complete"], true, "{coverage}");
        assert_eq!(coverage["passes"][0]["pass"], "chassis");
        assert_eq!(coverage["passes"][1]["pass"], "internal");
    }

    #[test]
    fn unresolved_queries_never_count_as_complete_even_without_hits() {
        let clean = json!({"interferences":[], "unchecked":[], "budget_exceeded":false,
            "truncated":false, "pairs_not_checked":0, "skipped_pairs":0});
        for (key, value) in [
            ("unchecked", json!([{"a":"wire", "b":"panel", "reason":"failed boolean"}])),
            ("budget_exceeded", json!(true)),
            ("truncated", json!(true)),
            ("pairs_not_checked", json!(1)),
            ("skipped_pairs", json!(1)),
        ] {
            let mut partial = clean.clone();
            partial[key] = value;
            let mut coverage = super::HarnessClearanceCoverage::new(true);
            coverage.record("H", Some("rotation=2"), "chassis", &partial).unwrap();
            coverage.record("H", None, "internal", &clean).unwrap();
            assert!(!coverage.complete, "{key}");
            assert_eq!(coverage.passes[0].pose.as_deref(), Some("rotation=2"));
        }
        let mut coverage = super::HarnessClearanceCoverage::new(true);
        assert!(coverage.record("H", None, "internal", &json!({})).is_err());
        coverage.record("H", None, "near", &json!({"near":[],"unchecked":[],"unchecked_count":1,"truncated":false})).unwrap();
        assert!(!coverage.complete);
    }

    #[test]
    fn clamp_offset_is_stable_and_short_catalog_ears_fail_closed() {
        let (mut s, initial) = setup_plate_harness(3.5, "p_clamp", 30.0);
        let opts = json!({"check_clearance":false,"check_port_exit":false});
        let hole = &initial["mounting_holes"][0];
        assert_eq!(hole["offset_source"], "generic_nominal");
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","max_bundle_od":"40 mm"}));
        assert_eq!(run(&mut s,"harness.check",opts.clone())["mounting_holes"][0], *hole);
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","driver_radius_mm":6.0,"catalog_c_mm":16.0}));
        let catalog = run(&mut s,"harness.check",opts.clone());
        assert_eq!(catalog["mounting_holes"][0]["offset_source"], "catalog_input");
        assert_eq!(catalog["mounting_holes"][0]["hole_xyz_mm"][1], 46.0);
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","driver_radius_mm":15.0}));
        let wide = run(&mut s, "harness.check", opts.clone());
        assert_eq!(wide["clip_anchor_violations"][0]["kind"], "fastener_envelope");
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","driver_radius_mm":6.0}));
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","catalog_c_mm":7.0}));
        let bad = run(&mut s,"harness.check",opts.clone());
        assert_eq!(bad["mounting_holes"], json!([]));
        assert_eq!(bad["clip_anchor_violations"][0]["kind"], "fastener_envelope");
        assert_eq!(bad["ok"], false);
        run(&mut s, "harness.clip.edit", json!({"tag":"CL_MID","catalog_c_mm":null,"driver_radius_mm":null}));
        assert_eq!(run(&mut s,"harness.check",opts)["mounting_holes"][0], *hole);
    }

    #[test]
    fn saddle_has_no_hole_and_failed_margin_cannot_move_an_ear() {
        let (_, saddle) = setup_plate_harness(3.5, "printed_saddle", 30.0);
        assert_eq!(saddle["mounting_holes"], json!([]));
        assert_eq!(saddle["clip_anchor_violations"], json!([]));
        let (_, original) = setup_plate_harness(3.5, "p_clamp", 48.0);
        assert!(original["restraint_advisories"].as_array().unwrap().iter().any(|a| a["reason"] == "unspecified_standoff"));
        let y = original["mounting_holes"][0]["hole_xyz_mm"][1].as_f64().unwrap();
        assert!(y < 48.0, "a wider ear must face inboard");
        let (mut s, seated) = setup_plate_harness(3.5, "p_clamp", 43.0);
        let y = seated["mounting_holes"][0]["hole_xyz_mm"][1].as_f64().unwrap();
        assert!(y > 52.0 && y < 56.5);
        let strict = run(&mut s, "harness.check", json!({"check_clearance":false, "min_hole_edge_margin_mm":8.0}));
        assert_eq!(strict["mounting_holes"], json!([]), "{strict}");
        assert_eq!(strict["clip_anchor_violations"][0]["kind"], "edge_overhang");
    }

    #[test]
    fn zip_tie_bridge_plate_thickness_dfm_and_suggest_gating() {
        // 1.5 mm thin plate: zip_tie_bridge passes with 0 advisories
        let (_, thin_chk) = setup_plate_harness(1.5, "zip_tie_bridge", 30.0);
        assert_eq!(thin_chk["ok"], true, "thin plate zip_tie_bridge should pass: {thin_chk}");
        assert!(
            thin_chk["restraint_advisories"].as_array().is_some_and(Vec::is_empty),
            "1.5 mm plate must produce 0 zip_tie_bridge advisories: {thin_chk}"
        );

        // 3.5 mm thick plate: zip_tie_bridge emits zip_tie_bridge_thick_plate advisory
        let (_, thick_chk) = setup_plate_harness(3.5, "zip_tie_bridge", 30.0);
        let advs = thick_chk["restraint_advisories"].as_array().expect("restraint_advisories array");
        assert!(
            advs.iter().any(|a| a["reason"] == "zip_tie_bridge_thick_plate" && a["clip_tag"] == "CL_MID"),
            "3.5 mm plate must emit zip_tie_bridge_thick_plate advisory: {thick_chk}"
        );

        // clips.suggest on 1.5 mm thin plate -> zip_tie_bridge; on 3.5 mm thick plate -> fir_tree
        for (thick, expected_kind) in [(1.5_f64, "zip_tie_bridge"), (3.5_f64, "fir_tree")] {
            let mut s = Session::new(solidcraft_doc::Document::new("dfm_test"));
            run(
                &mut s,
                "solid.box",
                json!({"name": "DeckPlate", "body_name": "DeckPlate", "corner": [0.0, 0.0, 0.0], "length": 220.0, "width": 60.0, "height": thick}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "W_SIG", "gauge": "24 AWG", "wirecount": 2, "colors": ["WH", "GN"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "W_SIG:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "W_SIG:2", "to": "J_B:2"}
                    ]
                }),
            );
            let z_port = thick + 8.0;
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [10.0, 30.0, z_port]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [210.0, 30.0, z_port]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_SUG",
                    "nodes": [{"id": "J_A", "kind": "port", "refdes": "J_A"}, {"id": "J_B", "kind": "port", "refdes": "J_B"}],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B"}]
                }),
            );
            let sug = run(&mut s, "harness.clips.suggest", json!({"harness": "H_SUG", "max_span_mm": 120.0}));
            let arr = sug["suggestions"].as_array().expect("suggestions array");
            assert!(!arr.is_empty(), "expected suggestion on {thick} mm plate: {sug}");
            assert_eq!(arr[0]["clip_kind"], expected_kind, "wrong clip_kind for {thick} mm plate: {sug}");
        }
    }

    #[test]
    fn fir_tree_enforces_5_5_mm_center_to_edge_margin() {
        // 4.5 mm from plate Y=0 edge: > 3.5 mm (M4) but < 5.5 mm (FirTree Ø6.5 mm) -> MUST fail edge_overhang!
        let (_, near_edge) = setup_plate_harness(3.5, "fir_tree", 4.5);
        let anchor_v = near_edge["clip_anchor_violations"].as_array().expect("clip_anchor_violations array");
        assert!(
            anchor_v.iter().any(|v| v["clip_tag"] == "CL_MID" && v["kind"] == "edge_overhang"),
            "fir_tree at 4.5 mm from edge must fail 5.5 mm center-to-edge margin: {near_edge}"
        );

        // 6.5 mm from plate Y=0 edge: >= 5.5 mm -> MUST pass cleanly with Ø6.5 mm hole!
        let (_, safe_edge) = setup_plate_harness(3.5, "fir_tree", 6.5);
        assert_eq!(safe_edge["ok"], true, "fir_tree at 6.5 mm from edge must pass: {safe_edge}");
        let holes = safe_edge["mounting_holes"].as_array().expect("mounting_holes array");
        assert_eq!(holes.len(), 1);
        assert_eq!(holes[0]["clip_kind"], "fir_tree");
        assert_eq!(holes[0]["hole_diameter_mm"], 6.5);
    }

    #[test]
    fn harness_check_exposes_hairpin_p0_and_vibration_physics() {
        // Synthetic 180° hairpin at Branch node MUST fail P0 (`ok == false`, `hairpin_junction_violations.len() >= 1`).
        let mut s_hp = Session::new(solidcraft_doc::Document::new("hairpin_test"));
        run(
            &mut s_hp,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"}
                ],
                "cables": [{"id": "W_CAN", "gauge": "26 AWG", "wirecount": 1, "colors": ["GN"]}],
                "connections": [{"from": "J_A:1", "cable": "W_CAN:1", "to": "J_B:1"}]
            }),
        );
        run(&mut s_hp, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 60.0, 0.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s_hp, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [0.0, 80.0, 10.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s_hp,
            "harness.route.create",
            json!({
                "name": "H_HP",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "BRK_N", "kind": "branch", "position": [0.0, 0.0, 0.0], "tangent": [0.0, -1.0, 0.0]},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_IN", "from": "J_A", "to": "BRK_N"},
                    {"id": "SEG_OUT", "from": "BRK_N", "to": "J_B"}
                ]
            }),
        );
        let chk_hp = run(
            &mut s_hp,
            "harness.check",
            json!({"harness": "H_HP", "check_clearance": false, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}),
        );
        assert_eq!(chk_hp["ok"], false, "180° hairpin must fail P0 in harness.check: {chk_hp}");
        let hps = chk_hp["hairpin_junction_violations"].as_array().expect("hairpin_junction_violations array");
        assert_eq!(hps.len(), 1, "expected 1 hairpin violation: {chk_hp}");
        assert_eq!(hps[0]["node_id"], "BRK_N");
        assert!(hps[0]["turn_angle_deg"].as_f64().unwrap_or(0.0) > 170.0);
        assert!(chk_hp["max_bump_sag_3g_mm"].as_f64().is_some_and(|v| v > 0.0));
        assert!(chk_hp["min_natural_freq_hz"].as_f64().is_some_and(|v| v > 0.0));

        // Synthetic smooth 8° sweep through Branch node MUST pass (`ok == true`, 0 hairpin/breakout violations).
        let mut s_ok = Session::new(solidcraft_doc::Document::new("smooth_test"));
        run(
            &mut s_ok,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "JST-GH 2P", "pincount": 2, "plating": "Tin"}
                ],
                "cables": [{"id": "W_CAN", "gauge": "26 AWG", "wirecount": 1, "colors": ["GN"]}],
                "connections": [{"from": "J_A:1", "cable": "W_CAN:1", "to": "J_B:1"}]
            }),
        );
        run(&mut s_ok, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [-60.0, 0.0, 0.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s_ok, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [60.0, 8.43, 0.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s_ok,
            "harness.route.create",
            json!({
                "name": "H_OK",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "BRK_N", "kind": "branch", "position": [0.0, 0.0, 0.0], "tangent": [1.0, 0.0, 0.0]},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_IN", "from": "J_A", "to": "BRK_N"},
                    {"id": "SEG_OUT", "from": "BRK_N", "to": "J_B"}
                ]
            }),
        );
        let chk_ok = run(
            &mut s_ok,
            "harness.check",
            json!({"harness": "H_OK", "check_clearance": false, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}),
        );
        assert_eq!(chk_ok["ok"], true, "smooth 8° sweep must pass harness.check: {chk_ok}");
        assert!(chk_ok["hairpin_junction_violations"].as_array().is_some_and(Vec::is_empty));
        assert!(chk_ok["unrestrained_breakout_violations"].as_array().is_some_and(Vec::is_empty));
        assert!(chk_ok["min_natural_freq_hz"].as_f64().is_some_and(|v| v > 15.0));
    }

    #[test]
    fn sheathed_segment_updates_clip_fill_and_printed_saddle_standoff() {
        let mut s = Session::new(solidcraft_doc::Document::new("sheath_drc_test"));
        run(
            &mut s,
            "solid.box",
            json!({
                "name": "P1S_TopHat",
                "body_name": "P1S_TopHat",
                "corner": [0.0, 0.0, 0.0],
                "length": 180.0,
                "width": 60.0,
                "height": 4.0
            }),
        );
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "JST-GH 3P", "pincount": 3, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "JST-GH 3P", "pincount": 3, "plating": "Tin"}
                ],
                "cables": [
                    {"id": "W_CAN", "gauge": "26 AWG", "wirecount": 3, "colors": ["WH", "GN", "BK"]}
                ],
                "connections": [
                    {"from": "J_A:1", "cable": "W_CAN:1", "to": "J_B:1"},
                    {"from": "J_A:2", "cable": "W_CAN:2", "to": "J_B:2"},
                    {"from": "J_A:3", "cable": "W_CAN:3", "to": "J_B:3"}
                ]
            }),
        );
        // Bare 3x26 AWG OD is ~2.37 mm, but 0.5 mm PVC sleeve sweeps at ~5.57 mm OD (r=2.79 mm -> saddle needs >= 3.79 mm standoff).
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [15.0, 30.0, 12.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [165.0, 30.0, 12.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.clip.create",
            json!({
                "tag": "CL_SAD",
                "anchor": {"face": [90.0, 30.0, 4.0], "body": "P1S_TopHat"},
                "axis": [1.0, 0.0, 0.0],
                "normal_offset": "3.0 mm",
                "max_bundle_od": "4.5 mm",
                "clip_kind": "printed_saddle"
            }),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_SHEATH",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_1", "from": "J_A", "to": "J_B", "clips": ["CL_SAD"], "covering": {"kind": "pvc_sleeve", "wall_mm": 0.5}}
                ]
            }),
        );
        let bad = run(&mut s, "harness.check", json!({"harness": "H_SHEATH", "check_clearance": false, "check_port_exit": false}));
        assert_eq!(bad["ok"], false, "undersized clip on PVC-sleeved segment must fail DRC: {bad}");
        let fill_v = bad["clip_fill_violations"].as_array().expect("clip_fill_violations");
        assert!(fill_v.iter().any(|v| v["clip_tag"] == "CL_SAD"), "expected clip_fill violation for PVC sleeve: {bad}");
        let anc_v = bad["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
        assert!(
            anc_v.iter().any(|v| v["clip_tag"] == "CL_SAD" && v["kind"] == "standoff_too_small"),
            "expected standoff_too_small for 3.0 mm saddle under ~5.57 mm PVC sleeve: {bad}"
        );

        // Increase max_bundle_od to 8 mm and normal_offset to 5.5 mm -> passes cleanly!
        run(
            &mut s,
            "harness.clip.edit",
            json!({"tag": "CL_SAD", "normal_offset": "5.5 mm", "max_bundle_od": "8 mm"}),
        );
        let good = run(&mut s, "harness.check", json!({"harness": "H_SHEATH", "check_clearance": false, "check_port_exit": false}));
        assert_eq!(good["ok"], true, "properly sized PVC-sleeved saddle must pass DRC: {good}");
        assert!(good["clip_fill_violations"].as_array().is_some_and(Vec::is_empty));
        assert!(good["clip_anchor_violations"].as_array().is_some_and(Vec::is_empty));
    }

    #[test]
    fn printed_saddle_overhang_on_narrow_rail_fails_and_wide_rail_passes() {
        let run_rail = |rail_width_mm: f64| -> serde_json::Value {
            let mut s = Session::new(solidcraft_doc::Document::new("rail_overhang_test"));
            run(
                &mut s,
                "solid.box",
                json!({
                    "name": "P1S_Rail",
                    "body_name": "P1S_Rail",
                    "corner": [0.0, -rail_width_mm * 0.5, 0.0],
                    "length": 180.0,
                    "width": rail_width_mm,
                    "height": 4.0
                }),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W_PWR", "gauge": "12 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}
                    ],
                    "connections": [
                        {"from": "J_A:1", "cable": "W_PWR:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "W_PWR:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [15.0, 0.0, 12.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [165.0, 0.0, 12.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.clip.create",
                json!({
                    "tag": "CL_RAIL",
                    "anchor": {"face": [90.0, 0.0, 4.0], "body": "P1S_Rail"},
                    "axis": [1.0, 0.0, 0.0],
                    "normal_offset": "8.0 mm",
                    "max_bundle_od": "14 mm",
                    "clip_kind": "printed_saddle"
                }),
            );
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_RAIL",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [
                        {"id": "SEG_1", "from": "J_A", "to": "J_B", "clips": ["CL_RAIL"]}
                    ]
                }),
            );
            run(&mut s, "harness.check", json!({"harness": "H_RAIL", "check_clearance": false, "check_port_exit": false, "check_wire_overlaps": false}))
        };

        // 8 mm rail: flared saddle overhangs both sides -> MUST fail P0 clip_footprint_overhang!
        let narrow = run_rail(8.0);
        assert_eq!(narrow["ok"], false, "saddle on 8 mm rail must fail P0: {narrow}");
        let anc_v = narrow["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
        assert!(
            anc_v.iter().any(|v| v["clip_tag"] == "CL_RAIL" && v["kind"] == "clip_footprint_overhang"),
            "expected clip_footprint_overhang on 8 mm rail: {narrow}"
        );

        // The flared base spans 2*(1.1*r + 5.05) mm here. Even r=5 mm needs
        // 21.1 mm. The 20 mm legacy fixture is too narrow. At rated r=7, 26 mm fits.
        let marginal = run_rail(20.0);
        assert_eq!(marginal["ok"], false);
        assert_eq!(marginal["clip_anchor_violations"][0]["kind"], "clip_footprint_overhang");
        let wide = run_rail(26.0);
        assert_eq!(wide["ok"], true, "saddle on 26 mm rail must pass: {wide}");
        assert!(wide["clip_anchor_violations"].as_array().is_some_and(Vec::is_empty));
    }

    #[test]
    fn tilted_surface_clip_fails_and_flush_passes() {
        let mut s = Session::new(solidcraft_doc::Document::new("clip_tilt_test"));
        run(
            &mut s,
            "solid.box",
            json!({
                "name": "P1S_WagoRail",
                "body_name": "P1S_WagoRail",
                "corner": [0.0, 0.0, 0.0],
                "length": 24.0,
                "width": 4.0,
                "height": 180.0
            }),
        );
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                ],
                "cables": [{"id": "W_1", "gauge": "14 AWG", "wirecount": 1, "colors": ["RD"]}],
                "connections": [{"from": "J_A:1", "cable": "W_1:1", "to": "J_B:1"}]
            }),
        );
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [12.0, -8.0, 15.0]}, "exit_dir": [0.0, 0.0, 1.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [12.0, -8.0, 165.0]}, "exit_dir": [0.0, 0.0, -1.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.clip.create",
            json!({
                "tag": "CL_TILT",
                "anchor": {"face": [12.0, 0.0, 90.0], "body": "P1S_WagoRail"},
                "axis": [0.0, -0.25, 0.9682],
                "normal_offset": "8.0 mm",
                "max_bundle_od": "12 mm",
                "clip_kind": "printed_saddle"
            }),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_TILT",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_1", "from": "J_A", "to": "J_B", "clips": ["CL_TILT"]}
                ]
            }),
        );
        let tilted = run(&mut s, "harness.check", json!({"harness": "H_TILT", "check_clearance": false, "check_port_exit": false}));
        assert_eq!(tilted["ok"], false, "14.5° tilted clip must fail P0: {tilted}");
        let anc_v = tilted["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
        assert!(
            anc_v.iter().any(|v| v["clip_tag"] == "CL_TILT" && v["kind"] == "clip_axis_tilted"),
            "expected clip_axis_tilted for |axis·n|=0.25: {tilted}"
        );

        // Align axis [0, 0, 1] flush parallel to vertical wall -> MUST pass!
        run(&mut s, "harness.clip.edit", json!({"tag": "CL_TILT", "axis": [0.0, 0.0, 1.0]}));
        let flush = run(&mut s, "harness.check", json!({"harness": "H_TILT", "check_clearance": false, "check_port_exit": false}));
        assert_eq!(flush["ok"], true, "0° flush vertical clip must pass: {flush}");
        assert!(flush["clip_anchor_violations"].as_array().is_some_and(Vec::is_empty));
    }

    #[test]
    fn bare_wire_shared_port_and_pin_swap_crossover_fail_p0() {
        let mk_session = |swap_sb50_pins: bool, add_crossing_riser: bool| -> serde_json::Value {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_overlap_test"));
            let mut conns = vec![
                json!({"from": "WAGO:1", "cable": "W_TAIL:1", "to": if swap_sb50_pins { "SB50:1" } else { "SB50:2" }}),
                json!({"from": "WAGO:2", "cable": "W_TAIL:2", "to": if swap_sb50_pins { "SB50:2" } else { "SB50:1" }}),
            ];
            let mut cables = vec![json!({"id": "W_TAIL", "gauge": "12 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]})];
            let mut connectors = vec![
                json!({"refdes": "WAGO", "connector_type": "WAGO 221-415", "pincount": 4, "plating": "Tin"}),
                json!({"refdes": "SB50", "connector_type": "WAGO 221-412", "pincount": 2, "plating": "Tin"}),
            ];
            if add_crossing_riser {
                connectors.push(json!({"refdes": "PDB", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}));
                cables.push(json!({"id": "W_POS", "gauge": "14 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["RD"]}));
                conns.push(json!({"from": "WAGO:3", "cable": "W_POS:1", "to": "PDB:1"}));
            }
            run(&mut s, "harness.netlist.set", json!({"connectors": connectors, "cables": cables, "connections": conns}));
            run(&mut s, "harness.port.create", json!({"refdes": "WAGO", "anchor": {"point": [0.0, 0.0, 0.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "4 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "SB50", "anchor": {"point": [0.0, -80.0, 0.0]}, "exit_dir": [0.0, 1.0, 0.0], "stub_length": "4 mm"}));
            let mut nodes = vec![
                json!({"id": "WAGO", "kind": "port", "refdes": "WAGO"}),
                json!({"id": "SB50", "kind": "port", "refdes": "SB50"}),
            ];
            let mut segs = vec![json!({"id": "SEG_WHIP", "from": "WAGO", "to": "SB50", "lay_mode": "parallel"})];
            if add_crossing_riser {
                run(&mut s, "harness.port.create", json!({"refdes": "PDB", "anchor": {"point": [-40.0, -50.0, 0.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "4 mm"}));
                nodes.push(json!({"id": "PDB", "kind": "port", "refdes": "PDB"}));
                segs.push(json!({"id": "SEG_RISER", "from": "WAGO", "to": "PDB", "waypoints": [[-15.0, -40.0, 0.0]], "lay_mode": "parallel"}));
            }
            run(&mut s, "harness.route.create", json!({"name": "H_WAGO", "nodes": nodes, "segments": segs}));
            run(
                &mut s,
                "harness.check",
                json!({"harness": "H_WAGO", "check_clearance": false, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}),
            )
        };

        // 1. Pin-swapped RD/BK X-crossing in SEG_WHIP -> MUST fail P0 intra_segment_crossover!
        let swapped = mk_session(true, false);
        assert_eq!(swapped["ok"], false, "pin-swapped RD/BK X-cross must fail P0: {swapped}");
        let ov_swap = swapped["wire_overlap_violations"].as_array().expect("wire_overlap_violations");
        assert!(
            ov_swap.iter().any(|v| v["kind"] == "intra_segment_crossover"),
            "expected intra_segment_crossover: {swapped}"
        );

        // 2. Parallel aligned pin order -> 0 wire_overlap_violations!
        let clean = mk_session(false, false);
        assert!(
            clean["wire_overlap_violations"].as_array().is_some_and(Vec::is_empty),
            "parallel RD/BK wires must have 0 wire_overlap_violations: {clean}"
        );

        // 3. Shared-port corridor crossover (SEG_RISER from WAGO:3 sweeps across SEG_WHIP) -> MUST fail P0 shared_port_crossover!
        let shared = mk_session(false, true);
        assert_eq!(shared["ok"], false, "shared-port corridor crossover must fail P0: {shared}");
        let ov_sh = shared["wire_overlap_violations"].as_array().expect("wire_overlap_violations");
        assert!(
            ov_sh.iter().any(|v| v["kind"] == "shared_port_crossover"),
            "expected shared_port_crossover: {shared}"
        );
    }

    #[test]
    fn universal_all_pairs_brep_gate_catches_all_five_collision_classes() {
        // (a) Foreign `clip_strap × wire`: wire W_FOREIGN slices across CL_A's top zip-tie strap without touching W_MAIN.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("brep_clip_strap_wire"));
            run(
                &mut s,
                "solid.box",
                json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -50.0, 0.0], "length": 200.0, "width": 100.0, "height": 4.0}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_A2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W_MAIN", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W_FOREIGN", "gauge": "16 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["YE"]}
                    ],
                    "connections": [
                        {"from": "J_A1:1", "cable": "W_MAIN:1", "to": "J_A2:1"},
                        {"from": "J_B1:1", "cable": "W_FOREIGN:1", "to": "J_B2:1"}
                    ]
                }),
            );
            // W_MAIN at Z=12 (10 AWG r≈2.35 mm -> PrintedSaddle strap arch spans Z≈14.6..16.0 mm).
            // W_FOREIGN crosses along Y at X=100, Z=15.4 mm (clear of W_MAIN top 14.35, right through CL_A_strap!).
            run(&mut s, "harness.port.create", json!({"refdes": "J_A1", "anchor": {"point": [20.0, 0.0, 12.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_A2", "anchor": {"point": [180.0, 0.0, 12.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B1", "anchor": {"point": [100.0, -40.0, 15.6]}, "exit_dir": [0.0, 1.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B2", "anchor": {"point": [100.0, 40.0, 15.6]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.clip.create",
                json!({"tag": "CL_A", "anchor": {"face": [100.0, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "8.0 mm", "max_bundle_od": "12 mm", "clip_kind": "printed_saddle"}),
            );
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_STRAP",
                    "nodes": [
                        {"id": "J_A1", "kind": "port", "refdes": "J_A1"},
                        {"id": "J_A2", "kind": "port", "refdes": "J_A2"},
                        {"id": "J_B1", "kind": "port", "refdes": "J_B1"},
                        {"id": "J_B2", "kind": "port", "refdes": "J_B2"}
                    ],
                    "segments": [
                        {"id": "SEG_A", "from": "J_A1", "to": "J_A2", "clips": ["CL_A"]},
                        {"id": "SEG_B", "from": "J_B1", "to": "J_B2"}
                    ]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_STRAP", "check_clearance": true, "check_port_exit": false, "check_floating_wires": false, "check_wire_crossings": false, "check_wire_overlaps": false}));
            assert_eq!(chk["ok"], false, "foreign clip_strap x wire must fail P0: {chk}");
            assert!(
                chk["brep_collision_counts"]["clip_strap_x_wire"].as_u64().unwrap_or(0) >= 1,
                "expected clip_strap_x_wire B-Rep hit: {chk}"
            );
        }

        // (b) Foreign `port × wire`: wire W_STR stabs straight through foreign port_J_P1 housing.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("brep_port_wire"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_P1", "connector_type": "Molex Micro-Fit 3.0 4P", "pincount": 4, "plating": "Tin"},
                        {"refdes": "J_P2", "connector_type": "Molex Micro-Fit 3.0 4P", "pincount": 4, "plating": "Tin"},
                        {"refdes": "J_S1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_S2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W_P", "gauge": "22 AWG", "wirecount": 1, "colors": ["GN"]},
                        {"id": "W_STR", "gauge": "12 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}
                    ],
                    "connections": [
                        {"from": "J_P1:1", "cable": "W_P:1", "to": "J_P2:1"},
                        {"from": "J_S1:1", "cable": "W_STR:1", "to": "J_S2:1"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_P1", "connector_id": "molex_microfit_3_0_rcpt", "anchor": {"point": [100.0, 0.0, 20.0]}, "exit_dir": [0.0, 1.0, 0.0], "stub_length": "10 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_P2", "connector_id": "molex_microfit_3_0_rcpt", "anchor": {"point": [100.0, 80.0, 20.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "10 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_S1", "anchor": {"point": [20.0, 0.0, 20.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_S2", "anchor": {"point": [180.0, 0.0, 20.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_PORT",
                    "nodes": [
                        {"id": "J_P1", "kind": "port", "refdes": "J_P1"},
                        {"id": "J_P2", "kind": "port", "refdes": "J_P2"},
                        {"id": "J_S1", "kind": "port", "refdes": "J_S1"},
                        {"id": "J_S2", "kind": "port", "refdes": "J_S2"}
                    ],
                    "segments": [
                        {"id": "SEG_P", "from": "J_P1", "to": "J_P2"},
                        {"id": "SEG_S", "from": "J_S1", "to": "J_S2"}
                    ]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_PORT", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false, "check_wire_crossings": false, "check_wire_overlaps": false}));
            assert_eq!(chk["ok"], false, "foreign port x wire must fail P0: {chk}");
            assert!(
                chk["brep_collision_counts"]["port_x_wire"].as_u64().unwrap_or(0) >= 1,
                "expected port_x_wire B-Rep hit: {chk}"
            );
        }

        // (c) Mid-span `sheath × sheath`: two crossing braided trunks whose sheaths intersect mid-span.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("brep_sheath_sheath"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J3", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J4", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W1", "gauge": "18 AWG", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W2", "gauge": "18 AWG", "wirecount": 1, "colors": ["BK"]}
                    ],
                    "connections": [
                        {"from": "J1:1", "cable": "W1:1", "to": "J2:1"},
                        {"from": "J3:1", "cable": "W2:1", "to": "J4:1"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": {"point": [20.0, 0.0, 20.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": {"point": [180.0, 0.0, 20.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J3", "anchor": {"point": [100.0, -60.0, 23.5]}, "exit_dir": [0.0, 1.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J4", "anchor": {"point": [100.0, 60.0, 23.5]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_SH",
                    "nodes": [
                        {"id": "J1", "kind": "port", "refdes": "J1"},
                        {"id": "J2", "kind": "port", "refdes": "J2"},
                        {"id": "J3", "kind": "port", "refdes": "J3"},
                        {"id": "J4", "kind": "port", "refdes": "J4"}
                    ],
                    "segments": [
                        {"id": "SEG_1", "from": "J1", "to": "J2", "covering": {"kind": "pet_braid", "wall_mm": 0.6}},
                        {"id": "SEG_2", "from": "J3", "to": "J4", "covering": {"kind": "pet_braid", "wall_mm": 0.6}}
                    ]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_SH", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false, "check_wire_crossings": false, "check_wire_overlaps": false}));
            assert_eq!(chk["ok"], false, "mid-span sheath x sheath must fail P0: {chk}");
            assert!(
                chk["brep_collision_counts"]["sheath_x_sheath"].as_u64().unwrap_or(0) >= 1,
                "expected sheath_x_sheath B-Rep hit: {chk}"
            );
        }

        // (d) `wire × wire` B-Rep overlap: two crossing bare 12 AWG wires intersecting at [100, 0, 20].
        {
            let mut s = Session::new(solidcraft_doc::Document::new("brep_wire_wire"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J3", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J4", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W1", "gauge": "12 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W2", "gauge": "12 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["BK"]}
                    ],
                    "connections": [
                        {"from": "J1:1", "cable": "W1:1", "to": "J2:1"},
                        {"from": "J3:1", "cable": "W2:1", "to": "J4:1"}
                    ]
                }),
            );
            // Both short pinned stub spans J1->J2 and J3->J4 cross squarely at [100, 0, 20] so wire relaxation cannot dodge either.
            run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": {"point": [90.0, 0.0, 20.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": {"point": [110.0, 0.0, 20.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J3", "anchor": {"point": [100.0, -10.0, 20.0]}, "exit_dir": [0.0, 1.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J4", "anchor": {"point": [100.0, 10.0, 20.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_WW",
                    "nodes": [
                        {"id": "J1", "kind": "port", "refdes": "J1"},
                        {"id": "J2", "kind": "port", "refdes": "J2"},
                        {"id": "J3", "kind": "port", "refdes": "J3"},
                        {"id": "J4", "kind": "port", "refdes": "J4"}
                    ],
                    "segments": [
                        {"id": "SEG_1", "from": "J1", "to": "J2"},
                        {"id": "SEG_2", "from": "J3", "to": "J4"}
                    ]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_WW", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false, "check_wire_crossings": false, "check_wire_overlaps": false}));
            assert_eq!(chk["ok"], false, "bare wire x wire overlap must fail P0: {chk}");
            assert!(
                chk["brep_collision_counts"]["wire_x_wire"].as_u64().unwrap_or(0) >= 1,
                "expected wire_x_wire B-Rep hit: {chk}"
            );
        }

        // (e) `own_clip_bite > 1.0 mm³`: routed 8 AWG wire bites deeply into its own PrintedSaddle floor.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("brep_own_clip_bite"));
            run(
                &mut s,
                "solid.box",
                json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -40.0, 0.0], "length": 200.0, "width": 80.0, "height": 4.0}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J1", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J2", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [{"id": "W8", "gauge": "8 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                    "connections": [{"from": "J1:1", "cable": "W8:1", "to": "J2:1"}]
                }),
            );
            // 8 AWG (r=3.1 mm): CL_BITE has normal_offset=2.0 mm, so printed saddle lifts cradle center up to
            // h_c = r + 1.45 = 4.55 mm while wire sits at Z = 4 + 2.0 = 6.0 mm -> wire bites solidly through saddle floor!
            run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": {"point": [20.0, 0.0, 6.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": {"point": [180.0, 0.0, 6.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.clip.create",
                json!({"tag": "CL_BITE", "anchor": {"face": [100.0, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "2.0 mm", "max_bundle_od": "12 mm", "clip_kind": "printed_saddle"}),
            );
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_BITE",
                    "nodes": [
                        {"id": "J1", "kind": "port", "refdes": "J1"},
                        {"id": "J2", "kind": "port", "refdes": "J2"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J1", "to": "J2", "clips": ["CL_BITE"]}]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_BITE", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}));
            assert_eq!(chk["ok"], false, "own_clip_bite > 1.0 mm³ must fail P0: {chk}");
            assert!(
                chk["brep_collision_counts"]["own_clip_bite"].as_u64().unwrap_or(0) >= 1,
                "expected own_clip_bite B-Rep hit: {chk}"
            );
        }
    }

    #[test]
    fn point_anchored_port_host_and_mated_bulkhead_ports_exempt_without_hiding_foreign_hits() {
        let mut s = Session::new(solidcraft_doc::Document::new("mated_and_host_port_test"));
        // Own module block for J_A, a 2 mm bulkhead wall for mated disconnect J_PLUG === J_RCPT, and a second module block for J_B.
        run(&mut s, "solid.box", json!({"name": "ModuleA", "body_name": "ModuleA", "corner": [0.0, -10.0, 10.0], "length": 20.0, "width": 20.0, "height": 20.0}));
        run(&mut s, "solid.box", json!({"name": "Bulkhead", "body_name": "Bulkhead", "corner": [99.0, -25.0, 0.0], "length": 2.0, "width": 50.0, "height": 40.0}));
        run(&mut s, "solid.box", json!({"name": "ModuleB", "body_name": "ModuleB", "corner": [180.0, -10.0, 10.0], "length": 20.0, "width": 20.0, "height": 20.0}));
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Molex Micro-Fit 3.0 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_PLUG", "connector_type": "Molex Micro-Fit 3.0 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_RCPT", "connector_type": "Molex Micro-Fit 3.0 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "Molex Micro-Fit 3.0 2P", "pincount": 2, "plating": "Tin"}
                ],
                "cables": [
                    {"id": "W_L", "gauge": "20 AWG", "wirecount": 1, "colors": ["RD"]},
                    {"id": "W_R", "gauge": "20 AWG", "wirecount": 1, "colors": ["RD"]}
                ],
                "connections": [
                    {"from": "J_A:1", "cable": "W_L:1", "to": "J_PLUG:1"},
                    {"from": "J_RCPT:1", "cable": "W_R:1", "to": "J_B:1"}
                ],
                "mates": [{"a": "J_PLUG", "b": "J_RCPT"}]
            }),
        );
        // Point-anchored ports (NO explicit `body`) on ModuleA, Bulkhead, and ModuleB!
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "connector_id": "molex_microfit_3_0_rcpt", "anchor": {"point": [20.0, 0.0, 20.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_PLUG", "connector_id": "molex_microfit_3_0_plug", "anchor": {"point": [99.0, 0.0, 20.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_RCPT", "connector_id": "molex_microfit_3_0_rcpt", "anchor": {"point": [101.0, 0.0, 20.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "connector_id": "molex_microfit_3_0_rcpt", "anchor": {"point": [180.0, 0.0, 20.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_MATE",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_PLUG", "kind": "port", "refdes": "J_PLUG"},
                    {"id": "J_RCPT", "kind": "port", "refdes": "J_RCPT"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_L", "from": "J_A", "to": "J_PLUG"},
                    {"id": "SEG_R", "from": "J_RCPT", "to": "J_B"}
                ]
            }),
        );
        let chk = run(&mut s, "harness.check", json!({"harness": "H_MATE", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}));
        assert_eq!(chk["all_pairs_brep_collisions"], 0, "point-anchored own host & explicitly mated bulkhead disconnect must have 0 B-Rep collisions: {chk}");
        assert_eq!(chk["ok"], true, "expected clean pass: {chk}");

        // Now add a foreign structural P1S rail overlapping J_A's connector housing -> MUST still fail chassis_x_port!
        run(&mut s, "solid.box", json!({"name": "P1S_ForeignRail", "body_name": "P1S_ForeignRail", "corner": [19.0, -5.0, 15.0], "length": 6.0, "width": 10.0, "height": 10.0}));
        let bad = run(&mut s, "harness.check", json!({"harness": "H_MATE", "check_clearance": true, "check_port_exit": false, "check_clip_anchoring": false, "check_floating_wires": false}));
        assert_eq!(bad["ok"], false, "foreign P1S rail colliding with J_A housing must fail P0: {bad}");
        assert!(
            bad["brep_collision_counts"]["chassis_x_port"].as_u64().unwrap_or(0) >= 1,
            "expected chassis_x_port on P1S_ForeignRail: {bad}"
        );
    }

    fn reference_session(case: &str) -> Session {
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../benchmarks/harness_bench_25/cases").join(case).join("reference_solution.sc");
        Session::new(solidcraft_io::read_design(&std::fs::read(path).unwrap()).unwrap())
    }

    #[test]
    fn opposed_fans_on_a_raceway_and_a_merging_power_pair_respect_bend_limits() {
        for (case, id) in [("11_manhattan_cabinet_raceway", "W_RLY_COIL:1"), ("12_tight_battery_controller_bay", "W_DRV_PWR:2")] {
            let s = reference_session(case);
            let ws = s.world_state().unwrap();
            let route = ws.harness_routes.values().next().unwrap();
            let wire = route.wires.iter().find(|w| w.wire_id == id).unwrap();
            assert!(wire.bend_cert.min_radius_mm >= wire.required_bend_radius_mm, "{id}: {:?}", wire.bend_cert);
            assert!(super::check_individual_wire_bends(&route.wires, None).is_empty());
        }
    }

    #[test]
    fn asymmetric_sleeves_have_a_real_interior_wall_probe() {
        for (case, id) in [
            ("12_tight_battery_controller_bay", "seg_hub_drv"),
            ("14_inline_fuse_service_slack", "seg_tap_a"),
            ("23_avionics_gimbal_bay_15cable", "s03_fc_pwr"),
        ] {
            let s = reference_session(case);
            let ws = s.world_state().unwrap();
            let route = ws.harness_routes.values().next().unwrap();
            let p = route.sheath_probes[id];
            let name = format!("{}:sheath_{id}", route.name);
            let body = &ws.bodies.iter().find(|b| b.name == name).unwrap().body;
            let (u, v) = super::plane_basis(p.tangent, None);
            for dir in [u, u * -1.0, v, v * -1.0] {
                let wall = super::outer_wall(p.radius_mm, 40.0, |r| body.contains(p.center + dir * r));
                assert!(wall.is_some_and(|r| r > 0.4), "{name}: {dir:?}");
            }
        }
    }

    #[test]
    fn planned_wall_seed_reduces_probes_without_losing_the_fallback() {
        let probe = |seed| {
            let calls = std::cell::Cell::new(0);
            let radius = super::outer_wall(seed, 25.0, |r| {
                calls.set(calls.get() + 1);
                (8.1..8.75).contains(&r)
            })
            .unwrap();
            assert!((radius - 8.75).abs() < 0.008);
            calls.get()
        };
        assert!(probe(8.75) < probe(6.0));
    }

    #[test]
    fn protected_mouths_long_power_trunk() {
        check_protected_trunk("08_flush_pclamp_rules", "seg_trunk", Trunk::Straight(380.0), &["CL_RAIL_1", "CL_RAIL_2", "CL_RAIL_3"]);
    }

    #[test]
    fn protected_mouths_close_power_clips() {
        check_protected_trunk("09_power_signal_emi", "seg_pwr_north", Trunk::Straight(200.0), &["CL_PWR_W", "CL_PWR_E"]);
    }

    #[test]
    fn protected_mouths_short_breakout() {
        check_protected_trunk("13_mixed_pcb_breakout", "seg_pwr_trunk", Trunk::Breakout, &["CL_PWR"]);
    }

    #[test]
    fn protected_mouths_stacked_ring_lug() {
        check_protected_trunk("22_rover_power_control_12cable", "s_batt_brn", Trunk::StackedLug, &["CL_NEG_W", "CL_NEG_M"]);
    }

    enum Trunk {
        Straight(f64),
        Breakout,
        StackedLug,
    }

    fn check_protected_trunk(case: &str, id: &str, trunk: Trunk, tags: &[&str]) {
        let mut s = reference_session(case);
        let ws = s.world_state().unwrap();
        let route = ws.harness_routes.values().next().unwrap();
        let seg = route.segments.iter().find(|seg| seg.id == id).unwrap();
        let body = |suffix: &str| {
            let name = format!("{}:{suffix}", route.name);
            &ws.bodies.iter().find(|b| b.name == name).unwrap_or_else(|| panic!("missing {name}")).body
        };
        let sheath = body(&format!("sheath_{id}"));
        assert!(!route.failed_sheath_segments.contains(id));
        let bounds = sheath.exact_bounds().unwrap();
        let radius = route.sheath_probes[id].radius_mm;
        let wires: Vec<_> = route.wires.iter().filter(|w| w.segment_ids.iter().any(|sid| sid == id)).collect();
        assert_eq!(wires.len(), 2);
        let index = super::PoseBodyIndex::new(&ws, 0.0).unwrap();
        let (violations, _, _, _) = super::check_clip_anchoring_and_holes(&mut s, &index, route, 12.0, 3.5).unwrap();
        for &tag in tags {
            let _mount = &route.clip_mounts[tag];
        }
        let wire_bodies: Vec<_> = wires
            .iter()
            .map(|w| body(&format!("wire_{}", w.sanitized_id())))
            .collect();
        for wire in &wire_bodies {
            assert_no_overlap(wire, sheath, "wire × sheath");
        }
        if let Trunk::Straight(length) = trunk {
            assert!((seg.arc_length_mm - length).abs() < 1e-6);
            assert!(bounds.max.x - bounds.min.x > 4.0);
            assert_no_overlap(wire_bodies[0], wire_bodies[1], "wire × wire");
            for &tag in tags {
                let cushion = body(&format!("clip_{tag}_cushion"));
                assert_no_overlap(sheath, cushion, "sheath × cushion");
                for wire in &wire_bodies {
                    assert_no_overlap(wire, cushion, "wire × cushion");
                }
                let mount = &route.clip_mounts[tag];
                assert!((mount.bolt_offset_mm.unwrap() - 16.19).abs() < 1e-6);
                assert!(mount.bolt_offset_mm.unwrap() > mount.min_bolt_offset_mm);
                let clip = ws.harness_clips.values().find(|clip| clip.tag == tag).unwrap();
                let center = clip.world_origin;
                for k in -14..=14 {
                    let p = center + super::Vec3::X * (6.95 * f64::from(k) / 14.0) + super::Vec3::Y * (radius - 0.3);
                    assert!(sheath.contains(p), "missing sleeve under {tag} at {p:?}");
                }
            }
            assert!(super::check_individual_wire_bends(&route.wires, None).is_empty());
            assert!(seg.bend_cert.min_radius_mm >= seg.required_bend_radius_mm);
            assert!(!violations.iter().any(|v| v.kind == "fastener_envelope"));
        } else {
            for &tag in tags {
                assert!(violations.iter().any(|v| v.kind == "fastener_envelope" && v.clip_tag == tag), "{tag}: {violations:?}");
            }
            if matches!(trunk, Trunk::Breakout) {
                assert!((seg.arc_length_mm - 32.0).abs() < 1e-6);
                assert!(bounds.max.x - bounds.min.x > 4.0);
                assert!(bounds.max.x > 52.0 - 6.95, "lost contact with the endpoint cushion");
            }
        }
    }

    fn assert_no_overlap(a: &solidcraft_kernel::Body, b: &solidcraft_kernel::Body, label: &str) {
        let overlap = solidcraft_kernel::boolean(a, b, solidcraft_kernel::BoolOp::Intersect).unwrap();
        let volume = overlap.map_or(0.0, |solid| solidcraft_kernel::measure_mass(&solid).unwrap().volume);
        assert_eq!(volume, 0.0, "{label}");
    }

    fn assert_zero_kernel_intersection(a: &solidcraft_kernel::Body, b: &solidcraft_kernel::Body, label: &str) {
        let inter = solidcraft_kernel::boolean(a, b, solidcraft_kernel::BoolOp::Intersect)
            .unwrap_or_else(|e| panic!("direct kernel boolean intersect failed (fail-closed) for {label}: {e}"));
        if let Some(solid) = inter {
            let mass = solidcraft_kernel::measure_mass(&solid)
                .unwrap_or_else(|e| panic!("direct kernel measure_mass failed (fail-closed) for {label}: {e}"));
            assert!(
                mass.volume <= 1e-4,
                "non-zero direct kernel intersection for {label}: vol={:.6} mm³",
                mass.volume
            );
        }
    }

    #[test]
    fn failed_sheath_blocks_clip_anchoring_holes_and_host_exemptions() {
        const P_CLAMP_ENV_OFFSET: f64 = 3.27 + 4.5;

        let build_scene = |with_kink: bool| -> Session {
            let mut s = Session::new(solidcraft_doc::Document::new(if with_kink { "failed_sheath_kink" } else { "failed_sheath_ctrl" }));
            run(
                &mut s,
                "solid.box",
                json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -60.0, 0.0], "length": 240.0, "width": 120.0, "height": 4.0}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C_PWR", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C_PWR:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C_PWR:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 18.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [220.0, 0.0, 18.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut s,
                "harness.clip.create",
                json!({"tag": "CL_P", "anchor": {"face": [75.0, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "14 mm", "max_bundle_od": "18 mm", "clip_kind": "p_clamp"}),
            );
            run(
                &mut s,
                "harness.clip.create",
                json!({"tag": "CL_S", "anchor": {"face": [165.0, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "14 mm", "max_bundle_od": "18 mm", "clip_kind": "printed_saddle"}),
            );
            let waypoints = if with_kink {
                json!([[118.0, 0.0, 18.0], [120.0, 12.0, 18.0], [122.0, 0.0, 18.0]])
            } else {
                json!([])
            };
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_SHEATH",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_1",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_P", "CL_S"],
                        "waypoints": waypoints,
                        "covering": {"kind": "pvc_sleeve", "wall_mm": 1.2}
                    }]
                }),
            );
            s
        };

        // Failed sheath (tight bend R_min <= 1.05 * r_outer skips sheath sweep).
        let mut s = build_scene(true);
        let ws = s.world_state().expect("world state");
        let route = ws.harness_routes.values().next().expect("route").clone();
        assert!(route.failed_sheath_segments.contains("SEG_1"), "SEG_1 must be recorded as failed sheath");
        assert!(route.sheath_bodies.is_empty(), "sheath sweep must be skipped on tight bend");

        // Nominal covered collar/saddle sizing must still be preserved.
        let cov_r = solidcraft_feature_harness::drc::effective_covered_radius_mm(&route.segments[0]);
        let p_mount = route.clip_mounts.get("CL_P").expect("CL_P mount");
        let s_mount = route.clip_mounts.get("CL_S").expect("CL_S mount");
        assert!(
            p_mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET >= cov_r - 1e-6,
            "CL_P nominal covered sizing lost: swept_r={:.3}, cov_r={:.3}",
            p_mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET,
            cov_r
        );
        assert!(
            s_mount.base_half_w_mm >= cov_r + 0.25 + 3.8 + 1.0 - 1e-6,
            "CL_S nominal covered saddle sizing lost: base_half_w={:.3}, cov_r={:.3}",
            s_mount.base_half_w_mm,
            cov_r
        );

        // Direct anchor helper check: zero holes, zero clip_host_bodies exemptions, missing_sheath on both clips.
        {
            let index = super::PoseBodyIndex::new(&ws, 0.0).expect("pose index");
            let (violations, holes, _adv, hosts) = super::check_clip_anchoring_and_holes(&mut s, &index, &route, 12.0, 3.5).expect("anchor check");
            assert!(holes.is_empty(), "failed sheath must emit zero mounting holes: {holes:?}");
            assert!(hosts.is_empty(), "failed sheath must emit zero clip_host_bodies exemptions: {hosts:?}");
            for tag in ["CL_P", "CL_S"] {
                assert!(
                    violations.iter().any(|v| v.clip_tag == tag && v.kind == "missing_sheath"),
                    "expected missing_sheath violation on {tag}: {violations:?}"
                );
            }
        }

        // harness.check with check_clearance: false AND check_clearance: true.
        for check_clr in [false, true] {
            let chk = run(
                &mut s,
                "harness.check",
                json!({
                    "harness": "H_SHEATH",
                    "check_clearance": check_clr,
                    "check_port_exit": false,
                    "check_floating_wires": false,
                    "check_bend_radius": false,
                    "check_wire_overlaps": false
                }),
            );
            assert_eq!(chk["ok"], false, "failed sheath must fail harness.check (check_clearance={check_clr}): {chk}");
            assert_eq!(chk["mounting_holes"].as_array().map(Vec::len).unwrap_or(99), 0, "zero mounting holes expected: {chk}");
            let cavs = chk["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
            for tag in ["CL_P", "CL_S"] {
                assert!(
                    cavs.iter().any(|v| v["clip_tag"] == tag && v["kind"] == "missing_sheath"),
                    "missing_sheath expected on {tag} (check_clearance={check_clr}): {chk}"
                );
            }
            if check_clr {
                assert_eq!(
                    chk["clearance_coverage"]["complete"], false,
                    "failed sheath must report incomplete containment when check_clearance=true: {chk}"
                );
            }
        }

        // Positive control: straight segment sweeps sheath cleanly and passes end-to-end.
        let mut ctrl = build_scene(false);
        let ctrl_ws = ctrl.world_state().expect("ctrl world state");
        let ctrl_route = ctrl_ws.harness_routes.values().next().expect("ctrl route");
        assert!(ctrl_route.failed_sheath_segments.is_empty(), "control must have zero failed sheaths");
        assert_eq!(ctrl_route.sheath_bodies.len(), 1, "control must emit sheath body");
        let ctrl_chk = run(
            &mut ctrl,
            "harness.check",
            json!({
                "harness": "H_SHEATH",
                "check_clearance": true,
                "check_port_exit": false,
                "check_floating_wires": false
            }),
        );
        assert_eq!(ctrl_chk["ok"], true, "positive control must pass: {ctrl_chk}");
        assert_eq!(ctrl_chk["clearance_coverage"]["complete"], true, "control coverage must be complete: {ctrl_chk}");
        assert_eq!(ctrl_chk["mounting_holes"].as_array().map(Vec::len).unwrap_or(0), 1, "control must emit CL_P hole: {ctrl_chk}");

        // Direct-kernel 0.0 mm³ intersection checks on the positive control across wire / sheath / clips.
        let ctrl_wires: Vec<_> = ctrl_ws.bodies.iter().filter(|b| b.name.starts_with("H_SHEATH:wire_")).collect();
        let ctrl_sheath = ctrl_ws.bodies.iter().find(|b| b.name == "H_SHEATH:sheath_SEG_1").expect("ctrl sheath");
        let ctrl_clips: Vec<_> = ctrl_ws.bodies.iter().filter(|b| b.name.starts_with("H_SHEATH:clip_")).collect();
        assert_eq!(ctrl_wires.len(), 2, "expected 2 wires on control");
        assert!(!ctrl_clips.is_empty(), "expected CL_P and CL_S hardware bodies on control");
        for w in &ctrl_wires {
            assert_zero_kernel_intersection(&w.body, &ctrl_sheath.body, &format!("ctrl {} x sheath", w.name));
            for cb in &ctrl_clips {
                assert_zero_kernel_intersection(&w.body, &cb.body, &format!("ctrl {} x {}", w.name, cb.name));
            }
        }
        for cb in &ctrl_clips {
            assert_zero_kernel_intersection(&ctrl_sheath.body, &cb.body, &format!("ctrl sheath x {}", cb.name));
        }

        // Unassigned covered branch (empty packed slots / missing packing) in individual mode
        // must remain in `failed_sheath_segments` and fail closed (no holes, no host exemptions).
        {
            let mut u = Session::new(solidcraft_doc::Document::new("unassigned_covered_branch"));
            run(
                &mut u,
                "solid.box",
                json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -80.0, 0.0], "length": 240.0, "width": 160.0, "height": 4.0}),
            );
            run(
                &mut u,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_UNUSED", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C_1", "gauge": "16 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                    "connections": [{"from": "J_A:1", "cable": "C_1:1", "to": "J_B:1"}]
                }),
            );
            run(&mut u, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 14.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut u, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [200.0, 0.0, 14.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut u, "harness.port.create", json!({"refdes": "J_UNUSED", "anchor": {"point": [110.0, 60.0, 14.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut u,
                "harness.clip.create",
                json!({"tag": "CL_UNASSIGNED", "anchor": {"face": [110.0, 35.0, 4.0], "body": "Deck"}, "axis": [0.0, 1.0, 0.0], "normal_offset": "10 mm", "max_bundle_od": "14 mm", "clip_kind": "p_clamp"}),
            );
            run(
                &mut u,
                "harness.route.create",
                json!({
                    "name": "H_UNASSIGNED",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "BR_1", "kind": "branch", "position": [110.0, 0.0, 14.0]},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"},
                        {"id": "J_UNUSED", "kind": "port", "refdes": "J_UNUSED"}
                    ],
                    "segments": [
                        {"id": "SEG_MAIN_1", "from": "J_A", "to": "BR_1"},
                        {"id": "SEG_MAIN_2", "from": "BR_1", "to": "J_B"},
                        {
                            "id": "SEG_UNASSIGNED",
                            "from": "BR_1",
                            "to": "J_UNUSED",
                            "clips": ["CL_UNASSIGNED"],
                            "covering": {"kind": "pvc_sleeve", "wall_mm": 1.0}
                        }
                    ]
                }),
            );
            let u_ws = u.world_state().expect("unassigned world state");
            let u_route = u_ws.harness_routes.values().next().expect("unassigned route").clone();
            assert!(
                u_route.failed_sheath_segments.contains("SEG_UNASSIGNED"),
                "unassigned covered branch must stay in failed_sheath_segments: {:?}",
                u_route.failed_sheath_segments
            );
            let idx = super::PoseBodyIndex::new(&u_ws, 0.0).expect("unassigned pose index");
            let (viols, holes, _adv, hosts) = super::check_clip_anchoring_and_holes(&mut u, &idx, &u_route, 12.0, 3.5).expect("unassigned anchor check");
            assert!(
                viols.iter().any(|v| v.clip_tag == "CL_UNASSIGNED" && v.kind == "missing_sheath"),
                "expected missing_sheath on CL_UNASSIGNED: {viols:?}"
            );
            assert!(holes.is_empty(), "unassigned covered branch must emit zero holes: {holes:?}");
            assert!(!hosts.contains_key("CL_UNASSIGNED"), "unassigned covered branch must not get host exemption: {hosts:?}");
            let u_chk = run(
                &mut u,
                "harness.check",
                json!({
                    "harness": "H_UNASSIGNED",
                    "check_clearance": false,
                    "check_port_exit": false,
                    "check_floating_wires": false
                }),
            );
            assert_eq!(u_chk["ok"], false, "unassigned covered branch must fail harness.check: {u_chk}");
        }

        // All 5 ClipKinds (PClamp, PrintedSaddle, FirTree, ZipTieBridge, Grommet) on a failed-sheath
        // covered segment must fail closed with `missing_sheath`, zero holes, and zero host exemptions.
        {
            let mut all5 = Session::new(solidcraft_doc::Document::new("failed_sheath_all_five_kinds"));
            run(
                &mut all5,
                "solid.box",
                json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -60.0, 0.0], "length": 340.0, "width": 120.0, "height": 4.0}),
            );
            run(
                &mut all5,
                "solid.box",
                json!({"name": "Bulkhead", "body_name": "Bulkhead", "corner": [284.0, -40.0, 4.0], "length": 2.0, "width": 80.0, "height": 36.0}),
            );
            run(
                &mut all5,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C_PWR", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C_PWR:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C_PWR:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut all5, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 18.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut all5, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [320.0, 0.0, 18.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            for (tag, x, kind) in [
                ("CL_PC", 65.0, "p_clamp"),
                ("CL_PS", 110.0, "printed_saddle"),
                ("CL_FT", 210.0, "fir_tree"),
                ("CL_ZT", 250.0, "zip_tie_bridge"),
            ] {
                run(
                    &mut all5,
                    "harness.clip.create",
                    json!({"tag": tag, "anchor": {"face": [x, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "14 mm", "max_bundle_od": "18 mm", "clip_kind": kind}),
                );
            }
            run(
                &mut all5,
                "harness.clip.create",
                json!({"tag": "CL_GR", "anchor": {"face": [284.0, 0.0, 18.0], "body": "Bulkhead"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "0 mm", "max_bundle_od": "18 mm", "clip_kind": "grommet"}),
            );
            run(
                &mut all5,
                "harness.route.create",
                json!({
                    "name": "H_ALL5",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_1",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_PC", "CL_PS", "CL_FT", "CL_ZT", "CL_GR"],
                        "waypoints": [[158.0, 0.0, 18.0], [160.0, 12.0, 18.0], [162.0, 0.0, 18.0]],
                        "covering": {"kind": "pvc_sleeve", "wall_mm": 1.2}
                    }]
                }),
            );
            let ws5 = all5.world_state().expect("all5 world state");
            let rt5 = ws5.harness_routes.values().next().expect("all5 route").clone();
            assert!(rt5.failed_sheath_segments.contains("SEG_1"), "SEG_1 must be failed");
            let idx5 = super::PoseBodyIndex::new(&ws5, 0.0).expect("all5 pose index");
            let (viols, holes, _adv, hosts) = super::check_clip_anchoring_and_holes(&mut all5, &idx5, &rt5, 12.0, 3.5).expect("all5 anchor check");
            assert!(holes.is_empty(), "all 5 clip kinds must emit zero holes on failed sheath: {holes:?}");
            assert!(hosts.is_empty(), "all 5 clip kinds must emit zero host exemptions on failed sheath: {hosts:?}");
            for tag in ["CL_PC", "CL_PS", "CL_FT", "CL_ZT", "CL_GR"] {
                assert!(
                    viols.iter().any(|v| v.clip_tag == tag && v.kind == "missing_sheath"),
                    "expected missing_sheath on {tag}: {viols:?}"
                );
            }
        }

        // Empty-frame scene (`frame_bodies.is_empty()`) with a failed-sheath covered segment
        // must still emit hard `missing_sheath` violations, zero holes, and zero host exemptions.
        {
            let mut empty = Session::new(solidcraft_doc::Document::new("failed_sheath_empty_frame"));
            run(
                &mut empty,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C_PWR", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C_PWR:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C_PWR:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut empty, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 18.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut empty, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [220.0, 0.0, 18.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(
                &mut empty,
                "harness.clip.create",
                json!({"tag": "CL_EMPTY", "anchor": {"point": [75.0, 0.0, 18.0]}, "axis": [1.0, 0.0, 0.0], "max_bundle_od": "18 mm", "clip_kind": "p_clamp"}),
            );
            run(
                &mut empty,
                "harness.route.create",
                json!({
                    "name": "H_EMPTY",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_1",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_EMPTY"],
                        "waypoints": [[118.0, 0.0, 18.0], [120.0, 12.0, 18.0], [122.0, 0.0, 18.0]],
                        "covering": {"kind": "pvc_sleeve", "wall_mm": 1.2}
                    }]
                }),
            );
            let wse = empty.world_state().expect("empty world state");
            let rte = wse.harness_routes.values().next().expect("empty route").clone();
            assert!(rte.failed_sheath_segments.contains("SEG_1"));
            let idxe = super::PoseBodyIndex::new(&wse, 0.0).expect("empty pose index");
            assert!(idxe.frames.is_empty(), "expected empty frame_bodies");
            let (viols, holes, _adv, hosts) = super::check_clip_anchoring_and_holes(&mut empty, &idxe, &rte, 12.0, 3.5).expect("empty anchor check");
            assert!(holes.is_empty(), "empty-frame failed sheath must emit zero holes: {holes:?}");
            assert!(hosts.is_empty(), "empty-frame failed sheath must emit zero host exemptions: {hosts:?}");
            assert!(
                viols.iter().any(|v| v.clip_tag == "CL_EMPTY" && v.kind == "missing_sheath"),
                "expected missing_sheath on CL_EMPTY in empty-frame scene: {viols:?}"
            );
        }
    }

    #[test]
    fn clip_contact_zone_exempts_validated_host_only_not_foreign_chassis() {
        let mut s = Session::new(solidcraft_doc::Document::new("clip_contact_zone_host_scope"));
        // Narrow HostDeck mounting pad strictly under CL_HOST (`X = 88..112`, top at Z = 4):
        // bundle sits at Z = 13 (normal_offset = 9 mm) with 16 AWG + 0.8 mm sleeve (r_outer ≈ 3.25 mm),
        // so gap to HostDeck is ~5.75 mm < 7.0 mm clearance -> validated host MUST be exempted!
        run(
            &mut s,
            "solid.box",
            json!({"name": "HostDeck", "body_name": "HostDeck", "corner": [88.0, -60.0, 0.0], "length": 24.0, "width": 120.0, "height": 4.0}),
        );
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                ],
                "cables": [{"id": "C_1", "gauge": "16 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                "connections": [{"from": "J_A:1", "cable": "C_1:1", "to": "J_B:1"}]
            }),
        );
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 13.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [180.0, 0.0, 13.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.clip.create",
            json!({"tag": "CL_HOST", "anchor": {"face": [100.0, 0.0, 4.0], "body": "HostDeck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "9 mm", "max_bundle_od": "14 mm", "clip_kind": "p_clamp"}),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_ZONE",
                "wire_mode": "individual",
                "sheath_mode": "solid",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [{
                    "id": "SEG_1",
                    "from": "J_A",
                    "to": "J_B",
                    "clips": ["CL_HOST"],
                    "covering": {"kind": "pvc_sleeve", "wall_mm": 0.8}
                }]
            }),
        );

        // With clearance_mm = 7.0 mm, HostDeck sits at ~5.75 mm < 7.0 mm directly inside CL_HOST's
        // clip_contact_zone -> validated host MUST be exempted and pass with ok == true.
        let ok_host = run(
            &mut s,
            "harness.check",
            json!({
                "harness": "H_ZONE",
                "check_clearance": true,
                "clearance_mm": 7.0,
                "check_port_exit": false,
                "check_floating_wires": false
            }),
        );
        assert_eq!(ok_host["ok"], true, "validated host deck inside clip contact zone must be exempted: {ok_host}");

        // Place a ForeignBlock strictly inside CL_HOST's contact sphere (centered at [100, 0, 13], radius ~12.5 mm)
        // at Z = 18.5..24.5 (~2.2 mm gap above sheath top, < 7.0 mm required clearance, zero overlap).
        run(
            &mut s,
            "solid.box",
            json!({"name": "ForeignBlock", "body_name": "ForeignBlock", "corner": [97.0, -4.0, 18.5], "length": 6.0, "width": 8.0, "height": 6.0}),
        );
        let bad_foreign = run(
            &mut s,
            "harness.check",
            json!({
                "harness": "H_ZONE",
                "check_clearance": true,
                "clearance_mm": 7.0,
                "check_port_exit": false,
                "check_floating_wires": false
            }),
        );
        assert_eq!(bad_foreign["ok"], false, "foreign chassis inside clip contact sphere at < clearance_mm must NOT be exempted: {bad_foreign}");
        let hits = bad_foreign["clearance_hits"].as_array().expect("clearance_hits");
        assert!(
            hits.iter().any(|h| h["other_body"] == "ForeignBlock" && h["overlap"] == false),
            "expected positive-clearance near-miss hit on ForeignBlock: {bad_foreign}"
        );
    }

    #[test]
    fn port_edit_connector_id_invalidates_cache_and_matches_fresh_eval() {
        const P_CLAMP_ENV_OFFSET: f64 = 3.27 + 4.5;

        let mut s = Session::new(solidcraft_doc::Document::new("port_edit_connector_cache"));
        run(
            &mut s,
            "solid.box",
            json!({"name": "Deck", "body_name": "Deck", "corner": [0.0, -60.0, 0.0], "length": 440.0, "width": 120.0, "height": 4.0}),
        );
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Amass XT90", "pincount": 2, "plating": "Gold"},
                    {"refdes": "J_B", "connector_type": "Amass XT90", "pincount": 2, "plating": "Gold"}
                ],
                "cables": [{"id": "C_TRUNK", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}],
                "connections": [
                    {"from": "J_A:1", "cable": "C_TRUNK:1", "to": "J_B:1"},
                    {"from": "J_A:2", "cable": "C_TRUNK:2", "to": "J_B:2"}
                ]
            }),
        );
        run(
            &mut s,
            "harness.port.create",
            json!({"refdes": "J_A", "connector_id": "amass_xt90", "anchor": {"point": [20.0, 0.0, 18.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "10 mm"}),
        );
        run(
            &mut s,
            "harness.port.create",
            json!({"refdes": "J_B", "connector_id": "amass_xt90", "anchor": {"point": [400.0, 0.0, 18.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "10 mm"}),
        );
        for (tag, x) in [("CL_1", 115.0), ("CL_MID", 210.0), ("CL_2", 305.0)] {
            run(
                &mut s,
                "harness.clip.create",
                json!({"tag": tag, "anchor": {"face": [x, 0.0, 4.0], "body": "Deck"}, "axis": [1.0, 0.0, 0.0], "normal_offset": "14 mm", "max_bundle_od": "18 mm", "clip_kind": "p_clamp"}),
            );
        }
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_TRUNK",
                "wire_mode": "individual",
                "sheath_mode": "solid",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [{
                    "id": "SEG_1",
                    "from": "J_A",
                    "to": "J_B",
                    "clips": ["CL_1", "CL_MID", "CL_2"],
                    "covering": {"kind": "pvc_sleeve", "wall_mm": 0.65}
                }]
            }),
        );
        // Populate evaluation cache with amass_xt90 first.
        let _warm = s.world_state().expect("warm cache");

        // Edit both ports from amass_xt90 -> amass_xt60.
        let ed_a = run(&mut s, "harness.port.edit", json!({"refdes": "J_A", "connector_id": "amass_xt60"}));
        let ed_b = run(&mut s, "harness.port.edit", json!({"refdes": "J_B", "connector_id": "amass_xt60"}));
        assert_eq!(ed_a["connector_id"], "amass_xt60", "J_A edit reply: {ed_a}");
        assert_eq!(ed_b["connector_id"], "amass_xt60", "J_B edit reply: {ed_b}");

        let ws_edited = s.world_state().expect("edited world state");
        for refdes in ["J_A", "J_B"] {
            let p = ws_edited.harness_ports.values().find(|p| p.refdes == refdes).expect("port");
            assert_eq!(p.connector_id.as_deref(), Some("amass_xt60"), "stale cached connector_id on {refdes}");
        }

        // Parity with fresh evaluation of the identical document.
        let fresh = Session::new((*s.doc).clone());
        let ws_fresh = fresh.world_state().expect("fresh world state");
        let rt_edited = ws_edited.harness_routes.values().next().expect("edited route");
        let rt_fresh = ws_fresh.harness_routes.values().next().expect("fresh route");
        assert_eq!(rt_edited.bodies, rt_fresh.bodies, "edited vs fresh route bodies diverged");
        assert_eq!(rt_edited.clip_mounts, rt_fresh.clip_mounts, "edited vs fresh clip_mounts diverged");

        let mount = rt_edited.clip_mounts.get("CL_MID").expect("CL_MID mount");
        let swept_r = mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET;
        assert!(swept_r <= 7.40, "expected swept_r <= 7.40 mm for 2×10 AWG XT60 trunk, got {swept_r:.3} mm");

        let chk = run(
            &mut s,
            "harness.check",
            json!({
                "harness": "H_TRUNK",
                "check_clearance": true,
                "check_port_exit": false,
                "check_floating_wires": false
            }),
        );
        assert_eq!(chk["ok"], true, "edited XT60 trunk must pass harness.check: {chk}");

        // Direct kernel 0.0 mm³ intersections across wire / sheath / clamp / cushion.
        let wires: Vec<_> = ws_edited.bodies.iter().filter(|b| b.name.starts_with("H_TRUNK:wire_")).collect();
        let sheath = ws_edited.bodies.iter().find(|b| b.name == "H_TRUNK:sheath_SEG_1").expect("sheath");
        let clips: Vec<_> = ws_edited.bodies.iter().filter(|b| b.name.starts_with("H_TRUNK:clip_CL_MID")).collect();
        assert_eq!(wires.len(), 2, "expected 2 wires");
        assert!(!clips.is_empty(), "expected CL_MID hardware bodies");
        for i in 0..wires.len() {
            for j in (i + 1)..wires.len() {
                assert_zero_kernel_intersection(&wires[i].body, &wires[j].body, &format!("{} x {}", wires[i].name, wires[j].name));
            }
            assert_zero_kernel_intersection(&wires[i].body, &sheath.body, &format!("{} x sheath", wires[i].name));
            for cb in &clips {
                assert_zero_kernel_intersection(&wires[i].body, &cb.body, &format!("{} x {}", wires[i].name, cb.name));
            }
        }
        for cb in &clips {
            assert_zero_kernel_intersection(&sheath.body, &cb.body, &format!("sheath x {}", cb.name));
        }
    }

    #[test]
    fn cross_segment_slab_bleed_does_not_inflate_clip_collar() {
        // Multi-segment U-return route (non-crossing outer/inner U-turn pinout):
        // - `SEG_A` runs +X along Y = 0 from `J_A` (X=0) to `B_TURN_1` (X=160), with clip `CL_A` at X=40, Y=0.
        // - `SEG_B` turns across +Y from `B_TURN_1` (X=160, Y=0) to `B_TURN_2` (X=160, Y=16).
        // - `SEG_C` runs -X along Y = 16 from `B_TURN_2` (X=160, Y=16) back to `J_B` (X=0, Y=16),
        //   passing directly through `CL_A`'s axial slab `X = 40 ± half_win` at `perp = 16 mm < 24 mm`.
        // Because `SEG_C` is owned by the same wires, without per-piece segment ownership `CL_A`'s
        // collar radius would be inflated to ~18+ mm. With per-piece ownership, `CL_A` is sized
        // strictly from `SEG_A`'s owned wire pieces (~2.5 mm), while still clearing `SEG_A` cleanly.
        const P_CLAMP_ENV_OFFSET: f64 = 3.27 + 4.5;
        let mut s = Session::new(solidcraft_doc::Document::new("cross_segment_slab_bleed"));
        run(&mut s, "solid.box", json!({"name": "BasePlate", "body_name": "BasePlate", "corner": [-10.0, -30.0, 0.0], "length": 190.0, "width": 70.0, "height": 4.0}));
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                ],
                "cables": [{"id": "C_SIG", "gauge": "18 AWG", "insulation": "pvc", "wirecount": 2, "colors": ["RD", "BK"]}],
                "connections": [
                    {"from": "J_A:1", "cable": "C_SIG:1", "to": "J_B:2"},
                    {"from": "J_A:2", "cable": "C_SIG:2", "to": "J_B:1"}
                ]
            }),
        );
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 14.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [0.0, 16.0, 14.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.clip.create",
            json!({
                "tag": "CL_A",
                "anchor": {"point": [40.0, 0.0, 14.0]},
                "axis": [1.0, 0.0, 0.0],
                "max_bundle_od": "12 mm",
                "clip_kind": "p_clamp",
                "owner_body": "BasePlate"
            }),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_URETURN",
                "wire_mode": "individual",
                "sheath_mode": "hidden",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "B_TURN_1", "kind": "branch", "position": [160.0, 0.0, 14.0]},
                    {"id": "B_TURN_2", "kind": "branch", "position": [160.0, 16.0, 14.0]},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_A", "from": "J_A", "to": "B_TURN_1", "clips": ["CL_A"]},
                    {"id": "SEG_B", "from": "B_TURN_1", "to": "B_TURN_2"},
                    {"id": "SEG_C", "from": "B_TURN_2", "to": "J_B"}
                ]
            }),
        );

        let ws = s.world_state().expect("world state");
        let route = ws.harness_routes.values().next().expect("route");
        assert_eq!(route.wires.len(), 2);
        for w in &route.wires {
            assert_eq!(w.piece_segment_ids.len(), w.pieces.len());
        }
        let mount = route.clip_mounts.get("CL_A").expect("CL_A mount");
        let swept_r = mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET;
        assert!(
            swept_r < 6.0,
            "CL_A collar radius was inflated by non-owned return leg SEG_C (expected < 6.0 mm, got {swept_r:.3} mm)"
        );
        assert!(
            swept_r >= 2.0,
            "CL_A collar radius must still size to owned SEG_A wires (expected >= 2.0 mm, got {swept_r:.3} mm)"
        );

        // Owned SEG_A wires must still clear CL_A hardware with 0.0 mm³ overlap.
        let clips: Vec<_> = ws.bodies.iter().filter(|b| b.name.starts_with("H_URETURN:clip_CL_A")).collect();
        assert!(!clips.is_empty(), "expected CL_A hardware bodies");
        let wires: Vec<_> = ws.bodies.iter().filter(|b| b.name.starts_with("H_URETURN:wire_")).collect();
        assert_eq!(wires.len(), 2, "expected 2 swept wire bodies");
        for wb in wires {
            for cb in &clips {
                assert_zero_kernel_intersection(&wb.body, &cb.body, &format!("{} x {}", wb.name, cb.name));
            }
        }
    }

    #[test]
    fn returning_non_owned_leg_of_same_wire_does_not_get_own_clip_exemption() {
        // Single-wire U-return: `SEG_A` runs +X along Y = 0 through `CL_A` at X = 40, Y = 0,
        // `SEG_B` turns across +Y at X = 160, and `SEG_C` returns along Y = offset grazing `CL_A`
        // (`0 < vol <= 1.0 mm³`). Even though the wire owns `CL_A` via `SEG_A`, the returning leg
        // `SEG_C` must NOT receive the own-clip exemption.
        let mut s = Session::new(solidcraft_doc::Document::new("return_leg_own_clip"));
        run(&mut s, "solid.box", json!({"name": "BasePlate", "body_name": "BasePlate", "corner": [-10.0, -30.0, 0.0], "length": 190.0, "width": 70.0, "height": 4.0}));
        run(
            &mut s,
            "harness.netlist.set",
            json!({
                "connectors": [
                    {"refdes": "J_A", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"},
                    {"refdes": "J_B", "connector_type": "Generic 1P", "pincount": 1, "plating": "Tin"}
                ],
                "cables": [{"id": "C_RET", "gauge": "18 AWG", "insulation": "pvc", "wirecount": 1, "colors": ["RD"]}],
                "connections": [
                    {"from": "J_A:1", "cable": "C_RET:1", "to": "J_B:1"}
                ]
            }),
        );
        run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 14.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [0.0, 16.0, 14.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
        run(
            &mut s,
            "harness.clip.create",
            json!({
                "tag": "CL_A",
                "anchor": {"point": [40.0, 0.0, 14.0]},
                "axis": [1.0, 0.0, 0.0],
                "max_bundle_od": "12 mm",
                "clip_kind": "fir_tree",
                "owner_body": "BasePlate"
            }),
        );
        run(
            &mut s,
            "harness.route.create",
            json!({
                "name": "H_RET",
                "wire_mode": "individual",
                "sheath_mode": "hidden",
                "nodes": [
                    {"id": "J_A", "kind": "port", "refdes": "J_A"},
                    {"id": "B_1", "kind": "branch", "position": [160.0, 0.0, 14.0]},
                    {"id": "B_2", "kind": "branch", "position": [160.0, 16.0, 14.0]},
                    {"id": "J_B", "kind": "port", "refdes": "J_B"}
                ],
                "segments": [
                    {"id": "SEG_A", "from": "J_A", "to": "B_1", "clips": ["CL_A"]},
                    {"id": "SEG_B", "from": "B_1", "to": "B_2"},
                    {"id": "SEG_C", "from": "B_2", "to": "J_B", "waypoints": [[40.0, 3.85, 14.0]]}
                ]
            }),
        );
        let ws = s.world_state().expect("world state");
        let route = ws.harness_routes.values().next().expect("route");
        let wire = route.wires.first().expect("wire");
        let mut owned = std::collections::BTreeSet::new();
        owned.insert("SEG_A");
        assert!(super::wire_owns_clip_at_point(wire, &owned, Some(super::Vec3::new(40.0, 0.0, 14.0))));
        assert!(!super::wire_owns_clip_at_point(wire, &owned, Some(super::Vec3::new(40.0, 3.85, 14.0))));

        let chk = run(
            &mut s,
            "harness.check",
            json!({
                "harness": "H_RET",
                "check_clearance": true,
                "check_bend_radius": false,
                "check_port_exit": false,
                "check_floating_wires": false,
                "check_clip_anchoring": false
            }),
        );
        let hits = chk["clearance_hits"].as_array().expect("clearance_hits");
        let ret_hit = hits.iter().find(|h| {
            h["overlap"] == true
                && matches!(h["pair_class"].as_str(), Some("clip_strap_x_wire" | "clip_body_x_wire"))
                && (h["harness_body"].as_str().unwrap_or("").contains("CL_A")
                    || h["other_body"].as_str().unwrap_or("").contains("CL_A"))
        });
        let ret_hit = ret_hit.unwrap_or_else(|| panic!("expected non-owned returning leg collision against CL_A, got hits={hits:?}"));
        let vol = ret_hit["volume_mm3"].as_f64().unwrap_or(0.0);
        assert!(vol > 0.01 && vol <= 1.0, "expected grazing overlap in (0.01, 1.0] mm³ to test own-clip exemption, got {vol:.4} mm³ ({ret_hit})");
    }

    #[test]
    fn sheath_failure_diagnostics_report_explicit_reasons_and_clean_control() {
        // 1. EmptyPacking: covered branch with zero routed wires.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("diag_empty_packing"));
            run(&mut s, "solid.box", json!({"name": "Plate", "body_name": "Plate", "corner": [0.0, -40.0, 0.0], "length": 220.0, "width": 120.0, "height": 4.0}));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C1", "gauge": "16 AWG", "insulation": "pvc", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C1:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C1:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 16.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [180.0, 0.0, 16.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.clip.create", json!({"tag": "CL_EMPTY_SEG", "anchor": {"point": [100.0, 30.0, 16.0]}, "axis": [0.0, 1.0, 0.0], "max_bundle_od": "16 mm", "clip_kind": "p_clamp", "owner_body": "Plate"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_EMPTY_PK",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "B_MID", "kind": "branch", "position": [100.0, 0.0, 16.0]},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"},
                        {"id": "B_DEAD", "kind": "branch", "position": [100.0, 60.0, 16.0]}
                    ],
                    "segments": [
                        {"id": "SEG_MAIN_1", "from": "J_A", "to": "B_MID"},
                        {"id": "SEG_MAIN_2", "from": "B_MID", "to": "J_B"},
                        {"id": "SEG_EMPTY", "from": "B_MID", "to": "B_DEAD", "clips": ["CL_EMPTY_SEG"], "covering": {"kind": "pet_braid", "wall_mm": 0.8}}
                    ]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_EMPTY_PK", "check_clearance": true, "check_port_exit": false, "check_floating_wires": false}));
            let sf = chk["sheath_failures"].as_array().expect("sheath_failures array");
            assert!(
                sf.iter().any(|e| e["route"] == "H_EMPTY_PK" && e["segment_id"] == "SEG_EMPTY" && e["reason"] == "empty_packing" && e["detail"].as_str().is_some_and(|d| d.contains("no packed wires"))),
                "expected empty_packing in sheath_failures: {sf:?}"
            );
            let passes = chk["clearance_coverage"]["passes"].as_array().expect("passes");
            assert!(
                passes.iter().any(|p| p["sheaths_skipped"].to_string().contains("SEG_EMPTY") && p["sheaths_skipped"].to_string().contains("no packed wires")),
                "expected detailed sheaths_skipped for EmptyPacking: {passes:?}"
            );
            let cavs = chk["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
            assert!(
                cavs.iter().any(|v| v["clip_tag"] == "CL_EMPTY_SEG" && v["kind"] == "missing_sheath" && v["message"].as_str().is_some_and(|m| m.contains("no packed wires"))),
                "expected detailed missing_sheath for EmptyPacking: {cavs:?}"
            );
        }

        // 2. BendRadiusTooTight: sharp kink in covered segment.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("diag_bend_tight"));
            run(&mut s, "solid.box", json!({"name": "Plate", "body_name": "Plate", "corner": [0.0, -30.0, 0.0], "length": 260.0, "width": 80.0, "height": 4.0}));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C1", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C1:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C1:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 18.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [220.0, 0.0, 18.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.clip.create", json!({"tag": "CL_TIGHT", "anchor": {"point": [75.0, 0.0, 18.0]}, "axis": [1.0, 0.0, 0.0], "max_bundle_od": "18 mm", "clip_kind": "p_clamp", "owner_body": "Plate"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_TIGHT",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_TIGHT",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_TIGHT"],
                        "waypoints": [[118.0, 0.0, 18.0], [120.0, 12.0, 18.0], [122.0, 0.0, 18.0]],
                        "covering": {"kind": "pvc_sleeve", "wall_mm": 1.2}
                    }]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_TIGHT", "check_clearance": true, "check_port_exit": false, "check_floating_wires": false}));
            let sf = chk["sheath_failures"].as_array().expect("sheath_failures array");
            assert!(
                sf.iter().any(|e| e["route"] == "H_TIGHT" && e["segment_id"] == "SEG_TIGHT" && e["reason"] == "bend_radius_too_tight" && e["min_radius_mm"].is_f64() && e["required_mm"].is_f64()),
                "expected bend_radius_too_tight in sheath_failures: {sf:?}"
            );
            let passes = chk["clearance_coverage"]["passes"].as_array().expect("passes");
            assert!(
                passes.iter().any(|p| p["sheaths_skipped"].to_string().contains("SEG_TIGHT") && p["sheaths_skipped"].to_string().contains("bend radius")),
                "expected detailed sheaths_skipped for BendRadiusTooTight: {passes:?}"
            );
            let cavs = chk["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
            assert!(
                cavs.iter().any(|v| v["clip_tag"] == "CL_TIGHT" && v["kind"] == "missing_sheath" && v["message"].as_str().is_some_and(|m| m.contains("bend radius"))),
                "expected detailed missing_sheath for BendRadiusTooTight: {cavs:?}"
            );
        }

        // 3. TrimmedEmpty: short covered segment between two ports where end trims consume the arc length.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("diag_trimmed_empty"));
            run(&mut s, "solid.box", json!({"name": "Plate", "body_name": "Plate", "corner": [0.0, -30.0, 0.0], "length": 100.0, "width": 60.0, "height": 4.0}));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C1", "gauge": "16 AWG", "insulation": "pvc", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C1:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C1:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 16.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [29.0, 0.0, 16.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.clip.create", json!({"tag": "CL_SHORT", "anchor": {"point": [24.5, 0.0, 16.0]}, "axis": [1.0, 0.0, 0.0], "max_bundle_od": "14 mm", "clip_kind": "p_clamp", "owner_body": "Plate"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_TRIM",
                    "wire_mode": "individual",
                    "sheath_mode": "peeled",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_TRIM",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_SHORT"],
                        "covering": {"kind": "pet_braid", "wall_mm": 0.8}
                    }]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_TRIM", "check_clearance": true, "check_port_exit": false, "check_floating_wires": false}));
            let sf = chk["sheath_failures"].as_array().expect("sheath_failures array");
            assert!(
                sf.iter().any(|e| e["route"] == "H_TRIM" && e["segment_id"] == "SEG_TRIM" && e["reason"] == "trimmed_empty" && e["arc_length_mm"].is_f64() && e["trim_start_mm"].is_f64() && e["trim_end_mm"].is_f64()),
                "expected trimmed_empty in sheath_failures: {sf:?}"
            );
            let passes = chk["clearance_coverage"]["passes"].as_array().expect("passes");
            assert!(
                passes.iter().any(|p| p["sheaths_skipped"].to_string().contains("SEG_TRIM") && p["sheaths_skipped"].to_string().contains("trimmed empty")),
                "expected detailed sheaths_skipped for TrimmedEmpty: {passes:?}"
            );
            let cavs = chk["clip_anchor_violations"].as_array().expect("clip_anchor_violations");
            assert!(
                cavs.iter().any(|v| v["clip_tag"] == "CL_SHORT" && v["kind"] == "missing_sheath" && v["message"].as_str().is_some_and(|m| m.contains("trimmed empty"))),
                "expected detailed missing_sheath for TrimmedEmpty: {cavs:?}"
            );
        }

        // 4. Clean control: straight covered segment emits cleanly with zero sheath_failures.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("diag_clean_control"));
            run(&mut s, "solid.box", json!({"name": "Plate", "body_name": "Plate", "corner": [0.0, -30.0, 0.0], "length": 220.0, "width": 60.0, "height": 4.0}));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Generic 2P", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [{"id": "C1", "gauge": "16 AWG", "insulation": "pvc", "wirecount": 2, "colors": ["RD", "BK"]}],
                    "connections": [
                        {"from": "J_A:1", "cable": "C1:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "C1:2", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [20.0, 0.0, 16.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [180.0, 0.0, 16.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "8 mm"}));
            run(&mut s, "harness.clip.create", json!({"tag": "CL_OK", "anchor": {"point": [100.0, 0.0, 16.0]}, "axis": [1.0, 0.0, 0.0], "max_bundle_od": "16 mm", "clip_kind": "p_clamp", "owner_body": "Plate"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_CLEAN",
                    "wire_mode": "individual",
                    "sheath_mode": "solid",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{
                        "id": "SEG_OK",
                        "from": "J_A",
                        "to": "J_B",
                        "clips": ["CL_OK"],
                        "covering": {"kind": "pet_braid", "wall_mm": 0.8}
                    }]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_CLEAN", "check_clearance": true, "check_port_exit": false, "check_floating_wires": false}));
            let sf = chk["sheath_failures"].as_array().expect("sheath_failures array");
            assert!(sf.is_empty(), "clean control must have empty sheath_failures: {sf:?}");
        }
    }

    #[test]
    fn rotated_fixed_axial_port_row_dir_keeps_zero_port_exit_violations() {
        use solidcraft_kernel::MeshTolerance;

        let build_case = |pad_normal: [f64; 3], row_dir: Option<[f64; 3]>| {
            let mut s = Session::new(solidcraft_doc::Document::new("row_dir_fixed_axial"));
            run(
                &mut s,
                "solid.box",
                json!({"name": "HostHdr", "body_name": "HostHdr", "corner": [2.0, 12.0, -10.0], "length": 16.0, "width": 16.0, "height": 10.0}),
            );
            run(
                &mut s,
                "solid.box",
                json!({"name": "FarHdr", "body_name": "FarHdr", "corner": [2.0, 12.0, 80.0], "length": 16.0, "width": 16.0, "height": 10.0}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_PCB", "connector_type": "Molex Micro-Fit 3.0 8P", "pincount": 8},
                        {"refdes": "J_FAR", "connector_type": "Molex Micro-Fit 3.0 8P", "pincount": 8}
                    ],
                    "cables": [{"id": "C_SIG", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 8, "colors": ["RD", "BK", "OG", "GN", "BU", "WH", "VT", "YE"]}],
                    "connections": (1..=8).map(|p| json!({"from": format!("J_PCB:{p}"), "cable": format!("C_SIG:{p}"), "to": format!("J_FAR:{p}")})).collect::<Vec<_>>()
                }),
            );
            let mut port_params = json!({
                "refdes": "J_PCB",
                "connector_id": "molex_microfit_3_0_rcpt",
                "anchor": {"point": [10.0, 20.0, 0.0]},
                "exit_dir": [0.0, 0.0, 1.0],
                "pad_normal": pad_normal,
                "stub_length": "6 mm",
                "meta": {"pincount": 8}
            });
            if let Some(rd) = row_dir {
                port_params["row_dir"] = json!(rd);
            }
            let created = run(&mut s, "harness.port.create", port_params);
            assert_eq!(created["world_row_dir"].is_null(), row_dir.is_none());
            run(
                &mut s,
                "harness.port.create",
                json!({
                    "refdes": "J_FAR",
                    "connector_id": "molex_microfit_3_0_rcpt",
                    "anchor": {"point": [10.0, 20.0, 80.0]},
                    "exit_dir": [0.0, 0.0, -1.0],
                    "pad_normal": [0.0, 0.0, -1.0],
                    "stub_length": "6 mm",
                    "meta": {"pincount": 8}
                }),
            );
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_ROW_DIR",
                    "wire_mode": "individual",
                    "nodes": [
                        {"id": "J_PCB", "kind": "port", "refdes": "J_PCB"},
                        {"id": "J_FAR", "kind": "port", "refdes": "J_FAR"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_PCB", "to": "J_FAR"}]
                }),
            );
            let ws = s.world_state().expect("world state");
            let hbody = ws.bodies.iter().find(|b| b.name == "H_ROW_DIR:port_J_PCB").expect("J_PCB housing");
            let host = ws.bodies.iter().find(|b| b.name == "HostHdr").expect("HostHdr");
            assert_zero_kernel_intersection(&hbody.body, &host.body, "port_J_PCB x HostHdr");
            let route = ws.harness_routes.values().next().expect("route");
            let mut pin_starts = Vec::new();
            for p in 1..=8_u32 {
                let wid = format!("C_SIG:{p}");
                let wire = route.wires.iter().find(|w| w.wire_id == wid).expect("wire");
                let first = wire.pieces.first().expect("first piece");
                let start = match first {
                    solidcraft_feature_harness::spline_graph::CenterlinePiece::Line { a, .. } => *a,
                    solidcraft_feature_harness::spline_graph::CenterlinePiece::CubicBezier { ctrl } => ctrl[0],
                };
                pin_starts.push((p, start));
            }
            let mesh = hbody.body.mesh(&MeshTolerance::chord(0.05)).expect("housing mesh");
            let x_span = mesh.positions.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max)
                - mesh.positions.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
            let y_span = mesh.positions.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max)
                - mesh.positions.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
            let chk = run(
                &mut s,
                "harness.check",
                json!({"harness": "H_ROW_DIR", "check_clearance": false, "check_port_exit": true, "check_floating_wires": false}),
            );
            (x_span, y_span, pin_starts, chk)
        };

        // Positive case: rotated via explicit `row_dir=[0,1,0]` with axial `pad_normal=[0,0,1]` ->
        // Y-major housing, top-view dual-row pin order (1..4 on -X row, 5..8 on +X row, ascending +Y),
        // 0.0 mm³ intersection with flush host ending at Z=0, and 0 port_exit_violations.
        let (rx, ry, pin_starts, rchk) = build_case([0.0, 0.0, 1.0], Some([0.0, 1.0, 0.0]));
        assert!(ry > rx + 4.0, "expected rotated housing Y_span ({ry:.2}) > X_span ({rx:.2})");
        for (p, pt) in pin_starts {
            let want_x = if p <= 4 { 8.5 } else { 11.5 };
            let want_y = 15.5 + 3.0 * f64::from((p - 1) % 4);
            assert!(
                (pt[0] - want_x).abs() < 1e-4 && (pt[1] - want_y).abs() < 1e-4 && pt[2].abs() < 1e-4,
                "pin {p} start mismatch: got {pt:?}, want ({want_x}, {want_y}, 0.0)"
            );
        }
        let rviols = rchk["port_exit_violations"].as_array().expect("port_exit_violations");
        assert!(rviols.is_empty(), "expected 0 port_exit_violations with row_dir, got {rviols:?}");

        // Negative guard: orthogonal `pad_normal=[1,0,0]` on FixedAxial connector must still fail `port_non_axial_exit`.
        let (_nx, _ny, _npins, nchk) = build_case([1.0, 0.0, 0.0], None);
        let nviols = nchk["port_exit_violations"].as_array().expect("port_exit_violations");
        assert!(
            nviols.iter().any(|v| v["kind"] == "port_non_axial_exit"),
            "expected FixedAxial port_non_axial_exit when pad_normal is orthogonal: {nviols:?}"
        );
    }

    #[test]
    fn unemitted_wire_fails_clearance_coverage_closed_and_tight_valid_wire_sweeps() {
        // 1. Positive case: 10 AWG silicone (OD=5.2 mm, r=2.6 mm, 1.15r=2.99 mm, 2.2r=5.72 mm)
        //    on a ~4.5 mm quarter-circle bend (`1.4r < R_min < 2.2r`) must sweep cleanly via
        //    `checked_wire_sweep` and report complete coverage with zero wire_failures.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_tight_valid"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [{"id": "W_TIGHT", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                    "connections": [{"from": "J_A:1", "cable": "W_TIGHT:1", "to": "J_B:1"}]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "2 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [18.5, 18.5, 10.0]}, "exit_dir": [0.0, -1.0, 0.0], "stub_length": "2 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_VALID",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B", "min_bend_factor": 0.5}]
                }),
            );
            let ws = s.world_state().expect("world state");
            let route = ws.harness_routes.values().next().expect("route");
            let wire = route.wires.first().expect("wire");
            let wr = wire.od_mm * 0.5;
            assert!(
                wire.bend_cert.min_radius_mm > wr * 1.15 && wire.bend_cert.min_radius_mm < wr * 2.2,
                "test geometry must sit in (1.15r, 2.2r): R_min={:.3}, r={wr:.3}",
                wire.bend_cert.min_radius_mm
            );
            assert!(route.failed_wires.is_empty(), "valid tight wire must sweep cleanly: {:?}", route.failed_wires);
            assert!(ws.bodies.iter().any(|b| b.name == "H_VALID:wire_W_TIGHT_1"), "expected swept wire body in world_state");
            let chk = run(&mut s, "harness.check", json!({"harness": "H_VALID", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk["wire_failures"], json!([]), "expected empty wire_failures: {chk}");
            assert_eq!(chk["clearance_coverage"]["complete"], true, "expected complete coverage: {chk}");
            assert_eq!(chk["clearance_coverage"]["omitted_bodies"], json!([]), "expected zero omitted_bodies: {chk}");
        }

        // 2. Negative fail-closed case: 180-deg hairpin (`R_min <= 1.15r`) omits wire solid and
        //    MUST record failed_wires, wire_failures, omitted_bodies, complete=false, ok=false.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_hairpin_omit"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [{"id": "W_TIGHT", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                    "connections": [{"from": "J_A:1", "cable": "W_TIGHT:1", "to": "J_B:1"}]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "2 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [0.0, 2.5, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "2 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_FAIL",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B", "min_bend_factor": 0.5}]
                }),
            );
            let ws = s.world_state().expect("world state");
            let route = ws.harness_routes.values().next().expect("route");
            assert!(route.failed_wires.contains_key("W_TIGHT:1"), "hairpin wire must record failed_wires: {:?}", route.failed_wires);
            let chk = run(&mut s, "harness.check", json!({"harness": "H_FAIL", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk["ok"], false, "omitted wire must fail ok: {chk}");
            assert_eq!(chk["clearance_coverage"]["complete"], false, "omitted wire must fail clearance_coverage.complete: {chk}");
            let omitted = chk["clearance_coverage"]["omitted_bodies"].as_array().expect("omitted_bodies");
            assert!(omitted.iter().any(|v| v == "H_FAIL:wire_W_TIGHT_1"), "expected H_FAIL:wire_W_TIGHT_1 in omitted_bodies: {omitted:?}");
            let wf = chk["wire_failures"].as_array().expect("wire_failures");
            assert!(wf.iter().any(|v| v["wire_id"] == "W_TIGHT:1"), "expected W_TIGHT:1 in wire_failures: {wf:?}");
            let chk_noclr = run(&mut s, "harness.check", json!({"harness": "H_FAIL", "check_clearance": false, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk_noclr["ok"], false, "wire_failures must force ok=false even with check_clearance=false");
        }

        // 3. Positive-clearance `near` pass MUST also mark `complete=false` and list missing wire in `unchecked`.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_hairpin_near"));
            run(
                &mut s,
                "solid.box",
                json!({"name": "Wall", "body_name": "Wall", "corner": [0.0, 30.0, 0.0], "length": 40.0, "width": 5.0, "height": 30.0}),
            );
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [{"id": "W_TIGHT", "gauge": "10 AWG", "insulation": "silicone", "wirecount": 1, "colors": ["RD"]}],
                    "connections": [{"from": "J_A:1", "cable": "W_TIGHT:1", "to": "J_B:1"}]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "2 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [0.0, 2.5, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "2 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_FAIL",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B", "min_bend_factor": 0.5}]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_FAIL", "check_clearance": true, "clearance_mm": 2.0, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk["clearance_coverage"]["complete"], false);
            let passes = chk["clearance_coverage"]["passes"].as_array().expect("passes");
            for name in ["chassis", "near", "internal"] {
                let pass = passes.iter().find(|p| p["pass"] == name).unwrap_or_else(|| panic!("missing `{name}` pass in {passes:?}"));
                assert_eq!(pass["complete"], false, "`{name}` pass must be marked incomplete: {pass}");
                let unchecked = pass["unchecked"].as_array().expect("unchecked");
                assert!(
                    unchecked.iter().any(|v| v == "H_FAIL:wire_W_TIGHT_1"),
                    "`{name}` pass unchecked must include H_FAIL:wire_W_TIGHT_1: {unchecked:?}"
                );
            }
        }

        // 4. Dropped-path reconciliation: loopback wire (`segment_ids.is_empty()`) fails closed even with `check_completeness=false`.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_drop_reconcile"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Ring Lug M4", "pincount": 3, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Ring Lug M4", "pincount": 1, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W_LOOP", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W_OK", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["BK"]}
                    ],
                    "connections": [
                        {"from": "J_A:1", "cable": "W_LOOP:1", "to": "J_A:2"},
                        {"from": "J_A:3", "cable": "W_OK:1", "to": "J_B:1"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [40.0, 0.0, 10.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_DROP",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B", "min_bend_factor": 3.0}]
                }),
            );
            let chk = run(&mut s, "harness.check", json!({"harness": "H_DROP", "check_completeness": false, "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk["ok"], false, "dropped path must fail ok: {chk}");
            assert_eq!(chk["clearance_coverage"]["complete"], false);
            assert!(chk["clearance_coverage"]["omitted_bodies"].as_array().expect("omitted").iter().any(|v| v == "H_DROP:wire_W_LOOP_1"));
            assert!(chk["wire_failures"].as_array().expect("wire_failures").iter().any(|v| v["wire_id"] == "W_LOOP:1"));
        }

        // 5. Sanitized-ID collision rejection: `W.A:1` and `W_A:1` both sanitize to `W_A_1`.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_sanitized_collision"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_A", "connector_type": "Ring Lug M4", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_B", "connector_type": "Ring Lug M4", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W.A", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W_A", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["BK"]}
                    ],
                    "connections": [
                        {"from": "J_A:1", "cable": "W.A:1", "to": "J_B:1"},
                        {"from": "J_A:2", "cable": "W_A:1", "to": "J_B:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_A", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_B", "anchor": {"point": [40.0, 0.0, 10.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_COLLIDE",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_A", "kind": "port", "refdes": "J_A"},
                        {"id": "J_B", "kind": "port", "refdes": "J_B"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_A", "to": "J_B", "min_bend_factor": 3.0}]
                }),
            );
            let ws = s.world_state().expect("world state");
            let route = ws.harness_routes.values().next().expect("route");
            assert!(route.failed_wires.contains_key("W.A:1"), "expected W.A:1 in failed_wires: {:?}", route.failed_wires);
            assert!(route.failed_wires.contains_key("W_A:1"), "expected W_A:1 in failed_wires: {:?}", route.failed_wires);
            assert!(!ws.bodies.iter().any(|b| b.name == "H_COLLIDE:wire_W_A_1"), "collided wire body must not be emitted");
            let chk = run(&mut s, "harness.check", json!({"harness": "H_COLLIDE", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}));
            assert_eq!(chk["ok"], false);
            assert_eq!(chk["clearance_coverage"]["complete"], false);
            let wf = chk["wire_failures"].as_array().expect("wire_failures");
            assert!(wf.iter().any(|v| v["wire_id"] == "W.A:1"), "missing W.A:1 in wire_failures: {wf:?}");
            assert!(wf.iter().any(|v| v["wire_id"] == "W_A:1"), "missing W_A:1 in wire_failures: {wf:?}");
        }

        // 6. BOM single-MPN resolution (`43030-0001+0038`) and individual conductor arc lengths.
        {
            let mut s = Session::new(solidcraft_doc::Document::new("wire_bom_mpn_arc_len"));
            run(
                &mut s,
                "harness.netlist.set",
                json!({
                    "connectors": [
                        {"refdes": "J_BOM", "connector_type": "Molex Micro-Fit 3.0", "terminal_mpn": "43030-0001+0038", "pincount": 2, "plating": "Tin"},
                        {"refdes": "J_FAR", "connector_type": "Molex Micro-Fit 3.0", "pincount": 2, "plating": "Tin"}
                    ],
                    "cables": [
                        {"id": "W_18", "gauge": "18 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["RD"]},
                        {"id": "W_22", "gauge": "22 AWG", "insulation": "ptfe", "wirecount": 1, "colors": ["BK"]}
                    ],
                    "connections": [
                        {"from": "J_BOM:1", "cable": "W_18:1", "to": "J_FAR:1"},
                        {"from": "J_BOM:2", "cable": "W_22:1", "to": "J_FAR:2"}
                    ]
                }),
            );
            run(&mut s, "harness.port.create", json!({"refdes": "J_BOM", "anchor": {"point": [0.0, 0.0, 10.0]}, "exit_dir": [1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(&mut s, "harness.port.create", json!({"refdes": "J_FAR", "anchor": {"point": [40.0, 20.0, 10.0]}, "exit_dir": [-1.0, 0.0, 0.0], "stub_length": "4 mm"}));
            run(
                &mut s,
                "harness.route.create",
                json!({
                    "name": "H_BOM",
                    "wire_mode": "individual",
                    "sheath_mode": "hidden",
                    "nodes": [
                        {"id": "J_BOM", "kind": "port", "refdes": "J_BOM"},
                        {"id": "J_FAR", "kind": "port", "refdes": "J_FAR"}
                    ],
                    "segments": [{"id": "SEG_1", "from": "J_BOM", "to": "J_FAR", "min_bend_factor": 3.0}]
                }),
            );
            let ws = s.world_state().expect("world state");
            let route = ws.harness_routes.values().next().expect("route");
            let w18_arc = route.wires.iter().find(|w| w.wire_id == "W_18:1").expect("W_18:1").arc_length_mm;
            let w22_arc = route.wires.iter().find(|w| w.wire_id == "W_22:1").expect("W_22:1").arc_length_mm;
            let bom = run(&mut s, "harness.bom", json!({"harness": "H_BOM"}));
            let rows = bom["wires"].as_array().expect("wires");
            let r18 = rows.iter().find(|r| r["wire_id"] == "W_18:1").expect("W_18:1 row");
            let r22 = rows.iter().find(|r| r["wire_id"] == "W_22:1").expect("W_22:1 row");
            assert_eq!(r18["from_terminal_mpn"], "43030-0038", "18 AWG must resolve to 43030-0038: {r18}");
            assert_eq!(r22["from_terminal_mpn"], "43030-0001", "22 AWG must resolve to 43030-0001: {r22}");
            assert!((r18["measured_3d_mm"].as_f64().expect("len18") - w18_arc).abs() < 1e-6);
            assert!((r22["measured_3d_mm"].as_f64().expect("len22") - w22_arc).abs() < 1e-6);
        }
    }
}
