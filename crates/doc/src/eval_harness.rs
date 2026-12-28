//! Parametric timeline evaluation for `FeatureKind::HarnessPort`, `FeatureKind::HarnessClip`,
//! and `FeatureKind::HarnessRoute`.
//!
//! Resolves persistent `GeoRef` anchors and occurrence transforms (`Mat`) so moving a bracket
//! parameter or driving an assembly joint automatically updates port frames, clip frames, 3D
//! Bézier centerlines, swept B-Rep solids, and exact arc lengths.

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_feature_harness::bundle_od::BundleWire;
use solidcraft_feature_harness::connector_library::{PortExitMode, resolve_connector};
use solidcraft_feature_harness::drc::{is_ring_lug_connector, ring_lug_expected_stud_axis};
use solidcraft_feature_harness::netlist::{ConnectorMeta, assign_wires_to_segments};
use solidcraft_feature_harness::spline_graph::{
    CenterlinePiece, ResolvedNode, ResolvedNodeKind, SegmentClipPass, SegmentInput, compute_branch_tangents, evaluate_harness_segments,
    project_point_onto_line, project_point_onto_plane, radial_dir, unit_dir, unit_dir_or,
};
use solidcraft_feature_harness::wire_packing::{
    EvaluatedWire, SheathDisplayMode, WireRenderMode, iec_wire_rgb, sanitize_wire_id, solve_individual_wire_paths, trim_centerline_by_arc_length,
};
use solidcraft_feature_harness::wire_table::color_info;
use solidcraft_geom::{PlaneGeom, Vec3Geom};
use solidcraft_kernel::api::record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel::{self as kernel, Body, FaceSurface, PathSeg, PointPath, PointPiece, SpaceBezier, SweepOptions};

use crate::construct::{self, Ctx, GeoRef};
use crate::eval::{ModelBody, ModelState};
use crate::expr::{Kind, Value};
use crate::harness::{
    EvaluatedHarnessClip, EvaluatedHarnessPort, EvaluatedHarnessRoute, HarnessClipSpec, HarnessPortSpec, HarnessRouteSpec, RouteNodeKind, RoutePoint,
};
use crate::points::{Dir, Position};
use crate::{DocError, Document, Expr, Feature, Mat, Result, apply_point, apply_vector, mat_mul};

fn eval_length(vals: &BTreeMap<String, Value>, e: &Expr) -> Result<f64> {
    let v = crate::eval::val(vals, e.as_str(), Kind::Length)?;
    if !v.is_finite() {
        return Err(DocError::Invalid(format!("non-finite expression `{}`", e.as_str())));
    }
    Ok(v)
}

fn eval_scalar(vals: &BTreeMap<String, Value>, e: &Expr) -> Result<f64> {
    let v = crate::eval::val(vals, e.as_str(), Kind::Unitless)?;
    if !v.is_finite() {
        return Err(DocError::Invalid(format!("non-finite expression `{}`", e.as_str())));
    }
    Ok(v)
}

fn eval_position(_vals: &BTreeMap<String, Value>, p: &Position) -> Result<Vec3> {
    Ok(p.0)
}

fn eval_dir(_vals: &BTreeMap<String, Value>, d: &Dir) -> Result<Vec3> {
    unit_dir(d.0).ok_or_else(|| DocError::Invalid("direction vector must be non-zero".into()))
}

/// Compute the world transform for an occurrence path (or component's primary occurrence if path is empty).
pub(crate) fn path_world_transform(doc: &Document, occurrence_path: &[u64], component: u64) -> Mat {
    if !occurrence_path.is_empty() {
        let mut m = crate::IDENTITY;
        for &occ_id in occurrence_path {
            if let Some(occ) = doc.occurrences.iter().find(|o| o.id == occ_id) {
                m = mat_mul(&m, &occ.transform);
            }
        }
        return m;
    }
    if component != 0
        && let Some(occ) = doc.occurrences.iter().find(|o| o.component == component)
    {
        return crate::joints::occurrence_world(doc, occ.id);
    }
    crate::IDENTITY
}

/// Resolve a `GeoRef` anchor to `(origin_local, default_normal_local, optional_owner_body)`.
fn resolve_anchor(
    doc: &Document,
    vals: &BTreeMap<String, Value>,
    st: &ModelState,
    component: u64,
    anchor: &GeoRef,
    explicit_body: Option<&str>,
) -> Result<(Vec3, Option<Vec3>, Option<String>)> {
    let ctx = Ctx { doc, vals, st, depth: 0, component };
    match anchor {
        GeoRef::Face { at, name, .. } => {
            if let Ok((mb, fi)) = construct::face_pick(st, anchor)
                && explicit_body.is_none_or(|body| mb.name == body)
            {
                let (pt, normal) = face_point_and_normal(&mb.body, fi, *at);
                return Ok((pt, normal, Some(mb.name.clone())));
            }
            if let Some(bname) = explicit_body
                && let Some(mb) = st.body(bname)
                && !mb.body.is_mesh()
                && let Some((_dist, fi)) = mb.body.nearest_face(*at)
            {
                let (pt, normal) = face_point_and_normal(&mb.body, fi, *at);
                return Ok((pt, normal, Some(mb.name.clone())));
            }
            let _ = name;
            // Fallback to explicit coordinate if face disappeared or body lives in another occurrence.
            Ok((*at, None, explicit_body.map(str::to_string)))
        }
        GeoRef::PlacedEdge { body, at, .. } => {
            if let Some((bname, _ei, pt)) = construct::placed_edge_pick(doc, st, anchor) {
                return Ok((pt, None, Some(bname)));
            }
            Ok((*at, None, Some(body.to_string())))
        }
        GeoRef::Axis { .. } => {
            let (origin, dir) = construct::line(&ctx, anchor)?;
            Ok((origin, unit_dir(dir), explicit_body.map(str::to_string)))
        }
        _ => {
            let pt = construct::point(&ctx, anchor)?;
            Ok((pt, None, explicit_body.map(str::to_string)))
        }
    }
}

/// Live parametric point and outward normal/axis of face `fi` on `body` for nominal pick `at`.
///
/// Projects `at` onto the current moved face surface so a port placed off-center on a plate
/// preserves its in-plane offset while tracking parametric translations/offsets cleanly.
fn face_point_and_normal(body: &Body, fi: usize, at: Vec3) -> (Vec3, Option<Vec3>) {
    match kernel::face_surface(body, fi) {
        Some(FaceSurface::Plane { point, normal, .. }) => {
            let n = Vec3::from(normal);
            (project_point_onto_plane(at, point, n), Some(n))
        }
        Some(FaceSurface::Cylinder { origin, axis, .. }) => {
            let a = Vec3::from(axis);
            (project_point_onto_line(at, origin, a), Some(a))
        }
        Some(FaceSurface::Cone { apex, axis, .. }) => {
            let a = Vec3::from(axis);
            (project_point_onto_line(at, apex, a), Some(a))
        }
        Some(FaceSurface::Torus { center, axis, .. }) => (center, Some(Vec3::from(axis))),
        Some(FaceSurface::Sphere { center, .. }) => (center, radial_dir(at, center)),
        None => (at, None),
    }
}

/// Resolve a `RoutePoint` in component/world coordinates.
fn resolve_route_point(doc: &Document, vals: &BTreeMap<String, Value>, st: &ModelState, component: u64, rp: &RoutePoint) -> Result<Vec3> {
    match rp {
        RoutePoint::Position { pos } => eval_position(vals, pos),
        RoutePoint::Geo { anchor, offset } => {
            let (pt, _, _) = resolve_anchor(doc, vals, st, component, anchor, None)?;
            let off = match offset {
                Some(o) => eval_position(vals, o)?,
                None => Vec3::ZERO,
            };
            Ok(pt + off)
        }
    }
}

/// Evaluate `FeatureKind::HarnessPort` into `st.harness_ports`.
pub(crate) fn eval_harness_port(
    doc: &Document,
    vals: &BTreeMap<String, Value>,
    st: &mut ModelState,
    f: &Feature,
    spec: &HarnessPortSpec,
) -> Result<()> {
    let (local_origin, default_dir, owner_body) = resolve_anchor(doc, vals, st, f.component, &spec.anchor, spec.body.as_deref())?;
    let mut local_dir = match &spec.exit_dir {
        Some(d) => eval_dir(vals, d)?,
        None => default_dir.unwrap_or(Vec3::Z),
    };
    if spec.flip_exit {
        local_dir = local_dir * -1.0;
    }
    let stub_length_mm = eval_length(vals, &spec.stub_length)?.max(0.0);
    let internal_length_mm = eval_length(vals, &spec.internal_length)?.max(0.0);
    let mating_clearance_mm = match &spec.mating_clearance {
        Some(mc) => Some(eval_length(vals, mc)?.max(0.0)),
        None => None,
    };

    let xform = path_world_transform(doc, &spec.occurrence_path, f.component);
    let world_origin = apply_point(&xform, local_origin);
    let world_exit_dir = unit_dir_or(apply_vector(&xform, local_dir), Vec3::Z);
    let world_pad_normal = match &spec.pad_normal {
        Some(pn) => {
            let local_pn = eval_dir(vals, pn)?;
            unit_dir(apply_vector(&xform, local_pn))
        }
        None => None,
    };
    let world_row_dir = match &spec.row_dir {
        Some(rd) => {
            let local_rd = eval_dir(vals, rd)?;
            unit_dir(apply_vector(&xform, local_rd))
        }
        None => None,
    };

    let mut meta = spec.meta.clone();
    if let Some(net_conn) = doc.harness_netlist.connectors.get(&spec.refdes) {
        if meta.connector_type.is_empty() {
            meta.connector_type = net_conn.meta.connector_type.clone();
        }
        if meta.mpn.is_empty() {
            meta.mpn = net_conn.meta.mpn.clone();
        }
        if meta.manufacturer.is_empty() {
            meta.manufacturer = net_conn.meta.manufacturer.clone();
        }
        if meta.pincount == 0 {
            meta.pincount = net_conn.meta.pincount;
        }
        if meta.pinlabels.is_empty() {
            meta.pinlabels = net_conn.meta.pinlabels.clone();
        }
        if meta.plating.is_none() {
            meta.plating = net_conn.meta.plating;
        }
        if meta.terminal_mpn.is_none() {
            meta.terminal_mpn = net_conn.meta.terminal_mpn.clone();
        }
    }

    st.harness_ports.insert(
        f.id,
        EvaluatedHarnessPort {
            feature_id: f.id,
            component: f.component,
            refdes: spec.refdes.clone(),
            occurrence_path: spec.occurrence_path.clone(),
            world_origin,
            world_exit_dir,
            stub_length_mm,
            internal_length_mm,
            mating_clearance_mm,
            connector_id: spec.connector_id.clone(),
            world_pad_normal,
            world_row_dir,
            owner_body,
            meta,
        },
    );
    Ok(())
}

/// Evaluate `FeatureKind::HarnessClip` into `st.harness_clips`.
pub(crate) fn eval_harness_clip(
    doc: &Document,
    vals: &BTreeMap<String, Value>,
    st: &mut ModelState,
    f: &Feature,
    spec: &HarnessClipSpec,
) -> Result<()> {
    let (local_origin, default_dir, owner_body) = resolve_anchor(doc, vals, st, f.component, &spec.anchor, spec.body.as_deref())?;
    let local_axis = match &spec.axis {
        Some(d) => Some(eval_dir(vals, d)?),
        None => default_dir,
    };
    let normal_offset = eval_length(vals, &spec.normal_offset)?;
    let pass_length_mm = eval_length(vals, &spec.pass_length)?.max(0.0);
    let max_bundle_od_mm = eval_length(vals, &spec.max_bundle_od)?.max(0.5);

    let offset_vec = default_dir.or(local_axis).unwrap_or(Vec3::Z) * normal_offset;
    let shifted_local = local_origin + offset_vec;
    if spec.catalog_c_mm.is_some_and(|c| !c.is_finite() || c < 5.0)
        || spec.driver_radius_mm.is_some_and(|r| !r.is_finite() || r <= 0.0)
    {
        return Err(DocError::Invalid("Invalid P-clamp offset or driver radius".into()));
    }

    let xform = path_world_transform(doc, &spec.occurrence_path, f.component);
    let world_origin = apply_point(&xform, shifted_local);
    let world_axis = local_axis.and_then(|a| unit_dir(apply_vector(&xform, a)));
    let world_surface_normal = default_dir.and_then(|n| unit_dir(apply_vector(&xform, n)));
    let world_surface_point = Some(apply_point(&xform, local_origin));
    let owner_body = owner_body.map(|name| {
        if let Some(last) = spec.occurrence_path.last()
            && let Some(occ) = doc.occurrences.iter().find(|o| o.id == *last)
        {
            return doc.world_body_name(st, &name, occ.component, &spec.occurrence_path);
        }
        name
    });

    st.harness_clips.insert(
        f.id,
        EvaluatedHarnessClip {
            feature_id: f.id,
            component: f.component,
            tag: spec.tag.clone(),
            occurrence_path: spec.occurrence_path.clone(),
            world_origin,
            world_axis,
            pass_length_mm,
            max_bundle_od_mm,
            is_strain_relief: spec.is_strain_relief,
            zone: spec.zone.clone(),
            owner_body,
            clip_kind: spec.clip_kind,
            normal_offset_mm: normal_offset,
            standoff_mm: spec.standoff_mm,
            driver_radius_mm: spec.driver_radius_mm,
            catalog_c_mm: spec.catalog_c_mm,
            world_surface_normal,
            world_surface_point,
        },
    );
    Ok(())
}

/// Build a circular `Region2` of radius `r` (two 180° arcs, matching `pipe_region` in `eval.rs`).
fn circle_region(radius: f64) -> Region2 {
    let pi = std::f64::consts::PI;
    Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Arc { center: Vec2::ZERO, radius, start: 0.0, sweep: pi },
                Seg2::Arc { center: Vec2::ZERO, radius, start: pi, sweep: pi },
            ],
        },
        holes: Vec::new(),
    }
}

/// Build a rectangular `Region2` centered at `(cx, cy)` of width `w` and height `h`.
fn rect_region_at(cx: f64, cy: f64, w: f64, h: f64) -> Region2 {
    let hw = (w * 0.5).max(0.5);
    let hh = (h * 0.5).max(0.5);
    let p0 = Vec2::new(cx - hw, cy - hh);
    let p1 = Vec2::new(cx + hw, cy - hh);
    let p2 = Vec2::new(cx + hw, cy + hh);
    let p3 = Vec2::new(cx - hw, cy + hh);
    Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Line { a: p0, b: p1 },
                Seg2::Line { a: p1, b: p2 },
                Seg2::Line { a: p2, b: p3 },
                Seg2::Line { a: p3, b: p0 },
            ],
        },
        holes: Vec::new(),
    }
}

/// Build a rectangular `Region2` centered at `(0, 0)` of width `w` and height `h`.
fn rect_region(w: f64, h: f64) -> Region2 {
    rect_region_at(0.0, 0.0, w, h)
}

/// Build a regular hexagon `Region2` centered at `(0, 0)` with circumradius `radius`.
fn hex_region(radius: f64) -> Region2 {
    let r = radius.max(1.0);
    let mut pts = Vec::with_capacity(6);
    for k in 0..6 {
        let ang = (f64::from(k) * std::f64::consts::TAU) / 6.0;
        pts.push(Vec2::new(r * ang.cos(), r * ang.sin()));
    }
    Region2 { outer: Loop2::polygon(&pts), holes: Vec::new() }
}

/// Nominal ISO 4032 / ASME B18.2.2 RingLug stud geometry keyed strictly by stud size (NEVER wire OD).
#[derive(Clone, Copy)]
struct RingLugStudSpec {
    ring_ir: f64,
    ring_or: f64,
    tongue_t: f64,
    washer_r: f64,
    af: f64,
    nut_h: f64,
}

/// Resolve RingLug ring eye, washer, and hex nut dimensions strictly from `connector_id` / stud spec.
/// Never scales the stud/nut by wire gauge — only the crimp barrel & heat-shrink sleeve scale with wire OD!
fn infer_ring_lug_stud_spec(connector_id: Option<&str>, meta: &ConnectorMeta) -> RingLugStudSpec {
    let cid = connector_id.unwrap_or("").to_ascii_lowercase();
    let meta_low = format!("{} {} {} {}", meta.connector_type, meta.mpn, meta.subtype.as_deref().unwrap_or(""), meta.notes).to_ascii_lowercase();

    let is_3_8 = cid.contains("3_8") || cid.contains("3/8") || cid.contains("m10") || meta_low.contains("3/8") || meta_low.contains("m10");
    let is_m8 = cid.contains("m8") || cid.contains("5_16") || meta_low.contains("m8") || meta_low.contains("5/16");
    let is_m6 = cid.contains("m6") || cid.contains("1_4") || meta_low.contains("m6") || meta_low.contains("1/4");
    let is_m5 = cid.contains("m5") || meta_low.contains("m5");
    let is_m4 = cid.contains("m4") || meta_low.contains("m4");
    let is_m3 = cid.contains("m3") || meta_low.contains("m3");

    if is_3_8 {
        RingLugStudSpec { ring_ir: 5.00, ring_or: 9.0, tongue_t: 2.0, washer_r: 9.0, af: 14.3, nut_h: 7.8 }
    } else if is_m8 {
        RingLugStudSpec { ring_ir: 4.25, ring_or: 7.8, tongue_t: 1.8, washer_r: 7.8, af: 13.0, nut_h: 6.5 }
    } else if is_m6 {
        RingLugStudSpec { ring_ir: 3.25, ring_or: 6.2, tongue_t: 1.4, washer_r: 6.0, af: 10.0, nut_h: 5.0 }
    } else if is_m5 {
        RingLugStudSpec { ring_ir: 2.65, ring_or: 5.2, tongue_t: 1.2, washer_r: 5.0, af: 8.0, nut_h: 4.0 }
    } else if is_m4 {
        RingLugStudSpec { ring_ir: 2.15, ring_or: 4.4, tongue_t: 1.0, washer_r: 4.4, af: 7.0, nut_h: 3.2 }
    } else if is_m3 {
        RingLugStudSpec { ring_ir: 1.65, ring_or: 3.6, tongue_t: 0.8, washer_r: 3.5, af: 5.5, nut_h: 2.4 }
    } else {
        // Safe M5 fallback if no stud size was declared — still never inflated by wire OD.
        RingLugStudSpec { ring_ir: 2.65, ring_or: 5.2, tongue_t: 1.2, washer_r: 5.0, af: 8.0, nut_h: 4.0 }
    }
}

/// Build a sleek revolved heat-shrink sleeve/collar aligned along `axis` (`z in [z0, z1]`)
/// with smooth conical end tapers (`taper_lo` at `z0`, `taper_hi` at `z1`).
#[allow(clippy::too_many_arguments)]
fn build_tapered_sleeve(
    origin: Vec3,
    axis: Vec3,
    r_main: f64,
    r_lo: f64,
    r_hi: f64,
    z0: f64,
    z1: f64,
    taper_lo: f64,
    taper_hi: f64,
) -> Option<Body> {
    let up = unit_dir(axis)?;
    let side = up.any_perp();
    let rp = Plane::new(origin, side, up)?;
    let len = z1 - z0;
    if !(len > 0.5 && r_main > 0.3) {
        return None;
    }
    let t_lo = taper_lo.clamp(0.0, len * 0.4);
    let t_hi = taper_hi.clamp(0.0, len * 0.4);
    let mut pts = Vec::with_capacity(6);
    pts.push(Vec2::new(0.0, z1));
    pts.push(Vec2::new(r_hi.max(0.3), z1));
    if t_hi > 0.15 && (r_main - r_hi).abs() > 0.05 {
        pts.push(Vec2::new(r_main, z1 - t_hi));
    }
    if t_lo > 0.15 && (r_main - r_lo).abs() > 0.05 {
        pts.push(Vec2::new(r_main, z0 + t_lo));
    }
    pts.push(Vec2::new(r_lo.max(0.3), z0));
    pts.push(Vec2::new(0.0, z0));

    let region = Region2 { outer: Loop2::polygon(&pts), holes: Vec::new() };
    if let Ok(mut bodies) = kernel::revolve(&rp, &[region], Vec2::ZERO, Vec2::Y, std::f64::consts::TAU)
        && let Some(body) = bodies.pop()
    {
        return Some(body);
    }
    // Safe cylindrical fallback if revolve is declined on degenerate parameters.
    let plane = Plane::from_normal(origin, up)?;
    kernel::extrude(&plane, &[circle_region(r_main)], z0, z1).ok().and_then(|mut v| v.pop())
}

/// Resolve an `[r, g, b]` display color (`0.0..=1.0`) for a RingLug heat-shrink sleeve from its
/// attached wire color (IEC 60757) or standard insulated crimp-lug gauge coding.
fn ring_lug_sleeve_rgb(doc: &Document, refdes: &str, max_r: f64) -> [f32; 3] {
    for conn in &doc.harness_netlist.connections {
        if (conn.from_refdes == refdes || conn.to_refdes == refdes)
            && let Some(cable) = doc.harness_netlist.cables.get(&conn.cable_id)
            && let Some(wire) = cable.wires.iter().find(|w| w.index == conn.wire_index).or_else(|| cable.wires.first())
            && let Some(info) = color_info(&wire.color)
        {
            return [f32::from(info.rgb[0]) / 255.0, f32::from(info.rgb[1]) / 255.0, f32::from(info.rgb[2]) / 255.0];
        }
    }
    if max_r >= 2.2 {
        [0.86, 0.72, 0.12] // Heavy gauge yellow collar
    } else if max_r >= 1.4 {
        [0.14, 0.40, 0.82] // Mid gauge blue collar
    } else {
        [0.82, 0.16, 0.16] // Light gauge red collar
    }
}

/// Compute effective packed multi-wire conductor radius `(bundle_r_mm, wire_count)` at a port so
/// multi-wire stacked ring-lug barrels & heat-shrink sleeves enclose ALL terminating conductors cleanly
/// without any secondary wire peeking out the side of the sleeve taper.
fn packed_port_wire_radius(radii: &[f64]) -> (f64, usize) {
    if radii.is_empty() {
        return (1.2, 0);
    }
    if radii.len() == 1 {
        return (radii[0], 1);
    }
    let max_r = radii.iter().copied().fold(0.0_f64, f64::max);
    let area_r = radii.iter().map(|r| r * r).sum::<f64>().sqrt() * 1.25;
    let pair_r = if radii.len() == 2 { (radii[0] + radii[1]) * 0.98 } else { area_r };
    (area_r.max(pair_r).max(max_r + 0.35).clamp(0.5, 6.2), radii.len())
}

/// Single source of truth for how far a port's 3D hardware solid (ring-lug barrel + heat-shrink
/// sleeve, rectangular Molex/JST/KF301 housing, barrel plug, or grommet boot) extends along
/// `exit_dir` from `origin` (mm). Both spline stub generation and 3D hardware builders share this
/// exact geometry so NO wire on ANY connector family can bend inside or burst out the side wall
/// of its own connector housing, crimp barrel, or heat-shrink sleeve.
fn port_hardware_exit_extent_mm(
    connector_id: Option<&str>,
    meta: &ConnectorMeta,
    raw_stub_mm: f64,
    wire_r: f64,
) -> (f64, bool, bool, bool) {
    let low = format!("{} {} {}", connector_id.unwrap_or(""), meta.connector_type, meta.mpn).to_ascii_lowercase();
    let is_ring = connector_id
        .and_then(resolve_connector)
        .map_or_else(|| is_ring_lug_connector(meta), |e| e.exit_mode == PortExitMode::TangentToPad);
    let is_usb = !is_ring && (low.contains("usb") || low.contains("rj45") || low.contains("hdmi"));
    let is_barrel = !is_ring && !is_usb && (low.contains("barrel") || low.contains("5.5") || low.contains("circular") || low.contains("m12"));
    let is_rect = !is_ring
        && !is_usb
        && !is_barrel
        && (meta.pincount >= 2 || low.contains("molex") || low.contains("jst") || low.contains("mini-fit") || low.contains("xt60") || low.contains("xt90") || low.contains("sb50") || low.contains("wago") || low.contains("kf301"));

    let extent = if is_ring {
        let stud = infer_ring_lug_stud_spec(connector_id, meta);
        let eff_wire_r = wire_r.clamp(0.5, 6.2);
        let barrel_start = stud.ring_or + 0.4;
        let barrel_len = (eff_wire_r * 1.85).clamp(4.0, 9.0);
        let sleeve_extra = (raw_stub_mm * 0.45).clamp(4.5, 9.5);
        barrel_start + barrel_len + sleeve_extra
    } else if is_usb {
        11.0_f64.max(raw_stub_mm.min(14.0))
    } else if is_rect {
        let depth = (raw_stub_mm * 0.55).clamp(6.0, 11.0);
        depth * 0.55
    } else if is_barrel {
        (raw_stub_mm * 0.75).clamp(8.0, 15.0)
    } else {
        (raw_stub_mm * 0.48).clamp(4.5, 10.0)
    };
    (extent, is_ring, is_barrel, is_rect)
}

/// Resolve realistic display RGB color for molded/stamped connector housings.
fn port_housing_rgb(connector_id: Option<&str>, meta: &ConnectorMeta) -> [f32; 3] {
    let low = format!("{} {} {}", connector_id.unwrap_or(""), meta.connector_type, meta.mpn).to_ascii_lowercase();
    if low.contains("xt60") || low.contains("xt90") {
        [0.90, 0.72, 0.08] // Amass yellow nylon
    } else if low.contains("sb50") || low.contains("anderson") {
        [0.78, 0.14, 0.14] // Anderson red polycarbonate
    } else if low.contains("kf301") || low.contains("phoenix") || low.contains("screw") {
        [0.12, 0.52, 0.22] // PCB terminal-block green
    } else if low.contains("jst") {
        [0.91, 0.90, 0.86] // Natural white JST nylon
    } else if low.contains("wago") {
        [0.44, 0.47, 0.52] // Smoked polycarbonate
    } else if low.contains("bmi") || low.contains("mini-fit") {
        [0.86, 0.85, 0.82] // Natural white Mini-Fit BMI
    } else if low.contains("usb") || low.contains("barrel") || low.contains("microfit") || low.contains("micro-fit") || low.contains("molex") {
        [0.15, 0.16, 0.18] // Matte black PVC / nylon overmold
    } else {
        [0.72, 0.74, 0.78]
    }
}

/// Build realistic 3-part bolted RingLug hardware (supports stacked multi-wire terminals):
/// 1. Flat stamped ring eye(s) + transition tang + metallic crimp barrel (tin-plated copper/silver),
/// 2. Concentric flat washer + 6-sided hex nut/bolt clamping on top of the ring-eye stack,
/// 3. Tapered color-coded heat-shrink insulation sleeve sized to the true packed multi-wire radius.
#[allow(clippy::too_many_arguments)]
fn build_ring_lug_hardware(
    doc: &Document,
    refdes: &str,
    connector_id: Option<&str>,
    meta: &ConnectorMeta,
    origin: Vec3,
    exit_dir: Vec3,
    pad_normal: Option<Vec3>,
    stub_length_mm: f64,
    wire_r: f64,
    wire_count: usize,
) -> Vec<(String, Body)> {
    let mut parts: Vec<(String, Body)> = Vec::new();
    let Some(e_dir) = unit_dir(exit_dir) else { return parts };

    // Choose bolt/stud normal axis orthogonal to `e_dir`.
    let preferred_stud = pad_normal.and_then(unit_dir).or_else(|| ring_lug_expected_stud_axis(meta)).unwrap_or(Vec3::Y);
    let stud_n = (preferred_stud - e_dir * e_dir.dot(preferred_stud))
        .normalized()
        .or_else(|| (Vec3::Z - e_dir * e_dir.dot(Vec3::Z)).normalized())
        .or_else(|| (Vec3::Y - e_dir * e_dir.dot(Vec3::Y)).normalized())
        .or_else(|| (Vec3::X - e_dir * e_dir.dot(Vec3::X)).normalized())
        .unwrap_or(Vec3::Z);
    let Some(side_u) = unit_dir(stud_n.cross(e_dir)) else { return parts };
    let Some(tongue_plane) = Plane::new(origin, e_dir, side_u) else { return parts };
    let Some(barrel_plane) = Plane::from_normal(origin, e_dir) else { return parts };

    // Ring eye, washer, and hex nut follow exact stud spec (NEVER inflated by wire OD).
    let stud = infer_ring_lug_stud_spec(connector_id, meta);
    let ring_ir = stud.ring_ir;
    let ring_or = stud.ring_or;
    let tongue_t = stud.tongue_t;
    let stack_layers = wire_count.clamp(1, 3) as f64;
    let z_eye_bot = -tongue_t * 0.5;
    let z_eye_top = z_eye_bot + tongue_t * stack_layers;

    // Only the crimp barrel & heat-shrink insulation sleeve scale with the true packed conductor bundle radius.
    let eff_wire_r = wire_r.clamp(0.5, 6.2);
    let barrel_r = (eff_wire_r + 0.45).clamp(1.6, 6.6);
    let neck_w = (barrel_r * 1.9).clamp(3.4, ring_or * 1.85);
    let barrel_start = ring_or + 0.4;
    let barrel_len = (eff_wire_r * 1.85).clamp(4.0, 9.0);

    // 1. Flat ring eye (stacked when >= 2 wires terminate on the same stud) + transition tang + metallic crimp barrel.
    let mut metal_solids = Vec::new();
    if let Ok(mut v) = kernel::extrude(&tongue_plane, &[annulus_region(ring_or, ring_ir)], z_eye_bot, z_eye_top)
        && let Some(eye) = v.pop()
    {
        metal_solids.push(eye);
    }
    let tang_x0 = (ring_or - 1.0).max(ring_ir + 0.35);
    let tang_x1 = barrel_start + 1.0;
    let tang_len = (tang_x1 - tang_x0).max(1.2);
    if let Ok(mut v) = kernel::extrude(&tongue_plane, &[rect_region_at(0.5 * (tang_x0 + tang_x1), 0.0, tang_len, neck_w)], z_eye_bot, z_eye_top)
        && let Some(tang) = v.pop()
    {
        metal_solids.push(tang);
    }
    if let Ok(mut v) = kernel::extrude(&barrel_plane, &[circle_region(barrel_r)], barrel_start, barrel_start + barrel_len)
        && let Some(barrel) = v.pop()
    {
        metal_solids.push(barrel);
    }

    let lug_color = Some([0.78_f32, 0.80, 0.84]);
    if let Some(lug_body) = match metal_solids.len() {
        0 => None,
        1 => metal_solids.pop(),
        _ => {
            let refs: Vec<&Body> = metal_solids.iter().collect();
            kernel::union_all(&refs).ok().or_else(|| metal_solids.into_iter().next())
        }
    } {
        parts.push((String::new(), lug_body.with_color(lug_color)));
    }

    // 2. Concentric flat washer + 6-sided hex nut/bolt head clamping down on `+stud_n` atop the lug stack.
    let washer_r = stud.washer_r;
    let washer_h = (tongue_t * 0.65).clamp(0.6, 1.2);
    let hex_r = stud.af / 3.0_f64.sqrt();
    let nut_h = stud.nut_h;
    let z_base = z_eye_top;
    let mut fastener_solids = Vec::new();
    if let Ok(mut v) = kernel::extrude(&tongue_plane, &[annulus_region(washer_r, ring_ir * 0.92)], z_base, z_base + washer_h)
        && let Some(washer) = v.pop()
    {
        fastener_solids.push(washer);
    }
    if let Ok(mut v) = kernel::extrude(&tongue_plane, &[hex_region(hex_r)], z_base + washer_h - 0.05, z_base + washer_h + nut_h)
        && let Some(nut) = v.pop()
    {
        fastener_solids.push(nut);
    }
    let nut_color = Some([0.62_f32, 0.65, 0.69]);
    if let Some(nut_body) = match fastener_solids.len() {
        0 => None,
        1 => fastener_solids.pop(),
        _ => {
            let refs: Vec<&Body> = fastener_solids.iter().collect();
            kernel::union_all(&refs).ok().or_else(|| fastener_solids.into_iter().next())
        }
    } {
        parts.push(("_nut".into(), nut_body.with_color(nut_color)));
    }

    // 3. Sleek tapered color-coded heat-shrink insulation sleeve colinear with `e_dir`,
    //    blending flush onto the conductor jacket OD with zero bulbous shoulder step.
    let sleeve_z0 = barrel_start + barrel_len * 0.45;
    let sleeve_extra = (stub_length_mm * 0.45).clamp(4.5, 9.5);
    let sleeve_z1 = barrel_start + barrel_len + sleeve_extra;
    let sleeve_r = barrel_r + 0.25;
    let sleeve_end_r = (eff_wire_r + 0.08).min(sleeve_r - 0.08).max(0.45);
    let sleeve_color = Some(ring_lug_sleeve_rgb(doc, refdes, eff_wire_r));
    if let Some(sleeve_body) = build_tapered_sleeve(origin, e_dir, sleeve_r, sleeve_r, sleeve_end_r, sleeve_z0, sleeve_z1, 0.0, 3.2) {
        parts.push(("_sleeve".into(), sleeve_body.with_color(sleeve_color)));
    }

    parts
}

/// Build an annular (ring) `Region2` for P-clamp collars, bulkhead grommets, and connector strain-relief boots.
fn annulus_region(r_outer: f64, r_inner: f64) -> Region2 {
    let pi = std::f64::consts::PI;
    let ri = r_inner.clamp(0.4, (r_outer - 0.5).max(0.4));
    Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Arc { center: Vec2::ZERO, radius: r_outer, start: 0.0, sweep: pi },
                Seg2::Arc { center: Vec2::ZERO, radius: r_outer, start: pi, sweep: pi },
            ],
        },
        holes: vec![Loop2 {
            segs: vec![
                Seg2::Arc { center: Vec2::ZERO, radius: ri, start: 0.0, sweep: -pi },
                Seg2::Arc { center: Vec2::ZERO, radius: ri, start: -pi, sweep: -pi },
            ],
        }],
    }
}

/// Convert `CenterlinePiece`s to a kernel `PointPath` (`PointPiece::Spans(Vec<PathSeg>)`).
fn centerline_to_point_path(pieces: &[CenterlinePiece]) -> Result<PointPath> {
    let mut segs = Vec::with_capacity(pieces.len());
    for piece in pieces {
        match piece {
            CenterlinePiece::Line { a, b } => {
                segs.push(PathSeg::Line { a: Vec3::new(a[0], a[1], a[2]), b: Vec3::new(b[0], b[1], b[2]) });
            }
            CenterlinePiece::CubicBezier { ctrl } => {
                let pts = [
                    Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]),
                    Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]),
                    Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]),
                    Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]),
                ];
                let bez = SpaceBezier::cubic(pts).ok_or_else(|| DocError::Invalid("harness cubic Bézier span is not finite".into()))?;
                segs.push(PathSeg::Bezier(bez));
            }
        }
    }
    Ok(PointPath { pieces: vec![PointPiece::Spans(segs)] })
}

/// Evaluate `FeatureKind::HarnessRoute`: resolves nodes & clips, assigns netlist wires, solves
/// exact Bézier splines and bundle ODs, and sweeps each segment into a named 3D B-Rep solid.
pub(crate) fn eval_harness_route(
    doc: &Document,
    vals: &BTreeMap<String, Value>,
    st: &mut ModelState,
    f: &Feature,
    spec: &HarnessRouteSpec,
) -> Result<()> {
    // 1. Resolve all graph nodes to world coordinates.
    let mut resolved_nodes: BTreeMap<String, ResolvedNode> = BTreeMap::new();
    let mut port_nodes: BTreeMap<String, String> = BTreeMap::new();
    let mut anchor_bodies: Vec<String> = Vec::new();

    for node in &spec.nodes {
        match &node.kind {
            RouteNodeKind::Port { refdes, feature, occurrence_path } => {
                let port = feature
                    .and_then(|fid| st.harness_ports.get(&fid.0))
                    .or_else(|| st.harness_ports.values().find(|p| p.refdes == *refdes))
                    .ok_or_else(|| DocError::Unknown(format!("harness port `{refdes}` (create it earlier in the timeline)")))?;
                let (pos, exit_dir, pad_normal, row_dir) = if !occurrence_path.is_empty() && *occurrence_path != port.occurrence_path {
                    // Re-apply explicit occurrence override relative to port's own occurrence.
                    let m = path_world_transform(doc, occurrence_path, port.component);
                    let base = if port.occurrence_path.is_empty() && port.component == 0 {
                        None
                    } else {
                        Some(path_world_transform(doc, &port.occurrence_path, port.component))
                    };
                    let p0 = match &base {
                        Some(b) => crate::mat_inverse(b).map_or(port.world_origin, |inv| apply_point(&inv, port.world_origin)),
                        None => port.world_origin,
                    };
                    let d0 = match &base {
                        Some(b) => crate::mat_inverse(b)
                            .and_then(|inv| unit_dir(apply_vector(&inv, port.world_exit_dir)))
                            .unwrap_or(port.world_exit_dir),
                        None => port.world_exit_dir,
                    };
                    let pn0 = port.world_pad_normal.map(|pn| match &base {
                        Some(b) => crate::mat_inverse(b).and_then(|inv| unit_dir(apply_vector(&inv, pn))).unwrap_or(pn),
                        None => pn,
                    });
                    let rd0 = port.world_row_dir.map(|rd| match &base {
                        Some(b) => crate::mat_inverse(b).and_then(|inv| unit_dir(apply_vector(&inv, rd))).unwrap_or(rd),
                        None => rd,
                    });
                    (
                        apply_point(&m, p0),
                        unit_dir_or(apply_vector(&m, d0), port.world_exit_dir),
                        pn0.and_then(|v| unit_dir(apply_vector(&m, v))),
                        rd0.and_then(|v| unit_dir(apply_vector(&m, v))),
                    )
                } else {
                    (port.world_origin, port.world_exit_dir, port.world_pad_normal, port.world_row_dir)
                };
                if let Some(ref b) = port.owner_body
                    && !anchor_bodies.contains(b)
                {
                    anchor_bodies.push(b.clone());
                }
                port_nodes.insert(port.refdes.clone(), node.id.clone());
                resolved_nodes.insert(
                    node.id.clone(),
                    ResolvedNode {
                        id: node.id.clone(),
                        position: pos,
                        kind: ResolvedNodeKind::Port {
                            refdes: port.refdes.clone(),
                            exit_dir,
                            stub_length_mm: port.stub_length_mm,
                            internal_length_mm: port.internal_length_mm,
                            connector_id: port.connector_id.clone(),
                            pad_normal,
                            row_dir,
                        },
                    },
                );
            }
            RouteNodeKind::Clip { tag, feature, occurrence_path } => {
                let clip = feature
                    .and_then(|fid| st.harness_clips.get(&fid.0))
                    .or_else(|| st.harness_clips.values().find(|c| c.tag == *tag))
                    .ok_or_else(|| DocError::Unknown(format!("harness clip `{tag}` (create it earlier in the timeline)")))?;
                let (pos, axis) = if !occurrence_path.is_empty() && *occurrence_path != clip.occurrence_path {
                    let m = path_world_transform(doc, occurrence_path, clip.component);
                    (apply_point(&m, clip.world_origin), clip.world_axis.and_then(|a| unit_dir(apply_vector(&m, a))))
                } else {
                    (clip.world_origin, clip.world_axis)
                };
                if let Some(ref b) = clip.owner_body
                    && !anchor_bodies.contains(b)
                {
                    anchor_bodies.push(b.clone());
                }
                resolved_nodes.insert(
                    node.id.clone(),
                    ResolvedNode {
                        id: node.id.clone(),
                        position: pos,
                        kind: ResolvedNodeKind::Clip {
                            tag: clip.tag.clone(),
                            axis,
                            pass_length_mm: clip.pass_length_mm,
                            max_bundle_od_mm: clip.max_bundle_od_mm,
                            is_strain_relief: clip.is_strain_relief,
                            zone: clip.zone.clone(),
                        },
                    },
                );
            }
            RouteNodeKind::Branch { position, tangent } => {
                let pos = resolve_route_point(doc, vals, st, f.component, position)?;
                let tan = match tangent {
                    Some(d) => Some(eval_dir(vals, d)?),
                    None => None,
                };
                resolved_nodes
                    .insert(node.id.clone(), ResolvedNode { id: node.id.clone(), position: pos, kind: ResolvedNodeKind::Branch { tangent: tan } });
            }
            RouteNodeKind::Waypoint { position } => {
                let pos = resolve_route_point(doc, vals, st, f.component, position)?;
                resolved_nodes.insert(node.id.clone(), ResolvedNode { id: node.id.clone(), position: pos, kind: ResolvedNodeKind::Waypoint });
            }
        }
    }

    // 2. Assign logical wires from `doc.harness_netlist` across segments by shortest path on graph.
    let edges: Vec<(String, String, String)> = spec.segments.iter().map(|s| (s.id.clone(), s.from.clone(), s.to.clone())).collect();
    let (routed_wires, wires_by_segment) = assign_wires_to_segments(&doc.harness_netlist, &port_nodes, &edges, spec.netlist_filter.as_deref());

    // 2b. Universal Port Hardware Exit-Extent Coupling:
    //     Ensure every routed port's straight wire stub clears the FULL axial length of its own
    //     3D hardware solid (ring-lug barrel + heat-shrink sleeve, Molex/JST/KF301 housing, barrel
    //     plug, or grommet boot) before any bend can begin. Capped to 42% of the shortest incident
    //     segment chord so short jumpers remain smooth, and stored back in `stub_length_mm` so both
    //     wire splines AND procedural hardware solids stay 100% geometrically locked.
    let mut pre_port_wire_radii: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for rw in &routed_wires {
        let bw = BundleWire { gauge: rw.gauge, insulation: rw.insulation, od_override_mm: rw.od_override_mm, shielded: rw.shielded };
        let wr = (bw.effective_od_mm() * 0.5).max(0.4);
        pre_port_wire_radii.entry(rw.connection.from_refdes.clone()).or_default().push(wr);
        pre_port_wire_radii.entry(rw.connection.to_refdes.clone()).or_default().push(wr);
    }
    let mut node_min_chord: BTreeMap<String, f64> = BTreeMap::new();
    for seg in &spec.segments {
        if let (Some(a), Some(b)) = (resolved_nodes.get(&seg.from), resolved_nodes.get(&seg.to)) {
            let d = a.position.distance(b.position);
            node_min_chord.entry(seg.from.clone()).and_modify(|m| *m = m.min(d)).or_insert(d);
            node_min_chord.entry(seg.to.clone()).and_modify(|m| *m = m.min(d)).or_insert(d);
        }
    }
    let mut port_raw_stub_mm: BTreeMap<String, f64> = BTreeMap::new();
    for node in resolved_nodes.values_mut() {
        if let ResolvedNodeKind::Port { refdes, stub_length_mm, connector_id, .. } = &mut node.kind {
            port_raw_stub_mm.insert(refdes.clone(), *stub_length_mm);
            let meta = st
                .harness_ports
                .values()
                .find(|p| p.refdes == *refdes)
                .map(|p| p.meta.clone())
                .or_else(|| doc.harness_netlist.connectors.get(refdes).map(|c| c.meta.clone()))
                .unwrap_or_default();
            let (wr, _) = pre_port_wire_radii.get(refdes).map_or((1.2, 0), |v| packed_port_wire_radius(v));
            let (hw_exit, _, _, _) = port_hardware_exit_extent_mm(connector_id.as_deref(), &meta, *stub_length_mm, wr);
            let min_chord = node_min_chord.get(&node.id).copied().unwrap_or(100.0);
            let max_safe_stub = (min_chord * 0.44).max(*stub_length_mm);
            let target_stub = (*stub_length_mm).max(hw_exit + 1.0).min(max_safe_stub);
            *stub_length_mm = target_stub;
        }
    }

    // 3. Build `SegmentInput`s with resolved interior clips, waypoints, and wire bundles.
    let packing_override = match &spec.packing_factor {
        Some(e) => Some(eval_scalar(vals, e)?),
        None => None,
    };

    let mut seg_inputs = Vec::with_capacity(spec.segments.len());
    for seg in &spec.segments {
        let mut clips = Vec::with_capacity(seg.clips.len());
        for tag in &seg.clips {
            let clip = st
                .harness_clips
                .values()
                .find(|c| c.tag == *tag)
                .ok_or_else(|| DocError::Unknown(format!("harness clip `{tag}` referenced by segment `{}`", seg.id)))?;
            if let Some(ref b) = clip.owner_body
                && !anchor_bodies.contains(b)
            {
                anchor_bodies.push(b.clone());
            }
            clips.push(SegmentClipPass {
                tag: clip.tag.clone(),
                position: clip.world_origin,
                axis: clip.world_axis,
                pass_length_mm: clip.pass_length_mm,
                max_bundle_od_mm: clip.max_bundle_od_mm,
                is_strain_relief: clip.is_strain_relief,
                zone: clip.zone.clone(),
            });
        }
        let mut waypoints = Vec::with_capacity(seg.waypoints.len());
        for wp in &seg.waypoints {
            waypoints.push(resolve_route_point(doc, vals, st, f.component, wp)?);
        }
        let bundle_wires: Vec<BundleWire> = wires_by_segment
            .get(&seg.id)
            .into_iter()
            .flatten()
            .map(|rw| BundleWire { gauge: rw.gauge, insulation: rw.insulation, od_override_mm: rw.od_override_mm, shielded: rw.shielded })
            .collect();
        let slack_pct = eval_scalar(vals, &seg.slack_percent)?.max(0.0);
        let extra_mm = eval_length(vals, &seg.extra_length)?.max(0.0);
        let min_bend_factor = eval_scalar(vals, &seg.min_bend_factor)?.max(1.0);
        let floor_mm = match &seg.min_bend_radius_floor {
            Some(e) => Some(eval_length(vals, e)?),
            None => None,
        };
        let fallback_od_mm = match &seg.fallback_od {
            Some(e) => Some(eval_length(vals, e)?),
            None => None,
        };

        seg_inputs.push(SegmentInput {
            id: seg.id.clone(),
            from_node: seg.from.clone(),
            to_node: seg.to.clone(),
            clips,
            waypoints,
            wires: bundle_wires,
            fallback_od_mm,
            covering: seg.covering.clone(),
            slack_fraction: slack_pct / 100.0,
            extra_length_mm: extra_mm,
            is_dynamic: seg.is_dynamic,
            min_bend_factor,
            min_bend_radius_floor_mm: floor_mm,
            packing_factor_override: packing_override,
        });
    }

    // 4. Evaluate exact spline centerlines, bundle ODs, and certified bend radii.
    let branch_tangents = compute_branch_tangents(&seg_inputs, &resolved_nodes);
    let evaluated_segments = evaluate_harness_segments(&seg_inputs, &resolved_nodes).map_err(|e| DocError::Invalid(e.to_string()))?;

    // Clear any stale bodies previously generated by this route feature (essential when toggling
    // `wire_mode` or `sheath_mode` between `solid` / `translucent` / `peeled` / `hidden`).
    let route_prefix = format!("{}:", spec.name);
    st.bodies.retain(|b| b.feature != f.id && !b.name.starts_with(&route_prefix));

    let effective_wire_mode = match spec.wire_mode {
        Some(m) => m,
        None => {
            if routed_wires.is_empty() {
                WireRenderMode::Bundle
            } else {
                WireRenderMode::Individual
            }
        }
    };
    let run_individual = effective_wire_mode == WireRenderMode::Individual && !routed_wires.is_empty();
    let sheath_mode = spec.sheath_mode.unwrap_or(SheathDisplayMode::Solid);
    let sheath_peel_raw = match &spec.sheath_peel_mm {
        Some(e) => eval_length(vals, e)?.max(0.0),
        None => 0.0,
    };
    let eff_peel_mm = if sheath_peel_raw > 1e-3 { sheath_peel_raw } else { 50.0 };

    // 5. Solve individual physical wires (when in `Individual` mode) and sweep B-Rep solids.
    let mut created_bodies = Vec::new();
    let mut segment_bodies = Vec::new();
    let mut sheath_bodies = Vec::new();
    let mut hardware_bodies = Vec::new();
    let mut contact_zones: Vec<(Vec3, f64)> = Vec::new();
    let mut clip_contact_zones: Vec<(String, Vec3, f64)> = Vec::new();
    let mut branch_max_radius: BTreeMap<String, f64> = BTreeMap::new();
    let mut branch_fallback_tangent: BTreeMap<String, (f64, Vec3)> = BTreeMap::new();
    let mut port_max_radius: BTreeMap<String, f64> = BTreeMap::new();
    let mut clip_collar_specs: BTreeMap<String, (Vec3, Vec3, f64, f64)> = BTreeMap::new();

    let (evaluated_wires, segment_packings): (Vec<EvaluatedWire>, BTreeMap<String, crate::harness::PackedCrossSection>) = if run_individual {
        let mut lay_modes = BTreeMap::new();
        for s_spec in &spec.segments {
            if let Some(lm) = s_spec.lay_mode {
                lay_modes.insert(s_spec.id.clone(), lm);
            }
        }
        solve_individual_wire_paths(&evaluated_segments, &resolved_nodes, &doc.harness_netlist, &routed_wires, &lay_modes)
    } else {
        (Vec::new(), BTreeMap::new())
    };

    for (seg, seg_in) in evaluated_segments.iter().zip(seg_inputs.iter()) {
        let bundle_radius = solidcraft_feature_harness::drc::effective_covered_radius_mm(seg).max(0.5);
        let eff_radius = if run_individual {
            segment_packings
                .get(&seg.id)
                .filter(|pk| !pk.slots.is_empty() && pk.enclosing_radius_mm > 0.25)
                .map_or(bundle_radius, |pk| {
                    // When covered, match at least the shared `effective_covered_radius_mm(seg)`
                    // and `enclosing_r + SHEATH_INNER_CLEARANCE_MM + wall.clamp(SHEATH_MIN_WALL_MM, SHEATH_MAX_WALL_MM)`;
                    // later, when the actual `:sheath_` tube is swept, `clip_collar_specs` is upgraded
                    // to the exact swept `r_outer` so clips NEVER get swallowed by a curved sleeve!
                    let wall = seg.covering.as_ref().map_or(0.15, |c| {
                        c.effective_wall_mm().clamp(
                            solidcraft_feature_harness::drc::SHEATH_MIN_WALL_MM,
                            solidcraft_feature_harness::drc::SHEATH_MAX_WALL_MM,
                        ) + solidcraft_feature_harness::drc::SHEATH_INNER_CLEARANCE_MM
                    });
                    (pk.enclosing_radius_mm + wall).max(bundle_radius).max(0.5)
                })
        } else {
            bundle_radius
        };
        for (nid, tan_at_node) in [(&seg.from_node, seg.start_tangent), (&seg.to_node, seg.end_tangent)] {
            if let Some(n) = resolved_nodes.get(nid) {
                match &n.kind {
                    ResolvedNodeKind::Branch { .. } => {
                        branch_max_radius.entry(nid.clone()).and_modify(|r| *r = r.max(eff_radius)).or_insert(eff_radius);
                        branch_fallback_tangent
                            .entry(nid.clone())
                            .and_modify(|(best_r, best_t)| {
                                if eff_radius > *best_r {
                                    *best_r = eff_radius;
                                    *best_t = tan_at_node;
                                }
                            })
                            .or_insert((eff_radius, tan_at_node));
                    }
                    ResolvedNodeKind::Port { .. } => {
                        port_max_radius.entry(nid.clone()).and_modify(|r| *r = r.max(eff_radius)).or_insert(eff_radius);
                    }
                    ResolvedNodeKind::Clip { tag, axis, pass_length_mm, .. } => {
                        let c_axis = axis.unwrap_or(tan_at_node);
                        clip_collar_specs
                            .entry(tag.clone())
                            .and_modify(|entry| entry.2 = entry.2.max(eff_radius))
                            .or_insert((n.position, c_axis, eff_radius, *pass_length_mm));
                        let len_eff = if *pass_length_mm > 1.0 { pass_length_mm.clamp(7.0, 14.0) } else { 11.5 };
                        clip_contact_zones.push((tag.clone(), n.position, len_eff * 0.5 + eff_radius + 3.5));
                    }
                    _ => {}
                }
            }
        }
        for cp in &seg_in.clips {
            let axis = cp.axis.unwrap_or(seg.start_tangent);
            let len = if cp.pass_length_mm > 1.0 { cp.pass_length_mm.clamp(7.0, 14.0) } else { 11.5 };
            clip_collar_specs
                .entry(cp.tag.clone())
                .and_modify(|entry| entry.2 = entry.2.max(eff_radius))
                .or_insert((cp.position, axis, eff_radius, cp.pass_length_mm));
            clip_contact_zones.push((cp.tag.clone(), cp.position, len * 0.5 + eff_radius + 3.5));
        }

        // In `Bundle` mode (or on a segment with zero assigned netlist wires), sweep the segment tube directly.
        let seg_has_wires = segment_packings.get(&seg.id).is_some_and(|pk| !pk.slots.is_empty());
        if !run_individual || !seg_has_wires {
            let start = seg.start_point().ok_or_else(|| DocError::Invalid(format!("segment `{}` has no start point", seg.id)))?;
            let plane =
                Plane::from_normal(start, seg.start_tangent).ok_or_else(|| DocError::Invalid(format!("segment `{}` has invalid start plane", seg.id)))?;
            let point_path = centerline_to_point_path(&seg.pieces)?;
            // Skip self-intersecting tubes (`R_min <= 1.05 * r`) so `harness.check` still reports exact bend errors.
            let swept_opt = if seg.bend_cert.has_cusp || seg.bend_cert.min_radius_mm <= bundle_radius * 1.05 {
                None
            } else {
                kernel::sweep_point_path_with(&plane, &circle_region(bundle_radius), &point_path, &SweepOptions::default()).ok()
            };
            let body_name = format!("{}:{}", spec.name, seg.id);
            if let Some(swept) = swept_opt {
                let mut mb = ModelBody::new(body_name.clone(), swept, f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(body_name.clone());
                segment_bodies.push(body_name);
            }
        }
    }

    // Freeze nominal packing before sheath trimming and local chord sagitta
    // enlarge the modeled collar. These adjustments may invalidate a hole only.
    let nominal_radii: BTreeMap<_, _> = clip_collar_specs.iter().map(|(tag, spec)| (tag.clone(), spec.2)).collect();
    let mut failed_sheath_segments: BTreeSet<String> = BTreeSet::new();
    let mut sheath_failures: BTreeMap<String, crate::harness::SheathFailureReason> = BTreeMap::new();
    let mut failed_wires: BTreeMap<String, String> = BTreeMap::new();
    let mut emitted_sheath_spans: BTreeMap<String, (Vec<CenterlinePiece>, f64)> = BTreeMap::new();
    let mut emitted_cuff_spans: BTreeMap<String, Vec<(Vec<CenterlinePiece>, f64)>> = BTreeMap::new();
    // 5b. In `Individual` mode: sweep EVERY SINGLE PHYSICAL WIRE at exact wire OD + IEC insulation color,
    //     plus separate smooth hollow peelable/translucent sheathing over covered trunk spans!
    if run_individual {
        let mut routed_counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut san_to_wids: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for rw in &routed_wires {
            let wid = format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index);
            *routed_counts.entry(wid.clone()).or_insert(0) += 1;
            san_to_wids.entry(sanitize_wire_id(&wid)).or_default().insert(wid);
        }
        for (wid, count) in &routed_counts {
            if *count > 1 {
                failed_wires.insert(wid.clone(), format!("duplicate routed wire id `{wid}` ({count} occurrences)"));
            }
        }
        for (san, wids) in &san_to_wids {
            if wids.len() > 1 {
                let list = wids.iter().cloned().collect::<Vec<_>>().join(", ");
                for wid in wids {
                    failed_wires.insert(
                        wid.clone(),
                        format!("sanitized wire id collision `{san}` shared by [{list}]"),
                    );
                }
            }
        }
        let mut eval_counts: BTreeMap<&str, usize> = BTreeMap::new();
        for wire in &evaluated_wires {
            *eval_counts.entry(wire.wire_id.as_str()).or_insert(0) += 1;
        }
        for rw in &routed_wires {
            let wid = format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index);
            if !eval_counts.contains_key(wid.as_str()) {
                let msg = if rw.segment_ids.is_empty() {
                    "routed wire has empty segment path (dropped before centerline evaluation)".to_string()
                } else {
                    "routed wire was dropped during centerline evaluation".to_string()
                };
                failed_wires.entry(wid).or_insert(msg);
            }
        }
        for (wid, count) in eval_counts {
            if count > 1 {
                failed_wires.insert(wid.to_string(), format!("duplicate evaluated wire path `{wid}` ({count} occurrences)"));
            }
        }
        for wire in &evaluated_wires {
            if failed_wires.contains_key(&wire.wire_id) {
                continue;
            }
            let wire_r = (wire.od_mm * 0.5).max(0.25);
            // Only skip physically self-intersecting / cusped wires (`R_min <= 1.15 * wire_r`);
            // try both single-circle and 8-arc validated sweeps so tight valid bends are checked
            // in B-Rep clearance DRC, and record any omission in `failed_wires` (fail closed!).
            if wire.bend_cert.has_cusp {
                failed_wires.insert(wire.wire_id.clone(), "wire centerline has a geometric cusp".into());
                continue;
            }
            if wire.bend_cert.min_radius_mm <= wire_r * 1.15 {
                failed_wires.insert(
                    wire.wire_id.clone(),
                    format!(
                        "bend radius {:.2} mm <= {:.2} mm (1.15x wire radius {:.2} mm)",
                        wire.bend_cert.min_radius_mm,
                        wire_r * 1.15,
                        wire_r
                    ),
                );
                continue;
            }
            if let Some(swept) = checked_wire_sweep(&wire.pieces, wire_r) {
                let body_name = format!("{}:wire_{}", spec.name, wire.sanitized_id());
                let mut mb = ModelBody::new(body_name.clone(), swept.with_color(Some(iec_wire_rgb(&wire.color))), f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(body_name.clone());
                segment_bodies.push(body_name);
            } else {
                failed_wires.insert(
                    wire.wire_id.clone(),
                    format!("wire B-Rep sweep failed validation (r={wire_r:.2} mm, R_min={:.2} mm)", wire.bend_cert.min_radius_mm),
                );
            }
        }

        if sheath_mode != SheathDisplayMode::Hidden {
            // Count how many covered segments meet at each node so adjacent covered trunk spans
            // join 100% flush with zero bare gap in `Solid`/`Translucent` modes.
            let mut covered_node_radii: BTreeMap<String, Vec<(f64, Vec3, [f32; 3])>> = BTreeMap::new();
            let mut node_incident_segs: BTreeMap<String, Vec<&crate::harness::EvaluatedSegment>> = BTreeMap::new();
            for seg in &evaluated_segments {
                node_incident_segs.entry(seg.from_node.clone()).or_default().push(seg);
                node_incident_segs.entry(seg.to_node.clone()).or_default().push(seg);
            }
            // Pre-sample swept individual wire centerlines so every hollow PET sheath inner radius
            // encloses 100% of actual swept wire splines (including curved/helical deviations) with
            // zero visual wire-through-sleeve clipping.
            let eval_piece = |piece: &CenterlinePiece, t: f64| -> Vec3 {
                eval_centerline_piece(piece, t)
            };
            let wire_samples: BTreeMap<String, (f64, Vec<Vec3>)> = evaluated_wires
                .iter()
                .map(|w| {
                    let mut pts = Vec::new();
                    for piece in &w.pieces {
                        for k in 0..=8 {
                            pts.push(eval_piece(piece, f64::from(k) / 8.0));
                        }
                    }
                    (w.wire_id.clone(), (w.od_mm * 0.5, pts))
                })
                .collect();

            // Pre-sample segment centerlines near every multi-way Branch node (`degree >= 3`) so
            // diverging daughter sheaths pull back cleanly past where sibling sleeves & wires separate
            // (eliminating `sheath_x_sheath` and `sheath_x_wire` collisions at Y-junctions / fan-outs!).
            let sample_seg_near_node = |seg: &crate::harness::EvaluatedSegment, from_start: bool, max_dist: f64| -> Vec<Vec3> {
                let mut pts = Vec::new();
                let mut acc = 0.0_f64;
                if from_start {
                    for piece in &seg.pieces {
                        let plen = piece.arc_length_mm().max(1e-6);
                        let steps = ((plen / 1.5).ceil() as usize).clamp(2, 24);
                        for k in 0..=steps {
                            let s = acc + plen * (k as f64) / (steps as f64);
                            if s > max_dist {
                                return pts;
                            }
                            pts.push(eval_piece(piece, (k as f64) / (steps as f64)));
                        }
                        acc += plen;
                    }
                } else {
                    for piece in seg.pieces.iter().rev() {
                        let plen = piece.arc_length_mm().max(1e-6);
                        let steps = ((plen / 1.5).ceil() as usize).clamp(2, 24);
                        for k in 0..=steps {
                            let s = acc + plen * (k as f64) / (steps as f64);
                            if s > max_dist {
                                return pts;
                            }
                            pts.push(eval_piece(piece, 1.0 - (k as f64) / (steps as f64)));
                        }
                        acc += plen;
                    }
                }
                pts
            };
            let approx_seg_outer_r = |seg: &crate::harness::EvaluatedSegment| -> f64 {
                let base_r = segment_packings
                    .get(&seg.id)
                    .map(|pk| pk.enclosing_radius_mm)
                    .unwrap_or_else(|| (seg.sizing.bundle_od_mm * 0.5).max(0.75));
                let wall = seg.covering.as_ref().map_or(0.0, |c| {
                    solidcraft_feature_harness::drc::SHEATH_INNER_CLEARANCE_MM + c.effective_wall_mm().clamp(0.65, 2.0)
                });
                base_r + wall
            };
            let compute_branch_pullback = |seg: &crate::harness::EvaluatedSegment, nid: &str, from_start: bool| -> f64 {
                let Some(node) = resolved_nodes.get(nid) else { return 0.0 };
                let Some(inc) = node_incident_segs.get(nid) else { return 0.0 };
                let is_junction = matches!(node.kind, ResolvedNodeKind::Branch { .. })
                    || (matches!(node.kind, ResolvedNodeKind::Clip { .. }) && inc.len() >= 3);
                if !is_junction {
                    return 0.0;
                }
                if inc.len() < 2 {
                    return 0.0;
                }
                let my_t = if from_start { seg.start_tangent } else { seg.end_tangent * -1.0 };
                let my_r = approx_seg_outer_r(seg);
                let my_wire_ids: std::collections::BTreeSet<&str> = segment_packings
                    .get(&seg.id)
                    .map(|pk| pk.slots.iter().map(|s| s.wire_id.as_str()).collect())
                    .unwrap_or_default();

                // Collect sibling segments that diverge at a non-collinear angle or belong to a degree >= 3 fan-out.
                let mut sibling_pts: Vec<(f64, Vec<Vec3>)> = Vec::new();
                for &other in inc {
                    if other.id == seg.id {
                        continue;
                    }
                    let other_from_start = other.from_node == nid;
                    let other_t = if other_from_start { other.start_tangent } else { other.end_tangent * -1.0 };
                    // Pure degree-2 collinear pass-through (`inc.len() == 2 && dot < -0.75`) joins flush with 0 pullback.
                    if inc.len() == 2 && my_t.dot(other_t) < -0.75 {
                        continue;
                    }
                    // At degree >= 3 junctions, check ALL siblings (both diverging daughters AND parent trunk if angled).
                    if other.covering.is_some() || my_t.dot(other_t) > -0.35 {
                        let o_r = approx_seg_outer_r(other);
                        sibling_pts.push((o_r, sample_seg_near_node(other, other_from_start, 36.0)));
                    }
                }
                // Also check foreign wires passing through this branch node (not owned by `seg`).
                let mut foreign_wire_pts: Vec<(f64, Vec3)> = Vec::new();
                if inc.len() >= 3 {
                    for w in &evaluated_wires {
                        if my_wire_ids.contains(w.wire_id.as_str()) {
                            continue;
                        }
                        let touches_node = w.segment_ids.iter().any(|sid| inc.iter().any(|o| &o.id == sid));
                        if !touches_node {
                            continue;
                        }
                        if let Some((wr, pts)) = wire_samples.get(&w.wire_id) {
                            for &pt in pts {
                                if pt.distance(node.position) <= 38.0 {
                                    foreign_wire_pts.push((*wr, pt));
                                }
                            }
                        }
                    }
                }
                if sibling_pts.is_empty() && foreign_wire_pts.is_empty() {
                    return 0.0;
                }
                let max_trim = (seg.arc_length_mm * 0.40).min(34.0);
                let my_pts = sample_seg_near_node(seg, from_start, max_trim);
                if my_pts.len() < 2 {
                    return 0.0;
                }
                // Walk outward along `seg` until `p(s)` clears every sibling sheath and foreign wire by >= 0.8 mm!
                let mut clear_s = 0.0_f64;
                let mut acc = 0.0_f64;
                for idx in 0..my_pts.len() {
                    if idx > 0 {
                        acc += my_pts[idx].distance(my_pts[idx - 1]);
                    }
                    let p = my_pts[idx];
                    let mut blocked = false;
                    for (o_r, opts) in &sibling_pts {
                        let req = my_r + *o_r + 0.8;
                        // Skip the first ~2.5 mm of a straight parent going in the opposite direction if we're already past 4 mm.
                        if opts.iter().skip(1).any(|&q| p.distance(q) < req) {
                            blocked = true;
                            break;
                        }
                    }
                    if !blocked {
                        for &(wr, q) in &foreign_wire_pts {
                            if p.distance(q) < my_r + wr + 0.8 {
                                blocked = true;
                                break;
                            }
                        }
                    }
                    if blocked {
                        clear_s = (acc + 1.5).min(max_trim);
                    }
                }
                clear_s
            };

            let seg_end_trim = |seg: &crate::harness::EvaluatedSegment, pk: &crate::harness::PackedCrossSection, nid: &str, from_start: bool| -> f64 {
                let single_jacket_cable = pk.slots.len() == 1;
                match resolved_nodes.get(nid).map(|n| &n.kind) {
                    Some(ResolvedNodeKind::Port { stub_length_mm, .. }) => match sheath_mode {
                        SheathDisplayMode::Peeled => eff_peel_mm.max(stub_length_mm + 1.0).min(seg.arc_length_mm * 0.42),
                        // Butt single-jacket sheaths (e.g. USB3 overmolded cable) cleanly at the back
                        // of the port strain-relief boot (`stub_length_mm - 0.35`) so the sheath never
                        // embeds inside the plug housing (`0.0 mm³` overlap).
                        _ if single_jacket_cable => (stub_length_mm - 0.35).max(2.0).min(seg.arc_length_mm * 0.30),
                        _ => (stub_length_mm + 8.0).min(seg.arc_length_mm * 0.30),
                    },
                    Some(ResolvedNodeKind::Branch { .. } | ResolvedNodeKind::Clip { .. }) => {
                        let branch_pull = compute_branch_pullback(seg, nid, from_start);
                        match sheath_mode {
                            SheathDisplayMode::Peeled => (eff_peel_mm * 0.40).max(branch_pull).min(seg.arc_length_mm * 0.40),
                            _ => branch_pull,
                        }
                    }
                    _ => match sheath_mode {
                        SheathDisplayMode::Peeled => (eff_peel_mm * 0.35).min(seg.arc_length_mm * 0.30),
                        _ => 0.0,
                    },
                }
            };

            // Fail closed: every non-Hidden individual-mode covered segment starts marked as failed
            // and is cleared ONLY after its swept sheath solid actually succeeds.
            for seg in &evaluated_segments {
                if seg.covering.is_some() {
                    failed_sheath_segments.insert(seg.id.clone());
                }
            }

            let mut seg_sheath_plan = BTreeMap::new();
            for seg in &evaluated_segments {
                let Some(cov) = seg.covering.as_ref() else { continue };
                let Some(pk) = segment_packings.get(&seg.id) else {
                    sheath_failures.insert(seg.id.clone(), crate::harness::SheathFailureReason::EmptyPacking);
                    continue;
                };
                if pk.slots.is_empty() {
                    sheath_failures.insert(seg.id.clone(), crate::harness::SheathFailureReason::EmptyPacking);
                    continue;
                }
                if seg.arc_length_mm < 4.0 {
                    sheath_failures.insert(
                        seg.id.clone(),
                        crate::harness::SheathFailureReason::TooShort { arc_length_mm: seg.arc_length_mm, min_mm: 4.0 },
                    );
                    continue;
                }
                let raw_trim_start = seg_end_trim(seg, pk, &seg.from_node, true);
                let raw_trim_end = seg_end_trim(seg, pk, &seg.to_node, false);
                let wall_t = cov.effective_wall_mm().clamp(0.65, 2.0);
                // Protect the physical band and both rolled cushion lips. Endpoint clips
                // retain their requested peel/branch cut but allow no additional retreat.
                let mut protected = Vec::new();
                for station in &seg.clip_stations {
                    let pass = clip_collar_specs.get(&station.tag).map_or(0.0, |entry| entry.3);
                    let kind = st.harness_clips.values().find(|c| c.tag == station.tag).map(|c| c.clip_kind);
                    let half = match kind {
                        Some(crate::harness::ClipKind::PrintedSaddle) => crate::harness_clip_geom::saddle_half_width(pass),
                        _ => {
                            let band = if pass > 1.0 { pass.clamp(9.5, 14.0) } else { 11.5 };
                            0.5 * band + 1.20
                        }
                    };
                    protected.push((station.arc_length_mm - half, station.arc_length_mm + half));
                }
                for (node, station) in [(&seg.from_node, raw_trim_start), (&seg.to_node, seg.arc_length_mm - raw_trim_end)] {
                    if matches!(resolved_nodes.get(node).map(|n| &n.kind), Some(ResolvedNodeKind::Clip { .. })) {
                        protected.push((station, station));
                    }
                }
                let plans = compute_bore_safe_sheath_trim_and_radius(seg, pk, &wire_samples, raw_trim_start, raw_trim_end, wall_t, &protected);
                let Some(plan) = plans.first() else {
                    sheath_failures.insert(
                        seg.id.clone(),
                        crate::harness::SheathFailureReason::TrimmedEmpty {
                            arc_length_mm: seg.arc_length_mm,
                            trim_start_mm: raw_trim_start,
                            trim_end_mm: raw_trim_end,
                        },
                    );
                    continue;
                };
                let r_outer = plan.inner + wall_t;
                seg_sheath_plan.insert(seg.id.clone(), plans);
                let rgb = cov
                    .color
                    .as_deref()
                    .and_then(color_info)
                    .map(|c| [f32::from(c.rgb[0]) / 255.0, f32::from(c.rgb[1]) / 255.0, f32::from(c.rgb[2]) / 255.0])
                    .unwrap_or([0.13, 0.14, 0.16]);
                covered_node_radii.entry(seg.from_node.clone()).or_default().push((r_outer, seg.start_tangent, rgb));
                covered_node_radii.entry(seg.to_node.clone()).or_default().push((r_outer, seg.end_tangent, rgb));
            }

            for seg in &evaluated_segments {
                let Some(cov) = seg.covering.as_ref() else { continue };
                let Some(plans) = seg_sheath_plan.get(&seg.id) else { continue };
                let wall = cov.effective_wall_mm().clamp(0.65, 2.0);
                let mut primary_failure: Option<crate::harness::SheathFailureReason> = None;
                let mut sweep = None;
                for &SheathPlan { start: trim_start, end: trim_end, inner: r_inner } in plans {
                    let r_outer = r_inner + wall;
                    if seg.bend_cert.has_cusp {
                        primary_failure.get_or_insert(crate::harness::SheathFailureReason::HasCusp);
                        continue;
                    }
                    if seg.bend_cert.min_radius_mm <= r_outer * 1.05 {
                        primary_failure.get_or_insert(crate::harness::SheathFailureReason::BendRadiusTooTight {
                            min_radius_mm: seg.bend_cert.min_radius_mm,
                            required_mm: r_outer * 1.05,
                        });
                        continue;
                    }
                    if trim_start + trim_end + 4.0 >= seg.arc_length_mm {
                        primary_failure.get_or_insert(crate::harness::SheathFailureReason::TrimmedEmpty {
                            arc_length_mm: seg.arc_length_mm,
                            trim_start_mm: trim_start,
                            trim_end_mm: trim_end,
                        });
                        continue;
                    }
                    let mut sheath_pieces = trim_centerline_by_arc_length(&seg.pieces, trim_start, trim_end);
                    if sheath_pieces.is_empty() {
                        primary_failure.get_or_insert(crate::harness::SheathFailureReason::TrimmedEmpty {
                            arc_length_mm: seg.arc_length_mm,
                            trim_start_mm: trim_start,
                            trim_end_mm: trim_end,
                        });
                        continue;
                    }
                    // In `Solid`/`Translucent` mode, slightly lap collinear degree-2 covered trunk joints
                    // (`+0.4 mm`, strictly inside the 4 mm node contact zone) so straight sleeves never show a seam.
                    if sheath_mode != SheathDisplayMode::Peeled {
                        if trim_start <= 1e-4
                            && covered_node_radii.get(&seg.from_node).is_some_and(|v| v.len() == 2)
                            && node_incident_segs.get(&seg.from_node).is_some_and(|v| v.len() == 2)
                            && let Some((s_pt, s_tan)) = sheath_pieces.first().and_then(CenterlinePiece::start_point_and_tangent)
                        {
                            let p_ext = s_pt - s_tan * 0.4;
                            sheath_pieces.insert(0, CenterlinePiece::Line { a: [p_ext.x, p_ext.y, p_ext.z], b: [s_pt.x, s_pt.y, s_pt.z] });
                        }
                        if trim_end <= 1e-4
                            && covered_node_radii.get(&seg.to_node).is_some_and(|v| v.len() == 2)
                            && node_incident_segs.get(&seg.to_node).is_some_and(|v| v.len() == 2)
                            && let Some((e_pt, e_tan)) = sheath_pieces.last().and_then(CenterlinePiece::end_point_and_tangent)
                        {
                            let p_ext = e_pt + e_tan * 0.4;
                            sheath_pieces.push(CenterlinePiece::Line { a: [e_pt.x, e_pt.y, e_pt.z], b: [p_ext.x, p_ext.y, p_ext.z] });
                        }
                    }
                    let Some(swept) = checked_sheath_sweep(&sheath_pieces, r_inner, r_outer) else {
                        primary_failure.get_or_insert(crate::harness::SheathFailureReason::SweepFailed {
                            r_inner_mm: r_inner,
                            r_outer_mm: r_outer,
                        });
                        continue;
                    };
                    sweep = Some((swept, sheath_pieces, trim_start, trim_end, r_inner, r_outer));
                    break;
                }
                if let Some((swept, sheath_pieces, trim_start, trim_end, r_inner, r_outer)) = sweep {
                    if let Some(first) = plans.first()
                        && (r_outer - (first.inner + wall)).abs() > 1e-9
                    {
                        for (nid, tan) in [(&seg.from_node, seg.start_tangent), (&seg.to_node, seg.end_tangent)] {
                            if let Some(entries) = covered_node_radii.get_mut(nid) {
                                for entry in entries.iter_mut() {
                                    if (entry.0 - (first.inner + wall)).abs() <= 1e-9
                                        && (entry.1.x - tan.x).abs() <= 1e-9
                                        && (entry.1.y - tan.y).abs() <= 1e-9
                                        && (entry.1.z - tan.z).abs() <= 1e-9
                                    {
                                        entry.0 = r_outer;
                                    }
                                }
                            }
                        }
                    }
                    let styled = match sheath_mode {
                        SheathDisplayMode::Translucent => swept.with_color(Some([0.16, 0.18, 0.21])).with_paint(Some(kernel::Paint {
                            opacity: 0.28,
                            faces: Vec::new(),
                            name: Some("Translucent Sheath".into()),
                            layer: None,
                        })),
                        _ => {
                            let rgb = cov
                                .color
                                .as_deref()
                                .and_then(color_info)
                                .map(|c| [f32::from(c.rgb[0]) / 255.0, f32::from(c.rgb[1]) / 255.0, f32::from(c.rgb[2]) / 255.0])
                                .unwrap_or([0.13, 0.14, 0.16]);
                            swept.with_color(Some(rgb))
                        }
                    };
                    let body_name = format!("{}:sheath_{}", spec.name, seg.id);
                    let mut mb = ModelBody::new(body_name.clone(), styled, f.id);
                    mb.component = f.component;
                    st.bodies.push(mb);
                    created_bodies.push(body_name.clone());
                    sheath_bodies.push(body_name.clone());
                    segment_bodies.push(body_name);
                    emitted_sheath_spans.insert(seg.id.clone(), (sheath_pieces.clone(), r_outer));

                    // Add slim heat-shrink termination cuffs swept along exact trimmed subpaths of
                    // `sheath_pieces` so cuffs follow curved sleeves cleanly without opposing-edge
                    // collisions or overshoot. Leave `seg.id` in `failed_sheath_segments` if any
                    // required peeled cuff fails to emit.
                    let mut cuffs_ok = true;
                    if sheath_mode == SheathDisplayMode::Peeled {
                        let sheath_len: f64 = sheath_pieces.iter().map(CenterlinePiece::arc_length_mm).sum();
                        let emit_a = trim_start > 1.0;
                        let emit_b = trim_end > 1.0;
                        let cuff_len = if emit_a && emit_b {
                            (sheath_len * 0.45).min(5.0)
                        } else {
                            (sheath_len * 0.90).min(5.0)
                        };
                        let r_cuff_outer = r_outer + 0.28;
                        if emit_a || emit_b {
                            if cuff_len <= 0.1 {
                                cuffs_ok = false;
                            } else {
                                let trim_rem = (sheath_len - cuff_len).max(0.0);
                                if emit_a {
                                    let cuff_a_pieces = trim_centerline_by_arc_length(&sheath_pieces, 0.0, trim_rem);
                                    if let Some(cuff) = checked_sheath_sweep(&cuff_a_pieces, r_inner + 0.02, r_cuff_outer) {
                                        let cname = format!("{}:sheath_cuff_{}_a", spec.name, seg.id);
                                        let mut mb = ModelBody::new(cname.clone(), cuff.with_color(Some([0.10, 0.11, 0.13])), f.id);
                                        mb.component = f.component;
                                        st.bodies.push(mb);
                                        created_bodies.push(cname.clone());
                                        hardware_bodies.push(cname);
                                        emitted_cuff_spans.entry(seg.id.clone()).or_default().push((cuff_a_pieces, r_cuff_outer));
                                    } else {
                                        cuffs_ok = false;
                                    }
                                }
                                if emit_b {
                                    let cuff_b_pieces = trim_centerline_by_arc_length(&sheath_pieces, trim_rem, 0.0);
                                    if let Some(cuff) = checked_sheath_sweep(&cuff_b_pieces, r_inner + 0.02, r_cuff_outer) {
                                        let cname = format!("{}:sheath_cuff_{}_b", spec.name, seg.id);
                                        let mut mb = ModelBody::new(cname.clone(), cuff.with_color(Some([0.10, 0.11, 0.13])), f.id);
                                        mb.component = f.component;
                                        st.bodies.push(mb);
                                        created_bodies.push(cname.clone());
                                        hardware_bodies.push(cname);
                                        emitted_cuff_spans.entry(seg.id.clone()).or_default().push((cuff_b_pieces, r_cuff_outer));
                                    } else {
                                        cuffs_ok = false;
                                    }
                                }
                            }
                        }
                    }
                    if cuffs_ok {
                        failed_sheath_segments.remove(&seg.id);
                        sheath_failures.remove(&seg.id);
                    } else {
                        sheath_failures.insert(seg.id.clone(), crate::harness::SheathFailureReason::CuffFailed);
                    }
                } else if let Some(reason) = primary_failure {
                    sheath_failures.insert(seg.id.clone(), reason);
                }
            }
        }
    }

    // Snapshot existing non-harness chassis bodies before emitting route hardware so clip tabs can seat flush on frame faces.
    let mut existing_harness_names: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for r in st.harness_routes.values() {
        for b in &r.bodies {
            existing_harness_names.insert(b.clone());
        }
    }
    // The clip axis and seat are already in world coordinates. An occurrence's
    // definition-space solid cannot answer a backing probe after a joint drive.
    let placed = if doc.occurrences.is_empty() || clip_collar_specs.is_empty() { None } else { Some(crate::world_state(doc, st)?) };
    let frame_refs: Vec<(String, Body)> = placed
        .as_ref()
        .unwrap_or(st)
        .bodies
        .iter()
        .filter(|mb| !existing_harness_names.contains(&mb.name) && !mb.name.starts_with(&format!("{}:", spec.name)) && !mb.body.is_mesh())
        .map(|mb| (mb.name.clone(), mb.body.clone()))
        .collect();

    drop(placed);

    // Compute actual attached conductor radii per port refdes so RingLug barrels & sleeves scale
    // accurately for both single-wire and stacked multi-wire terminals (never inflated by PET sheathing!).
    let mut port_wire_radii: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for w in &evaluated_wires {
        let wr = (w.od_mm * 0.5).max(0.25);
        port_wire_radii.entry(w.from_refdes.clone()).or_default().push(wr);
        port_wire_radii.entry(w.to_refdes.clone()).or_default().push(wr);
    }

    // Emit realistic 3D connector housing silhouettes (rectangular Molex/JST plug, ring lug, barrel plug,
    // or strain-relief collar) at every routed Port node and register each port's localized contact zone.
    for (nid, max_r) in port_max_radius {
        if let Some(node) = resolved_nodes.get(&nid)
            && let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, connector_id, pad_normal, row_dir, .. } = &node.kind
        {
            contact_zones.push((node.position, stub_length_mm.max(6.0) + max_r + 3.0));
            let meta = st
                .harness_ports
                .values()
                .find(|p| p.refdes == *refdes)
                .map(|p| p.meta.clone())
                .or_else(|| doc.harness_netlist.connectors.get(refdes).map(|c| c.meta.clone()))
                .unwrap_or_default();
            let low = format!("{} {} {}", connector_id.as_deref().unwrap_or(""), meta.connector_type, meta.mpn).to_ascii_lowercase();
            let is_ring = connector_id
                .as_deref()
                .and_then(resolve_connector)
                .map_or_else(|| is_ring_lug_connector(&meta), |e| e.exit_mode == PortExitMode::TangentToPad);
            let is_usb = !is_ring && (low.contains("usb") || low.contains("rj45") || low.contains("hdmi"));
            let is_bullet = !is_ring
                && !is_usb
                && (connector_id.as_deref() == Some("bullet_4mm") || low.contains("bullet") || low.contains("4mm"));
            let is_barrel = !is_ring
                && !is_usb
                && !is_bullet
                && (low.contains("barrel") || low.contains("5.5") || low.contains("circular") || low.contains("m12"));
            let is_rect = !is_ring
                && !is_usb
                && !is_bullet
                && !is_barrel
                && (meta.pincount >= 2 || low.contains("molex") || low.contains("jst") || low.contains("mini-fit") || low.contains("xt60") || low.contains("xt90") || low.contains("sb50") || low.contains("wago") || low.contains("kf301"));

            if is_ring {
                let (lug_wire_r, wire_count) = port_wire_radii.get(refdes).map_or((max_r, 1), |v| packed_port_wire_radius(v));
                let raw_stub = port_raw_stub_mm.get(refdes).copied().unwrap_or(*stub_length_mm);
                // Keep sleeve end strictly inside the effective straight wire stub (`*stub_length_mm - 0.5`)
                // so ALL terminating conductors ALWAYS exit cleanly out the back of the tapered heat-shrink sleeve!
                let stud = infer_ring_lug_stud_spec(connector_id.as_deref(), &meta);
                let eff_wr = lug_wire_r.clamp(0.5, 6.2);
                let barrel_end = stud.ring_or + 0.4 + (eff_wr * 1.85).clamp(4.0, 9.0);
                let max_sleeve_extra = (*stub_length_mm - barrel_end - 0.5).clamp(1.5, 9.5);
                let clamped_stub_for_sleeve = raw_stub.min(max_sleeve_extra / 0.45);
                for (suffix, body) in build_ring_lug_hardware(
                    doc,
                    refdes,
                    connector_id.as_deref(),
                    &meta,
                    node.position,
                    *exit_dir,
                    *pad_normal,
                    clamped_stub_for_sleeve,
                    lug_wire_r,
                    wire_count,
                ) {
                    let body_name = format!("{}:port_{refdes}{suffix}", spec.name);
                    st.bodies.retain(|b| b.name != body_name);
                    let mut mb = ModelBody::new(body_name.clone(), body, f.id);
                    mb.component = f.component;
                    st.bodies.push(mb);
                    created_bodies.push(body_name.clone());
                    hardware_bodies.push(body_name);
                }
                continue;
            }

            if is_bullet {
                // Render real individual gold `4 mm` cylindrical bullet barrels + matte charcoal
                // heat-shrink insulation boots centered at exact `pin_cavity_world_pos` (`6.5 mm`
                // pitch for 3-phase motor banks, strictly enclosing all `14 AWG` conductors).
                let pins = meta.pincount.max(1);
                let barrel_r = 2.40_f64;
                let boot_r = 2.55_f64;
                let barrel_end = (*stub_length_mm * 0.45).clamp(2.2, 4.0).min((*stub_length_mm - 1.2).max(1.8));
                let boot_end = (*stub_length_mm - 0.4).clamp(barrel_end + 1.2, 7.5);
                let gold_rgb = Some([0.84_f32, 0.70, 0.24]);
                let boot_rgb = Some([0.14_f32, 0.15, 0.18]);
                for pin in 1..=pins {
                    let pin_pos = solidcraft_feature_harness::wire_packing::pin_cavity_world_pos(node, &meta, pin);
                    let Some(pin_plane) = Plane::from_normal(pin_pos, *exit_dir) else { continue };
                    if let Ok(mut v) = kernel::extrude(&pin_plane, &[circle_region(barrel_r)], -1.5, barrel_end)
                        && let Some(barrel) = v.pop()
                    {
                        let body_name = if pin == 1 {
                            format!("{}:port_{refdes}", spec.name)
                        } else {
                            format!("{}:port_{refdes}_p{pin}", spec.name)
                        };
                        st.bodies.retain(|b| b.name != body_name);
                        let mut mb = ModelBody::new(body_name.clone(), barrel.with_color(gold_rgb), f.id);
                        mb.component = f.component;
                        st.bodies.push(mb);
                        created_bodies.push(body_name.clone());
                        hardware_bodies.push(body_name);
                    }
                    if let Ok(mut v) = kernel::extrude(&pin_plane, &[circle_region(boot_r)], barrel_end - 0.3, boot_end)
                        && let Some(boot) = v.pop()
                    {
                        let body_name = format!("{}:port_{refdes}_boot{pin}", spec.name);
                        st.bodies.retain(|b| b.name != body_name);
                        let mut mb = ModelBody::new(body_name.clone(), boot.with_color(boot_rgb), f.id);
                        mb.component = f.component;
                        st.bodies.push(mb);
                        created_bodies.push(body_name.clone());
                        hardware_bodies.push(body_name);
                    }
                }
                continue;
            }

            let raw_stub = port_raw_stub_mm.get(refdes).copied().unwrap_or(*stub_length_mm);
            let h_rgb = port_housing_rgb(connector_id.as_deref(), &meta);
            let solid_opt = if let Some(plane) = solidcraft_feature_harness::wire_packing::port_local_frame(*exit_dir, *pad_normal, *row_dir)
                .and_then(|(u, v)| Plane::new(node.position, u, v))
                .or_else(|| Plane::from_normal(node.position, *exit_dir))
            {
                if is_usb {
                    // Realistic rectangular overmolded USB-C / USB-A plug + tapered strain-relief boot + metallic shell tip.
                    let is_usba = low.contains("usb_a") || low.contains("usb-a") || low.contains("usb3");
                    let (bw, bh, shell_w, shell_h) = if is_usba { (14.6, 7.4, 12.0, 4.5) } else { (11.4, 6.2, 8.4, 2.8) };
                    let overmold_len = raw_stub.clamp(7.5, 8.5);
                    let boot_end = (*stub_length_mm - 0.5).clamp(overmold_len + 2.5, 13.5);
                    let mut usb_parts = Vec::new();
                    if let Ok(mut v) = kernel::extrude(&plane, &[rect_region(bw, bh)], 0.0, overmold_len)
                        && let Some(b) = v.pop()
                    {
                        usb_parts.push(b);
                    }
                    if let Ok(mut v) = kernel::extrude(&plane, &[circle_region((max_r + 1.0).clamp(2.8, 3.6))], overmold_len - 0.5, boot_end)
                        && let Some(b) = v.pop()
                    {
                        usb_parts.push(b);
                    }
                    // Emit distinct metallic silver plug nose protruding -2.0..0.4 mm into the mating socket.
                    if let Ok(mut v) = kernel::extrude(&plane, &[rect_region(shell_w, shell_h)], -2.0, 0.4)
                        && let Some(shell) = v.pop()
                    {
                        let sname = format!("{}:port_{refdes}_shell", spec.name);
                        st.bodies.retain(|b| b.name != sname);
                        let mut mb = ModelBody::new(sname.clone(), shell.with_color(Some([0.76, 0.79, 0.82])), f.id);
                        mb.component = f.component;
                        st.bodies.push(mb);
                        created_bodies.push(sname.clone());
                        hardware_bodies.push(sname);
                    }
                    match usb_parts.len() {
                        0 => None,
                        1 => usb_parts.pop(),
                        _ => {
                            let refs: Vec<&Body> = usb_parts.iter().collect();
                            kernel::union_all(&refs).ok().or_else(|| usb_parts.into_iter().next())
                        }
                    }
                    .map(|b| b.with_color(Some(h_rgb)))
                } else if is_rect {
                    let pins = meta.pincount.max(2);
                    let (cols, rows) = if pins >= 6 { (pins.div_ceil(2), 2) } else { (pins, 1) };
                    let pitch = if low.contains("jst-gh") || low.contains("jst_gh") {
                        1.25
                    } else if low.contains("jst-ph")
                        || low.contains("jst_ph")
                        || low.contains("phr-")
                        || low.contains("phr_")
                        || low.contains("jst")
                    {
                        2.2
                    } else if low.contains("micro-fit") || low.contains("microfit") {
                        3.0
                    } else {
                        4.2
                    };
                    let w = (f64::from(cols) * pitch + 2.6).max(max_r * 2.1).min(34.0);
                    let h = (f64::from(rows) * pitch + 2.4).max(max_r * 1.9).min(14.0);
                    let depth = (raw_stub * 0.55).clamp(6.0, 11.0).min((*stub_length_mm - 0.5).max(3.0) / 0.55);
                    kernel::extrude(&plane, &[rect_region(w, h)], 0.05, depth * 0.55)
                        .ok()
                        .and_then(|mut v| v.pop())
                        .map(|b| b.with_color(Some(h_rgb)))
                } else if is_barrel {
                    let len = (raw_stub * 0.75).clamp(8.0, 15.0).min((*stub_length_mm - 0.5).max(4.0));
                    kernel::extrude(&plane, &[circle_region((max_r + 2.0).clamp(4.5, 6.5))], -2.0, len)
                        .ok()
                        .and_then(|mut v| v.pop())
                        .map(|b| b.with_color(Some(h_rgb)))
                } else {
                    let boot_len = (raw_stub * 0.48).clamp(4.5, 10.0).min((*stub_length_mm - 0.5).max(3.0));
                    kernel::extrude(&plane, &[annulus_region(max_r + 2.2, max_r + 0.1)], 0.2, boot_len)
                        .ok()
                        .and_then(|mut v| v.pop())
                        .map(|b| b.with_color(Some(h_rgb)))
                }
            } else {
                None
            };

            if let Some(collar) = solid_opt {
                let body_name = format!("{}:port_{refdes}", spec.name);
                st.bodies.retain(|b| b.name != body_name);
                let mut mb = ModelBody::new(body_name.clone(), collar, f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(body_name.clone());
                hardware_bodies.push(body_name);
            }
        }
    }

    // Upgrade every clip collar radius from the ACTUAL solved individual wire centerlines passing
    // through that clip's segment(s) within `±(pass_len/2 + 2.5 mm)` of the clip station so radial
    // bundle spread or pairwise separation NEVER causes an owned wire to bite into its own clip
    // cushion, saddle wall, or zip-tie strap (`0.0 mm³` own-clip bite)!
    if run_individual && !evaluated_wires.is_empty() {
        let mut clip_owned_segs: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for seg in &evaluated_segments {
            for cs in &seg.clip_stations {
                clip_owned_segs.entry(cs.tag.clone()).or_default().push(seg.id.clone());
            }
            for nid in [&seg.from_node, &seg.to_node] {
                if let Some(ResolvedNodeKind::Clip { tag, .. }) = resolved_nodes.get(nid).map(|n| &n.kind) {
                    clip_owned_segs.entry(tag.clone()).or_default().push(seg.id.clone());
                }
            }
        }
        for (tag, entry) in &mut clip_collar_specs {
            let Some(seg_ids) = clip_owned_segs.get(tag) else { continue };
            let (clip_pos, clip_axis, cur_r, pass_len) = *entry;
            let Some(ax) = unit_dir(clip_axis) else { continue };
            let half_win = (if pass_len > 1.0 { pass_len.clamp(9.5, 16.0) } else { 11.5 }) * 0.5 + 2.5;
            let mut max_wire_env = cur_r;
            for w in &evaluated_wires {
                if !w.segment_ids.iter().any(|sid| seg_ids.iter().any(|cs| cs == sid)) {
                    continue;
                }
                let wr = (w.od_mm * 0.5).max(0.25);
                for (idx, piece) in w.pieces.iter().enumerate() {
                    if w.piece_segment_ids
                        .get(idx)
                        .is_some_and(|owners| !owners.is_empty() && !owners.iter().any(|sid| seg_ids.iter().any(|cs| cs == sid)))
                    {
                        continue;
                    }
                    for k in 0..=12 {
                        let p = eval_centerline_piece(piece, f64::from(k) / 12.0);
                        let rel = p - clip_pos;
                        let along = rel.dot(ax);
                        if along.abs() > half_win {
                            continue;
                        }
                        let perp = (rel - ax * along).length();
                        if perp < 24.0 {
                            max_wire_env = max_wire_env.max(perp + wr + 0.14);
                        }
                    }
                }
            }
            // Also measure the actually emitted curved swept sheath outer envelope (post-trim/post-lap,
            // including chord sagitta on curved trunks) and any emitted peeled termination cuffs across
            // `±half_win` using adaptive arc-length sampling + exact window-boundary crossing checks so
            // long curved pieces never miss a radial maximum inside the axial window!
            let mut max_emitted_sheath_env = cur_r;
            let mut scan_emitted_piece = |piece: &CenterlinePiece, r_out: f64| {
                if let Some(perp) = max_window_radius(piece, clip_pos, ax, half_win) {
                    let env = perp + r_out + 0.14;
                    max_wire_env = max_wire_env.max(env);
                    max_emitted_sheath_env = max_emitted_sheath_env.max(env);
                }
            };
            for seg in &evaluated_segments {
                if !seg_ids.iter().any(|cs| cs == &seg.id) {
                    continue;
                }
                if let Some((sheath_pieces, r_sheath_out)) = emitted_sheath_spans.get(&seg.id) {
                    for piece in sheath_pieces {
                        scan_emitted_piece(piece, *r_sheath_out);
                    }
                }
                if let Some(cuffs) = emitted_cuff_spans.get(&seg.id) {
                    for (cuff_pieces, r_cuff_out) in cuffs {
                        for piece in cuff_pieces {
                            scan_emitted_piece(piece, *r_cuff_out);
                        }
                    }
                }
            }
            if max_wire_env > entry.2 {
                entry.2 = max_wire_env;
            }
            // Only expand host-scoped `clip_contact_zones` when an actual emitted sheath/cuff
            // grew past `cur_r` on a clip whose owned segments all emitted cleanly (never on
            // wire-only growth or failed sheaths).
            let has_failed_owned_sheath = seg_ids.iter().any(|sid| failed_sheath_segments.contains(sid));
            if max_emitted_sheath_env > cur_r && !has_failed_owned_sheath {
                let len_eff = if entry.3 > 1.0 { entry.3.clamp(7.0, 14.0) } else { 11.5 };
                clip_contact_zones.push((tag.clone(), entry.0, len_eff * 0.5 + max_emitted_sheath_env + 3.5));
            }
        }
    }

    // Emit parametric procedural solidcore B-Rep restraint hardware for all 5 `ClipKind`s at every Clip station.
    let mut clip_mounts = BTreeMap::new();
    for (tag, (pos, axis, max_r, pass_len)) in clip_collar_specs {
        let eval_clip = st.harness_clips.values().find(|c| c.tag == tag);
        let clip_kind = eval_clip.map_or(crate::harness::ClipKind::PClamp, |c| c.clip_kind);
        let fallback_r = eval_clip.map_or(2.0, |c| (c.max_bundle_od_mm * 0.5).max(0.75));
        let eff_r = if max_r.is_finite() && max_r > 0.5 { max_r } else { fallback_r };
        let owner_body = eval_clip.and_then(|c| c.owner_body.as_deref());
        let standoff_mm = eval_clip.and_then(|c| c.standoff_mm);
        let anchor_sp = eval_clip.and_then(|c| c.world_surface_point);
        let anchor_sn = eval_clip.and_then(|c| c.world_surface_normal);

        let mount = crate::harness_clip_geom::resolve_clip_mount_context(
            &frame_refs,
            owner_body,
            pos,
            axis,
            eff_r,
            nominal_radii.get(&tag).copied().unwrap_or(fallback_r),
            eval_clip.and_then(|c| c.catalog_c_mm),
            eval_clip.and_then(|c| c.driver_radius_mm),
            clip_kind,
            anchor_sp,
            anchor_sn,
            pass_len,
        );

        let geom_input = crate::harness_clip_geom::ClipGeomInput {
            clip_kind,
            bundle_center: pos,
            axis,
            surface_point: mount.as_ref().map(|m| m.surface_point),
            surface_normal: mount.as_ref().map(|m| m.surface_normal),
            bolt_side_dir: mount.as_ref().and_then(|m| m.bolt_side_dir),
            bolt_offset_mm: mount.as_ref().and_then(|m| m.bolt_offset_mm),
            driver_radius_mm: eval_clip.and_then(|c| c.driver_radius_mm),
            bundle_radius_mm: eff_r,
            pass_length_mm: pass_len,
            standoff_mm,
            panel_thickness_mm: mount.as_ref().map_or(2.0, |m| m.panel_thickness_mm),
        };

        if let Some(mount) = mount {
            clip_mounts.insert(tag.clone(), mount);
        }
        for (suffix, body) in crate::harness_clip_geom::build_clip_geometry(&geom_input) {
            let body_name = format!("{}:clip_{tag}{suffix}", spec.name);
            st.bodies.retain(|b| b.name != body_name);
            let mut mb = ModelBody::new(body_name.clone(), body, f.id);
            mb.component = f.component;
            st.bodies.push(mb);
            created_bodies.push(body_name.clone());
            hardware_bodies.push(body_name);
        }
    }

    // Emit sleek tapered directional heat-shrink / wrap collars at Branch breakout nodes ONLY in
    // legacy `Bundle` mode — in `Individual` mode, smooth hollow `:sheath_*` tubes + individual
    // color-coded wires replace artificial stacked node collars!
    if !run_individual {
        let branch_positions: Vec<(&String, Vec3)> = branch_max_radius
            .keys()
            .filter_map(|nid| resolved_nodes.get(nid).map(|n| (nid, n.position)))
            .collect();
        for (nid, trunk_r) in &branch_max_radius {
            if let Some(node) = resolved_nodes.get(nid) {
                let axis = branch_tangents
                    .get(nid)
                    .copied()
                    .or_else(|| branch_fallback_tangent.get(nid).map(|&(_, t)| t))
                    .and_then(unit_dir)
                    .unwrap_or(Vec3::X);
                let collar_r = trunk_r + 0.45;
                let end_r = (trunk_r + 0.08).max(0.5);
                let mut length = (2.4 * trunk_r).clamp(10.0, 22.0);
                // Keep adjacent breakouts along a comb as crisp discrete wrap bands without overlapping lumps.
                let mut min_nbr_dist = f64::INFINITY;
                for &(other_id, other_pos) in &branch_positions {
                    if other_id != nid {
                        let d = node.position.distance(other_pos);
                        if d > 1e-3 && d < min_nbr_dist {
                            min_nbr_dist = d;
                        }
                    }
                }
                if min_nbr_dist.is_finite() {
                    length = length.min((0.72 * min_nbr_dist).max(6.0));
                }
                let half_len = length * 0.5;
                let taper = (length * 0.18).clamp(1.0, 2.8);
                if let Some(collar) = build_tapered_sleeve(node.position, axis, collar_r, end_r, end_r, -half_len, half_len, taper, taper) {
                    let body_name = format!("{}:boot_{nid}", spec.name);
                    let mut mb = ModelBody::new(body_name.clone(), collar.with_color(Some([0.16, 0.17, 0.19])), f.id);
                    mb.component = f.component;
                    st.bodies.retain(|b| b.name != body_name);
                    st.bodies.push(mb);
                    created_bodies.push(body_name.clone());
                    hardware_bodies.push(body_name);
                }
            }
        }
    }

    st.harness_routes.insert(
        f.id,
        EvaluatedHarnessRoute {
            feature_id: f.id,
            name: spec.name.clone(),
            nodes: resolved_nodes,
            segments: evaluated_segments,
            routed_wires,
            wires: evaluated_wires,
            wire_mode: if run_individual { WireRenderMode::Individual } else { WireRenderMode::Bundle },
            sheath_mode,
            bodies: created_bodies,
            segment_bodies,
            sheath_bodies,
            sheath_probes: emitted_sheath_spans
                .into_iter()
                .filter_map(|(id, (pieces, radius_mm))| {
                    let half = pieces.iter().map(CenterlinePiece::arc_length_mm).sum::<f64>() * 0.5;
                    let tail = trim_centerline_by_arc_length(&pieces, half, 0.0);
                    let (center, tangent) = tail.first()?.start_point_and_tangent()?;
                    Some((id, crate::harness::SheathProbe { center, tangent, radius_mm }))
                })
                .collect(),
            failed_sheath_segments,
            sheath_failures,
            failed_wires,
            clip_mounts,
            hardware_bodies,
            contact_zones,
            clip_contact_zones,
            anchor_bodies,
        },
    );
    Ok(())
}

/// Split at every axial turning point so even a grazing double crossing has
/// monotone brackets. Bound radial chord error by max |P''| Δt² / 8.
fn max_window_radius(piece: &CenterlinePiece, origin: Vec3, axis: Vec3, half: f64) -> Option<f64> {
    let along = |t| (eval_centerline_piece(piece, t) - origin).dot(axis);
    let mut cuts = vec![0.0, 1.0];
    let mut steps = (piece.arc_length_mm() / 1.5).ceil().clamp(16.0, 128.0);
    if let CenterlinePiece::CubicBezier { ctrl } = piece {
        let [p, q, r, s] = ctrl.map(|[x, y, z]| Vec3::new(x, y, z));
        let d0 = r - q * 2.0 + p;
        let d1 = s - r * 2.0 + q;
        steps = steps.max((6.0 * d0.length().max(d1.length()) / 0.008).sqrt().ceil()).min(4096.0);
        // Axial derivative / 3 = a t² + b t + c.
        let a = (d1 - d0).dot(axis);
        let b = 2.0 * d0.dot(axis);
        let c = (q - p).dot(axis);
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let h = -0.5 * (b + disc.sqrt().copysign(b));
            if a != 0.0 {
                cuts.push(h / a);
            }
            if h != 0.0 {
                cuts.push(c / h);
            }
        }
    }
    cuts.retain(|t| (0.0..=1.0).contains(t));
    cuts.sort_by(f64::total_cmp);
    let mut best: Option<f64> = None;
    let mut consider = |t| {
        let rel = eval_centerline_piece(piece, t) - origin;
        let axial = rel.dot(axis);
        let radial = (rel - axis * axial).length();
        if axial.abs() <= half + 1e-6 && radial < 24.0 {
            best = Some(best.map_or(radial, |r| r.max(radial)));
        }
    };
    for pair in cuts.windows(2) {
        let [start, end] = [pair[0], pair[1]];
        let n = ((end - start) * steps).ceil().max(1.0) as u32;
        let mut prev = start;
        let mut x = along(start);
        consider(start);
        for k in 1..=n {
            let t = start + (end - start) * f64::from(k) / f64::from(n);
            let y = along(t);
            consider(t);
            for bound in [-half, half] {
                if x.min(y) < bound && bound < x.max(y) {
                    if matches!(piece, CenterlinePiece::Line { .. }) {
                        consider(prev + (t - prev) * ((bound - x) / (y - x)));
                        continue;
                    }
                    let (mut lo, mut hi) = (prev, t);
                    for _ in 0..10 {
                        let mid = (lo + hi) * 0.5;
                        if (along(mid) < bound) == (x < bound) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    // Select the bracket end on the inside of this window face.
                    consider(if (x < y) == (bound > 0.0) { lo } else { hi });
                }
            }
            prev = t;
            x = y;
        }
    }
    best
}

/// Evaluate a [`CenterlinePiece`] at parameter `t ∈ [0, 1]`.
fn eval_centerline_piece(piece: &CenterlinePiece, t: f64) -> Vec3 {
    match piece {
        CenterlinePiece::Line { a, b } => Vec3::new(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t),
        CenterlinePiece::CubicBezier { ctrl } => {
            let u = 1.0 - t;
            let b0 = u * u * u;
            let b1 = 3.0 * u * u * t;
            let b2 = 3.0 * u * t * t;
            let b3 = t * t * t;
            Vec3::new(
                b0 * ctrl[0][0] + b1 * ctrl[1][0] + b2 * ctrl[2][0] + b3 * ctrl[3][0],
                b0 * ctrl[0][1] + b1 * ctrl[1][1] + b2 * ctrl[2][1] + b3 * ctrl[3][1],
                b0 * ctrl[0][2] + b1 * ctrl[1][2] + b2 * ctrl[2][2] + b3 * ctrl[3][2],
            )
        }
    }
}

/// Compute the inner radius of a swept cable sheath along the **trimmed** covered span
/// `[trim_start_mm + 2.0 .. arc_length_mm - trim_end_mm - 2.0]`, strictly ignoring bare
/// Exact point-to-polyline distance (mm) across consecutive sample segments.
fn min_dist_to_polyline(p: Vec3, pts: &[Vec3]) -> f64 {
    if pts.is_empty() {
        return f64::INFINITY;
    }
    if pts.len() == 1 {
        return p.distance(pts[0]);
    }
    let mut best_sq = f64::INFINITY;
    for w in pts.windows(2) {
        let a = w[0];
        let b = w[1];
        let ab = b - a;
        let len_sq = ab.dot(ab);
        let q = if len_sq > 1e-12 {
            let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
            a + ab * t
        } else {
            a
        };
        let d = p - q;
        let d2 = d.dot(d);
        if d2 < best_sq {
            best_sq = d2;
        }
    }
    best_sq.sqrt()
}

/// Validate a solid circular wire sweep before publication, retrying with an
/// exact 8-arc circle profile when a semicircular spline control net folds on a tight bend.
fn checked_wire_sweep(pieces: &[CenterlinePiece], radius: f64) -> Option<Body> {
    let (origin, tangent) = pieces.first()?.start_point_and_tangent()?;
    let plane = Plane::from_normal(origin, tangent)?;
    let path = centerline_to_point_path(pieces).ok()?;
    let sweep = |region| {
        let body = kernel::sweep_point_path_with(&plane, &region, &path, &SweepOptions::default()).ok()?;
        kernel::check_kept(&body).ok()?;
        Some(body)
    };
    sweep(circle_region(radius)).or_else(|| {
        let angle = std::f64::consts::FRAC_PI_4;
        let outer = Loop2 {
            segs: (0..8).map(|i| Seg2::Arc { center: Vec2::ZERO, radius, start: f64::from(i) * angle, sweep: angle }).collect(),
        };
        sweep(Region2 { outer, holes: Vec::new() })
    })
}

/// Validate before publication: deferred feature validation would otherwise
/// reject every wire and clip along with a single defective swept surface.
fn checked_sheath_sweep(pieces: &[CenterlinePiece], inner: f64, outer: f64) -> Option<Body> {
    let (origin, tangent) = pieces.first()?.start_point_and_tangent()?;
    let plane = Plane::from_normal(origin, tangent)?;
    let path = centerline_to_point_path(pieces).ok()?;
    let sweep = |region| {
        let body = kernel::sweep_point_path_with(&plane, &region, &path, &SweepOptions::default()).ok()?;
        kernel::check_kept(&body).ok()?;
        Some(body)
    };
    sweep(annulus_region(outer, inner)).or_else(|| {
        // A wide semicircular profile can produce a folded spline control
        // net on a bend. Split the same exact circles into shorter arcs
        // before changing any coverage, bore or wall dimensions.
        let circle = |radius, sweep: f64| Loop2 {
            segs: (0..8).map(|i| Seg2::Arc { center: Vec2::ZERO, radius, start: f64::from(i) * sweep, sweep }).collect(),
        };
        let angle = std::f64::consts::FRAC_PI_4;
        sweep(Region2 { outer: circle(outer, angle), holes: vec![circle(inner, -angle)] })
    })
}

#[derive(Clone, Copy, PartialEq)]
struct SheathPlan {
    start: f64,
    end: f64,
    inner: f64,
}

/// Retreat past fan-outs where coverage permits, then size the bore to all retained
/// wire samples. Inflation limits guide retreat but never clip the required bore.
fn compute_bore_safe_sheath_trim_and_radius(
    seg: &crate::harness::EvaluatedSegment,
    pk: &crate::harness::PackedCrossSection,
    wire_samples: &BTreeMap<String, (f64, Vec<Vec3>)>,
    raw_trim_start_mm: f64,
    raw_trim_end_mm: f64,
    wall_t_mm: f64,
    protected: &[(f64, f64)],
) -> Vec<SheathPlan> {
    let r_base = pk.enclosing_radius_mm.max(0.6) + solidcraft_feature_harness::drc::SHEATH_INNER_CLEARANCE_MM;
    let max_r_inner_allowed = (solidcraft_feature_harness::drc::max_allowed_sheath_radius_mm(seg) - wall_t_mm - 0.35).max(r_base);
    let r_tight_cap = (r_base + 0.50).min(max_r_inner_allowed);

    let mut pts_with_s: Vec<(f64, Vec3, Vec3)> = Vec::new();
    let mut cum_s = 0.0_f64;
    let mut prev: Option<Vec3> = None;
    for piece in &seg.pieces {
        let plen = piece.arc_length_mm().max(1e-6);
        let steps = ((plen / 1.5).ceil() as usize).clamp(4, 512);
        for k in 0..=steps {
            if k == 0 && prev.is_some() {
                continue;
            }
            let p = eval_centerline_piece(piece, (k as f64) / (steps as f64));
            if let Some(pp) = prev {
                cum_s += pp.distance(p);
            }
            pts_with_s.push((cum_s, p, Vec3::ZERO));
            prev = Some(p);
        }
    }
    let n_pts = pts_with_s.len();
    if n_pts < 2 || cum_s <= 1e-4 {
        return Vec::new();
    }
    for i in 0..n_pts {
        let lo = i.saturating_sub(1);
        let hi = (i + 1).min(n_pts - 1);
        let d = pts_with_s[hi].1 - pts_with_s[lo].1;
        pts_with_s[i].2 = d.normalized().unwrap_or(seg.start_tangent);
    }

    // Build exact per-station required inner bore radius `r_req_at[i]` combining:
    // (a) spine-point to owned-wire polyline distance (catches straight wire chords), AND
    // (b) exact cross-sectional projection of owned-wire samples onto the segment spine
    //     (zero `cos(θ)` slant underestimation + accounts for wire radius crossing cut mouths!).
    let mut r_req_at: Vec<f64> = vec![r_base; n_pts];
    let mut max_wr = 0.25_f64;
    for slot in &pk.slots {
        let Some((wr, wpts)) = wire_samples.get(&slot.wire_id) else { continue };
        max_wr = max_wr.max(*wr);
        for (i, &(_, sp, _)) in pts_with_s.iter().enumerate() {
            let d = min_dist_to_polyline(sp, wpts);
            if d < 18.0 {
                r_req_at[i] = r_req_at[i].max(d + *wr + 0.35);
            }
        }
        // Project every owned wire sample (plus midpoints of long wire chords) onto the spine.
        for wi in 0..wpts.len() {
            let candidates = if wi + 1 < wpts.len() {
                [Some(wpts[wi]), Some((wpts[wi] + wpts[wi + 1]) * 0.5)]
            } else {
                [Some(wpts[wi]), None]
            };
            for wp in candidates.into_iter().flatten() {
                let mut best_d2 = f64::INFINITY;
                let mut best_idx = 0_usize;
                let mut best_s = 0.0_f64;
                let mut best_q = pts_with_s[0].1;
                let mut best_t = pts_with_s[0].2;
                for i in 0..(n_pts - 1) {
                    let (sa, pa, _) = pts_with_s[i];
                    let (sb, pb, _) = pts_with_s[i + 1];
                    let ab = pb - pa;
                    let len_sq = ab.dot(ab);
                    let t = if len_sq > 1e-12 { ((wp - pa).dot(ab) / len_sq).clamp(0.0, 1.0) } else { 0.0 };
                    let q = pa + ab * t;
                    let d2 = (wp - q).dot(wp - q);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_idx = if t < 0.5 { i } else { i + 1 };
                        best_s = sa + (sb - sa) * t;
                        best_q = q;
                        best_t = ab.normalized().unwrap_or(pts_with_s[i].2);
                    }
                }
                let rel = wp - best_q;
                let ax = rel.dot(best_t).abs();
                let r_cross = (rel - best_t * rel.dot(best_t)).length();
                if ax <= 1.25 && r_cross < 18.0 {
                    let req = r_cross + *wr + 0.35;
                    // Spread axially by `wr + 0.75` so wires crossing a sheath cut face cleanly trigger mouth pullback.
                    let ax_win = *wr + 0.75;
                    let mut j = best_idx;
                    while j < n_pts && (pts_with_s[j].0 - best_s).abs() <= ax_win {
                        r_req_at[j] = r_req_at[j].max(req);
                        j += 1;
                    }
                    let mut j = best_idx;
                    while j > 0 {
                        j -= 1;
                        if (pts_with_s[j].0 - best_s).abs() <= ax_win {
                            r_req_at[j] = r_req_at[j].max(req);
                        } else {
                            break;
                        }
                    }
                }
            }
        }
    }

    let budget = (cum_s.min(seg.arc_length_mm) - 4.001).max(0.0);
    if raw_trim_start_mm + raw_trim_end_mm > budget {
        return Vec::new();
    }
    let (start_limit, end_limit) = protected.iter().fold((budget, budget), |(start, end), &(lo, hi)| {
        (start.min(lo.max(0.0)), end.min((cum_s - hi).max(0.0)))
    });
    let mut trim_start = raw_trim_start_mm.clamp(0.0, start_limit);
    let mut trim_end = raw_trim_end_mm.clamp(0.0, end_limit.min((budget - trim_start).max(0.0)));
    let original = (trim_start, trim_end);
    let retreat_limit = |limit: f64, opposite: f64, fraction: f64| {
        limit.min(budget - opposite).min(cum_s * fraction).min(56.0)
    };

    // 1. Advance start/end sheath mouths past wide connector fan-outs or sharp CornerFillet cuts.
    //    Stop once `>= 8.0 mm` of consecutive clean bore-safe trunk is observed so a mid-span wire
    //    deviation never causes the mouth to eat the whole segment.
    let pull_mouths = |t_start: &mut f64, t_end: &mut f64, limit_r: f64, hard_cap_frac: f64| {
        let max_s_trim = retreat_limit(start_limit, *t_end, hard_cap_frac);
        let mut clean_run = 0.0_f64;
        let mut prev_s = *t_start;
        for (i, &(s, _, _)) in pts_with_s.iter().enumerate() {
            if s < *t_start {
                continue;
            }
            if s > max_s_trim {
                break;
            }
            if r_req_at[i] > limit_r {
                *t_start = (s + 1.5).min(max_s_trim);
                clean_run = 0.0;
            } else {
                clean_run += (s - prev_s).max(0.0);
                if clean_run >= 8.0 {
                    break;
                }
            }
            prev_s = s;
        }
        let max_e_trim = retreat_limit(end_limit, *t_start, hard_cap_frac);
        let mut clean_run = 0.0_f64;
        let mut prev_d = *t_end;
        for (i, &(s, _, _)) in pts_with_s.iter().enumerate().rev() {
            let d_end = cum_s - s;
            if d_end < *t_end {
                continue;
            }
            if d_end > max_e_trim {
                break;
            }
            if r_req_at[i] > limit_r {
                *t_end = (d_end + 1.5).min(max_e_trim);
                clean_run = 0.0;
            } else {
                clean_run += (d_end - prev_d).max(0.0);
                if clean_run >= 8.0 {
                    break;
                }
            }
            prev_d = d_end;
        }
    };

    pull_mouths(&mut trim_start, &mut trim_end, r_tight_cap, 0.68);

    // 2. Scan the ENTIRE trimmed span `[trim_start .. cum_s - trim_end]`.
    //    If any end station still exceeds `max_r_inner_allowed`, allow full mouth retreat past it.
    let span_max_req = |ts: f64, te: f64| -> f64 {
        let lo = ts.clamp(0.0, cum_s);
        let hi = (cum_s - te).clamp(lo, cum_s);
        let mut m = r_base;
        for (i, &(s, _, _)) in pts_with_s.iter().enumerate() {
            if s >= lo - 0.5 && s <= hi + 0.5 {
                m = m.max(r_req_at[i]);
            }
        }
        m
    };

    if span_max_req(trim_start, trim_end) > max_r_inner_allowed {
        // Pull back aggressively past any stations exceeding the hard DRC sheath-inflation ceiling.
        pull_mouths(&mut trim_start, &mut trim_end, max_r_inner_allowed, 0.98);
        // If even after asymmetric retreat the first/last stations exceed `max_r_inner_allowed`,
        // advance only while the protected span and joint sweep floor permit it.
        let lo_margin = max_wr + 1.0;
        while trim_start + trim_end + 4.0 < cum_s {
            let start_bad = pts_with_s
                .iter()
                .enumerate()
                .any(|(i, &(s, _, _))| s >= trim_start && s <= trim_start + lo_margin && r_req_at[i] > max_r_inner_allowed);
            let end_bad = pts_with_s
                .iter()
                .enumerate()
                .any(|(i, &(s, _, _))| {
                    let d_end = cum_s - s;
                    d_end >= trim_end && d_end <= trim_end + lo_margin && r_req_at[i] > max_r_inner_allowed
                });
            let before = (trim_start, trim_end);
            if start_bad {
                trim_start = trim_start.max((trim_start + 2.0).min(retreat_limit(start_limit, trim_end, 0.98)));
            }
            if end_bad {
                trim_end = trim_end.max((trim_end + 2.0).min(retreat_limit(end_limit, trim_start, 0.98)));
            }
            if before == (trim_start, trim_end) {
                break;
            }
        }
    }

    // A cut near a curved span boundary can leave an ill-conditioned
    // sweep. Restore coverage in stages, remeasuring the entire bore each
    // time. Every alternative lies between the protected initial and final cuts.
    let mut plans = Vec::new();
    for fraction in [1.0, 0.5, 0.0] {
        let start = original.0 + (trim_start - original.0) * fraction;
        let end = original.1 + (trim_end - original.1) * fraction;
        let plan = SheathPlan { start, end, inner: span_max_req(start, end) };
        if plans.last() != Some(&plan) {
            plans.push(plan);
        }
    }
    plans
}

/// Compute the inner bore radius of a hollow swept sheath strictly over its trimmed trunk interior
/// `[trim_start .. L - trim_end]`, excluding wide connector pin fan-out zones near ports so wide
/// multi-pin housings (e.g. 2×6 Molex Mini-Fit BMI with `±10.5 mm` corner pin spread) never balloon
/// the trunk sleeve.
#[cfg(test)]
fn compute_trimmed_sheath_inner_radius(
    seg: &crate::harness::EvaluatedSegment,
    pk: &crate::harness::PackedCrossSection,
    wire_samples: &BTreeMap<String, (f64, Vec<Vec3>)>,
    trim_start_mm: f64,
    trim_end_mm: f64,
    from_is_port: bool,
    to_is_port: bool,
) -> f64 {
    let r_base = pk.enclosing_radius_mm.max(0.6) + solidcraft_feature_harness::drc::SHEATH_INNER_CLEARANCE_MM;
    let r_cap = r_base + 0.85;

    // Sample the segment centerline with cumulative arc length.
    let mut pts_with_s: Vec<(f64, Vec3)> = Vec::new();
    let mut cum_s = 0.0_f64;
    let mut prev: Option<Vec3> = None;
    for piece in &seg.pieces {
        for k in 0..=8 {
            if k == 0 && prev.is_some() {
                continue;
            }
            let p = eval_centerline_piece(piece, f64::from(k) / 8.0);
            if let Some(pp) = prev {
                cum_s += pp.distance(p);
            }
            pts_with_s.push((cum_s, p));
            prev = Some(p);
        }
    }
    if pts_with_s.len() < 2 || cum_s <= 1e-4 {
        return r_base;
    }

    // Restrict sampling strictly inside the trimmed sheath span `[trim_start + 2 .. L - trim_end - 2]`,
    // and advance past any residual port fan-out taper on port-connected ends (`+12 mm` interior margin
    // when room exists) with clean fallback to the midpoint of `[trim_start .. L - trim_end]`.
    let cov_lo = trim_start_mm.clamp(0.0, cum_s);
    let cov_hi = (cum_s - trim_end_mm).clamp(cov_lo, cum_s);
    let cov_mid = 0.5 * (cov_lo + cov_hi);
    let mut s_lo = (cov_lo + 2.0).min(cov_mid);
    let mut s_hi = (cov_hi - 2.0).max(cov_mid);
    if from_is_port {
        s_lo = (cov_lo + 14.0).min(cov_mid).max(s_lo);
    }
    if to_is_port {
        s_hi = (cov_hi - 14.0).max(cov_mid).min(s_hi);
    }

    let mut interior_pts: Vec<Vec3> = pts_with_s.iter().filter(|&&(s, _)| s >= s_lo && s <= s_hi).map(|&(_, p)| p).collect();
    if interior_pts.is_empty() {
        // Short sleeve fallback: sample the single point closest to the midpoint of `[cov_lo .. cov_hi]`.
        if let Some(&(_, mid_pt)) = pts_with_s.iter().min_by(|a, b| (a.0 - cov_mid).abs().total_cmp(&(b.0 - cov_mid).abs())) {
            interior_pts.push(mid_pt);
        } else {
            return r_base;
        }
    }

    let mut r_req = r_base;
    for slot in &pk.slots {
        let Some((wr, wpts)) = wire_samples.get(&slot.wire_id) else { continue };
        if wpts.is_empty() {
            continue;
        }
        for &sp in &interior_pts {
            let mut d_min = f64::INFINITY;
            for &wp in wpts {
                let d = sp.distance(wp);
                if d < d_min {
                    d_min = d;
                }
            }
            if d_min < 14.0 {
                r_req = r_req.max((d_min + *wr + 0.45).min(r_cap));
            }
        }
    }
    r_req
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_feature_harness::bundle_od::{CoveringKind, CoveringSpec};
    use solidcraft_feature_harness::netlist::{
        ConnectorMeta, HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection,
    };
    use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};

    #[test]
    fn short_curved_mouth_is_checked_before_the_route_keeps_it() {
        // Reduced deck breakout: a shallow bend, a 10 mm straight pass,
        // then a descending cubic. The wide bore stresses the control net on the descent.
        let path = [
            CenterlinePiece::Line { a: [46.0, -45.5, 296.0], b: [46.0, -41.2, 296.0] },
            CenterlinePiece::CubicBezier { ctrl: [
                [46.0, -41.2, 296.0], [46.0, -35.46046846665843, 296.0],
                [46.0, -29.73953153334157, 296.8], [46.0, -24.0, 296.8],
            ] },
            CenterlinePiece::Line { a: [46.0, -24.0, 296.8], b: [46.0, -14.0, 296.8] },
            CenterlinePiece::CubicBezier { ctrl: [
                [46.0, -14.0, 296.8], [46.0, 2.4730082255792034, 296.8],
                [25.101838413204423, 16.88808951837969, 278.0818882521095], [38.0, 18.0, 260.0],
            ] },
        ];
        let inner = 10.43916297428727;
        let station = 26.522311799890027;
        let start = station - crate::harness_clip_geom::saddle_half_width(10.0);
        let pieces = trim_centerline_by_arc_length(&path, start, 18.403317257169732);
        assert!(matches!(pieces.first(), Some(CenterlinePiece::Line { .. })));
        let (accepted, _) = kernel::validating(kernel::Validation::EachFeature, || {
            checked_sheath_sweep(&pieces, inner, inner + 0.65)
        });
        let body = accepted.expect("must find a valid sweep");
        kernel::check_kept(&body).unwrap();
        let mid = Vec3::new(46.0, -19.0, 296.8);
        assert!(!body.contains(mid + Vec3::X * (inner - 0.1)));
        assert!(body.contains(mid + Vec3::X * (inner + 0.3)));
    }

    #[test]
    fn curved_collar_window_resolves_crossings_and_interior_extrema() {
        // x = 16t², y = 12t. The upper face x = 5 cuts at y = 3√5.
        let curve = CenterlinePiece::CubicBezier {
            ctrl: [[0.0; 3], [0.0, 4.0, 0.0], [16.0 / 3.0, 8.0, 0.0], [16.0, 12.0, 0.0]],
        };
        let radius = max_window_radius(&curve, Vec3::ZERO, Vec3::X, 5.0).unwrap();
        assert!((radius - 3.0 * 5.0_f64.sqrt()).abs() < 0.001);
        // A radial maximum at t = 0.413 between samples, entirely inside the window.
        let crest = CenterlinePiece::CubicBezier {
            ctrl: [[0.0, 5.0, 0.0], [0.0, 5.826, 0.0], [0.0, 5.652, 0.0], [0.0, 4.478, 0.0]],
        };
        let radius = max_window_radius(&crest, Vec3::ZERO, Vec3::X, 5.0).unwrap();
        assert!((radius - (5.0 + 3.0 * 0.413_f64.powi(2))).abs() < 0.001);
        // A narrow excursion into the lower face between regular samples.
        let x = |t: f64| -5.0 + 1e-7 - (t - 0.413).powi(2);
        let grazing = CenterlinePiece::CubicBezier {
            ctrl: [[x(0.0), 0.0, 0.0], [x(0.0) + 0.826 / 3.0, 4.0, 0.0],
                   [x(1.0) + 1.174 / 3.0, 8.0, 0.0], [x(1.0), 12.0, 0.0]],
        };
        let radius = max_window_radius(&grazing, Vec3::ZERO, Vec3::X, 5.0).unwrap();
        assert!((radius - 12.0 * (0.413 + 1e-7_f64.sqrt())).abs() < 0.001);
    }

    #[test]
    fn sheath_radius_ignores_wide_port_pin_fanout() {
        // Build a 12-wire segment leaving a wide 2×6 Molex Mini-Fit BMI receptacle (`±10.5 mm`
        // corner pin spread) with `stub_length = 12 mm` (`trim_start = 20 mm` braid pullback).
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "BMI_12P".into(),
            ResolvedNode {
                id: "BMI_12P".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "BMI_12P".into(),
                    exit_dir: Vec3::Y,
                    stub_length_mm: 12.0,
                    internal_length_mm: 12.0,
                    connector_id: Some("molex_minifit_bmi_rcpt".into()),
                    pad_normal: Some(Vec3::Z),
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "BRK_END".into(),
            ResolvedNode {
                id: "BRK_END".into(),
                position: Vec3::new(0.0, 84.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_END".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 6.0,
                    internal_length_mm: 6.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );

        let mut netlist = HarnessNetlist::default();
        netlist.connectors.insert(
            "BMI_12P".into(),
            LogicalConnector {
                refdes: "BMI_12P".into(),
                meta: ConnectorMeta {
                    connector_type: "Molex Mini-Fit BMI 12P Receptacle".into(),
                    pincount: 12,
                    ..ConnectorMeta::default()
                },
            },
        );
        netlist.connectors.insert(
            "J_END".into(),
            LogicalConnector {
                refdes: "J_END".into(),
                meta: ConnectorMeta { pincount: 12, ..ConnectorMeta::default() },
            },
        );
        let gauge_18 = WireGauge::parse("18 AWG").expect("18 AWG");
        let palette = ["RD", "BK", "OG", "YE", "GN", "BU"];
        let wires: Vec<LogicalWire> = (1..=12_u32)
            .map(|i| LogicalWire {
                index: i,
                color: palette[((i - 1) as usize) % palette.len()].into(),
                gauge: gauge_18,
                insulation: InsulationType::Ptfe,
                od_override_mm: None,
                shielded: false,
            })
            .collect();
        netlist.cables.insert(
            "C_BMI".into(),
            LogicalCable {
                id: "C_BMI".into(),
                gauge: gauge_18,
                insulation: InsulationType::Ptfe,
                declared_length_m: None,
                wirecount: 12,
                wires,
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        for pin in 1..=12_u32 {
            netlist.connections.push(NetConnection {
                from_refdes: "BMI_12P".into(),
                from_pin: pin,
                to_refdes: "J_END".into(),
                to_pin: pin,
                cable_id: "C_BMI".into(),
                wire_index: pin,
            });
        }

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("BMI_12P".into(), "BMI_12P".into());
        port_nodes.insert("J_END".into(), "BRK_END".into());
        let edges = vec![("SEG_BMI_DECK".into(), "BMI_12P".into(), "BRK_END".into())];
        let (routed, wire_map) = assign_wires_to_segments(&netlist, &port_nodes, &edges, None);
        let bundle_wires: Vec<BundleWire> = wire_map
            .get("SEG_BMI_DECK")
            .into_iter()
            .flatten()
            .map(|w| BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded })
            .collect();
        let seg_inputs = vec![SegmentInput {
            id: "SEG_BMI_DECK".into(),
            from_node: "BMI_12P".into(),
            to_node: "BRK_END".into(),
            clips: Vec::new(),
            waypoints: Vec::new(),
            wires: bundle_wires,
            fallback_od_mm: None,
            covering: Some(CoveringSpec {
                kind: CoveringKind::PetBraid,
                wall_mm: Some(0.6),
                color: Some("#18181b".into()),
                mpn: None,
            }),
            slack_fraction: 0.0,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 2.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        }];
        let evaluated = evaluate_harness_segments(&seg_inputs, &nodes).expect("evaluate segment");
        let (eval_wires, packings) = solve_individual_wire_paths(&evaluated, &nodes, &netlist, &routed, &BTreeMap::new());

        let seg = &evaluated[0];
        let pk = packings.get("SEG_BMI_DECK").expect("packing");
        let wire_samples: BTreeMap<String, (f64, Vec<Vec3>)> = eval_wires
            .iter()
            .map(|w| {
                let mut pts = Vec::new();
                for piece in &w.pieces {
                    for k in 0..=8 {
                        pts.push(eval_centerline_piece(piece, f64::from(k) / 8.0));
                    }
                }
                (w.wire_id.clone(), (w.od_mm * 0.5, pts))
            })
            .collect();

        // Confirm the test genuinely reproduces wide 2×6 pin fan-out (`> 8.0 mm` radial offset at `y <= 14 mm`).
        let max_fan_r = eval_wires
            .iter()
            .flat_map(|w| w.pieces.iter().map(|p| eval_centerline_piece(p, 0.0)))
            .filter(|p| p.y <= 14.0)
            .map(|p| p.x.hypot(p.z))
            .fold(0.0_f64, f64::max);
        assert!(max_fan_r > 8.0, "expected wide 2×6 BMI_12P pin fan-out (> 8 mm), got {max_fan_r:.2} mm");

        let trim_start = 20.0_f64;
        let trim_end = 14.0_f64;
        let wall_t = 0.6_f64.clamp(0.65, 2.0);
        let r_inner = compute_trimmed_sheath_inner_radius(seg, pk, &wire_samples, trim_start, trim_end, true, true);
        let swept_sheath_od = 2.0 * (r_inner + wall_t);

        assert!(
            swept_sheath_od <= 13.5,
            "12-wire BMI_12P sheath OD must stay <= 13.5 mm (ignoring ±10.5 mm pin fan-out), got {swept_sheath_od:.2} mm"
        );
        let min_expected_od = 2.0 * (pk.enclosing_radius_mm + 0.95 + wall_t);
        assert!(
            swept_sheath_od >= min_expected_od - 1e-6,
            "sheath OD ({swept_sheath_od:.2} mm) must still enclose packed bundle ({min_expected_od:.2} mm)"
        );
    }

    #[test]
    fn curved_three_wire_14awg_segment_has_zero_brep_overlap_and_zero_own_clip_bite() {
        use solidcraft_feature_harness::bundle_od::BundleWire;
        use solidcraft_feature_harness::drc::ClipKind;
        use solidcraft_feature_harness::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection};
        use solidcraft_feature_harness::spline_graph::{SegmentClipPass, SegmentInput};
        use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};

        let clip_pos = Vec3::new(72.0, 24.0, 12.0);
        let clip_axis = Vec3::new(0.707_106_78, 0.707_106_78, 0.0);

        let mut nodes = BTreeMap::new();
        nodes.insert(
            "J_A".into(),
            ResolvedNode {
                id: "J_A".into(),
                position: Vec3::new(0.0, 0.0, 12.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_A".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 8.0,
                    internal_length_mm: 6.0,
                    connector_id: Some("bullet_4mm".into()),
                    pad_normal: Some(Vec3::Z),
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "J_B".into(),
            ResolvedNode {
                id: "J_B".into(),
                position: Vec3::new(105.0, 105.0, 12.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_B".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 6.0,
                    connector_id: Some("bullet_4mm".into()),
                    pad_normal: Some(Vec3::Z),
                    row_dir: None,
                },
            },
        );

        let mut netlist = HarnessNetlist::default();
        for refdes in ["J_A", "J_B"] {
            netlist.connectors.insert(
                refdes.into(),
                LogicalConnector {
                    refdes: refdes.into(),
                    meta: ConnectorMeta { connector_type: "4mm Bullet 3-Phase".into(), pincount: 3, ..ConnectorMeta::default() },
                },
            );
        }
        let g14 = WireGauge::parse("14 AWG").expect("14 AWG");
        let wires: Vec<LogicalWire> = ["YE", "BU", "GN"]
            .iter()
            .enumerate()
            .map(|(i, c)| LogicalWire {
                index: (i + 1) as u32,
                color: (*c).into(),
                gauge: g14,
                insulation: InsulationType::Silicone,
                od_override_mm: None,
                shielded: false,
            })
            .collect();
        netlist.cables.insert(
            "C_PH".into(),
            LogicalCable {
                id: "C_PH".into(),
                gauge: g14,
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 3,
                wires,
                shield: false,
                cable_type: "3-Phase".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        for pin in 1..=3_u32 {
            netlist.connections.push(NetConnection {
                from_refdes: "J_A".into(),
                from_pin: pin,
                to_refdes: "J_B".into(),
                to_pin: 4 - pin,
                cable_id: "C_PH".into(),
                wire_index: pin,
            });
        }

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J_A".into(), "J_A".into());
        port_nodes.insert("J_B".into(), "J_B".into());
        let edges = vec![("SEG_3PH".into(), "J_A".into(), "J_B".into())];
        let (routed, wire_map) = assign_wires_to_segments(&netlist, &port_nodes, &edges, None);
        let bundle_wires: Vec<BundleWire> = wire_map
            .get("SEG_3PH")
            .into_iter()
            .flatten()
            .map(|w| BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded })
            .collect();
        let seg_inputs = vec![SegmentInput {
            id: "SEG_3PH".into(),
            from_node: "J_A".into(),
            to_node: "J_B".into(),
            clips: vec![SegmentClipPass {
                tag: "CL_MID".into(),
                position: clip_pos,
                axis: Some(clip_axis),
                pass_length_mm: 11.0,
                max_bundle_od_mm: 14.0,
                is_strain_relief: true,
                zone: None,
            }],
            waypoints: Vec::new(),
            wires: bundle_wires,
            fallback_od_mm: None,
            covering: None,
            slack_fraction: 0.0,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 2.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        }];
        let evaluated = evaluate_harness_segments(&seg_inputs, &nodes).expect("eval segment");
        let (eval_wires, packings) = solve_individual_wire_paths(&evaluated, &nodes, &netlist, &routed, &BTreeMap::new());
        assert_eq!(eval_wires.len(), 3);

        // Sweep all 3 wires into real solidcore B-Rep solids.
        let mut wire_bodies = Vec::new();
        for w in &eval_wires {
            let (sp, st) = w.start_point_and_tangent().expect("wire start");
            let pl = Plane::from_normal(sp, st).expect("start plane");
            let pp = centerline_to_point_path(&w.pieces).expect("point path");
            let body = kernel::sweep_point_path_with(&pl, &circle_region(w.od_mm * 0.5), &pp, &SweepOptions::default())
                .expect("sweep 14 AWG wire");
            wire_bodies.push((w.wire_id.clone(), body));
        }

        // 1. Verify ZERO inter-wire B-Rep overlap across all 3 pairs!
        for i in 0..wire_bodies.len() {
            for j in (i + 1)..wire_bodies.len() {
                if let Ok(Some(inter)) = kernel::boolean(&wire_bodies[i].1, &wire_bodies[j].1, kernel::BoolOp::Intersect) {
                    let vol = inter.volume_at(1e-5).unwrap_or(0.0);
                    assert!(
                        vol < 0.05,
                        "curved 3×14 AWG inter-wire B-Rep overlap {} x {}: vol={vol:.3} mm³",
                        wire_bodies[i].0,
                        wire_bodies[j].0
                    );
                }
            }
        }

        // 2. Measure actual wire radial envelope at `CL_MID` (exact same logic as `eval_harness`)
        //    and verify ZERO own-clip radial bite for BOTH `PClamp` and `PrintedSaddle`!
        let pk = packings.get("SEG_3PH").expect("packing");
        let mut r_env = pk.enclosing_radius_mm + 0.15;
        let half_win = 11.0 * 0.5 + 2.5;
        for w in &eval_wires {
            let wr = w.od_mm * 0.5;
            for piece in &w.pieces {
                for k in 0..=8 {
                    let p = eval_centerline_piece(piece, f64::from(k) / 8.0);
                    let rel = p - clip_pos;
                    let along = rel.dot(clip_axis);
                    if along.abs() <= half_win {
                        let perp = (rel - clip_axis * along).length();
                        r_env = r_env.max(perp + wr + 0.12);
                    }
                }
            }
        }
        for kind in [ClipKind::PClamp, ClipKind::PrintedSaddle] {
            let inp = crate::harness_clip_geom::ClipGeomInput {
                clip_kind: kind,
                bundle_center: clip_pos,
                axis: clip_axis,
                surface_point: Some(Vec3::new(clip_pos.x, clip_pos.y, 0.0)),
                surface_normal: Some(Vec3::Z),
                bolt_side_dir: Some(Vec3::new(-clip_axis.y, clip_axis.x, 0.0)),
                bolt_offset_mm: None,
                driver_radius_mm: None,
                bundle_radius_mm: r_env,
                pass_length_mm: 11.0,
                standoff_mm: None,
                panel_thickness_mm: 2.5,
            };
            let parts = crate::harness_clip_geom::build_clip_geometry(&inp);
            assert!(!parts.is_empty());
            for (suffix, clip_body) in &parts {
                for (wid, wb) in &wire_bodies {
                    if let Ok(Some(inter)) = kernel::boolean(clip_body, wb, kernel::BoolOp::Intersect) {
                        let vol = inter.volume_at(1e-5).unwrap_or(0.0);
                        assert!(
                            vol < 0.05,
                            "own-clip radial bite {kind:?}{suffix} x {wid}: vol={vol:.3} mm³ (r_env={r_env:.2})"
                        );
                    }
                }
            }
        }
    }

    fn assert_zero_kernel_intersection(a: &Body, b: &Body, label: &str) {
        let inter = kernel::boolean(a, b, kernel::BoolOp::Intersect)
            .unwrap_or_else(|e| panic!("direct kernel boolean intersect failed (fail-closed) for {label}: {e}"));
        if let Some(solid) = inter {
            let mass = kernel::measure_mass(&solid)
                .unwrap_or_else(|e| panic!("direct kernel measure_mass failed (fail-closed) for {label}: {e}"));
            assert!(
                mass.volume <= 1e-4,
                "non-zero direct kernel intersection for {label}: vol={:.6} mm³",
                mass.volume
            );
        }
    }

    fn eval_doc(doc: &Document) -> ModelState {
        let mut model = crate::Model::new();
        model.evaluate(doc);
        assert!(model.param_errors.is_empty(), "doc param errors: {:?}", model.param_errors);
        (*model.state()).clone()
    }

    fn make_deck_doc(name: &str, length: f64) -> Document {
        use crate::{FeatureKind, Operation};
        let mut doc = Document::new(name);
        let fid = doc
            .add_feature(
                FeatureKind::Box {
                    corner: [Expr::new("0 mm"), Expr::new("-60 mm"), Expr::new("0 mm")],
                    length: Expr::new(format!("{length} mm")),
                    width: Expr::new("120 mm"),
                    height: Expr::new("4 mm"),
                    operation: Operation::NewBody,
                    centred: false,
                    turn: None,
                },
                Some("Deck"),
            )
            .expect("add Deck box");
        if let Some(f) = doc.features.iter_mut().find(|f| f.id == fid) {
            f.body_names = vec!["Deck".into()];
        }
        doc
    }

    #[test]
    fn emitted_sheath_and_cuff_accounting_and_short_peeled_sleeves() {
        use solidcraft_feature_harness::drc::ClipKind;
        use solidcraft_feature_harness::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection};
        use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};
        use crate::harness::{CoveringKind, CoveringSpec, RouteNodeSpec, RouteSegmentSpec};
        use crate::FeatureKind;

        const P_CLAMP_ENV_OFFSET: f64 = 3.27 + 4.5;

        let make_cable = |id: &str, gauge: WireGauge, insulation: InsulationType, colors: &[&str]| -> LogicalCable {
            LogicalCable {
                id: id.into(),
                gauge,
                insulation,
                declared_length_m: None,
                wirecount: colors.len() as u32,
                wires: colors
                    .iter()
                    .enumerate()
                    .map(|(i, c)| LogicalWire {
                        index: (i + 1) as u32,
                        color: (*c).into(),
                        gauge,
                        insulation,
                        od_override_mm: None,
                        shielded: false,
                    })
                    .collect(),
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            }
        };

        let add_port = |doc: &mut Document, refdes: &str, p: Vec3, dir_x: f64, stub: &str| {
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: refdes.into(),
                        anchor: GeoRef::Point { p },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::new(dir_x, 0.0, 0.0))),
                        flip_exit: false,
                        stub_length: Expr::new(stub),
                        internal_length: Expr::new("6 mm"),
                        mating_clearance: None,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                        meta: ConnectorMeta::default(),
                    }),
                },
                Some(refdes),
            )
            .expect("add port");
        };

        // (a) Retracted sheath > 20 mm outside ±half_win does NOT inflate branch clip.
        {
            let mut doc = make_deck_doc("retracted_sheath_branch_clip", 320.0);
            for refdes in ["J_A", "J_B"] {
                doc.harness_netlist.connectors.insert(
                    refdes.into(),
                    LogicalConnector {
                        refdes: refdes.into(),
                        meta: ConnectorMeta { connector_type: "Generic 2P".into(), pincount: 2, ..ConnectorMeta::default() },
                    },
                );
            }
            doc.harness_netlist.cables.insert("C_PWR".into(), make_cable("C_PWR", WireGauge::Awg(10), InsulationType::Silicone, &["RD", "BK"]));
            for pin in 1..=2_u32 {
                doc.harness_netlist.connections.push(NetConnection {
                    from_refdes: "J_A".into(),
                    from_pin: pin,
                    to_refdes: "J_B".into(),
                    to_pin: pin,
                    cable_id: "C_PWR".into(),
                    wire_index: pin,
                });
            }
            add_port(&mut doc, "J_A", Vec3::new(20.0, 0.0, 22.0), 1.0, "8 mm");
            add_port(&mut doc, "J_B", Vec3::new(300.0, 0.0, 22.0), -1.0, "8 mm");

            doc.add_feature(
                FeatureKind::HarnessClip {
                    spec: Box::new(HarnessClipSpec {
                        tag: "CL_BR".into(),
                        anchor: GeoRef::Face { at: Vec3::new(220.0, 0.0, 4.0), name: None, body: None },
                        body: Some("Deck".into()),
                        occurrence_path: Vec::new(),
                        axis: Some(Dir(Vec3::X)),
                        pass_length: Expr::new("10 mm"),
                        max_bundle_od: Expr::new("20 mm"),
                        normal_offset: Expr::new("18 mm"),
                        is_strain_relief: true,
                        zone: None,
                        clip_kind: ClipKind::PClamp,
                        standoff_mm: None,
                        catalog_c_mm: None,
                        driver_radius_mm: None,
                    }),
                },
                Some("CL_BR"),
            )
            .expect("add clip");

            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: "H_RET".into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_A".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_A".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "CL_BR".into(), kind: RouteNodeKind::Clip { feature: None, tag: "CL_BR".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_B".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_B".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![
                            RouteSegmentSpec {
                                id: "SEG_COV".into(),
                                from: "J_A".into(),
                                to: "CL_BR".into(),
                                clips: Vec::new(),
                                waypoints: Vec::new(),
                                covering: Some(CoveringSpec { kind: CoveringKind::CorrugatedLoom, wall_mm: Some(2.0), color: None, mpn: None }),
                                slack_percent: Expr::new("0"),
                                extra_length: Expr::new("0 mm"),
                                min_bend_factor: Expr::new("4"),
                                min_bend_radius_floor: None,
                                fallback_od: None,
                                is_dynamic: false,
                                lay_mode: None,
                            },
                            RouteSegmentSpec {
                                id: "SEG_BARE".into(),
                                from: "CL_BR".into(),
                                to: "J_B".into(),
                                clips: Vec::new(),
                                waypoints: Vec::new(),
                                covering: None,
                                slack_percent: Expr::new("0"),
                                extra_length: Expr::new("0 mm"),
                                min_bend_factor: Expr::new("4"),
                                min_bend_radius_floor: None,
                                fallback_od: None,
                                is_dynamic: false,
                                lay_mode: None,
                            },
                        ],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: Some(SheathDisplayMode::Peeled),
                        sheath_peel_mm: Some(Expr::new("80 mm")),
                    }),
                },
                Some("H_RET"),
            )
            .expect("add route");

            let st = eval_doc(&doc);
            let route = st.harness_routes.values().next().expect("route");
            let sheath_body = st.bodies.iter().find(|b| b.name == "H_RET:sheath_SEG_COV").expect("sheath body");
            let sheath_bb = kernel::measure_mass(&sheath_body.body).expect("sheath mass").bbox;
            // Sheath ends > 20 mm outside CL_BR's ±half_win (`half_win = 10/2 + 2.5 = 7.5 mm`, clip at X=220).
            assert!(
                220.0 - 7.5 - sheath_bb.max.x > 20.0,
                "expected retracted sheath end ({:.2}) > 20 mm outside CL_BR window [212.5..227.5]",
                sheath_bb.max.x
            );
            let mount = route.clip_mounts.get("CL_BR").expect("CL_BR mount");
            let swept_r = mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET;
            let nominal_r = mount.bolt_offset_mm.expect("nominal C") - 1.5 - P_CLAMP_ENV_OFFSET;
            let sheath_r_outer = (sheath_bb.max.y - sheath_bb.min.y) * 0.5;
            assert!(
                (swept_r - nominal_r).abs() < 1e-3,
                "retracted sheath > 20 mm outside ±half_win must NOT inflate branch clip: swept_r={swept_r:.3}, nominal_r={nominal_r:.3}, sheath_r_outer={sheath_r_outer:.3}"
            );
            assert!(
                swept_r < sheath_r_outer + 0.14 - 0.1,
                "expected swept_r ({swept_r:.3}) strictly below retracted sheath_r_outer+0.14 ({:.3})",
                sheath_r_outer + 0.14
            );
        }

        // (b) Emitted cuff crossing ±half_win increases collar to >= perp + r_cuff + 0.14
        //     and has 0.0 mm³ direct kernel intersection between cuff and clamp/cushion.
        {
            let mut doc = make_deck_doc("cuff_crossing_clip", 240.0);
            for refdes in ["J_A", "J_B"] {
                doc.harness_netlist.connectors.insert(
                    refdes.into(),
                    LogicalConnector {
                        refdes: refdes.into(),
                        meta: ConnectorMeta { connector_type: "Generic 2P".into(), pincount: 2, ..ConnectorMeta::default() },
                    },
                );
            }
            doc.harness_netlist.cables.insert("C_PWR".into(), make_cable("C_PWR", WireGauge::Awg(10), InsulationType::Silicone, &["RD", "BK"]));
            for pin in 1..=2_u32 {
                doc.harness_netlist.connections.push(NetConnection {
                    from_refdes: "J_A".into(),
                    from_pin: pin,
                    to_refdes: "J_B".into(),
                    to_pin: pin,
                    cable_id: "C_PWR".into(),
                    wire_index: pin,
                });
            }
            add_port(&mut doc, "J_A", Vec3::new(20.0, 0.0, 22.0), 1.0, "8 mm");
            add_port(&mut doc, "J_B", Vec3::new(220.0, 0.0, 22.0), -1.0, "8 mm");

            // With sheath_peel_mm = 30 mm on J_A(20) -> J_B(220), cuff A lies on X ∈ [50, 55]; place CL_CUFF at X = 53.
            doc.add_feature(
                FeatureKind::HarnessClip {
                    spec: Box::new(HarnessClipSpec {
                        tag: "CL_CUFF".into(),
                        anchor: GeoRef::Face { at: Vec3::new(53.0, 0.0, 4.0), name: None, body: None },
                        body: Some("Deck".into()),
                        occurrence_path: Vec::new(),
                        axis: Some(Dir(Vec3::X)),
                        pass_length: Expr::new("11 mm"),
                        max_bundle_od: Expr::new("22 mm"),
                        normal_offset: Expr::new("18 mm"),
                        is_strain_relief: true,
                        zone: None,
                        clip_kind: ClipKind::PClamp,
                        standoff_mm: None,
                        catalog_c_mm: None,
                        driver_radius_mm: None,
                    }),
                },
                Some("CL_CUFF"),
            )
            .expect("add clip");

            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: "H_CUFF".into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_A".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_A".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_B".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_B".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![RouteSegmentSpec {
                            id: "SEG_1".into(),
                            from: "J_A".into(),
                            to: "J_B".into(),
                            clips: vec!["CL_CUFF".into()],
                            waypoints: Vec::new(),
                            covering: Some(CoveringSpec { kind: CoveringKind::PvcSleeve, wall_mm: Some(1.0), color: None, mpn: None }),
                            slack_percent: Expr::new("0"),
                            extra_length: Expr::new("0 mm"),
                            min_bend_factor: Expr::new("4"),
                            min_bend_radius_floor: None,
                            fallback_od: None,
                            is_dynamic: false,
                            lay_mode: None,
                        }],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: Some(SheathDisplayMode::Peeled),
                        sheath_peel_mm: Some(Expr::new("30 mm")),
                    }),
                },
                Some("H_CUFF"),
            )
            .expect("add route");

            let st = eval_doc(&doc);
            let route = st.harness_routes.values().next().expect("route");
            let cuff_a = st.bodies.iter().find(|b| b.name == "H_CUFF:sheath_cuff_SEG_1_a").expect("cuff_a");
            let cuff_bb = kernel::measure_mass(&cuff_a.body).expect("cuff mass").bbox;
            let r_cuff = (cuff_bb.max.y - cuff_bb.min.y) * 0.5;
            let mount = route.clip_mounts.get("CL_CUFF").expect("CL_CUFF mount");
            let swept_r = mount.min_bolt_offset_mm - P_CLAMP_ENV_OFFSET;
            assert!(
                swept_r >= r_cuff + 0.14 - 1e-3,
                "emitted cuff crossing ±half_win must increase collar to >= perp + r_cuff + 0.14: swept_r={swept_r:.3}, r_cuff={r_cuff:.3}"
            );
            let clip_bodies: Vec<&ModelBody> = st.bodies.iter().filter(|b| b.name.starts_with("H_CUFF:clip_CL_CUFF")).collect();
            assert!(!clip_bodies.is_empty(), "expected CL_CUFF hardware bodies");
            for cb in clip_bodies {
                assert_zero_kernel_intersection(&cuff_a.body, &cb.body, &format!("cuff_a x {}", cb.name));
            }
        }

        // (c) Short peeled sleeves (4.5, 5.0, 6.0 mm) emit cuffs with 0.0 mm³ direct kernel
        //     cuff_a × cuff_b intersection and stay axially inside the emitted sleeve span.
        for target_sleeve_len in [4.5_f64, 5.0, 6.0] {
            // For peeled port-to-port segment with sheath_peel_mm >= 0.42*L, trim_start = trim_end = 0.42*L
            // => emitted sleeve length = 0.16 * L = target_sleeve_len.
            let seg_len = target_sleeve_len / 0.16;
            let mut doc = Document::new(&format!("short_peel_{target_sleeve_len:.1}"));
            for refdes in ["J_A", "J_B"] {
                doc.harness_netlist.connectors.insert(
                    refdes.into(),
                    LogicalConnector {
                        refdes: refdes.into(),
                        meta: ConnectorMeta { connector_type: "Generic 1P".into(), pincount: 1, ..ConnectorMeta::default() },
                    },
                );
            }
            doc.harness_netlist.cables.insert("C_1".into(), make_cable("C_1", WireGauge::Awg(16), InsulationType::default(), &["RD"]));
            doc.harness_netlist.connections.push(NetConnection {
                from_refdes: "J_A".into(),
                from_pin: 1,
                to_refdes: "J_B".into(),
                to_pin: 1,
                cable_id: "C_1".into(),
                wire_index: 1,
            });
            add_port(&mut doc, "J_A", Vec3::new(0.0, 0.0, 12.0), 1.0, "4 mm");
            add_port(&mut doc, "J_B", Vec3::new(seg_len, 0.0, 12.0), -1.0, "4 mm");

            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: "H_SHORT".into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_A".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_A".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_B".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_B".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![RouteSegmentSpec {
                            id: "SEG_1".into(),
                            from: "J_A".into(),
                            to: "J_B".into(),
                            clips: Vec::new(),
                            waypoints: Vec::new(),
                            covering: Some(CoveringSpec { kind: CoveringKind::PvcSleeve, wall_mm: Some(0.8), color: None, mpn: None }),
                            slack_percent: Expr::new("0"),
                            extra_length: Expr::new("0 mm"),
                            min_bend_factor: Expr::new("4"),
                            min_bend_radius_floor: None,
                            fallback_od: None,
                            is_dynamic: false,
                            lay_mode: None,
                        }],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: Some(SheathDisplayMode::Peeled),
                        sheath_peel_mm: Some(Expr::new("25 mm")),
                    }),
                },
                Some("H_SHORT"),
            )
            .expect("add route");

            let st = eval_doc(&doc);
            let sheath = st.bodies.iter().find(|b| b.name == "H_SHORT:sheath_SEG_1").expect("sheath body");
            let cuff_a = st.bodies.iter().find(|b| b.name == "H_SHORT:sheath_cuff_SEG_1_a").expect("cuff_a");
            let cuff_b = st.bodies.iter().find(|b| b.name == "H_SHORT:sheath_cuff_SEG_1_b").expect("cuff_b");
            let s_bb = kernel::measure_mass(&sheath.body).expect("sheath bbox").bbox;
            let a_bb = kernel::measure_mass(&cuff_a.body).expect("cuff_a bbox").bbox;
            let b_bb = kernel::measure_mass(&cuff_b.body).expect("cuff_b bbox").bbox;
            let actual_len = s_bb.max.x - s_bb.min.x;
            assert!(
                (actual_len - target_sleeve_len).abs() < 0.25,
                "expected sleeve length ~{target_sleeve_len:.2} mm, got {actual_len:.2} mm"
            );
            assert!(
                a_bb.min.x >= s_bb.min.x - 0.05 && a_bb.max.x <= s_bb.max.x + 0.05,
                "cuff_a [{:.3}..{:.3}] must stay inside sleeve [{:.3}..{:.3}] (len={target_sleeve_len:.1})",
                a_bb.min.x, a_bb.max.x, s_bb.min.x, s_bb.max.x
            );
            assert!(
                b_bb.min.x >= s_bb.min.x - 0.05 && b_bb.max.x <= s_bb.max.x + 0.05,
                "cuff_b [{:.3}..{:.3}] must stay inside sleeve [{:.3}..{:.3}] (len={target_sleeve_len:.1})",
                b_bb.min.x, b_bb.max.x, s_bb.min.x, s_bb.max.x
            );
            assert!(
                a_bb.max.x < b_bb.min.x,
                "cuff_a max ({:.3}) must stay strictly below cuff_b min ({:.3}) for len={target_sleeve_len:.1}",
                a_bb.max.x, b_bb.min.x
            );
            assert_zero_kernel_intersection(&cuff_a.body, &cuff_b.body, &format!("short_peel_{target_sleeve_len:.1} cuff_a x cuff_b"));
        }

        // (d) Curved short peeled sleeve (~8 mm arc, R ≈ 20 mm, r_cuff ≈ 4 mm):
        //     swept cuffs along trimmed centerline subpaths have 0.0 mm³ direct kernel
        //     cuff_a × cuff_b intersection and zero overshoot past the emitted curved sleeve.
        {
            let mut doc = Document::new("curved_short_peel_cuffs");
            for refdes in ["J_A", "J_B"] {
                doc.harness_netlist.connectors.insert(
                    refdes.into(),
                    LogicalConnector {
                        refdes: refdes.into(),
                        meta: ConnectorMeta { connector_type: "Generic 1P".into(), pincount: 1, ..ConnectorMeta::default() },
                    },
                );
            }
            doc.harness_netlist.cables.insert("C_12".into(), make_cable("C_12", WireGauge::Awg(12), InsulationType::Silicone, &["RD"]));
            doc.harness_netlist.connections.push(NetConnection {
                from_refdes: "J_A".into(),
                from_pin: 1,
                to_refdes: "J_B".into(),
                to_pin: 1,
                cable_id: "C_12".into(),
                wire_index: 1,
            });
            // 90° bend with ~20 mm bend radius: total arc ~47.4 mm, 0.16 * L ≈ 7.6 mm curved peeled sleeve.
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_A".into(),
                        anchor: GeoRef::Point { p: Vec3::new(0.0, 0.0, 12.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::X)),
                        flip_exit: false,
                        stub_length: Expr::new("8 mm"),
                        internal_length: Expr::new("4 mm"),
                        mating_clearance: None,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                        meta: ConnectorMeta::default(),
                    }),
                },
                Some("J_A"),
            )
            .expect("add J_A");
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_B".into(),
                        anchor: GeoRef::Point { p: Vec3::new(28.0, 28.0, 12.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::new(0.0, -1.0, 0.0))),
                        flip_exit: false,
                        stub_length: Expr::new("8 mm"),
                        internal_length: Expr::new("4 mm"),
                        mating_clearance: None,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                        meta: ConnectorMeta::default(),
                    }),
                },
                Some("J_B"),
            )
            .expect("add J_B");
            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: "H_CURVE_PEEL".into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_A".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_A".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_B".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_B".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![RouteSegmentSpec {
                            id: "SEG_1".into(),
                            from: "J_A".into(),
                            to: "J_B".into(),
                            clips: Vec::new(),
                            waypoints: Vec::new(),
                            covering: Some(CoveringSpec { kind: CoveringKind::PvcSleeve, wall_mm: Some(0.8), color: None, mpn: None }),
                            slack_percent: Expr::new("0"),
                            extra_length: Expr::new("0 mm"),
                            min_bend_factor: Expr::new("2"),
                            min_bend_radius_floor: None,
                            fallback_od: None,
                            is_dynamic: false,
                            lay_mode: None,
                        }],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: Some(SheathDisplayMode::Peeled),
                        sheath_peel_mm: Some(Expr::new("25 mm")),
                    }),
                },
                Some("H_CURVE_PEEL"),
            )
            .expect("add route");

            let st = eval_doc(&doc);
            let route = st.harness_routes.values().next().expect("curved route");
            assert!(route.failed_sheath_segments.is_empty(), "curved peeled sleeve must emit cleanly");
            let sheath = st.bodies.iter().find(|b| b.name == "H_CURVE_PEEL:sheath_SEG_1").expect("curved sheath");
            let cuff_a = st.bodies.iter().find(|b| b.name == "H_CURVE_PEEL:sheath_cuff_SEG_1_a").expect("curved cuff_a");
            let cuff_b = st.bodies.iter().find(|b| b.name == "H_CURVE_PEEL:sheath_cuff_SEG_1_b").expect("curved cuff_b");

            // 0.0 mm³ direct kernel intersection between opposing curved cuffs.
            assert_zero_kernel_intersection(&cuff_a.body, &cuff_b.body, "curved_short_peel cuff_a x cuff_b");

            // Exact endpoint-plane geometric checks on every tessellated surface vertex of both cuffs:
            // every point of `cuff_a` and `cuff_b` must lie on the interior side of the curved sleeve's
            // start plane `(p - s_pt) · s_tan >= -1e-3` and end plane `(p - e_pt) · e_tan <= 1e-3`,
            // with clean separation across the sleeve midpoint normal plane.
            let seg = &route.segments[0];
            let trim = (seg.arc_length_mm * 0.42).min(25.0);
            let sheath_pieces = trim_centerline_by_arc_length(&seg.pieces, trim, trim);
            let (s_pt, s_tan) = sheath_pieces.first().and_then(CenterlinePiece::start_point_and_tangent).expect("sleeve start");
            let (e_pt, e_tan) = sheath_pieces.last().and_then(CenterlinePiece::end_point_and_tangent).expect("sleeve end");
            let sheath_len: f64 = sheath_pieces.iter().map(CenterlinePiece::arc_length_mm).sum();
            let mid_half = trim_centerline_by_arc_length(&sheath_pieces, 0.0, sheath_len * 0.5);
            let (m_pt, m_tan) = mid_half.last().and_then(CenterlinePiece::end_point_and_tangent).expect("sleeve mid");

            let _ = sheath;
            for (cname, cbody, expect_before_mid) in [("cuff_a", &cuff_a.body, true), ("cuff_b", &cuff_b.body, false)] {
                let mesh = cbody.mesh(&kernel::MeshTolerance::chord(0.05)).expect("cuff mesh");
                assert!(!mesh.positions.is_empty(), "{cname} mesh must have vertices");
                for &p in &mesh.positions {
                    let d_start = (p - s_pt).dot(s_tan);
                    let d_end = (p - e_pt).dot(e_tan);
                    assert!(
                        d_start >= -1e-3,
                        "curved {cname} vertex {p:?} overshoots sleeve start plane: (p - s_pt)·s_tan = {d_start:.6}"
                    );
                    assert!(
                        d_end <= 1e-3,
                        "curved {cname} vertex {p:?} overshoots sleeve end plane: (p - e_pt)·e_tan = {d_end:.6}"
                    );
                    let d_mid = (p - m_pt).dot(m_tan);
                    if expect_before_mid {
                        assert!(
                            d_mid < -1e-2,
                            "curved {cname} vertex {p:?} crosses sleeve midpoint plane: (p - m_pt)·m_tan = {d_mid:.6}"
                        );
                    } else {
                        assert!(
                            d_mid > 1e-2,
                            "curved {cname} vertex {p:?} crosses sleeve midpoint plane: (p - m_pt)·m_tan = {d_mid:.6}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn vertical_rect_port_housing_aligns_with_pad_normal_pin_frame() {
        use crate::FeatureKind;
        use crate::harness::{RouteNodeSpec, RouteSegmentSpec};
        use solidcraft_feature_harness::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection};
        use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};

        let make_cable = |id: &str, gauge: WireGauge, insulation: InsulationType, colors: &[&str]| -> LogicalCable {
            LogicalCable {
                id: id.into(),
                gauge,
                insulation,
                declared_length_m: None,
                wirecount: colors.len() as u32,
                wires: colors
                    .iter()
                    .enumerate()
                    .map(|(i, c)| LogicalWire {
                        index: (i + 1) as u32,
                        color: (*c).into(),
                        gauge,
                        insulation,
                        od_override_mm: None,
                        shielded: false,
                    })
                    .collect(),
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            }
        };

        for (row_dir, expect_y_major) in [(Some(Vec3::Y), true), (None, false)] {
            let mut doc = Document::new("vert_rect_port_orientation");
            let meta = ConnectorMeta {
                connector_type: "Molex Micro-Fit 3.0 8P".into(),
                pincount: 8,
                ..ConnectorMeta::default()
            };
            for refdes in ["J_PCB", "J_FAR"] {
                doc.harness_netlist.connectors.insert(
                    refdes.into(),
                    LogicalConnector { refdes: refdes.into(), meta: meta.clone() },
                );
            }
            doc.harness_netlist.cables.insert(
                "C_SIG".into(),
                make_cable("C_SIG", WireGauge::Awg(22), InsulationType::Ptfe, &["RD", "BK", "OG", "GN", "BU", "WH", "VT", "YE"]),
            );
            for pin in 1..=8_u32 {
                doc.harness_netlist.connections.push(NetConnection {
                    from_refdes: "J_PCB".into(),
                    from_pin: pin,
                    to_refdes: "J_FAR".into(),
                    to_pin: pin,
                    cable_id: "C_SIG".into(),
                    wire_index: pin,
                });
            }
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_PCB".into(),
                        anchor: GeoRef::Point { p: Vec3::new(10.0, 20.0, 0.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::Z)),
                        flip_exit: false,
                        stub_length: Expr::new("6 mm"),
                        internal_length: Expr::new("10 mm"),
                        mating_clearance: None,
                        connector_id: Some("molex_microfit_3_0_rcpt".into()),
                        pad_normal: Some(Dir(Vec3::Z)),
                        row_dir: row_dir.map(Dir),
                        meta: meta.clone(),
                    }),
                },
                Some("J_PCB"),
            )
            .expect("add J_PCB");
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_FAR".into(),
                        anchor: GeoRef::Point { p: Vec3::new(10.0, 20.0, 80.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::new(0.0, 0.0, -1.0))),
                        flip_exit: false,
                        stub_length: Expr::new("6 mm"),
                        internal_length: Expr::new("10 mm"),
                        mating_clearance: None,
                        connector_id: Some("molex_microfit_3_0_rcpt".into()),
                        pad_normal: None,
                        row_dir: None,
                        meta: meta.clone(),
                    }),
                },
                Some("J_FAR"),
            )
            .expect("add J_FAR");
            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: "H_ORIENT".into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_PCB".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_PCB".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_FAR".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_FAR".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![RouteSegmentSpec {
                            id: "SEG_1".into(),
                            from: "J_PCB".into(),
                            to: "J_FAR".into(),
                            clips: Vec::new(),
                            waypoints: Vec::new(),
                            covering: None,
                            slack_percent: Expr::new("0"),
                            extra_length: Expr::new("0 mm"),
                            min_bend_factor: Expr::new("4"),
                            min_bend_radius_floor: None,
                            fallback_od: None,
                            is_dynamic: false,
                            lay_mode: None,
                        }],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: None,
                        sheath_peel_mm: None,
                    }),
                },
                Some("H_ORIENT"),
            )
            .expect("add route");

            let st = eval_doc(&doc);
            let housing = st.bodies.iter().find(|b| b.name == "H_ORIENT:port_J_PCB").expect("J_PCB housing");
            let mesh = housing.body.mesh(&kernel::MeshTolerance::chord(0.05)).expect("housing mesh");
            assert!(!mesh.positions.is_empty(), "housing mesh must be non-empty");
            let x_span = mesh.positions.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max)
                - mesh.positions.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
            let y_span = mesh.positions.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max)
                - mesh.positions.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);

            let pnode = ResolvedNode {
                id: "J_PCB".into(),
                position: Vec3::new(10.0, 20.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_PCB".into(),
                    exit_dir: Vec3::Z,
                    stub_length_mm: 6.0,
                    internal_length_mm: 10.0,
                    connector_id: Some("molex_microfit_3_0_rcpt".into()),
                    pad_normal: Some(Vec3::Z),
                    row_dir,
                },
            };
            let pins: Vec<Vec3> = (1..=8)
                .map(|pin| solidcraft_feature_harness::wire_packing::pin_cavity_world_pos(&pnode, &meta, pin))
                .collect();
            let pin_x_span = pins.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max) - pins.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
            let pin_y_span = pins.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max) - pins.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);

            if expect_y_major {
                assert!(y_span > x_span + 4.0, "expected rotated J_PCB housing Y_span ({y_span:.2}) > X_span ({x_span:.2})");
                assert!(pin_y_span > pin_x_span + 4.0, "expected rotated J_PCB pins Y_span ({pin_y_span:.2}) > X_span ({pin_x_span:.2})");
            } else {
                assert!(x_span > y_span + 4.0, "expected unrotated J_PCB housing X_span ({x_span:.2}) > Y_span ({y_span:.2})");
                assert!(pin_x_span > pin_y_span + 4.0, "expected unrotated J_PCB pins X_span ({pin_x_span:.2}) > Y_span ({pin_y_span:.2})");
            }
        }
    }

    #[test]
    fn reconciliation_catches_dropped_path_and_sanitized_id_collision() {
        use crate::FeatureKind;
        use crate::harness::{RouteNodeSpec, RouteSegmentSpec};
        use solidcraft_feature_harness::netlist::{HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection};
        use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};

        let make_cable = |id: &str, color: &str| LogicalCable {
            id: id.into(),
            gauge: WireGauge::Awg(22),
            insulation: InsulationType::Ptfe,
            declared_length_m: None,
            wirecount: 1,
            wires: vec![LogicalWire {
                index: 1,
                color: color.into(),
                gauge: WireGauge::Awg(22),
                insulation: InsulationType::Ptfe,
                od_override_mm: None,
                shielded: false,
            }],
            shield: false,
            cable_type: String::new(),
            mpn: String::new(),
            notes: String::new(),
        };
        let add_pair_ports = |doc: &mut Document| {
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_A".into(),
                        anchor: GeoRef::Point { p: Vec3::new(0.0, 0.0, 0.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(Vec3::X)),
                        flip_exit: false,
                        stub_length: Expr::new("4 mm"),
                        internal_length: Expr::new("5 mm"),
                        mating_clearance: None,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                        meta: ConnectorMeta::default(),
                    }),
                },
                Some("J_A"),
            )
            .expect("J_A");
            doc.add_feature(
                FeatureKind::HarnessPort {
                    spec: Box::new(HarnessPortSpec {
                        refdes: "J_B".into(),
                        anchor: GeoRef::Point { p: Vec3::new(40.0, 0.0, 0.0) },
                        body: None,
                        occurrence_path: Vec::new(),
                        exit_dir: Some(Dir(-Vec3::X)),
                        flip_exit: false,
                        stub_length: Expr::new("4 mm"),
                        internal_length: Expr::new("5 mm"),
                        mating_clearance: None,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                        meta: ConnectorMeta::default(),
                    }),
                },
                Some("J_B"),
            )
            .expect("J_B");
        };
        let add_route = |doc: &mut Document, name: &str| {
            doc.add_feature(
                FeatureKind::HarnessRoute {
                    spec: Box::new(HarnessRouteSpec {
                        name: name.into(),
                        nodes: vec![
                            RouteNodeSpec { id: "J_A".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_A".into(), occurrence_path: Vec::new() } },
                            RouteNodeSpec { id: "J_B".into(), kind: RouteNodeKind::Port { feature: None, refdes: "J_B".into(), occurrence_path: Vec::new() } },
                        ],
                        segments: vec![RouteSegmentSpec {
                            id: "SEG_1".into(),
                            from: "J_A".into(),
                            to: "J_B".into(),
                            clips: Vec::new(),
                            waypoints: Vec::new(),
                            covering: None,
                            slack_percent: Expr::new("0"),
                            extra_length: Expr::new("0 mm"),
                            is_dynamic: false,
                            min_bend_factor: Expr::new("3"),
                            min_bend_radius_floor: None,
                            fallback_od: None,
                            lay_mode: None,
                        }],
                        netlist_filter: None,
                        packing_factor: None,
                        wire_mode: Some(WireRenderMode::Individual),
                        sheath_mode: Some(SheathDisplayMode::Hidden),
                        sheath_peel_mm: None,
                    }),
                },
                Some(name),
            )
            .expect("route");
        };

        // 1. Dropped path: loopback wire J_A:1 -> J_A:2 yields empty segment_ids.
        {
            let mut doc = Document::new("dropped_wire_path");
            let mut net = HarnessNetlist::default();
            for r in ["J_A", "J_B"] {
                net.connectors.insert(r.into(), LogicalConnector { refdes: r.into(), meta: ConnectorMeta { pincount: 3, ..Default::default() } });
            }
            net.cables.insert("W_LOOP".into(), make_cable("W_LOOP", "RD"));
            net.cables.insert("W_OK".into(), make_cable("W_OK", "BK"));
            net.connections.push(NetConnection { from_refdes: "J_A".into(), from_pin: 1, cable_id: "W_LOOP".into(), wire_index: 1, to_refdes: "J_A".into(), to_pin: 2 });
            net.connections.push(NetConnection { from_refdes: "J_A".into(), from_pin: 3, cable_id: "W_OK".into(), wire_index: 1, to_refdes: "J_B".into(), to_pin: 1 });
            doc.harness_netlist = net;
            add_pair_ports(&mut doc);
            add_route(&mut doc, "H_DROP");
            let st = eval_doc(&doc);
            let route = st.harness_routes.values().next().expect("route");
            assert!(route.failed_wires.contains_key("W_LOOP:1"), "expected W_LOOP:1 in failed_wires: {:?}", route.failed_wires);
            assert!(!route.failed_wires.contains_key("W_OK:1"), "W_OK:1 should succeed: {:?}", route.failed_wires);
            assert!(st.bodies.iter().any(|b| b.name == "H_DROP:wire_W_OK_1"));
            assert!(!st.bodies.iter().any(|b| b.name == "H_DROP:wire_W_LOOP_1"));
        }

        // 2. Sanitized-ID collision: W.A:1 and W_A:1 both sanitize to W_A_1.
        {
            let mut doc = Document::new("sanitized_wire_collision");
            let mut net = HarnessNetlist::default();
            for r in ["J_A", "J_B"] {
                net.connectors.insert(r.into(), LogicalConnector { refdes: r.into(), meta: ConnectorMeta { pincount: 2, ..Default::default() } });
            }
            net.cables.insert("W.A".into(), make_cable("W.A", "RD"));
            net.cables.insert("W_A".into(), make_cable("W_A", "BK"));
            net.connections.push(NetConnection { from_refdes: "J_A".into(), from_pin: 1, cable_id: "W.A".into(), wire_index: 1, to_refdes: "J_B".into(), to_pin: 1 });
            net.connections.push(NetConnection { from_refdes: "J_A".into(), from_pin: 2, cable_id: "W_A".into(), wire_index: 1, to_refdes: "J_B".into(), to_pin: 2 });
            doc.harness_netlist = net;
            add_pair_ports(&mut doc);
            add_route(&mut doc, "H_COLLIDE");
            let st = eval_doc(&doc);
            let route = st.harness_routes.values().next().expect("route");
            assert!(route.failed_wires.contains_key("W.A:1"), "expected W.A:1 collision failure: {:?}", route.failed_wires);
            assert!(route.failed_wires.contains_key("W_A:1"), "expected W_A:1 collision failure: {:?}", route.failed_wires);
            assert!(!st.bodies.iter().any(|b| b.name == "H_COLLIDE:wire_W_A_1"), "ambiguous collided wire body must not be emitted");
        }
    }
}
