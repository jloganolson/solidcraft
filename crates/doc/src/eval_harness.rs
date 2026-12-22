//! Parametric timeline evaluation for `FeatureKind::HarnessPort`, `FeatureKind::HarnessClip`,
//! and `FeatureKind::HarnessRoute`.
//!
//! Resolves persistent `GeoRef` anchors and occurrence transforms (`Mat`) so moving a bracket
//! parameter or driving an assembly joint automatically updates port frames, clip frames, 3D
//! Bézier centerlines, swept B-Rep solids, and exact arc lengths.

use std::collections::BTreeMap;

use solidcraft_feature_harness::bundle_od::BundleWire;
use solidcraft_feature_harness::connector_library::{PortExitMode, resolve_connector};
use solidcraft_feature_harness::drc::{is_ring_lug_connector, ring_lug_expected_stud_axis};
use solidcraft_feature_harness::netlist::{ConnectorMeta, assign_wires_to_segments};
use solidcraft_feature_harness::spline_graph::{
    CenterlinePiece, ResolvedNode, ResolvedNodeKind, SegmentClipPass, SegmentInput, compute_branch_tangents, evaluate_harness_segments,
    project_point_onto_line, project_point_onto_plane, radial_dir, unit_dir, unit_dir_or,
};
use solidcraft_feature_harness::wire_packing::{
    EvaluatedWire, SheathDisplayMode, WireRenderMode, iec_wire_rgb, solve_individual_wire_paths, trim_centerline_by_arc_length,
};
use solidcraft_feature_harness::wire_table::color_info;
use solidcraft_geom::{PlaneGeom, Vec3Geom};
use solidcraft_kernel::api::record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel::{self as kernel, Body, FaceSurface, PathPiece, PathSeg, PointPath, SpaceBezier, SweepControl};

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
        GeoRef::Face { at, name } => {
            if let Ok((mb, fi)) = construct::face_pick(st, anchor) {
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

    let xform = path_world_transform(doc, &spec.occurrence_path, f.component);
    let world_origin = apply_point(&xform, shifted_local);
    let world_axis = local_axis.and_then(|a| unit_dir(apply_vector(&xform, a)));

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

/// Convert `CenterlinePiece`s to a kernel `PointPath` (`PathPiece::Segs(Vec<PathSeg>)`).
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
    Ok(PointPath { pieces: vec![PathPiece::Segs(segs)] })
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
                let (pos, exit_dir, pad_normal) = if !occurrence_path.is_empty() && *occurrence_path != port.occurrence_path {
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
                    (
                        apply_point(&m, p0),
                        unit_dir_or(apply_vector(&m, d0), port.world_exit_dir),
                        pn0.and_then(|v| unit_dir(apply_vector(&m, v))),
                    )
                } else {
                    (port.world_origin, port.world_exit_dir, port.world_pad_normal)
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
        let bundle_radius = (seg.sizing.bundle_od_mm * 0.5).max(0.5);
        let eff_radius = if run_individual {
            segment_packings
                .get(&seg.id)
                .filter(|pk| !pk.slots.is_empty() && pk.enclosing_radius_mm > 0.25)
                .map_or(bundle_radius, |pk| {
                    let wall = seg.covering.as_ref().map_or(0.15, |c| c.effective_wall_mm().clamp(0.45, 2.0) + 0.15);
                    (pk.enclosing_radius_mm + wall).max(0.5)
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
                    _ => {}
                }
            }
        }
        for cp in &seg_in.clips {
            let axis = cp.axis.unwrap_or(seg.start_tangent);
            let len = cp.pass_length_mm.clamp(7.0, 14.0);
            clip_collar_specs.entry(cp.tag.clone()).and_modify(|entry| entry.2 = entry.2.max(eff_radius)).or_insert((cp.position, axis, eff_radius, len));
            contact_zones.push((cp.position, len * 0.5 + eff_radius + 3.5));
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
                kernel::sweep_point_path_with(&plane, &circle_region(bundle_radius), &point_path, &SweepControl::default()).ok()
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

    // 5b. In `Individual` mode: sweep EVERY SINGLE PHYSICAL WIRE at exact wire OD + IEC insulation color,
    //     plus separate smooth hollow peelable/translucent sheathing over covered trunk spans!
    if run_individual {
        for wire in &evaluated_wires {
            let wire_r = (wire.od_mm * 0.5).max(0.25);
            // Skip sweeping severely kinked / near-self-intersecting wires (`R_min <= 2.2 * wire_r`)
            // so SMLib's strict control-net check never aborts route creation — `EvaluatedWire` still
            // records the exact `BendViolation` coordinates for `harness.check`!
            if wire.bend_cert.has_cusp || wire.bend_cert.min_radius_mm <= wire_r * 2.2 {
                continue;
            }
            let Some((start_pt, start_tan)) = wire.start_point_and_tangent() else { continue };
            let Some(plane) = Plane::from_normal(start_pt, start_tan) else { continue };
            let Ok(point_path) = centerline_to_point_path(&wire.pieces) else { continue };
            if let Ok(swept) = kernel::sweep_point_path_with(&plane, &circle_region(wire_r), &point_path, &SweepControl::default()) {
                let body_name = format!("{}:wire_{}", spec.name, wire.sanitized_id());
                let mut mb = ModelBody::new(body_name.clone(), swept.with_color(Some(iec_wire_rgb(&wire.color))), f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(body_name.clone());
                segment_bodies.push(body_name);
            }
        }

        if sheath_mode != SheathDisplayMode::Hidden {
            // Count how many covered segments meet at each node so adjacent covered trunk spans
            // join 100% flush with zero bare gap in `Solid`/`Translucent` modes.
            let mut covered_node_radii: BTreeMap<String, Vec<(f64, Vec3, [f32; 3])>> = BTreeMap::new();
            // Pre-sample swept individual wire centerlines so every hollow PET sheath inner radius
            // encloses 100% of actual swept wire splines (including curved/helical deviations) with
            // zero visual wire-through-sleeve clipping.
            let eval_piece = |piece: &CenterlinePiece, t: f64| -> Vec3 {
                match piece {
                    CenterlinePiece::Line { a, b } => Vec3::new(
                        a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        a[2] + (b[2] - a[2]) * t,
                    ),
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

            let actual_seg_wire_radius = |seg: &crate::harness::EvaluatedSegment, pk: &crate::harness::PackedCrossSection| -> f64 {
                let mut r_req = pk.enclosing_radius_mm.max(0.6) + 0.95;
                let mut seg_pts = Vec::new();
                for piece in &seg.pieces {
                    for k in 0..=8 {
                        seg_pts.push(eval_piece(piece, f64::from(k) / 8.0));
                    }
                }
                if seg_pts.len() < 2 {
                    return r_req;
                }
                // Check each wire packed inside this segment: at interior samples along this segment
                // (away from breakout/port flare ends), ensure sheath r_inner clears the actual swept wire!
                let n_seg = seg_pts.len();
                for slot in &pk.slots {
                    let Some((wr, wpts)) = wire_samples.get(&slot.wire_id) else { continue };
                    if wpts.is_empty() {
                        continue;
                    }
                    let lo = (n_seg / 6).max(1);
                    let hi = n_seg.saturating_sub(lo).max(lo + 1).min(n_seg);
                    for &sp in &seg_pts[lo..hi] {
                        let mut d_min = f64::INFINITY;
                        for &wp in wpts {
                            let d = sp.distance(wp);
                            if d < d_min {
                                d_min = d;
                            }
                        }
                        // Only count points where this wire is actually inside this segment corridor (< 14 mm).
                        if d_min < 14.0 {
                            r_req = r_req.max(d_min + *wr + 0.45);
                        }
                    }
                }
                r_req
            };

            for seg in &evaluated_segments {
                let Some(cov) = seg.covering.as_ref() else { continue };
                let Some(pk) = segment_packings.get(&seg.id) else { continue };
                if pk.slots.is_empty() || seg.arc_length_mm < 4.0 {
                    continue;
                }
                let r_outer = actual_seg_wire_radius(seg, pk) + cov.effective_wall_mm().clamp(0.65, 2.0);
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
                let Some(pk) = segment_packings.get(&seg.id) else { continue };
                if pk.slots.is_empty() || seg.arc_length_mm < 4.0 {
                    continue;
                }
                let wall_t = cov.effective_wall_mm().clamp(0.65, 2.0);
                let r_inner = actual_seg_wire_radius(seg, pk);
                let r_outer = r_inner + wall_t;
                if seg.bend_cert.has_cusp || seg.bend_cert.min_radius_mm <= r_outer * 1.05 {
                    continue;
                }

                let single_jacket_cable = pk.slots.len() == 1;
                let end_trim = |nid: &str| -> f64 {
                    match resolved_nodes.get(nid).map(|n| &n.kind) {
                        Some(ResolvedNodeKind::Port { stub_length_mm, .. }) => match sheath_mode {
                            SheathDisplayMode::Peeled => eff_peel_mm.min(seg.arc_length_mm * 0.42),
                            _ if single_jacket_cable => (stub_length_mm - 1.5).clamp(2.0, 9.5).min(seg.arc_length_mm * 0.25),
                            _ => (stub_length_mm + 8.0).min(seg.arc_length_mm * 0.30),
                        },
                        Some(ResolvedNodeKind::Branch { .. }) => match sheath_mode {
                            SheathDisplayMode::Peeled => (eff_peel_mm * 0.40).min(seg.arc_length_mm * 0.30),
                            _ => 0.0,
                        },
                        _ => match sheath_mode {
                            SheathDisplayMode::Peeled => (eff_peel_mm * 0.35).min(seg.arc_length_mm * 0.30),
                            _ => 0.0,
                        },
                    }
                };
                let trim_start = end_trim(&seg.from_node);
                let trim_end = end_trim(&seg.to_node);
                let mut sheath_pieces = trim_centerline_by_arc_length(&seg.pieces, trim_start, trim_end);
                if sheath_pieces.is_empty() {
                    continue;
                }
                // In `Solid`/`Translucent` mode, slightly overlap covered-to-covered trunk joints
                // (`+1.2 mm` along endpoint tangent) so angled/stepped sleeves never leave a bare gap.
                if sheath_mode != SheathDisplayMode::Peeled {
                    if trim_start <= 1e-4
                        && covered_node_radii.get(&seg.from_node).is_some_and(|v| v.len() >= 2)
                        && let Some((s_pt, s_tan)) = sheath_pieces.first().and_then(CenterlinePiece::start_point_and_tangent)
                    {
                        let p_ext = s_pt - s_tan * 1.2;
                        sheath_pieces.insert(0, CenterlinePiece::Line { a: [p_ext.x, p_ext.y, p_ext.z], b: [s_pt.x, s_pt.y, s_pt.z] });
                    }
                    if trim_end <= 1e-4
                        && covered_node_radii.get(&seg.to_node).is_some_and(|v| v.len() >= 2)
                        && let Some((e_pt, e_tan)) = sheath_pieces.last().and_then(CenterlinePiece::end_point_and_tangent)
                    {
                        let p_ext = e_pt + e_tan * 1.2;
                        sheath_pieces.push(CenterlinePiece::Line { a: [e_pt.x, e_pt.y, e_pt.z], b: [p_ext.x, p_ext.y, p_ext.z] });
                    }
                }
                let Some((s_pt, s_tan)) = sheath_pieces.first().and_then(CenterlinePiece::start_point_and_tangent) else {
                    continue;
                };
                let Some(plane) = Plane::from_normal(s_pt, s_tan) else { continue };
                let Ok(sheath_path) = centerline_to_point_path(&sheath_pieces) else { continue };
                if let Ok(swept) = kernel::sweep_point_path_with(&plane, &annulus_region(r_outer, r_inner), &sheath_path, &SweepControl::default()) {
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

                    // Add slim heat-shrink termination cuffs right at the cut edges when peeled back.
                    if sheath_mode == SheathDisplayMode::Peeled {
                        if trim_start > 1.0
                            && let Ok(mut v) = kernel::extrude(&plane, &[annulus_region(r_outer + 0.28, r_inner - 0.05)], 0.0, 5.0)
                            && let Some(cuff) = v.pop()
                        {
                            let cname = format!("{}:sheath_cuff_{}_a", spec.name, seg.id);
                            let mut mb = ModelBody::new(cname.clone(), cuff.with_color(Some([0.10, 0.11, 0.13])), f.id);
                            mb.component = f.component;
                            st.bodies.push(mb);
                            created_bodies.push(cname.clone());
                            hardware_bodies.push(cname);
                        }
                        if trim_end > 1.0
                            && let Some((e_pt, e_tan)) = sheath_pieces.last().and_then(CenterlinePiece::end_point_and_tangent)
                            && let Some(e_plane) = Plane::from_normal(e_pt, e_tan)
                            && let Ok(mut v) = kernel::extrude(&e_plane, &[annulus_region(r_outer + 0.28, r_inner - 0.05)], -5.0, 0.0)
                            && let Some(cuff) = v.pop()
                        {
                            let cname = format!("{}:sheath_cuff_{}_b", spec.name, seg.id);
                            let mut mb = ModelBody::new(cname.clone(), cuff.with_color(Some([0.10, 0.11, 0.13])), f.id);
                            mb.component = f.component;
                            st.bodies.push(mb);
                            created_bodies.push(cname.clone());
                            hardware_bodies.push(cname);
                        }
                    }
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
    let frame_refs: Vec<(String, Body)> = st
        .bodies
        .iter()
        .filter(|mb| !existing_harness_names.contains(&mb.name) && !mb.name.starts_with(&format!("{}:", spec.name)) && !mb.body.is_mesh())
        .map(|mb| (mb.name.clone(), mb.body.clone()))
        .collect();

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
            && let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, connector_id, pad_normal, .. } = &node.kind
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
            let is_barrel = !is_ring && !is_usb && (low.contains("barrel") || low.contains("5.5") || low.contains("circular") || low.contains("m12"));
            let is_rect = !is_ring
                && !is_usb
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

            let raw_stub = port_raw_stub_mm.get(refdes).copied().unwrap_or(*stub_length_mm);
            let h_rgb = port_housing_rgb(connector_id.as_deref(), &meta);
            let solid_opt = if let Some(plane) = Plane::from_normal(node.position, *exit_dir) {
                if is_usb {
                    // Realistic rectangular overmolded USB-C / USB-A plug + tapered strain-relief boot + metallic shell tip.
                    let is_usba = low.contains("usb_a") || low.contains("usb-a") || low.contains("usb3");
                    let (bw, bh, shell_w, shell_h) = if is_usba { (14.6, 7.4, 12.0, 4.5) } else { (11.4, 6.2, 8.4, 2.8) };
                    let overmold_len = (raw_stub.max(7.5)).min(8.5);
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
                    let pitch = if low.contains("jst") || low.contains("ph") { 2.2 } else { 4.2 };
                    let w = (f64::from(cols) * pitch + 2.6).clamp(max_r * 2.1, 34.0);
                    let h = (f64::from(rows) * pitch + 2.4).clamp(max_r * 1.9, 14.0);
                    let depth = (raw_stub * 0.55).clamp(6.0, 11.0).min((*stub_length_mm - 0.5).max(3.0) / 0.55);
                    kernel::extrude(&plane, &[rect_region(w, h)], -depth * 0.45, depth * 0.55)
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

    // Emit visible 3D P-clamp collars + flush mounting tabs anchored to real frame faces at every Clip station.
    for (tag, (pos, axis, max_r, len)) in clip_collar_specs {
        if let Some(plane) = Plane::from_normal(pos, axis)
            && let Ok(mut bodies) = kernel::extrude(&plane, &[annulus_region(max_r + 2.5, max_r + 0.15)], -len * 0.5, len * 0.5)
            && let Some(collar) = bodies.pop()
        {
            let body_name = format!("{}:clip_{tag}", spec.name);
            st.bodies.retain(|b| b.name != body_name);
            let mut mb = ModelBody::new(body_name.clone(), collar, f.id);
            mb.component = f.component;
            st.bodies.push(mb);
            created_bodies.push(body_name.clone());
            hardware_bodies.push(body_name);
        }

        // If a real frame planar face sits within flush P-clamp reach, emit the bolted mounting tang right on that face!
        let reach = max_r + 12.0;
        let mut nearest_plane: Option<(Vec3, Vec3, f64, usize)> = None;
        for (idx, (_, fb)) in frame_refs.iter().enumerate() {
            let cap = nearest_plane.map_or(reach, |np| np.2);
            if let Some((d, fi)) = fb.face_and_dist_at(pos, cap)
                && let Some(FaceSurface::Plane { point, normal, .. }) = kernel::face_surface(fb, fi)
            {
                let mut n = unit_dir_or(Vec3::from(normal), Vec3::Z);
                let sp = project_point_onto_plane(pos, point, n);
                if (pos - sp).dot(n) < 0.0 {
                    n = n * -1.0;
                }
                nearest_plane = Some((sp, n, d, idx));
            }
        }
        if let Some((sp, n, _d, fb_idx)) = nearest_plane
            && let Some(axis_u) = unit_dir(axis)
            && n.dot(axis_u).abs() < 0.85
            && let Some(side_u) = unit_dir(n.cross(axis_u))
        {
            let fb = &frame_refs[fb_idx].1;
            let bolt_off = (max_r + 4.5).clamp(7.0, 12.0);
            let chosen_side = [side_u, side_u * -1.0]
                .into_iter()
                .find(|&s| {
                    let q = sp + s * bolt_off;
                    fb.contains(q - n * 0.4) || fb.contains(q + n * 0.4)
                })
                .unwrap_or(side_u);
            let tab_ctr = sp + chosen_side * (bolt_off * 0.55);
            let tab_y = unit_dir_or(n.cross(chosen_side), axis_u);
            let tab_plane = Plane { origin: tab_ctr, x: chosen_side, y: tab_y };
            if let Ok(mut bodies) = kernel::extrude(&tab_plane, &[rect_region(bolt_off + 7.0, len.clamp(8.0, 12.0))], 0.0, 2.4)
                && let Some(tab) = bodies.pop()
            {
                let tab_name = format!("{}:clip_tab_{tag}", spec.name);
                st.bodies.retain(|b| b.name != tab_name);
                let mut mb = ModelBody::new(tab_name.clone(), tab, f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(tab_name.clone());
                hardware_bodies.push(tab_name);
            }
            let bolt_ctr = sp + chosen_side * bolt_off + n * 2.4;
            let bolt_plane = Plane { origin: bolt_ctr, x: chosen_side, y: tab_y };
            if let Ok(mut bodies) = kernel::extrude(&bolt_plane, &[circle_region(3.4)], 0.0, 3.2)
                && let Some(bolt) = bodies.pop()
            {
                let bolt_name = format!("{}:clip_bolt_{tag}", spec.name);
                st.bodies.retain(|b| b.name != bolt_name);
                let mut mb = ModelBody::new(bolt_name.clone(), bolt, f.id);
                mb.component = f.component;
                st.bodies.push(mb);
                created_bodies.push(bolt_name.clone());
                hardware_bodies.push(bolt_name);
            }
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
            hardware_bodies,
            contact_zones,
            anchor_bodies,
        },
    );
    Ok(())
}
