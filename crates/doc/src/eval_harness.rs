//! Parametric timeline evaluation for `FeatureKind::HarnessPort`, `FeatureKind::HarnessClip`,
//! and `FeatureKind::HarnessRoute`.
//!
//! Resolves persistent `GeoRef` anchors and occurrence transforms (`Mat`) so moving a bracket
//! parameter or driving an assembly joint automatically updates port frames, clip frames, 3D
//! Bézier centerlines, swept B-Rep solids, and exact arc lengths.

use std::collections::BTreeMap;

use solidcraft_feature_harness::bundle_od::BundleWire;
use solidcraft_feature_harness::netlist::assign_wires_to_segments;
use solidcraft_feature_harness::spline_graph::{
    CenterlinePiece, ResolvedNode, ResolvedNodeKind, SegmentClipPass, SegmentInput, evaluate_harness_segments, project_point_onto_line,
    project_point_onto_plane, radial_dir, unit_dir, unit_dir_or,
};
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

/// Build a rectangular `Region2` centered at `(0, 0)` of width `w` and height `h`.
fn rect_region(w: f64, h: f64) -> Region2 {
    let hw = (w * 0.5).max(0.5);
    let hh = (h * 0.5).max(0.5);
    let p0 = Vec2::new(-hw, -hh);
    let p1 = Vec2::new(hw, -hh);
    let p2 = Vec2::new(hw, hh);
    let p3 = Vec2::new(-hw, hh);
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
                let (pos, exit_dir) = if !occurrence_path.is_empty() && *occurrence_path != port.occurrence_path {
                    // Re-apply explicit occurrence override relative to port's own occurrence.
                    let m = path_world_transform(doc, occurrence_path, port.component);
                    let p0 = if port.occurrence_path.is_empty() && port.component == 0 {
                        port.world_origin
                    } else {
                        let base = path_world_transform(doc, &port.occurrence_path, port.component);
                        crate::mat_inverse(&base).map_or(port.world_origin, |inv| apply_point(&inv, port.world_origin))
                    };
                    let d0 = if port.occurrence_path.is_empty() && port.component == 0 {
                        port.world_exit_dir
                    } else {
                        let base = path_world_transform(doc, &port.occurrence_path, port.component);
                        crate::mat_inverse(&base).and_then(|inv| unit_dir(apply_vector(&inv, port.world_exit_dir))).unwrap_or(port.world_exit_dir)
                    };
                    (apply_point(&m, p0), unit_dir_or(apply_vector(&m, d0), port.world_exit_dir))
                } else {
                    (port.world_origin, port.world_exit_dir)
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
    let evaluated_segments = evaluate_harness_segments(&seg_inputs, &resolved_nodes).map_err(|e| DocError::Invalid(e.to_string()))?;

    // 5. Sweep each segment into a real 3D B-Rep solid using `kernel::sweep_point_path_with`.
    let mut created_bodies = Vec::new();
    let mut segment_bodies = Vec::new();
    let mut hardware_bodies = Vec::new();
    let mut contact_zones: Vec<(Vec3, f64)> = Vec::new();
    let mut branch_max_radius: BTreeMap<String, f64> = BTreeMap::new();
    let mut port_max_radius: BTreeMap<String, f64> = BTreeMap::new();
    let mut clip_collar_specs: BTreeMap<String, (Vec3, Vec3, f64, f64)> = BTreeMap::new();

    for (seg, seg_in) in evaluated_segments.iter().zip(seg_inputs.iter()) {
        let radius = (seg.sizing.bundle_od_mm * 0.5).max(0.5);
        for nid in [&seg.from_node, &seg.to_node] {
            if let Some(n) = resolved_nodes.get(nid) {
                match &n.kind {
                    ResolvedNodeKind::Branch { .. } => {
                        branch_max_radius.entry(nid.clone()).and_modify(|r| *r = r.max(radius)).or_insert(radius);
                    }
                    ResolvedNodeKind::Port { .. } => {
                        port_max_radius.entry(nid.clone()).and_modify(|r| *r = r.max(radius)).or_insert(radius);
                    }
                    _ => {}
                }
            }
        }
        for cp in &seg_in.clips {
            let axis = cp.axis.unwrap_or(seg.start_tangent);
            let len = cp.pass_length_mm.clamp(7.0, 14.0);
            clip_collar_specs.entry(cp.tag.clone()).and_modify(|entry| entry.2 = entry.2.max(radius)).or_insert((cp.position, axis, radius, len));
            contact_zones.push((cp.position, len * 0.5 + radius + 3.5));
        }

        let start = seg.start_point().ok_or_else(|| DocError::Invalid(format!("segment `{}` has no start point", seg.id)))?;
        let plane =
            Plane::from_normal(start, seg.start_tangent).ok_or_else(|| DocError::Invalid(format!("segment `{}` has invalid start plane", seg.id)))?;
        let point_path = centerline_to_point_path(&seg.pieces)?;
        // When a segment has a cusp or violates the geometric self-intersection floor
        // (`R_min <= 1.05 * r`), skip emitting a self-intersecting B-Rep tube so SMLib's
        // post-feature validator never aborts the route — `EvaluatedHarnessRoute` is still
        // recorded cleanly so `harness.check` reports the exact 3D bend violation coordinates!
        let swept_opt = if seg.bend_cert.has_cusp || seg.bend_cert.min_radius_mm <= radius * 1.05 {
            None
        } else {
            kernel::sweep_point_path_with(&plane, &circle_region(radius), &point_path, &SweepControl::default()).ok()
        };
        let body_name = format!("{}:{}", spec.name, seg.id);
        st.bodies.retain(|b| b.name != body_name);
        if let Some(swept) = swept_opt {
            let mut mb = ModelBody::new(body_name.clone(), swept, f.id);
            mb.component = f.component;
            st.bodies.push(mb);
            created_bodies.push(body_name.clone());
            segment_bodies.push(body_name);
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

    // Emit realistic 3D connector housing silhouettes (rectangular Molex/JST plug, ring lug, barrel plug,
    // or strain-relief collar) at every routed Port node and register each port's localized contact zone.
    for (nid, max_r) in port_max_radius {
        if let Some(node) = resolved_nodes.get(&nid)
            && let ResolvedNodeKind::Port { refdes, exit_dir, stub_length_mm, .. } = &node.kind
        {
            contact_zones.push((node.position, stub_length_mm.max(6.0) + max_r + 3.0));
            let meta = st
                .harness_ports
                .values()
                .find(|p| p.refdes == *refdes)
                .map(|p| p.meta.clone())
                .or_else(|| doc.harness_netlist.connectors.get(refdes).map(|c| c.meta.clone()))
                .unwrap_or_default();
            let low = format!("{} {}", meta.connector_type, meta.mpn).to_ascii_lowercase();
            let is_ring = low.contains("ring") || low.contains("stud") || low.contains("lug");
            let is_barrel = low.contains("barrel") || low.contains("5.5") || low.contains("circular") || low.contains("m12");
            let is_rect = !is_ring && !is_barrel && (meta.pincount >= 2 || low.contains("molex") || low.contains("jst") || low.contains("mini-fit"));

            let solid_opt = if let Some(plane) = Plane::from_normal(node.position, *exit_dir) {
                if is_rect {
                    let pins = meta.pincount.max(2);
                    let (cols, rows) = if pins >= 6 { (pins.div_ceil(2), 2) } else { (pins, 1) };
                    let pitch = if low.contains("jst") || low.contains("ph") { 2.2 } else { 4.2 };
                    let w = (f64::from(cols) * pitch + 2.6).clamp(max_r * 2.1, 34.0);
                    let h = (f64::from(rows) * pitch + 2.4).clamp(max_r * 1.9, 14.0);
                    let depth = (stub_length_mm * 0.55).clamp(6.0, 11.0);
                    kernel::extrude(&plane, &[rect_region(w, h)], -depth * 0.45, depth * 0.55).ok().and_then(|mut v| v.pop())
                } else if is_barrel {
                    let len = (stub_length_mm * 0.75).clamp(8.0, 15.0);
                    kernel::extrude(&plane, &[circle_region((max_r + 2.0).clamp(4.5, 6.5))], -2.0, len).ok().and_then(|mut v| v.pop())
                } else if is_ring {
                    let w = (max_r * 2.4).clamp(7.0, 12.0);
                    let h = (max_r * 1.4).clamp(3.0, 5.0);
                    kernel::extrude(&plane, &[rect_region(w, h)], -4.0, 4.0).ok().and_then(|mut v| v.pop())
                } else {
                    let boot_len = (stub_length_mm * 0.48).clamp(4.5, 10.0);
                    kernel::extrude(&plane, &[annulus_region(max_r + 2.2, max_r + 0.1)], 0.2, boot_len).ok().and_then(|mut v| v.pop())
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

    // Add smooth transition boot spheres at Y/T Branch nodes so multi-diameter splits look clean.
    for (nid, max_r) in branch_max_radius {
        if let Some(node) = resolved_nodes.get(&nid) {
            let boot_r = max_r * 1.15;
            if let Ok(sphere) = kernel::sphere(node.position, boot_r) {
                let body_name = format!("{}:boot_{nid}", spec.name);
                let mut mb = ModelBody::new(body_name.clone(), sphere, f.id);
                mb.component = f.component;
                st.bodies.retain(|b| b.name != body_name);
                st.bodies.push(mb);
                created_bodies.push(body_name.clone());
                hardware_bodies.push(body_name);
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
            bodies: created_bodies,
            segment_bodies,
            hardware_bodies,
            contact_zones,
            anchor_bodies,
        },
    );
    Ok(())
}
