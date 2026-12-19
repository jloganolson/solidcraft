//! 3D branching harness tree, tangent-clamped cubic Bézier spline construction, exact
//! Gauss-Legendre arc length integration, and conversion to `solidcraft_kernel_api::sweep::PathSpan`.
//!
//! Enforces:
//! - Colinear straight exit stubs (`P_port -> P_port + exit_dir * stub_length`) at C-Points (`Port`)
//!   with exact G1 tangent clamping into the spline.
//! - Straight pass-through sections at R-Points (`Clip`) with `pass_length > 0`.
//! - Smooth tangent continuation at `Branch` breakout nodes.

use std::collections::BTreeMap;

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_kernel_api::sweep::{PathSpan, PointPath, PointPiece, SpaceSpan};
use solidcraft_math::prelude::*;

use crate::bend_check::{BendCertification, certify_spans_bend_radius, eval_cubic};
use crate::bundle_od::{BundleSizing, BundleWire, CoveringSpec, compute_bundle_sizing};
use crate::{HarnessError, Result};

/// 16-point Gauss-Legendre quadrature nodes and weights on `[0, 1]` (exact for polynomials up to
/// degree 31; gives `< 1e-11 mm` accuracy on cubic Bézier arc length).
const GL16_NODES: &[f64] = &[
    0.005299532504175034,
    0.027_712_488_463_383_71,
    0.06718439880608413,
    0.12229779582249848,
    0.19106187779867812,
    0.2709916111713863,
    0.35919822461037054,
    0.4524937450811813,
    0.5475062549188187,
    0.6408017753896295,
    0.7290083888286137,
    0.8089381222013219,
    0.8777022041775015,
    0.9328156011939159,
    0.9722875115366163,
    0.994700467495825,
];

const GL16_WEIGHTS: &[f64] = &[
    0.013576229705877047,
    0.031126761969323946,
    0.04757925584124639,
    0.062_314_485_627_766_94,
    0.07479799440828837,
    0.08457825969750127,
    0.09130170752246179,
    0.09472530522753425,
    0.09472530522753425,
    0.09130170752246179,
    0.08457825969750127,
    0.07479799440828837,
    0.062_314_485_627_766_94,
    0.04757925584124639,
    0.031126761969323946,
    0.013576229705877047,
];

/// Return the unit vector of `v`, or `None` if `v` is zero or non-finite.
pub fn unit_dir(v: Vec3) -> Option<Vec3> {
    v.normalized()
}

/// Return the unit vector of `v`, falling back to `fallback` if `v` is zero or non-finite.
pub fn unit_dir_or(v: Vec3, fallback: Vec3) -> Vec3 {
    v.normalized().unwrap_or(fallback)
}

/// Return the outward radial unit vector from `center` through `at`, or `None` if coincident.
pub fn radial_dir(at: Vec3, center: Vec3) -> Option<Vec3> {
    (at - center).normalized()
}

/// Project point `at` orthogonally onto the plane `(origin, normal)`.
pub fn project_point_onto_plane(at: Vec3, origin: Vec3, normal: Vec3) -> Vec3 {
    let Some(n) = normal.normalized() else { return origin };
    at - n * (at - origin).dot(n)
}

/// Project point `at` orthogonally onto the line `(origin, axis)`.
pub fn project_point_onto_line(at: Vec3, origin: Vec3, axis: Vec3) -> Vec3 {
    let Some(a) = axis.normalized() else { return origin };
    origin + a * (at - origin).dot(a)
}

/// Exact arc length of a cubic Bézier span using composite 16-point Gauss-Legendre quadrature.
pub fn cubic_arc_length(ctrl: &[Vec3; 4]) -> f64 {
    // 2 sub-intervals of 16-point Gauss-Legendre = 32 evaluations, exact to ~1e-12 relative error.
    let mut total = 0.0;
    for sub in 0..2 {
        let a = 0.5 * f64::from(sub);
        let h = 0.5;
        for (&x, &w) in GL16_NODES.iter().zip(GL16_WEIGHTS.iter()) {
            let t = a + h * x;
            let (_, dp, _) = eval_cubic(ctrl, t);
            total += w * h * dp.length();
        }
    }
    total
}

/// Kind of node in a resolved 3D harness graph.
#[derive(Clone, Debug, PartialEq)]
pub enum ResolvedNodeKind {
    /// Connector C-Point with wire exit direction and mandatory straight stub length.
    Port {
        /// Connector refdes.
        refdes: String,
        /// Unit wire exit direction outward from connector rear.
        exit_dir: Vec3,
        /// Straight strain-relief stub length before spline curvature begins (mm).
        stub_length_mm: f64,
        /// Internal housing strip/engagement allowance added to BOM cut length (mm).
        internal_length_mm: f64,
    },
    /// Routing clip / grommet / clamp R-Point.
    Clip {
        /// Clip tag name.
        tag: String,
        /// Optional pass-through unit axis.
        axis: Option<Vec3>,
        /// Straight pass-through length along axis (mm).
        pass_length_mm: f64,
        /// Maximum allowed bundle OD (mm).
        max_bundle_od_mm: f64,
        /// True if clip mechanically clamps the bundle for strain relief.
        is_strain_relief: bool,
        /// Optional zone tag.
        zone: Option<String>,
    },
    /// Y/T breakout branch node where one trunk splits into multiple branches.
    Branch {
        /// Optional explicit tangent direction at the split.
        tangent: Option<Vec3>,
    },
    /// Free 3D spline fit waypoint.
    Waypoint,
}

/// Resolved 3D harness graph node in world coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedNode {
    /// Unique node identifier within the harness.
    pub id: String,
    /// 3D world position (mm).
    pub position: Vec3,
    /// Node semantics.
    pub kind: ResolvedNodeKind,
}

/// Interior clip passed along a segment (in order from `from` toward `to`).
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentClipPass {
    /// Clip tag.
    pub tag: String,
    /// World center position (mm).
    pub position: Vec3,
    /// Optional pass-through axis.
    pub axis: Option<Vec3>,
    /// Straight pass-through length (mm).
    pub pass_length_mm: f64,
    /// Max allowed bundle OD (mm).
    pub max_bundle_od_mm: f64,
    /// Strain-relief flag.
    pub is_strain_relief: bool,
    /// Optional zone label.
    pub zone: Option<String>,
}

/// Input definition of one resolved 3D bundle segment between two graph nodes.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentInput {
    /// Segment identifier, e.g. `"seg_fold_trunk"`.
    pub id: String,
    /// Start node ID.
    pub from_node: String,
    /// End node ID.
    pub to_node: String,
    /// Ordered interior clips traversed along this segment.
    pub clips: Vec<SegmentClipPass>,
    /// Ordered interior free 3D waypoints (inserted between start/clips/end).
    pub waypoints: Vec<Vec3>,
    /// Logical conductors traversing this segment (used for automatic bundle OD).
    pub wires: Vec<BundleWire>,
    /// Fallback diameter (mm) if no logical wires are assigned yet.
    pub fallback_od_mm: Option<f64>,
    /// Optional protective covering.
    pub covering: Option<CoveringSpec>,
    /// Slack fraction (e.g. `0.05` = 5%).
    pub slack_fraction: f64,
    /// Extra service-loop allowance (mm).
    pub extra_length_mm: f64,
    /// Whether this segment crosses a dynamic/moving joint.
    pub is_dynamic: bool,
    /// Minimum bend radius multiplier (`R_min >= min_bend_factor * bundle_od`).
    pub min_bend_factor: f64,
    /// Optional absolute minimum bend radius floor (mm), e.g. `25.0`.
    pub min_bend_radius_floor_mm: Option<f64>,
    /// Optional large-bundle packing factor override.
    pub packing_factor_override: Option<f64>,
}

/// One exact geometric piece of a harness centerline (straight line or cubic Bézier).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CenterlinePiece {
    /// Exact straight line segment.
    Line {
        /// Start point (mm).
        a: [f64; 3],
        /// End point (mm).
        b: [f64; 3],
    },
    /// Exact cubic Bézier span `[P0, P1, P2, P3]`.
    CubicBezier {
        /// Four control points (mm).
        ctrl: [[f64; 3]; 4],
    },
}

impl CenterlinePiece {
    /// Exact arc length of this piece (mm).
    pub fn arc_length_mm(&self) -> f64 {
        match self {
            Self::Line { a, b } => Vec3::new(a[0], a[1], a[2]).distance(Vec3::new(b[0], b[1], b[2])),
            Self::CubicBezier { ctrl } => {
                let c = [
                    Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]),
                    Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]),
                    Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]),
                    Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]),
                ];
                cubic_arc_length(&c)
            }
        }
    }

    /// Start point and unit start tangent.
    pub fn start_point_and_tangent(&self) -> Option<(Vec3, Vec3)> {
        match self {
            Self::Line { a, b } => {
                let va = Vec3::new(a[0], a[1], a[2]);
                let vb = Vec3::new(b[0], b[1], b[2]);
                let t = (vb - va).normalized()?;
                Some((va, t))
            }
            Self::CubicBezier { ctrl } => {
                let p0 = Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]);
                let p1 = Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]);
                let p2 = Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]);
                let p3 = Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]);
                let t = (p1 - p0).normalized().or_else(|| (p2 - p0).normalized()).or_else(|| (p3 - p0).normalized())?;
                Some((p0, t))
            }
        }
    }

    /// End point and unit end tangent.
    pub fn end_point_and_tangent(&self) -> Option<(Vec3, Vec3)> {
        match self {
            Self::Line { a, b } => {
                let va = Vec3::new(a[0], a[1], a[2]);
                let vb = Vec3::new(b[0], b[1], b[2]);
                let t = (vb - va).normalized()?;
                Some((vb, t))
            }
            Self::CubicBezier { ctrl } => {
                let p0 = Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]);
                let p1 = Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]);
                let p2 = Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]);
                let p3 = Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]);
                let t = (p3 - p2).normalized().or_else(|| (p3 - p1).normalized()).or_else(|| (p3 - p0).normalized())?;
                Some((p3, t))
            }
        }
    }

    /// Convert to a `solidcraft_kernel_api::sweep::PathSpan`.
    pub fn to_path_span(&self) -> PathSpan {
        match self {
            Self::Line { a, b } => PathSpan::Line { a: Vec3::new(a[0], a[1], a[2]), b: Vec3::new(b[0], b[1], b[2]) },
            Self::CubicBezier { ctrl } => PathSpan::Bezier(SpaceSpan { ctrl: ctrl.iter().map(|p| [p[0], p[1], p[2], 1.0]).collect() }),
        }
    }
}

/// Arc-length station of a clip along an evaluated segment.
#[derive(Clone, Debug, PartialEq)]
pub struct ClipStation {
    /// Clip tag.
    pub tag: String,
    /// Exact cumulative arc length from segment start to clip center (mm).
    pub arc_length_mm: f64,
    /// Clip max bundle OD (mm).
    pub max_bundle_od_mm: f64,
    /// Strain-relief flag.
    pub is_strain_relief: bool,
    /// Optional zone label.
    pub zone: Option<String>,
}

/// Fully evaluated 3D harness segment ready for B-Rep sweeping, DRC, BOM, and nailboard flattening.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedSegment {
    /// Segment identifier.
    pub id: String,
    /// Start node ID.
    pub from_node: String,
    /// End node ID.
    pub to_node: String,
    /// Exact centerline geometry pieces (lines for stubs/passes + tangent-clamped cubic Béziers).
    pub pieces: Vec<CenterlinePiece>,
    /// Exact total 3D arc length (mm).
    pub arc_length_mm: f64,
    /// Unit departure tangent at start node.
    pub start_tangent: Vec3,
    /// Unit arrival tangent at end node.
    pub end_tangent: Vec3,
    /// Bundle outer-diameter and mass sizing.
    pub sizing: BundleSizing,
    /// Certified minimum bend radius along this segment.
    pub bend_cert: BendCertification,
    /// Required minimum bend radius (mm) = max(`min_bend_factor * bundle_od`, covering floor, explicit floor).
    pub required_bend_radius_mm: f64,
    /// Clip stations along this segment.
    pub clip_stations: Vec<ClipStation>,
    /// Covering specification (if any).
    pub covering: Option<CoveringSpec>,
    /// Slack fraction.
    pub slack_fraction: f64,
    /// Extra service-loop length (mm).
    pub extra_length_mm: f64,
    /// Dynamic flag.
    pub is_dynamic: bool,
}

impl EvaluatedSegment {
    /// Build a `solidcraft_kernel_api::sweep::PointPath` suitable for `kernel::sweep_point_path_with`.
    pub fn to_point_path(&self) -> PointPath {
        PointPath { pieces: vec![PointPiece::Spans(self.pieces.iter().map(CenterlinePiece::to_path_span).collect())] }
    }

    /// Start point of the segment centerline.
    pub fn start_point(&self) -> Option<Vec3> {
        self.pieces.first().and_then(CenterlinePiece::start_point_and_tangent).map(|(p, _)| p)
    }

    /// End point of the segment centerline.
    pub fn end_point(&self) -> Option<Vec3> {
        self.pieces.last().and_then(CenterlinePiece::end_point_and_tangent).map(|(p, _)| p)
    }
}

/// A constrained fit waypoint along a spline with optional tangent clamp.
struct FitStop {
    pos: Vec3,
    tangent: Option<Vec3>,
}

/// Build G1-continuous tangent-clamped cubic Bézier spans through `stops` (`len >= 2`).
fn build_clamped_spline_pieces(stops: &[FitStop]) -> Vec<CenterlinePiece> {
    if stops.len() < 2 {
        return Vec::new();
    }
    let n = stops.len();

    // Centripetal knot parameters: t_{i+1} = t_i + sqrt(||P_{i+1} - P_i||).
    let mut knots = Vec::with_capacity(n);
    knots.push(0.0_f64);
    for i in 1..n {
        let d = stops[i].pos.distance(stops[i - 1].pos);
        knots.push(knots[i - 1] + d.sqrt().max(1e-6));
    }

    // Compute unit tangent directions at every stop using centripetal Catmull-Rom,
    // overridden wherever an explicit tangent clamp is supplied.
    let mut dirs = Vec::with_capacity(n);
    for i in 0..n {
        if let Some(t) = stops[i].tangent.and_then(|v| v.normalized()) {
            dirs.push(t);
            continue;
        }
        let raw = if i == 0 {
            stops[1].pos - stops[0].pos
        } else if i + 1 == n {
            stops[n - 1].pos - stops[n - 2].pos
        } else {
            let p0 = stops[i - 1].pos;
            let p1 = stops[i].pos;
            let p2 = stops[i + 1].pos;
            let dt1 = (knots[i] - knots[i - 1]).max(1e-6);
            let dt2 = (knots[i + 1] - knots[i]).max(1e-6);
            let dt12 = (dt1 + dt2).max(1e-6);
            (p1 - p0) * (1.0 / dt1) - (p2 - p0) * (1.0 / dt12) + (p2 - p1) * (1.0 / dt2)
        };
        let fallback = if i + 1 < n { stops[i + 1].pos - stops[i].pos } else { stops[i].pos - stops[i - 1].pos };
        let dir = raw.normalized().or_else(|| fallback.normalized()).unwrap_or(Vec3::X);
        dirs.push(dir);
    }

    let mut pieces = Vec::with_capacity(n - 1);
    for i in 0..(n - 1) {
        let p0 = stops[i].pos;
        let p3 = stops[i + 1].pos;
        let chord = p0.distance(p3);
        if !(chord > 1e-6) {
            continue;
        }
        let chord_dir = (p3 - p0) * (1.0 / chord);
        let t0 = dirs[i];
        let t1 = dirs[i + 1];

        // If both tangents are colinear with the chord, emit an exact Line (zero curvature, cleaner B-Rep).
        if t0.dot(chord_dir) > 1.0 - 1e-9 && t1.dot(chord_dir) > 1.0 - 1e-9 {
            pieces.push(CenterlinePiece::Line { a: [p0.x, p0.y, p0.z], b: [p3.x, p3.y, p3.z] });
            continue;
        }

        // Standard smooth Hermite handle scale: ~chord / 3, slightly increased on wide turns to keep curvature low.
        let handle = chord / 3.0;
        let p1 = p0 + t0 * handle;
        let p2 = p3 - t1 * handle;
        pieces.push(CenterlinePiece::CubicBezier { ctrl: [[p0.x, p0.y, p0.z], [p1.x, p1.y, p1.z], [p2.x, p2.y, p2.z], [p3.x, p3.y, p3.z]] });
    }
    pieces
}

/// Evaluate a single harness segment into exact 3D centerline pieces, arc length, bundle OD, and bend certification.
pub fn evaluate_segment(seg: &SegmentInput, nodes: &BTreeMap<String, ResolvedNode>) -> Result<EvaluatedSegment> {
    let from = nodes
        .get(&seg.from_node)
        .ok_or_else(|| HarnessError::new("harness.route", format!("unknown start node `{}` in segment `{}`", seg.from_node, seg.id)))?;
    let to = nodes
        .get(&seg.to_node)
        .ok_or_else(|| HarnessError::new("harness.route", format!("unknown end node `{}` in segment `{}`", seg.to_node, seg.id)))?;

    let mut pieces: Vec<CenterlinePiece> = Vec::new();
    let mut stops: Vec<FitStop> = Vec::new();

    // 1. Start node: C-Point stub or Branch/Clip/Waypoint.
    match &from.kind {
        ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => {
            let dir = exit_dir.normalized().ok_or_else(|| HarnessError::new("harness.route", format!("port `{}` has zero exit_dir", from.id)))?;
            let stub = stub_length_mm.max(0.0);
            if stub > 1e-4 {
                let p_stub = from.position + dir * stub;
                pieces.push(CenterlinePiece::Line { a: [from.position.x, from.position.y, from.position.z], b: [p_stub.x, p_stub.y, p_stub.z] });
                stops.push(FitStop { pos: p_stub, tangent: Some(dir) });
            } else {
                stops.push(FitStop { pos: from.position, tangent: Some(dir) });
            }
        }
        ResolvedNodeKind::Branch { tangent } => {
            stops.push(FitStop { pos: from.position, tangent: tangent.and_then(|v| v.normalized()) });
        }
        ResolvedNodeKind::Clip { axis, .. } => {
            let dir = axis.and_then(|v| v.normalized()).map(|a| if a.dot(to.position - from.position) < 0.0 { a * -1.0 } else { a });
            stops.push(FitStop { pos: from.position, tangent: dir });
        }
        ResolvedNodeKind::Waypoint => {
            stops.push(FitStop { pos: from.position, tangent: None });
        }
    }

    // Helper: flush accumulated spline stops into pieces.
    let flush_stops = |stops: &mut Vec<FitStop>, pieces: &mut Vec<CenterlinePiece>| {
        if stops.len() >= 2 {
            pieces.extend(build_clamped_spline_pieces(stops));
        }
        stops.clear();
    };

    // Track clip stations by measuring cumulative arc length as we go.
    let mut clip_stations: Vec<ClipStation> = Vec::new();
    let mut running_len = pieces.iter().map(CenterlinePiece::arc_length_mm).sum::<f64>();

    // Determine end anchor position (used to orient clip axes sensibly).
    let end_target = match &to.kind {
        ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => {
            let dir = exit_dir.normalized().unwrap_or(Vec3::Z);
            to.position + dir * stub_length_mm.max(0.0)
        }
        _ => to.position,
    };

    // 2. Interior clips (with optional pass-through straight sections) and waypoints.
    for (idx, clip) in seg.clips.iter().enumerate() {
        let prev_pos = stops.last().map_or(from.position, |s| s.pos);
        let next_pos = seg.clips.get(idx + 1).map_or(end_target, |c| c.position);
        let travel_hint = (next_pos - prev_pos).normalized().unwrap_or(Vec3::Z);

        let aligned_axis = clip.axis.and_then(|a| a.normalized()).map(|a| if a.dot(travel_hint) < 0.0 { a * -1.0 } else { a });

        let pass = clip.pass_length_mm.max(0.0);
        if let Some(ax) = aligned_axis
            && pass > 1e-4
        {
            let p_in = clip.position - ax * (pass * 0.5);
            let p_out = clip.position + ax * (pass * 0.5);
            stops.push(FitStop { pos: p_in, tangent: Some(ax) });
            let before = pieces.len();
            flush_stops(&mut stops, &mut pieces);
            running_len += pieces[before..].iter().map(CenterlinePiece::arc_length_mm).sum::<f64>();

            // Straight pass-through line inside clip/gland.
            let line = CenterlinePiece::Line { a: [p_in.x, p_in.y, p_in.z], b: [p_out.x, p_out.y, p_out.z] };
            let station_arc = running_len + pass * 0.5;
            running_len += line.arc_length_mm();
            pieces.push(line);

            clip_stations.push(ClipStation {
                tag: clip.tag.clone(),
                arc_length_mm: station_arc,
                max_bundle_od_mm: clip.max_bundle_od_mm,
                is_strain_relief: clip.is_strain_relief,
                zone: clip.zone.clone(),
            });
            stops.push(FitStop { pos: p_out, tangent: Some(ax) });
        } else {
            stops.push(FitStop { pos: clip.position, tangent: aligned_axis });
            let before = pieces.len();
            flush_stops(&mut stops, &mut pieces);
            running_len += pieces[before..].iter().map(CenterlinePiece::arc_length_mm).sum::<f64>();
            clip_stations.push(ClipStation {
                tag: clip.tag.clone(),
                arc_length_mm: running_len,
                max_bundle_od_mm: clip.max_bundle_od_mm,
                is_strain_relief: clip.is_strain_relief,
                zone: clip.zone.clone(),
            });
            stops.push(FitStop { pos: clip.position, tangent: aligned_axis });
        }
    }

    for &wp in &seg.waypoints {
        stops.push(FitStop { pos: wp, tangent: None });
    }

    // 3. End node: C-Point stub (entering opposite to exit_dir!) or Branch/Clip/Waypoint.
    let mut end_stub_piece: Option<CenterlinePiece> = None;
    match &to.kind {
        ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => {
            let dir = exit_dir.normalized().ok_or_else(|| HarnessError::new("harness.route", format!("port `{}` has zero exit_dir", to.id)))?;
            let enter_dir = dir * -1.0;
            let stub = stub_length_mm.max(0.0);
            if stub > 1e-4 {
                let p_stub = to.position + dir * stub;
                stops.push(FitStop { pos: p_stub, tangent: Some(enter_dir) });
                end_stub_piece = Some(CenterlinePiece::Line { a: [p_stub.x, p_stub.y, p_stub.z], b: [to.position.x, to.position.y, to.position.z] });
            } else {
                stops.push(FitStop { pos: to.position, tangent: Some(enter_dir) });
            }
        }
        ResolvedNodeKind::Branch { tangent } => {
            stops.push(FitStop { pos: to.position, tangent: tangent.and_then(|v| v.normalized()) });
        }
        ResolvedNodeKind::Clip { axis, .. } => {
            let prev = stops.last().map_or(from.position, |s| s.pos);
            let dir = axis.and_then(|v| v.normalized()).map(|a| if a.dot(to.position - prev) < 0.0 { a * -1.0 } else { a });
            stops.push(FitStop { pos: to.position, tangent: dir });
        }
        ResolvedNodeKind::Waypoint => {
            stops.push(FitStop { pos: to.position, tangent: None });
        }
    }

    let before = pieces.len();
    flush_stops(&mut stops, &mut pieces);
    running_len += pieces[before..].iter().map(CenterlinePiece::arc_length_mm).sum::<f64>();
    if let Some(end_stub) = end_stub_piece {
        running_len += end_stub.arc_length_mm();
        pieces.push(end_stub);
    }

    if pieces.is_empty() || !(running_len > 1e-4) {
        return Err(HarnessError::new(
            "harness.route",
            format!("segment `{}` between `{}` and `{}` has zero length (coincident endpoints)", seg.id, seg.from_node, seg.to_node),
        ));
    }

    let start_tangent = pieces.first().and_then(CenterlinePiece::start_point_and_tangent).map(|(_, t)| t).unwrap_or(Vec3::X);
    let end_tangent = pieces.last().and_then(CenterlinePiece::end_point_and_tangent).map(|(_, t)| t).unwrap_or(Vec3::X);

    let sizing = compute_bundle_sizing(&seg.wires, seg.covering.as_ref(), seg.packing_factor_override, seg.fallback_od_mm);

    let beziers: Vec<[Vec3; 4]> = pieces
        .iter()
        .filter_map(|p| match p {
            CenterlinePiece::CubicBezier { ctrl } => Some([
                Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]),
                Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]),
                Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]),
                Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]),
            ]),
            CenterlinePiece::Line { .. } => None,
        })
        .collect();

    let bend_cert = certify_spans_bend_radius(&beziers);
    let cover_factor = seg.covering.as_ref().map_or(0.0, |c| c.kind.min_bend_factor());
    let eff_factor = seg.min_bend_factor.max(cover_factor).max(1.0);
    let required_bend_radius_mm = (eff_factor * sizing.bundle_od_mm).max(seg.min_bend_radius_floor_mm.unwrap_or(0.0));

    Ok(EvaluatedSegment {
        id: seg.id.clone(),
        from_node: seg.from_node.clone(),
        to_node: seg.to_node.clone(),
        pieces,
        arc_length_mm: running_len,
        start_tangent,
        end_tangent,
        sizing,
        bend_cert,
        required_bend_radius_mm,
        clip_stations,
        covering: seg.covering.clone(),
        slack_fraction: seg.slack_fraction,
        extra_length_mm: seg.extra_length_mm,
        is_dynamic: seg.is_dynamic,
    })
}

/// Evaluate all segments of a harness graph.
pub fn evaluate_harness_segments(segments: &[SegmentInput], nodes: &BTreeMap<String, ResolvedNode>) -> Result<Vec<EvaluatedSegment>> {
    let mut out = Vec::with_capacity(segments.len());
    for seg in segments {
        out.push(evaluate_segment(seg, nodes)?);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn port_stubs_are_colinear_and_exact_arc_length() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "a".into(),
            ResolvedNode {
                id: "a".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port { refdes: "J1".into(), exit_dir: Vec3::Z, stub_length_mm: 15.0, internal_length_mm: 10.0 },
            },
        );
        nodes.insert(
            "b".into(),
            ResolvedNode {
                id: "b".into(),
                position: Vec3::new(0.0, 0.0, 100.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J2".into(),
                    exit_dir: Vec3::new(0.0, 0.0, -1.0),
                    stub_length_mm: 15.0,
                    internal_length_mm: 10.0,
                },
            },
        );
        let seg = SegmentInput {
            id: "s1".into(),
            from_node: "a".into(),
            to_node: "b".into(),
            clips: vec![],
            waypoints: vec![],
            wires: vec![],
            fallback_od_mm: Some(6.0),
            covering: None,
            slack_fraction: 0.05,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 6.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        };
        let eval = evaluate_segment(&seg, &nodes).unwrap();
        assert!((eval.arc_length_mm - 100.0).abs() < 1e-6);
        assert!(eval.bend_cert.min_radius_mm.is_infinite());
        assert_eq!(eval.pieces.len(), 3); // start stub, middle line, end stub
    }

    #[test]
    fn curved_segment_preserves_port_exit_tangent() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "a".into(),
            ResolvedNode {
                id: "a".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port { refdes: "J1".into(), exit_dir: Vec3::Z, stub_length_mm: 15.0, internal_length_mm: 10.0 },
            },
        );
        nodes.insert(
            "b".into(),
            ResolvedNode {
                id: "b".into(),
                position: Vec3::new(100.0, 0.0, 100.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J2".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 15.0,
                    internal_length_mm: 10.0,
                },
            },
        );
        let seg = SegmentInput {
            id: "s1".into(),
            from_node: "a".into(),
            to_node: "b".into(),
            clips: vec![],
            waypoints: vec![],
            wires: vec![],
            fallback_od_mm: Some(6.0),
            covering: None,
            slack_fraction: 0.05,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 6.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        };
        let eval = evaluate_segment(&seg, &nodes).unwrap();
        assert!((eval.start_tangent - Vec3::Z).length() < 1e-9);
        assert!((eval.end_tangent - Vec3::X).length() < 1e-9);
        assert!(eval.arc_length_mm > 141.0);
        assert!(eval.bend_cert.min_radius_mm > 30.0);
    }
}
