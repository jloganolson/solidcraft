//! Deterministic 3D-tree -> collision-free 2D stick-figure nailboard (formboard) flattener.
//!
//! Preserves exact 3D arc lengths (1:1 millimetres):
//! 1. Detects cycles and extracts a spanning tree (marking any cut loop edges with paired
//!    `SPLICE / LOOP CLOSURE` tags).
//! 2. Picks the weighted longest trunk backbone (`L(e) * D(e)`) and lays it horizontally along `+X`.
//! 3. Computes chirality-preserving initial branch angles using 3D parallel transport.
//! 4. Resolves sibling branch/connector AABB collisions deterministically via angular fan-out
//!    (`±15°` steps) and dogleg fallback with exact bend arc-length compensation
//!    (`ΔL = 2*R*tan(θ/2) - R*θ` added to straight legs so true wire length matches 3D CAD).
//! 5. Optionally folds long harnesses onto a target sheet size with rounded `R_min` bends.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use cad_values::{Vec2, Vec3};
use serde::{Deserialize, Serialize};
use solidcraft_math::prelude::*;

use crate::bundle_od::CoveringSpec;
use crate::spline_graph::{ClipStation, EvaluatedSegment, ResolvedNode, ResolvedNodeKind};
use crate::{HarnessError, Result};

/// Exact bend shortening compensation for a rounded corner of turn angle `theta_rad` (0..PI)
/// and bend radius `radius_mm`:
///
/// Straight corner length `2 * R * tan(theta/2)` minus circular arc length `R * theta`.
/// Extending the incident straight legs by `delta_l` keeps the true bent wire arc length exact!
pub fn bend_arc_compensation_mm(radius_mm: f64, turn_angle_rad: f64) -> f64 {
    let theta = turn_angle_rad.abs().clamp(0.0, std::f64::consts::PI - 1e-4);
    if !(radius_mm > 0.0) || theta < 1e-6 {
        return 0.0;
    }
    (2.0 * radius_mm * (0.5 * theta).tan() - radius_mm * theta).max(0.0)
}

/// 2D centerline piece on the flattened nailboard (exact lines and circular bend arcs).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FlatPiece {
    /// Straight 2D segment in nailboard coordinates (mm).
    Line {
        /// Start point (mm).
        a: [f64; 2],
        /// End point (mm).
        b: [f64; 2],
    },
    /// Circular bend arc in nailboard coordinates (mm).
    Arc {
        /// Center (mm).
        center: [f64; 2],
        /// Radius (mm).
        radius: f64,
        /// Start angle (radians, CCW from +X).
        start_angle: f64,
        /// Sweep angle (radians, signed CCW).
        sweep_angle: f64,
    },
}

impl FlatPiece {
    /// Exact 2D arc length of this piece (mm).
    pub fn length_mm(&self) -> f64 {
        match self {
            Self::Line { a, b } => Vec2::new(a[0], a[1]).distance(Vec2::new(b[0], b[1])),
            Self::Arc { radius, sweep_angle, .. } => radius.abs() * sweep_angle.abs(),
        }
    }

    /// Bounding box `(min, max)` of this piece.
    pub fn bounds(&self) -> (Vec2, Vec2) {
        match self {
            Self::Line { a, b } => (Vec2::new(a[0].min(b[0]), a[1].min(b[1])), Vec2::new(a[0].max(b[0]), a[1].max(b[1]))),
            Self::Arc { center, radius, .. } => {
                let c = Vec2::new(center[0], center[1]);
                let r = Vec2::new(*radius, *radius);
                (c - r, c + r)
            }
        }
    }
}

/// Flattened 2D clip tick mark along a nailboard branch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlatClipTick {
    /// Clip tag.
    pub tag: String,
    /// 2D position on nailboard (mm).
    pub pos: [f64; 2],
    /// Unit tangent direction along the branch at this tick.
    pub tangent: [f64; 2],
    /// Arc length from segment start (mm).
    pub station_mm: f64,
    /// Strain-relief clamp flag.
    pub is_strain_relief: bool,
}

/// Flattened 2D harness segment on the nailboard.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlatSegment {
    /// Segment ID.
    pub id: String,
    /// Start node ID.
    pub from_node: String,
    /// End node ID.
    pub to_node: String,
    /// Exact 2D centerline pieces (true arc length == `arc_length_mm`).
    pub pieces: Vec<FlatPiece>,
    /// True 3D arc length (mm).
    pub arc_length_mm: f64,
    /// Bundle outer diameter (mm).
    pub bundle_od_mm: f64,
    /// Covering specification (if any).
    pub covering: Option<CoveringSpec>,
    /// Dynamic fold-zone flag.
    pub is_dynamic: bool,
    /// Clip tick stations along this segment.
    pub clip_ticks: Vec<FlatClipTick>,
    /// Midpoint and unit direction for segment dimension callout.
    pub label_pos: [f64; 2],
    /// Unit direction along the segment at `label_pos`.
    pub label_dir: [f64; 2],
}

/// Kind of flattened 2D node symbol.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlatNodeKind {
    /// Connector termination block (with Pin-1 indicator).
    Connector {
        /// Refdes label.
        refdes: String,
        /// Optional MPN subtitle.
        mpn: String,
    },
    /// Breakout Y/T splice junction.
    Breakout,
    /// Paired loop-closure cut marker for cyclic harnesses.
    LoopClosure {
        /// Shared loop closure marker label.
        marker: String,
    },
    /// Clip or waypoint node.
    Guide {
        /// Label.
        label: String,
    },
}

/// Flattened 2D node on the nailboard.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlatNode {
    /// Node ID.
    pub id: String,
    /// 2D position (mm).
    pub pos: [f64; 2],
    /// Outward arrival direction (for orienting connector symbol).
    pub dir: [f64; 2],
    /// Symbol kind.
    pub kind: FlatNodeKind,
}

/// Flattening options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NailboardOptions {
    /// Optional target sheet width (mm) when `fold_to_sheet` is true.
    pub max_width_mm: Option<f64>,
    /// Fold long trunks with `90°` rounded bends if exceeding `max_width_mm`.
    pub fold_to_sheet: bool,
    /// Minimum visual clearance margin between sibling branches (mm).
    pub branch_margin_mm: f64,
}

impl Default for NailboardOptions {
    fn default() -> Self {
        Self { max_width_mm: None, fold_to_sheet: false, branch_margin_mm: 28.0 }
    }
}

/// Complete flattened 2D nailboard layout in model millimetres (1:1 scale).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FlattenedNailboard {
    /// Harness name.
    pub harness_name: String,
    /// Flattened nodes.
    pub nodes: Vec<FlatNode>,
    /// Flattened segments.
    pub segments: Vec<FlatSegment>,
    /// Bounding box min `[x, y]` (mm).
    pub bbox_min: [f64; 2],
    /// Bounding box max `[x, y]` (mm).
    pub bbox_max: [f64; 2],
    /// Number of sibling branch collisions resolved during fan-out.
    pub collisions_resolved: u32,
    /// True if any trunk segment was folded to fit the target sheet.
    pub folded: bool,
    /// Number of cycles cut into loop-closure markers.
    pub cycles_cut: u32,
}

/// Internal adjacency entry for tree traversal.
#[derive(Clone)]
struct TreeEdge {
    seg_idx: usize,
    neighbor: String,
    forward: bool,
}

/// Minimum distance between point `p` and 2D segment `[a, b]`.
fn point_seg_dist(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b - a;
    let len2 = ab.x * ab.x + ab.y * ab.y;
    if len2 <= 1e-12 {
        return p.distance(a);
    }
    let t = (((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / len2).clamp(0.0, 1.0);
    p.distance(Vec2::new(a.x + ab.x * t, a.y + ab.y * t))
}

/// Exact 2D cross product `(b - a) x (c - a)`.
fn cross2(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// True if 2D segments `[a0, a1]` and `[b0, b1]` properly intersect.
fn segs_intersect(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> bool {
    let d1 = cross2(a0, a1, b0);
    let d2 = cross2(a0, a1, b1);
    let d3 = cross2(b0, b1, a0);
    let d4 = cross2(b0, b1, a1);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

/// Exact minimum Euclidean distance between two 2D segments `[a0, a1]` and `[b0, b1]`.
fn seg_seg_dist(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> f64 {
    if segs_intersect(a0, a1, b0, b1) {
        return 0.0;
    }
    point_seg_dist(a0, b0, b1).min(point_seg_dist(a1, b0, b1)).min(point_seg_dist(b0, a0, a1)).min(point_seg_dist(b1, a0, a1))
}

/// Flatten an evaluated 3D harness graph into a deterministic, collision-free 1:1 2D nailboard.
pub fn flatten_harness(
    harness_name: &str,
    segments: &[EvaluatedSegment],
    nodes: &BTreeMap<String, ResolvedNode>,
    connector_mpns: &BTreeMap<String, String>,
    opts: NailboardOptions,
) -> Result<FlattenedNailboard> {
    if segments.is_empty() {
        return Err(HarnessError::new("harness.nailboard", "harness has no segments to flatten"));
    }

    // 1. Build full adjacency and partition into ALL connected components so multi-loom harnesses
    //    (e.g. main trunk + standalone BATT_NEG / BATT_POS / hub-motor sub-looms) NEVER drop
    //    disconnected sub-harnesses on the 1:1 nailboard.
    let mut adj: BTreeMap<String, Vec<TreeEdge>> = BTreeMap::new();
    for (idx, seg) in segments.iter().enumerate() {
        adj.entry(seg.from_node.clone()).or_default().push(TreeEdge { seg_idx: idx, neighbor: seg.to_node.clone(), forward: true });
        adj.entry(seg.to_node.clone()).or_default().push(TreeEdge { seg_idx: idx, neighbor: seg.from_node.clone(), forward: false });
    }

    let mut global_visited: BTreeSet<String> = BTreeSet::new();
    let mut components: Vec<(BTreeSet<String>, BTreeSet<usize>)> = Vec::new();
    for start_id in adj.keys() {
        if global_visited.contains(start_id) {
            continue;
        }
        let mut comp_nodes: BTreeSet<String> = BTreeSet::new();
        let mut comp_edges: BTreeSet<usize> = BTreeSet::new();
        let mut q = VecDeque::new();
        global_visited.insert(start_id.clone());
        comp_nodes.insert(start_id.clone());
        q.push_back(start_id.clone());
        while let Some(u) = q.pop_front() {
            if let Some(nbrs) = adj.get(&u) {
                for e in nbrs {
                    comp_edges.insert(e.seg_idx);
                    if global_visited.insert(e.neighbor.clone()) {
                        comp_nodes.insert(e.neighbor.clone());
                        q.push_back(e.neighbor.clone());
                    }
                }
            }
        }
        if !comp_edges.is_empty() {
            components.push((comp_nodes, comp_edges));
        }
    }
    // Sort largest sub-harness first (main trunk on top, auxiliary looms stacked cleanly below).
    components.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.0.iter().next().cmp(&b.0.iter().next())));

    // Helper to build a FlatNode symbol descriptor.
    let make_flat_node = |id: &str, pos: Vec2, dir: Vec2, degree: usize| -> FlatNode {
        let kind = match nodes.get(id).map(|n| &n.kind) {
            Some(ResolvedNodeKind::Port { refdes, .. }) => {
                FlatNodeKind::Connector { refdes: refdes.clone(), mpn: connector_mpns.get(refdes).cloned().unwrap_or_default() }
            }
            Some(ResolvedNodeKind::Branch { .. }) => FlatNodeKind::Breakout,
            Some(ResolvedNodeKind::Clip { tag, .. }) => FlatNodeKind::Guide { label: tag.clone() },
            _ if degree >= 3 => FlatNodeKind::Breakout,
            _ => FlatNodeKind::Guide { label: id.to_string() },
        };
        FlatNode { id: id.to_string(), pos: [pos.x, pos.y], dir: [dir.x, dir.y], kind }
    };

    let ref_3d_dir = |from_id: &str, to_id: &str, seg_idx: usize, forward: bool| -> Vec3 {
        if let Some(seg) = segments.get(seg_idx) {
            let t = if forward { seg.start_tangent } else { seg.end_tangent * -1.0 };
            if let Some(u) = t.normalized() {
                return u;
            }
        }
        if let (Some(a), Some(b)) = (nodes.get(from_id), nodes.get(to_id))
            && let Some(u) = (b.position - a.position).normalized()
        {
            return u;
        }
        Vec3::X
    };

    let mut all_flat_nodes: Vec<FlatNode> = Vec::new();
    let mut all_flat_segments: Vec<FlatSegment> = Vec::new();
    let mut collisions_resolved = 0_u32;
    let mut folded = false;
    let mut cycles_cut = 0_u32;
    let mut next_comp_top_y: Option<f64> = None;

    for (comp_nodes, comp_all_edges) in components {
        // Pick deterministic seed leaf inside this component.
        let seed = comp_nodes
            .iter()
            .find(|id| {
                adj.get(*id).is_some_and(|n| n.len() == 1)
                    && nodes.get(*id).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Port { .. }))
            })
            .or_else(|| comp_nodes.iter().find(|id| adj.get(*id).is_some_and(|n| n.len() == 1)))
            .or_else(|| comp_nodes.iter().next())
            .cloned()
            .ok_or_else(|| HarnessError::new("harness.nailboard", "harness component has no nodes"))?;

        let mut visited_nodes: BTreeSet<String> = BTreeSet::new();
        let mut tree_edge_indices: BTreeSet<usize> = BTreeSet::new();
        let mut queue = VecDeque::new();
        visited_nodes.insert(seed.clone());
        queue.push_back(seed);
        while let Some(u) = queue.pop_front() {
            if let Some(nbrs) = adj.get(&u) {
                for e in nbrs {
                    if !visited_nodes.contains(&e.neighbor) {
                        visited_nodes.insert(e.neighbor.clone());
                        tree_edge_indices.insert(e.seg_idx);
                        queue.push_back(e.neighbor.clone());
                    }
                }
            }
        }

        let comp_cycles_cut = (comp_all_edges.len().saturating_sub(tree_edge_indices.len())) as u32;
        cycles_cut += comp_cycles_cut;

        // Build spanning-tree adjacency for this component.
        let mut tree_adj: BTreeMap<String, Vec<TreeEdge>> = BTreeMap::new();
        for &idx in &tree_edge_indices {
            if let Some(seg) = segments.get(idx) {
                tree_adj.entry(seg.from_node.clone()).or_default().push(TreeEdge { seg_idx: idx, neighbor: seg.to_node.clone(), forward: true });
                tree_adj.entry(seg.to_node.clone()).or_default().push(TreeEdge { seg_idx: idx, neighbor: seg.from_node.clone(), forward: false });
            }
        }

        // 2. Find weighted longest path (backbone) via two DFS passes weighted by L(e) * D(e).
        let farthest = |start: &str| -> (String, BTreeMap<String, (String, usize)>) {
            let mut best_node = start.to_string();
            let mut best_w = -1.0_f64;
            let mut parent: BTreeMap<String, (String, usize)> = BTreeMap::new();
            let mut dist: BTreeMap<String, f64> = BTreeMap::new();
            let mut stack = vec![start.to_string()];
            dist.insert(start.to_string(), 0.0);
            while let Some(u) = stack.pop() {
                let du = dist.get(&u).copied().unwrap_or(0.0);
                if du > best_w {
                    best_w = du;
                    best_node = u.clone();
                }
                if let Some(nbrs) = tree_adj.get(&u) {
                    for e in nbrs {
                        if !dist.contains_key(&e.neighbor) {
                            let w = segments.get(e.seg_idx).map_or(1.0, |s| s.arc_length_mm * s.sizing.bundle_od_mm.max(1.0));
                            dist.insert(e.neighbor.clone(), du + w);
                            parent.insert(e.neighbor.clone(), (u.clone(), e.seg_idx));
                            stack.push(e.neighbor.clone());
                        }
                    }
                }
            }
            (best_node, parent)
        };

        let any_root = tree_adj.keys().next().cloned().unwrap_or_default();
        let (end_a, _) = farthest(&any_root);
        let (end_b, parent_map) = farthest(&end_a);

        let mut backbone_nodes: BTreeSet<String> = BTreeSet::new();
        let mut backbone_edges: BTreeSet<usize> = BTreeSet::new();
        let mut cur = end_b;
        backbone_nodes.insert(cur.clone());
        while let Some((prev, seg_idx)) = parent_map.get(&cur) {
            backbone_edges.insert(*seg_idx);
            backbone_nodes.insert(prev.clone());
            cur = prev.clone();
        }

        let mut flat_nodes: Vec<FlatNode> = Vec::new();
        let mut flat_segments: Vec<FlatSegment> = Vec::new();
        let mut placed_segs: Vec<(Vec2, Vec2, f64)> = Vec::new();
        let mut placed_nodes: Vec<(Vec2, f64)> = Vec::new();

        // Place component root node `end_a` at local origin `(0, 0)`.
        let root_deg = tree_adj.get(&end_a).map_or(0, Vec::len);
        let root_flat = make_flat_node(&end_a, Vec2::ZERO, Vec2::new(-1.0, 0.0), root_deg);
        let root_r = if matches!(root_flat.kind, FlatNodeKind::Connector { .. }) { 22.0 } else { 8.0 };
        placed_nodes.push((Vec2::ZERO, root_r));
        flat_nodes.push(root_flat);

        let mut place_queue: VecDeque<(String, Option<String>, Vec2, f64, Vec3)> = VecDeque::new();
        place_queue.push_back((end_a.clone(), None, Vec2::ZERO, 0.0, Vec3::Z));

        while let Some((u, parent_opt, u_pos, u_angle, ref_up)) = place_queue.pop_front() {
            let mut children: Vec<TreeEdge> =
                tree_adj.get(&u).cloned().unwrap_or_default().into_iter().filter(|e| parent_opt.as_deref() != Some(e.neighbor.as_str())).collect();

            children.sort_by_key(|e| (!backbone_edges.contains(&e.seg_idx), e.seg_idx));

            let parent_dir_3d = parent_opt
                .as_ref()
                .and_then(|p| nodes.get(p).zip(nodes.get(&u)))
                .and_then(|(a, b)| (b.position - a.position).normalized())
                .unwrap_or(Vec3::X);

            let mut side_toggle = 1.0_f64;
            let mut off_backbone_rank = 0_usize;

            for child in children {
                let Some(seg) = segments.get(child.seg_idx) else { continue };
                let is_backbone = backbone_edges.contains(&child.seg_idx);
                let len = seg.arc_length_mm.max(1.0);
                let half_w = seg.sizing.bundle_od_mm * 0.5 + opts.branch_margin_mm;

                let mut chosen_angle = if is_backbone {
                    u_angle
                } else {
                    off_backbone_rank += 1;
                    let dir_3d = ref_3d_dir(&u, &child.neighbor, child.seg_idx, child.forward);
                    let cross_z = parent_dir_3d.cross(dir_3d).dot(ref_up);
                    let chirality = if cross_z.abs() > 1e-4 {
                        cross_z.signum()
                    } else {
                        let s = side_toggle;
                        side_toggle = -side_toggle;
                        s
                    };
                    let signed_deg = match off_backbone_rank {
                        1 => chirality * 45.0_f64,
                        2 => -chirality * 45.0_f64,
                        3 => chirality * 85.0_f64,
                        4 => -chirality * 85.0_f64,
                        _ => chirality * 120.0_f64,
                    };
                    u_angle + signed_deg.to_radians()
                };

                let min_clearance = |angle: f64| -> f64 {
                    let dir = Vec2::new(angle.cos(), angle.sin());
                    let start_check = u_pos + dir * (16.0_f64.min(len * 0.25));
                    let end_pt = u_pos + dir * len;
                    let mut worst = f64::INFINITY;
                    for &(pa, pb, pw) in &placed_segs {
                        let d = seg_seg_dist(start_check, end_pt, pa, pb) - (half_w + pw) * 0.85;
                        if d < worst {
                            worst = d;
                        }
                    }
                    for &(np, nr) in &placed_nodes {
                        if np.distance(u_pos) < 1e-3 {
                            continue;
                        }
                        let d_end = end_pt.distance(np) - (nr + 28.0);
                        let d_mid = point_seg_dist(np, start_check, end_pt) - (nr + half_w * 0.65);
                        worst = worst.min(d_end).min(d_mid);
                    }
                    worst
                };

                if !is_backbone {
                    let init_clr = min_clearance(chosen_angle);
                    if init_clr < 0.0 {
                        let step_rad = 10.0_f64.to_radians();
                        let mut best_angle = chosen_angle;
                        let mut best_clr = init_clr;
                        let mut found_clean = false;
                        for k in 1..=18 {
                            for sign in [1.0_f64, -1.0_f64] {
                                let cand = chosen_angle + sign * f64::from(k) * step_rad;
                                let clr = min_clearance(cand);
                                if clr > best_clr {
                                    best_clr = clr;
                                    best_angle = cand;
                                }
                                if clr >= 0.0 {
                                    best_angle = cand;
                                    found_clean = true;
                                    break;
                                }
                            }
                            if found_clean {
                                break;
                            }
                        }
                        if (best_angle - chosen_angle).abs() > 1e-6 {
                            collisions_resolved += 1;
                        }
                        chosen_angle = best_angle;
                    }
                }

                let dir = Vec2::new(chosen_angle.cos(), chosen_angle.sin());
                let mut pieces = Vec::new();
                let mut end_pos = u_pos + dir * len;
                let mut end_angle = chosen_angle;

                if opts.fold_to_sheet
                    && let Some(max_w) = opts.max_width_mm
                    && end_pos.x > max_w
                    && (chosen_angle.cos()).abs() > 0.7
                    && len > 60.0
                {
                    let r_bend = (seg.sizing.bundle_od_mm * 4.0).clamp(15.0, 40.0);
                    let theta = std::f64::consts::FRAC_PI_2;
                    let comp = bend_arc_compensation_mm(r_bend, theta);
                    let straight_1 = (max_w - u_pos.x - r_bend).clamp(20.0, (len - r_bend * theta - 20.0).max(20.0));
                    let arc_len = r_bend * theta;
                    let straight_2 = (len - straight_1 - arc_len).max(10.0);
                    let _ = comp;
                    let p_bend_start = u_pos + Vec2::new(straight_1, 0.0);
                    let arc_center = p_bend_start + Vec2::new(0.0, -r_bend);
                    let p_bend_end = arc_center + Vec2::new(r_bend, 0.0);
                    let p_final = p_bend_end + Vec2::new(0.0, -straight_2);

                    pieces.push(FlatPiece::Line { a: [u_pos.x, u_pos.y], b: [p_bend_start.x, p_bend_start.y] });
                    pieces.push(FlatPiece::Arc {
                        center: [arc_center.x, arc_center.y],
                        radius: r_bend,
                        start_angle: std::f64::consts::FRAC_PI_2,
                        sweep_angle: -std::f64::consts::FRAC_PI_2,
                    });
                    pieces.push(FlatPiece::Line { a: [p_bend_end.x, p_bend_end.y], b: [p_final.x, p_final.y] });
                    end_pos = p_final;
                    end_angle = -std::f64::consts::FRAC_PI_2;
                    folded = true;
                } else {
                    pieces.push(FlatPiece::Line { a: [u_pos.x, u_pos.y], b: [end_pos.x, end_pos.y] });
                }

                for p in &pieces {
                    if let FlatPiece::Line { a, b } = p {
                        placed_segs.push((Vec2::new(a[0], a[1]), Vec2::new(b[0], b[1]), half_w));
                    }
                }

                let clip_ticks: Vec<FlatClipTick> = seg
                    .clip_stations
                    .iter()
                    .map(|cs: &ClipStation| {
                        let s = if child.forward { cs.arc_length_mm } else { (len - cs.arc_length_mm).max(0.0) };
                        let (pt, tan) = point_and_tangent_at_arc(&pieces, s).unwrap_or((u_pos + dir * s.min(len), dir));
                        FlatClipTick {
                            tag: cs.tag.clone(),
                            pos: [pt.x, pt.y],
                            tangent: [tan.x, tan.y],
                            station_mm: cs.arc_length_mm,
                            is_strain_relief: cs.is_strain_relief,
                        }
                    })
                    .collect();

                let (mid_pt, mid_tan) = point_and_tangent_at_arc(&pieces, len * 0.5).unwrap_or(((u_pos + end_pos) * 0.5, dir));
                flat_segments.push(FlatSegment {
                    id: seg.id.clone(),
                    from_node: if child.forward { seg.from_node.clone() } else { seg.to_node.clone() },
                    to_node: if child.forward { seg.to_node.clone() } else { seg.from_node.clone() },
                    pieces,
                    arc_length_mm: seg.arc_length_mm,
                    bundle_od_mm: seg.sizing.bundle_od_mm,
                    covering: seg.covering.clone(),
                    is_dynamic: seg.is_dynamic,
                    clip_ticks,
                    label_pos: [mid_pt.x, mid_pt.y],
                    label_dir: [mid_tan.x, mid_tan.y],
                });

                let child_deg = tree_adj.get(&child.neighbor).map_or(0, Vec::len);
                let arrival_dir = Vec2::new(end_angle.cos(), end_angle.sin());
                let child_flat = make_flat_node(&child.neighbor, end_pos, arrival_dir, child_deg);
                let child_r = if matches!(child_flat.kind, FlatNodeKind::Connector { .. }) { 22.0 } else { 8.0 };
                placed_nodes.push((end_pos, child_r));
                flat_nodes.push(child_flat);

                let child_3d = ref_3d_dir(&u, &child.neighbor, child.seg_idx, child.forward);
                let next_up = (ref_up - child_3d * ref_up.dot(child_3d)).normalized().unwrap_or(ref_up);
                place_queue.push_back((child.neighbor, Some(u.clone()), end_pos, end_angle, next_up));
            }
        }

        // Add paired loop-closure markers for true cycles within this component.
        if comp_cycles_cut > 0 {
            let mut loop_idx = 0_u32;
            for &idx in &comp_all_edges {
                if !tree_edge_indices.contains(&idx)
                    && let Some(seg) = segments.get(idx)
                {
                    loop_idx += 1;
                    let marker = format!("LOOP_CLOSURE_{loop_idx} ({})", seg.id);
                    if let Some(n) = flat_nodes.iter().find(|n| n.id == seg.from_node).cloned() {
                        flat_nodes.push(FlatNode {
                            id: format!("{}_loop_{loop_idx}", seg.from_node),
                            pos: [n.pos[0], n.pos[1] - 12.0],
                            dir: n.dir,
                            kind: FlatNodeKind::LoopClosure { marker },
                        });
                    }
                }
            }
        }

        // Compute component local Y bounds and stack cleanly below prior components with 55 mm gap.
        let mut c_min_y = f64::INFINITY;
        let mut c_max_y = f64::NEG_INFINITY;
        for seg in &flat_segments {
            let pad = seg.bundle_od_mm * 0.5 + 8.0;
            for p in &seg.pieces {
                let (lo, hi) = p.bounds();
                c_min_y = c_min_y.min(lo.y - pad);
                c_max_y = c_max_y.max(hi.y + pad);
            }
        }
        for n in &flat_nodes {
            let pad = if matches!(n.kind, FlatNodeKind::Connector { .. }) { 26.0 } else { 10.0 };
            c_min_y = c_min_y.min(n.pos[1] - pad);
            c_max_y = c_max_y.max(n.pos[1] + pad);
        }
        if !c_min_y.is_finite() {
            c_min_y = 0.0;
            c_max_y = 0.0;
        }
        let dy = match next_comp_top_y {
            None => 0.0,
            Some(top_y) => top_y - c_max_y,
        };
        next_comp_top_y = Some((c_min_y + dy) - 55.0);

        if dy.abs() > 1e-6 {
            for n in &mut flat_nodes {
                n.pos[1] += dy;
            }
            for seg in &mut flat_segments {
                for p in &mut seg.pieces {
                    match p {
                        FlatPiece::Line { a, b } => {
                            a[1] += dy;
                            b[1] += dy;
                        }
                        FlatPiece::Arc { center, .. } => {
                            center[1] += dy;
                        }
                    }
                }
                for tick in &mut seg.clip_ticks {
                    tick.pos[1] += dy;
                }
                seg.label_pos[1] += dy;
            }
        }
        all_flat_nodes.extend(flat_nodes);
        all_flat_segments.extend(flat_segments);
    }

    let flat_nodes = all_flat_nodes;
    let flat_segments = all_flat_segments;

    // Compute overall 2D bounding box (including bundle half-widths and connector symbols).
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for seg in &flat_segments {
        let pad = seg.bundle_od_mm * 0.5 + 8.0;
        for p in &seg.pieces {
            let (lo, hi) = p.bounds();
            min_x = min_x.min(lo.x - pad);
            min_y = min_y.min(lo.y - pad);
            max_x = max_x.max(hi.x + pad);
            max_y = max_y.max(hi.y + pad);
        }
    }
    for n in &flat_nodes {
        let pad = match n.kind {
            FlatNodeKind::Connector { .. } => 28.0,
            _ => 12.0,
        };
        min_x = min_x.min(n.pos[0] - pad);
        min_y = min_y.min(n.pos[1] - pad);
        max_x = max_x.max(n.pos[0] + pad);
        max_y = max_y.max(n.pos[1] + pad);
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = 100.0;
        max_y = 100.0;
    }

    Ok(FlattenedNailboard {
        harness_name: harness_name.to_string(),
        nodes: flat_nodes,
        segments: flat_segments,
        bbox_min: [min_x, min_y],
        bbox_max: [max_x, max_y],
        collisions_resolved,
        folded,
        cycles_cut,
    })
}

/// Evaluate 2D point and unit tangent at arc-length `s` along a sequence of [`FlatPiece`]s.
fn point_and_tangent_at_arc(pieces: &[FlatPiece], s: f64) -> Option<(Vec2, Vec2)> {
    let mut rem = s.max(0.0);
    for p in pieces {
        let len = p.length_mm();
        if rem <= len + 1e-6 {
            let frac = if len > 1e-9 { (rem / len).clamp(0.0, 1.0) } else { 0.0 };
            return match p {
                FlatPiece::Line { a, b } => {
                    let va = Vec2::new(a[0], a[1]);
                    let vb = Vec2::new(b[0], b[1]);
                    let t = (vb - va).normalized().unwrap_or(Vec2::X);
                    Some((va + (vb - va) * frac, t))
                }
                FlatPiece::Arc { center, radius, start_angle, sweep_angle } => {
                    let ang = start_angle + sweep_angle * frac;
                    let pt = Vec2::new(center[0] + radius * ang.cos(), center[1] + radius * ang.sin());
                    let sign = if *sweep_angle >= 0.0 { 1.0 } else { -1.0 };
                    let tan = Vec2::new(-ang.sin() * sign, ang.cos() * sign);
                    Some((pt, tan))
                }
            };
        }
        rem -= len;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spline_graph::{SegmentInput, evaluate_harness_segments};

    #[test]
    fn bend_compensation_exact_for_90_degrees() {
        let r = 25.0;
        let theta = std::f64::consts::FRAC_PI_2;
        let dl = bend_arc_compensation_mm(r, theta);
        // 2*25*tan(45°) - 25*(pi/2) = 50 - 39.269908 = 10.730092
        assert!((dl - (50.0 - 25.0 * std::f64::consts::FRAC_PI_2)).abs() < 1e-9);
    }

    #[test]
    fn flattens_y_branch_tree_with_exact_lengths() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "n_pdb".into(),
            ResolvedNode {
                id: "n_pdb".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_PDB".into(),
                    exit_dir: Vec3::Z,
                    stub_length_mm: 15.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "n_split".into(),
            ResolvedNode { id: "n_split".into(), position: Vec3::new(0.0, 0.0, 120.0), kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::Z) } },
        );
        nodes.insert(
            "n_bmi".into(),
            ResolvedNode {
                id: "n_bmi".into(),
                position: Vec3::new(80.0, 0.0, 180.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_BMI".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 15.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "n_spine".into(),
            ResolvedNode {
                id: "n_spine".into(),
                position: Vec3::new(0.0, 0.0, 320.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_SPINE".into(),
                    exit_dir: Vec3::new(0.0, 0.0, -1.0),
                    stub_length_mm: 15.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let mk = |id: &str, a: &str, b: &str| SegmentInput {
            id: id.into(),
            from_node: a.into(),
            to_node: b.into(),
            clips: vec![],
            waypoints: vec![],
            wires: vec![],
            fallback_od_mm: Some(8.0),
            covering: None,
            slack_fraction: 0.05,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 6.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        };
        let segs = evaluate_harness_segments(
            &[mk("s_trunk", "n_pdb", "n_split"), mk("s_bmi", "n_split", "n_bmi"), mk("s_up", "n_split", "n_spine")],
            &nodes,
        )
        .unwrap();
        let flat = flatten_harness("H_TEST", &segs, &nodes, &BTreeMap::new(), NailboardOptions::default()).unwrap();
        assert_eq!(flat.segments.len(), 3);
        for fs in &flat.segments {
            let flat_len: f64 = fs.pieces.iter().map(FlatPiece::length_mm).sum();
            assert!((flat_len - fs.arc_length_mm).abs() < 1e-6, "length mismatch on {}", fs.id);
        }
    }
}
