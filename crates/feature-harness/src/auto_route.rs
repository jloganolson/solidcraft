//! Shell- and obstacle-aware 3D automatic cable pathfinder (`harness.route.auto`).
//!
//! Pure Layer-1 math operating against an abstract [`ObstacleField`] (implemented in the engine
//! over exact B-Rep solid containment and nearest-face queries — zero mesh decisions):
//! 1. Respects mandatory straight connector C-Point exit stubs at both endpoints.
//! 2. Routes sequentially through any optional `via_points` (bulkhead grommets, P-clamps, trays).
//! 3. Uses 6-connected orthogonal 3D A* with turn penalty + wall-hugging cost bonus so routes
//!    run neatly along chassis decks, inner shell walls, and cable trays instead of cutting
//!    diagonally through mid-air.
//! 4. Prunes collinear grid steps and simplifies corners while verifying obstacle clearance and
//!    maintaining corner leg spacing so the resulting cubic Bézier spline satisfies `R_min`.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use cad_values::Vec3;
use solidcraft_math::prelude::*;

use crate::{HarnessError, Result};

/// Exact obstacle & enclosure query interface implemented by the engine over B-Rep solids.
pub trait ObstacleField {
    /// True iff a bundle centerline point `pt` has at least `required_radius_mm` clearance
    /// from every obstacle solid (and remains inside every `keep_inside` outer shell envelope
    /// with at least `required_radius_mm` wall margin).
    fn is_free(&mut self, pt: Vec3, required_radius_mm: f64) -> bool;

    /// Distance from `pt` to the nearest structural wall/floor/tray surface (mm), or
    /// `f64::INFINITY` if no wall surfaces are present. Used to gently pull cables along walls
    /// and trays instead of floating across empty space.
    fn wall_distance_mm(&mut self, pt: Vec3) -> f64;
}

/// Request parameters for automatic obstacle-avoiding 3D routing of one harness segment.
#[derive(Clone, Debug)]
pub struct AutoRouteRequest {
    /// Start point (mm).
    pub start: Vec3,
    /// Optional start exit direction (when starting from a Port; straight stub enforced).
    pub start_exit_dir: Option<Vec3>,
    /// Start stub length (mm).
    pub start_stub_mm: f64,
    /// End point (mm).
    pub end: Vec3,
    /// Optional end exit direction (when ending at a Port; straight stub enforced).
    pub end_exit_dir: Option<Vec3>,
    /// End stub length (mm).
    pub end_stub_mm: f64,
    /// Optional intermediate checkpoints (bulkhead grommets, clips) visited in order.
    pub via_points: Vec<Vec3>,
    /// Bundle outer diameter including covering sleeve (mm).
    pub bundle_od_mm: f64,
    /// Minimum required clearance outside the bundle wall (mm).
    pub clearance_mm: f64,
    /// Required minimum bend radius multiplier (`R_min = min_bend_factor * bundle_od_mm`).
    pub min_bend_factor: f64,
    /// Search grid step (mm); if `<= 0`, chosen automatically from span (`8..18 mm`).
    pub grid_step_mm: f64,
    /// Axis-aligned search domain minimum (mm).
    pub bounds_min: Vec3,
    /// Axis-aligned search domain maximum (mm).
    pub bounds_max: Vec3,
    /// Weight (`0.0..2.0`, default `0.45`) favoring paths that hug chassis floors/walls/trays.
    pub wall_hug_weight: f64,
    /// Target offset band from a wall/floor surface (mm, default `22.0`).
    pub wall_hug_band_mm: f64,
    /// Turn penalty in equivalent mm (default `16.0`) to favor crisp rectilinear runs.
    pub turn_penalty_mm: f64,
    /// Hard expansion budget to guarantee bounded runtime on impossible geometries.
    pub max_expansions: usize,
    /// Optional 3D axis-aligned keepout boxes `(min, max)` the route must stay strictly outside
    /// (e.g. PCB top service clearance, ESC heatsink thermal clearance).
    pub keepout_zones: Vec<(Vec3, Vec3)>,
    /// Optional stay-inside bounding envelope `(min, max)` (e.g. chassis floor perimeter).
    pub keep_inside_bounds: Option<(Vec3, Vec3)>,
    /// Apply Option-A contour-hugging natural sweep smoothing (skips artificial 90° staircase
    /// corners whenever the direct chord stays obstacle-free AND within `wall_hug_band_mm`).
    pub smooth_natural: bool,
    /// Optional centerline samples of existing same-class trunk corridors to attract this segment
    /// onto shared highways instead of creating lone parallel diagonals.
    pub trunk_attract_points: Vec<Vec3>,
    /// Trunk-attraction preference weight (`0.0..2.0`, default `0.35`); ignored when `trunk_attract_points` is empty.
    pub trunk_attract_weight: f64,
    /// Target bundling band around existing same-class trunk corridors (mm, default `24.0`).
    pub trunk_attract_band_mm: f64,
}

impl Default for AutoRouteRequest {
    fn default() -> Self {
        Self {
            start: Vec3::ZERO,
            start_exit_dir: None,
            start_stub_mm: 0.0,
            end: Vec3::new(100.0, 0.0, 0.0),
            end_exit_dir: None,
            end_stub_mm: 0.0,
            via_points: Vec::new(),
            bundle_od_mm: 8.0,
            clearance_mm: 3.0,
            min_bend_factor: 5.0,
            grid_step_mm: 0.0,
            bounds_min: Vec3::new(-500.0, -500.0, -500.0),
            bounds_max: Vec3::new(500.0, 500.0, 500.0),
            wall_hug_weight: 0.45,
            wall_hug_band_mm: 22.0,
            turn_penalty_mm: 16.0,
            max_expansions: 40_000,
            keepout_zones: Vec::new(),
            keep_inside_bounds: None,
            smooth_natural: true,
            trunk_attract_points: Vec::new(),
            trunk_attract_weight: 0.35,
            trunk_attract_band_mm: 24.0,
        }
    }
}

/// Result of automatic 3D cable routing.
#[derive(Clone, Debug)]
pub struct AutoRouteResult {
    /// Clean interior 3D waypoints (excluding the endpoints themselves, ready to plug straight
    /// into `HarnessRoute` segment `waypoints`!).
    pub waypoints: Vec<Vec3>,
    /// Approximate polyline length through stubs + waypoints (mm).
    pub estimated_length_mm: f64,
    /// Total A* state expansions performed.
    pub expanded_nodes: usize,
    /// Fraction `[0.0, 1.0]` of routed interior samples within `wall_hug_band_mm` of structure.
    pub wall_hugged_fraction: f64,
    /// Grid spacing used (mm).
    pub grid_step_mm: f64,
}

/// 6 orthogonal unit grid directions (`±X`, `±Y`, `±Z`).
const DIRS: [(i32, i32, i32); 6] = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)];

#[derive(Clone, Copy, Debug)]
struct OpenItem {
    f_cost: f64,
    g_cost: f64,
    cell: (i32, i32, i32),
    dir_idx: u8,
}

impl PartialEq for OpenItem {
    fn eq(&self, other: &Self) -> bool {
        self.f_cost == other.f_cost && self.cell == other.cell && self.dir_idx == other.dir_idx
    }
}

impl Eq for OpenItem {}

impl PartialOrd for OpenItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OpenItem {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap on `f_cost`, deterministic tie-break on cell coordinates.
        other.f_cost.total_cmp(&self.f_cost).then_with(|| self.cell.cmp(&other.cell)).then_with(|| self.dir_idx.cmp(&other.dir_idx))
    }
}

/// Adapter wrapping an [`ObstacleField`] with AABB keepout zones and stay-inside bounds.
struct ConstrainedField<'a, F: ObstacleField> {
    inner: &'a mut F,
    keepout_zones: &'a [(Vec3, Vec3)],
    keep_inside_bounds: Option<(Vec3, Vec3)>,
}

impl<F: ObstacleField> ObstacleField for ConstrainedField<'_, F> {
    fn is_free(&mut self, pt: Vec3, r: f64) -> bool {
        if let Some((lo, hi)) = self.keep_inside_bounds {
            if pt.x < lo.x + r || pt.x > hi.x - r || pt.y < lo.y + r || pt.y > hi.y - r || pt.z < lo.z + r || pt.z > hi.z - r {
                return false;
            }
        }
        for &(lo, hi) in self.keepout_zones {
            if pt.x >= lo.x - r && pt.x <= hi.x + r && pt.y >= lo.y - r && pt.y <= hi.y + r && pt.z >= lo.z - r && pt.z <= hi.z + r {
                return false;
            }
        }
        self.inner.is_free(pt, r)
    }

    fn wall_distance_mm(&mut self, pt: Vec3) -> f64 {
        self.inner.wall_distance_mm(pt)
    }
}

/// Check clearance along line segment `[a, b]` by sampling at `step_mm` spacing.
fn segment_is_free<F: ObstacleField>(field: &mut F, a: Vec3, b: Vec3, required_r: f64, step_mm: f64) -> bool {
    let dist = a.distance(b);
    let n = ((dist / step_mm.max(2.0)).ceil() as usize).clamp(1, 64);
    for i in 1..n {
        let t = (i as f64) / (n as f64);
        let p = Vec3::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
        if !field.is_free(p, required_r) {
            return false;
        }
    }
    true
}

/// Check whether every sample along line segment `[a, b]` stays within `max_standoff_mm` of structure.
fn segment_hugs_wall<F: ObstacleField>(field: &mut F, a: Vec3, b: Vec3, max_standoff_mm: f64, step_mm: f64) -> bool {
    let dist = a.distance(b);
    let n = ((dist / step_mm.max(3.0)).ceil() as usize).clamp(1, 48);
    for i in 1..n {
        let t = (i as f64) / (n as f64);
        let p = Vec3::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
        let wd = field.wall_distance_mm(p);
        if wd.is_finite() && wd > max_standoff_mm {
            return false;
        }
    }
    true
}

/// Snap a point to the nearest free grid cell within radius `<= 2` cells.
fn nearest_free_cell<F: ObstacleField>(
    field: &mut F,
    origin: Vec3,
    step: f64,
    target: Vec3,
    required_r: f64,
    min_c: (i32, i32, i32),
    max_c: (i32, i32, i32),
) -> Option<(i32, i32, i32)> {
    let to_cell = |p: Vec3| -> (i32, i32, i32) {
        (
            (((p.x - origin.x) / step).round() as i32).clamp(min_c.0, max_c.0),
            (((p.y - origin.y) / step).round() as i32).clamp(min_c.1, max_c.1),
            (((p.z - origin.z) / step).round() as i32).clamp(min_c.2, max_c.2),
        )
    };
    let cell_pt =
        |c: (i32, i32, i32)| Vec3::new(origin.x + f64::from(c.0) * step, origin.y + f64::from(c.1) * step, origin.z + f64::from(c.2) * step);
    let base = to_cell(target);
    if field.is_free(cell_pt(base), required_r) {
        return Some(base);
    }
    let mut best: Option<((i32, i32, i32), f64)> = None;
    for r in 1..=3_i32 {
        for dx in -r..=r {
            for dy in -r..=r {
                for dz in -r..=r {
                    if dx.abs().max(dy.abs()).max(dz.abs()) != r {
                        continue;
                    }
                    let c = ((base.0 + dx).clamp(min_c.0, max_c.0), (base.1 + dy).clamp(min_c.1, max_c.1), (base.2 + dz).clamp(min_c.2, max_c.2));
                    let p = cell_pt(c);
                    if field.is_free(p, required_r) {
                        let d = p.distance(target);
                        if best.is_none_or(|(_, bd)| d < bd) {
                            best = Some((c, d));
                        }
                    }
                }
            }
        }
        if let Some((c, _)) = best {
            return Some(c);
        }
    }
    None
}

/// Route one leg `[leg_start -> leg_end]` on a 3D orthogonal grid with wall-hugging & turn costs.
#[allow(clippy::too_many_arguments)]
fn route_leg_astar<F: ObstacleField>(
    field: &mut F,
    leg_start: Vec3,
    leg_end: Vec3,
    required_r: f64,
    step: f64,
    origin: Vec3,
    min_c: (i32, i32, i32),
    max_c: (i32, i32, i32),
    wall_hug_weight: f64,
    wall_hug_band_mm: f64,
    turn_penalty_mm: f64,
    max_expansions: usize,
    smooth_natural: bool,
    trunk_attract_points: &[Vec3],
    trunk_attract_weight: f64,
    trunk_attract_band_mm: f64,
) -> Result<(Vec<Vec3>, usize)> {
    let cell_pt =
        |c: (i32, i32, i32)| Vec3::new(origin.x + f64::from(c.0) * step, origin.y + f64::from(c.1) * step, origin.z + f64::from(c.2) * step);

    let start_c = nearest_free_cell(field, origin, step, leg_start, required_r, min_c, max_c).ok_or_else(|| {
        HarnessError::new(
            "harness.route.auto",
            format!(
                "start point [{:.1}, {:.1}, {:.1}] has no obstacle-free clearance of {:.1} mm",
                leg_start.x, leg_start.y, leg_start.z, required_r
            ),
        )
    })?;
    let goal_c = nearest_free_cell(field, origin, step, leg_end, required_r, min_c, max_c).ok_or_else(|| {
        HarnessError::new(
            "harness.route.auto",
            format!("end point [{:.1}, {:.1}, {:.1}] has no obstacle-free clearance of {:.1} mm", leg_end.x, leg_end.y, leg_end.z, required_r),
        )
    })?;

    if start_c == goal_c {
        return Ok((vec![leg_start, leg_end], 1));
    }

    let heuristic = |c: (i32, i32, i32)| -> f64 {
        let dx = f64::from((c.0 - goal_c.0).abs());
        let dy = f64::from((c.1 - goal_c.1).abs());
        let dz = f64::from((c.2 - goal_c.2).abs());
        (dx + dy + dz) * step
    };

    // Memoize cell queries inside this leg so each grid cell hits the B-Rep kernel at most once.
    let mut cell_cache: HashMap<(i32, i32, i32), (bool, f64)> = HashMap::new();
    let mut query_cell = |field: &mut F, c: (i32, i32, i32)| -> (bool, f64) {
        if let Some(&cached) = cell_cache.get(&c) {
            return cached;
        }
        let p = cell_pt(c);
        let free = field.is_free(p, required_r);
        let wd = if free { field.wall_distance_mm(p) } else { f64::INFINITY };
        cell_cache.insert(c, (free, wd));
        (free, wd)
    };

    let mut open: BinaryHeap<OpenItem> = BinaryHeap::new();
    let mut best_g: HashMap<((i32, i32, i32), u8), f64> = HashMap::new();
    let mut came_from: HashMap<((i32, i32, i32), u8), ((i32, i32, i32), u8)> = HashMap::new();

    let init_dir = 6_u8; // sentinel: no previous direction yet
    best_g.insert((start_c, init_dir), 0.0);
    open.push(OpenItem { f_cost: heuristic(start_c), g_cost: 0.0, cell: start_c, dir_idx: init_dir });

    let mut expansions = 0_usize;
    let mut goal_state: Option<((i32, i32, i32), u8)> = None;

    while let Some(cur) = open.pop() {
        if cur.cell == goal_c {
            goal_state = Some((cur.cell, cur.dir_idx));
            break;
        }
        if let Some(&known) = best_g.get(&(cur.cell, cur.dir_idx))
            && cur.g_cost > known + 1e-6
        {
            continue;
        }
        expansions += 1;
        if expansions > max_expansions {
            return Err(HarnessError::new(
                "harness.route.auto",
                format!(
                    "could not find collision-free path within {max_expansions} grid expansions \
                     (try widening clearance/bulkhead opening or adding a `via_clips` checkpoint)"
                ),
            ));
        }

        let cur_p = cell_pt(cur.cell);
        for (di, &(dx, dy, dz)) in DIRS.iter().enumerate() {
            let dir_u8 = di as u8;
            // Disallow immediate 180-degree reversal.
            if cur.dir_idx < 6 && (cur.dir_idx ^ 1) == dir_u8 {
                continue;
            }
            let nc = (cur.cell.0 + dx, cur.cell.1 + dy, cur.cell.2 + dz);
            if nc.0 < min_c.0 || nc.0 > max_c.0 || nc.1 < min_c.1 || nc.1 > max_c.1 || nc.2 < min_c.2 || nc.2 > max_c.2 {
                continue;
            }
            let (free, wd) = query_cell(field, nc);
            if !free {
                continue;
            }
            // Midpoint check prevents tunneling across thin sheet-metal walls or outer shell skins.
            let np = cell_pt(nc);
            let mid = Vec3::new((cur_p.x + np.x) * 0.5, (cur_p.y + np.y) * 0.5, (cur_p.z + np.z) * 0.5);
            if !field.is_free(mid, required_r * 0.92) {
                continue;
            }

            let turn_cost = if cur.dir_idx < 6 && cur.dir_idx != dir_u8 { turn_penalty_mm } else { 0.0 };
            // Gently penalize floating far away from chassis floors/walls/trays so cables tuck cleanly!
            let wall_cost = if wall_hug_weight > 0.0 && wd.is_finite() && wd > wall_hug_band_mm {
                wall_hug_weight * step * ((wd - wall_hug_band_mm) / 60.0).min(1.8)
            } else {
                0.0
            };
            // Admissible trunk attraction: cells outside `trunk_attract_band_mm` of existing
            // same-class trunks incur a gentle surcharge so compatible wires merge onto shared
            // raceway highways instead of scattering into lone parallel diagonals.
            let trunk_cost = if trunk_attract_weight > 0.0 && !trunk_attract_points.is_empty() {
                let mut td = f64::INFINITY;
                for &tp in trunk_attract_points {
                    let d = np.distance(tp);
                    if d < td {
                        td = d;
                    }
                }
                if td > trunk_attract_band_mm {
                    trunk_attract_weight * step * ((td - trunk_attract_band_mm) / 25.0).min(1.5)
                } else {
                    0.0
                }
            } else {
                0.0
            };
            let ng = cur.g_cost + step + turn_cost + wall_cost + trunk_cost;
            let key = (nc, dir_u8);
            if best_g.get(&key).is_none_or(|&prev| ng + 1e-6 < prev) {
                best_g.insert(key, ng);
                came_from.insert(key, (cur.cell, cur.dir_idx));
                open.push(OpenItem { f_cost: ng + heuristic(nc), g_cost: ng, cell: nc, dir_idx: dir_u8 });
            }
        }
    }

    let Some(mut state) = goal_state else {
        return Err(HarnessError::new("harness.route.auto", "no obstacle-free path connects start and end inside the shell/chassis constraints"));
    };

    // Reconstruct grid path.
    let mut rev_cells = vec![state.0];
    while let Some(&prev) = came_from.get(&state) {
        rev_cells.push(prev.0);
        state = prev;
    }
    rev_cells.reverse();

    // Collapse collinear runs to clean orthogonal corner vertices.
    let mut corners: Vec<Vec3> = Vec::new();
    corners.push(leg_start);
    for (idx, &c) in rev_cells.iter().enumerate() {
        let is_corner = if idx == 0 || idx + 1 == rev_cells.len() {
            true
        } else {
            let p = rev_cells[idx - 1];
            let n = rev_cells[idx + 1];
            (c.0 - p.0, c.1 - p.1, c.2 - p.2) != (n.0 - c.0, n.1 - c.1, n.2 - c.2)
        };
        if is_corner {
            let pt = cell_pt(c);
            if corners.last().is_none_or(|last| last.distance(pt) > step * 0.45) {
                corners.push(pt);
            }
        }
    }
    if corners.last().is_none_or(|last| last.distance(leg_end) > 1.0) {
        corners.push(leg_end);
    }

    // Gentle bend-safe corner spacing: drop tiny micro-jog waypoints that are closer than
    // `min_corner_gap` whenever skipping them stays strictly obstacle-free.
    let min_corner_gap = (step * 1.4).max(required_r * 1.6);
    let mut pruned: Vec<Vec3> = Vec::with_capacity(corners.len());
    pruned.push(corners[0]);
    let mut i = 1_usize;
    while i + 1 < corners.len() {
        let prev = *pruned.last().unwrap_or(&corners[0]);
        let cur = corners[i];
        let next = corners[i + 1];
        if (prev.distance(cur) < min_corner_gap || cur.distance(next) < min_corner_gap) && segment_is_free(field, prev, next, required_r, step * 0.5)
        {
            i += 1;
            continue;
        }
        pruned.push(cur);
        i += 1;
    }
    if let Some(&last) = corners.last()
        && pruned.last().is_none_or(|p| p.distance(last) > 0.5)
    {
        pruned.push(last);
    }

    // Option-A natural contour-hugging sweep smoothing: skip artificial 90° grid staircase corners
    // whenever the direct chord stays strictly obstacle-free AND remains within `wall_hug_band_mm`
    // of structural surfaces, eliminating jagged stair-steps on large-radius power/signal sweeps.
    if smooth_natural && pruned.len() >= 3 {
        let mut smoothed: Vec<Vec3> = Vec::with_capacity(pruned.len());
        let mut anchor_idx = 0_usize;
        smoothed.push(pruned[0]);
        while anchor_idx + 1 < pruned.len() {
            let mut next_idx = anchor_idx + 1;
            // Greedily look ahead for the furthest vertex reachable along a wall-hugging free chord.
            for cand in (anchor_idx + 2..pruned.len()).rev() {
                if segment_is_free(field, pruned[anchor_idx], pruned[cand], required_r, step * 0.5)
                    && segment_hugs_wall(field, pruned[anchor_idx], pruned[cand], wall_hug_band_mm + 4.0, step * 0.6)
                {
                    next_idx = cand;
                    break;
                }
            }
            smoothed.push(pruned[next_idx]);
            anchor_idx = next_idx;
        }
        pruned = smoothed;
    }

    Ok((pruned, expansions))
}

/// Automatically find an obstacle-free, shell-respecting, wall-hugging 3D waypoint path.
pub fn auto_route_segment<F: ObstacleField>(req: &AutoRouteRequest, field: &mut F) -> Result<AutoRouteResult> {
    if !req.bundle_od_mm.is_finite() || req.bundle_od_mm <= 0.0 {
        return Err(HarnessError::new("harness.route.auto", "bundle_od_mm must be positive"));
    }
    let mut wrapped = ConstrainedField {
        inner: field,
        keepout_zones: &req.keepout_zones,
        keep_inside_bounds: req.keep_inside_bounds,
    };
    let required_r = (req.bundle_od_mm * 0.5 + req.clearance_mm.max(0.0)).max(1.0);
    let span = req.start.distance(req.end).max(40.0);
    let step =
        if req.grid_step_mm.is_finite() && req.grid_step_mm >= 3.0 { req.grid_step_mm.clamp(3.0, 35.0) } else { (span / 28.0).clamp(8.0, 18.0) };

    // Anchor search grid origin at start stub tip so ports land cleanly on grid planes.
    let stub_start = match req.start_exit_dir.and_then(|d| d.normalized()) {
        Some(dir) if req.start_stub_mm > 0.0 => req.start + dir * (req.start_stub_mm + required_r * 0.35),
        _ => req.start,
    };
    let stub_end = match req.end_exit_dir.and_then(|d| d.normalized()) {
        Some(dir) if req.end_stub_mm > 0.0 => req.end + dir * (req.end_stub_mm + required_r * 0.35),
        _ => req.end,
    };

    let origin = stub_start;
    let min_c = (
        ((req.bounds_min.x - origin.x) / step).floor() as i32,
        ((req.bounds_min.y - origin.y) / step).floor() as i32,
        ((req.bounds_min.z - origin.z) / step).floor() as i32,
    );
    let max_c = (
        ((req.bounds_max.x - origin.x) / step).ceil() as i32,
        ((req.bounds_max.y - origin.y) / step).ceil() as i32,
        ((req.bounds_max.z - origin.z) / step).ceil() as i32,
    );

    let mut stops = Vec::with_capacity(req.via_points.len() + 2);
    stops.push(stub_start);
    stops.extend(req.via_points.iter().copied());
    stops.push(stub_end);

    let mut full_pts: Vec<Vec3> = Vec::new();
    let mut total_expansions = 0_usize;
    for win in stops.windows(2) {
        let (leg, exp) = route_leg_astar(
            &mut wrapped,
            win[0],
            win[1],
            required_r,
            step,
            origin,
            min_c,
            max_c,
            req.wall_hug_weight.clamp(0.0, 2.0),
            req.wall_hug_band_mm.max(required_r + 2.0),
            req.turn_penalty_mm.max(0.0),
            req.max_expansions.clamp(1_000, 120_000),
            req.smooth_natural,
            &req.trunk_attract_points,
            req.trunk_attract_weight.clamp(0.0, 2.0),
            req.trunk_attract_band_mm.max(required_r + 2.0),
        )?;
        total_expansions += exp;
        for pt in leg {
            if full_pts.last().is_none_or(|prev| prev.distance(pt) > 2.0) {
                full_pts.push(pt);
            }
        }
    }

    // Filter out waypoints too close to `start`, `end`, or `via_points` (clips already constrain
    // `via_points`, and port stubs already constrain `stub_start`/`stub_end`!).
    let stub_guard_start = (req.start_stub_mm + req.bundle_od_mm).max(step * 0.9);
    let stub_guard_end = (req.end_stub_mm + req.bundle_od_mm).max(step * 0.9);
    let mut interior: Vec<Vec3> = Vec::new();
    for pt in &full_pts {
        if pt.distance(req.start) < stub_guard_start || pt.distance(req.end) < stub_guard_end {
            continue;
        }
        if req.via_points.iter().any(|vp| vp.distance(*pt) < step * 1.1) {
            continue;
        }
        if interior.last().is_none_or(|prev| prev.distance(*pt) > step * 1.1) {
            interior.push(*pt);
        }
    }

    // Measure estimated length & wall-hugging fraction.
    let mut chain = Vec::with_capacity(interior.len() + 2);
    chain.push(req.start);
    chain.extend(interior.iter().copied());
    chain.push(req.end);
    let estimated_length_mm: f64 = chain.windows(2).map(|w| w[0].distance(w[1])).sum();

    let mut hugged = 0_usize;
    let mut total_samples = 0_usize;
    for w in chain.windows(2) {
        let d = w[0].distance(w[1]);
        let n = ((d / step).ceil() as usize).clamp(1, 32);
        for k in 0..=n {
            let t = (k as f64) / (n as f64);
            let p = Vec3::new(w[0].x + (w[1].x - w[0].x) * t, w[0].y + (w[1].y - w[0].y) * t, w[0].z + (w[1].z - w[0].z) * t);
            total_samples += 1;
            if wrapped.wall_distance_mm(p) <= req.wall_hug_band_mm + 4.0 {
                hugged += 1;
            }
        }
    }
    let wall_hugged_fraction = if total_samples > 0 { (hugged as f64) / (total_samples as f64) } else { 0.0 };

    Ok(AutoRouteResult { waypoints: interior, estimated_length_mm, expanded_nodes: total_expansions, wall_hugged_fraction, grid_step_mm: step })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simple analytical box-obstacle + enclosing shell field for unit testing.
    struct BoxWorld {
        shell_min: Vec3,
        shell_max: Vec3,
        obstacles: Vec<(Vec3, Vec3)>,
        floor_z: f64,
    }

    impl ObstacleField for BoxWorld {
        fn is_free(&mut self, pt: Vec3, r: f64) -> bool {
            // Stay strictly inside enclosing outer shell with margin `r`.
            if pt.x < self.shell_min.x + r
                || pt.x > self.shell_max.x - r
                || pt.y < self.shell_min.y + r
                || pt.y > self.shell_max.y - r
                || pt.z < self.shell_min.z + r
                || pt.z > self.shell_max.z - r
            {
                return false;
            }
            for &(lo, hi) in &self.obstacles {
                if pt.x >= lo.x - r && pt.x <= hi.x + r && pt.y >= lo.y - r && pt.y <= hi.y + r && pt.z >= lo.z - r && pt.z <= hi.z + r {
                    return false;
                }
            }
            true
        }

        fn wall_distance_mm(&mut self, pt: Vec3) -> f64 {
            let d_floor = (pt.z - self.floor_z).abs();
            let d_walls = (pt.x - self.shell_min.x)
                .abs()
                .min((self.shell_max.x - pt.x).abs())
                .min((pt.y - self.shell_min.y).abs())
                .min((self.shell_max.y - pt.y).abs());
            d_floor.min(d_walls)
        }
    }

    #[test]
    fn routes_around_central_battery_while_staying_inside_outer_shell() {
        let mut world = BoxWorld {
            shell_min: Vec3::new(-120.0, -100.0, 0.0),
            shell_max: Vec3::new(120.0, 100.0, 140.0),
            // Giant battery block sitting directly between start and end!
            obstacles: vec![(Vec3::new(-45.0, -55.0, 0.0), Vec3::new(45.0, 55.0, 110.0))],
            floor_z: 0.0,
        };
        let req = AutoRouteRequest {
            start: Vec3::new(-95.0, 0.0, 20.0),
            start_exit_dir: Some(Vec3::X),
            start_stub_mm: 10.0,
            end: Vec3::new(95.0, 0.0, 20.0),
            end_exit_dir: Some(Vec3::new(-1.0, 0.0, 0.0)),
            end_stub_mm: 10.0,
            bundle_od_mm: 8.0,
            clearance_mm: 4.0,
            grid_step_mm: 10.0,
            bounds_min: world.shell_min,
            bounds_max: world.shell_max,
            ..Default::default()
        };
        let res = auto_route_segment(&req, &mut world).expect("path around battery inside shell should succeed");
        assert!(!res.waypoints.is_empty(), "must produce waypoints detoured around battery");
        assert!(res.wall_hugged_fraction > 0.5, "should hug floor/walls rather than float, got {}", res.wall_hugged_fraction);
        for wp in &res.waypoints {
            assert!(world.is_free(*wp, 8.0), "waypoint {wp:?} violated obstacle or outer shell margin");
        }
    }

    #[test]
    fn avoids_keepout_zone_and_stays_within_bounds_with_natural_smoothing() {
        let mut world = BoxWorld {
            shell_min: Vec3::new(-140.0, -120.0, 0.0),
            shell_max: Vec3::new(140.0, 120.0, 140.0),
            obstacles: vec![],
            floor_z: 0.0,
        };
        let keepout = (Vec3::new(-30.0, -30.0, 0.0), Vec3::new(30.0, 30.0, 80.0));
        let bounds = (Vec3::new(-120.0, -100.0, 0.0), Vec3::new(120.0, 100.0, 100.0));
        let req = AutoRouteRequest {
            start: Vec3::new(-95.0, 0.0, 14.0),
            start_exit_dir: Some(Vec3::X),
            start_stub_mm: 8.0,
            end: Vec3::new(95.0, 0.0, 14.0),
            end_exit_dir: Some(Vec3::new(-1.0, 0.0, 0.0)),
            end_stub_mm: 8.0,
            bundle_od_mm: 8.0,
            clearance_mm: 3.0,
            grid_step_mm: 10.0,
            bounds_min: world.shell_min,
            bounds_max: world.shell_max,
            keepout_zones: vec![keepout],
            keep_inside_bounds: Some(bounds),
            smooth_natural: true,
            ..Default::default()
        };
        let res = auto_route_segment(&req, &mut world).expect("route around keepout should succeed");
        assert!(!res.waypoints.is_empty(), "must detour around PCB/heatsink keepout");
        for wp in &res.waypoints {
            let inside_keepout = wp.x > keepout.0.x - 6.0
                && wp.x < keepout.1.x + 6.0
                && wp.y > keepout.0.y - 6.0
                && wp.y < keepout.1.y + 6.0
                && wp.z > keepout.0.z - 6.0
                && wp.z < keepout.1.z + 6.0;
            assert!(!inside_keepout, "waypoint {wp:?} intruded into keepout zone");
            assert!(
                wp.x >= bounds.0.x + 6.0 && wp.x <= bounds.1.x - 6.0 && wp.y >= bounds.0.y + 6.0 && wp.y <= bounds.1.y - 6.0,
                "waypoint {wp:?} escaped keep_inside_bounds"
            );
        }
    }

    #[test]
    fn attracts_compatible_route_onto_existing_trunk_corridor() {
        let mut world = BoxWorld {
            shell_min: Vec3::new(-160.0, -100.0, 0.0),
            shell_max: Vec3::new(160.0, 100.0, 120.0),
            obstacles: vec![],
            floor_z: 0.0,
        };
        // Existing same-class horizontal highway along Y = +55, Z = 14.
        let trunk_pts: Vec<Vec3> = (-120..=120).step_by(12).map(|x| Vec3::new(f64::from(x), 55.0, 14.0)).collect();
        let req = AutoRouteRequest {
            start: Vec3::new(-110.0, 10.0, 14.0),
            start_exit_dir: Some(Vec3::Y),
            start_stub_mm: 6.0,
            end: Vec3::new(110.0, 10.0, 14.0),
            end_exit_dir: Some(Vec3::Y),
            end_stub_mm: 6.0,
            bundle_od_mm: 6.0,
            clearance_mm: 2.0,
            grid_step_mm: 10.0,
            bounds_min: world.shell_min,
            bounds_max: world.shell_max,
            wall_hug_weight: 0.2,
            turn_penalty_mm: 8.0,
            smooth_natural: false,
            trunk_attract_points: trunk_pts,
            trunk_attract_weight: 1.5,
            trunk_attract_band_mm: 12.0,
            ..Default::default()
        };
        let res = auto_route_segment(&req, &mut world).expect("trunk-attracted route should succeed");
        assert!(
            res.waypoints.iter().any(|w| w.y >= 35.0),
            "route should pull toward existing Y=55 trunk corridor, got {:?}",
            res.waypoints
        );
    }
}
