//! Exact minimum bend-radius certification on cubic Bézier spans via outward-rounded interval
//! arithmetic (`solidcraft_math::interval::Ivl`) and branch-and-bound subdivision.
//!
//! No display meshes or blind uniform sampling are used: every reported `R_min` is certified by
//! subdividing `[0, 1]` using exact de Casteljau Bézier splits until the certified curvature upper
//! bound agrees with the attained maximum curvature to `< 0.1 mm` in radius.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use cad_values::Vec3;
use solidcraft_math::interval::Ivl;
use solidcraft_math::prelude::*;

/// Maximum branch-and-bound subdivisions per cubic Bézier span (guards degenerate cusps).
const MAX_SUBDIVISIONS: usize = 2048;
/// Target radius-certification precision (mm).
const RADIUS_TOL_MM: f64 = 0.05;
/// Curvature below this threshold (1/mm, i.e. radius > 1e6 mm) is treated as straight.
const STRAIGHT_KAPPA: f64 = 1e-6;

/// Certified minimum bend radius on a cubic Bézier span (or straight line).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BendCertification {
    /// Certified lower bound on minimum radius of curvature `R_min` (mm); `f64::INFINITY` if straight.
    pub min_radius_mm: f64,
    /// Attained point-evaluated radius at `worst_t` (mm).
    pub attained_radius_mm: f64,
    /// Parameter `t in [0, 1]` on the cubic Bézier where sharpest curvature occurs.
    pub worst_t: f64,
    /// 3D world position `B(worst_t)` of the tightest bend.
    pub worst_point: Vec3,
    /// Whether the span had a near-zero tangent speed (cusp / degenerate control polygon).
    pub has_cusp: bool,
}

/// Evaluate cubic Bézier position `B(t)`, first derivative `B'(t)`, and second derivative `B''(t)`.
pub fn eval_cubic(ctrl: &[Vec3; 4], t: f64) -> (Vec3, Vec3, Vec3) {
    let u = 1.0 - t;
    let [p0, p1, p2, p3] = *ctrl;
    let pos = p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t);
    let d0 = p1 - p0;
    let d1 = p2 - p1;
    let d2 = p3 - p2;
    let dp = (d0 * (u * u) + d1 * (2.0 * u * t) + d2 * (t * t)) * 3.0;
    let ddp = ((d1 - d0) * u + (d2 - d1) * t) * 6.0;
    (pos, dp, ddp)
}

/// Exact point curvature `kappa(t) = ||B'(t) x B''(t)|| / ||B'(t)||^3`.
pub fn point_curvature(ctrl: &[Vec3; 4], t: f64) -> Option<f64> {
    let (_, dp, ddp) = eval_cubic(ctrl, t);
    let speed_sq = dp.dot(dp);
    if !(speed_sq > 1e-18) {
        return None;
    }
    let speed = speed_sq.sqrt();
    let cross_norm = dp.cross(ddp).length();
    let kappa = cross_norm / (speed_sq * speed);
    kappa.is_finite().then_some(kappa)
}

/// Exact de Casteljau midpoint split of a cubic Bézier into left and right halves.
fn split_cubic_mid(ctrl: &[Vec3; 4]) -> ([Vec3; 4], [Vec3; 4]) {
    let [p0, p1, p2, p3] = *ctrl;
    let q0 = (p0 + p1) * 0.5;
    let q1 = (p1 + p2) * 0.5;
    let q2 = (p2 + p3) * 0.5;
    let r0 = (q0 + q1) * 0.5;
    let r1 = (q1 + q2) * 0.5;
    let mid = (r0 + r1) * 0.5;
    ([p0, q0, r0, mid], [mid, r1, q2, p3])
}

/// Interval vector in 3D using outward-rounded [`Ivl`].
#[derive(Clone, Copy)]
struct Ivl3 {
    x: Ivl,
    y: Ivl,
    z: Ivl,
}

impl Ivl3 {
    fn hull_slice(pts: &[Vec3]) -> Self {
        let mut x = Ivl::from(pts[0].x);
        let mut y = Ivl::from(pts[0].y);
        let mut z = Ivl::from(pts[0].z);
        for p in &pts[1..] {
            x = x.hull(Ivl::from(p.x));
            y = y.hull(Ivl::from(p.y));
            z = z.hull(Ivl::from(p.z));
        }
        Self { x, y, z }
    }

    fn cross(self, o: Self) -> Self {
        Self { x: self.y * o.z - self.z * o.y, y: self.z * o.x - self.x * o.z, z: self.x * o.y - self.y * o.x }
    }

    fn norm_sq(self) -> Ivl {
        let sq = |v: Ivl| {
            let p = v * v;
            if v.lo <= 0.0 && v.hi >= 0.0 { Ivl::new(0.0, p.hi) } else { Ivl::new(p.lo.max(0.0), p.hi) }
        };
        sq(self.x) + sq(self.y) + sq(self.z)
    }
}

/// Certified upper bound on curvature `kappa` over a sub-Bézier `sub` (using Bernstein convex hull).
///
/// Notice scaling invariance: subdividing a Bézier by factor `1/2` scales `B'` by `1/2` and `B''`
/// by `1/4`, so `||B' x B''|| / ||B'||^3` is invariant — we compute curvature directly on the
/// sub-Bézier's own `[0, 1]` parameter!
fn curvature_upper_bound(sub: &[Vec3; 4]) -> f64 {
    let d0 = (sub[1] - sub[0]) * 3.0;
    let d1 = (sub[2] - sub[1]) * 3.0;
    let d2 = (sub[3] - sub[2]) * 3.0;
    let e0 = (d1 - d0) * 2.0;
    let e1 = (d2 - d1) * 2.0;

    let dp_box = Ivl3::hull_slice(&[d0, d1, d2]);
    let ddp_box = Ivl3::hull_slice(&[e0, e1]);

    let speed_sq = dp_box.norm_sq();
    if !(speed_sq.lo > 1e-18) {
        return f64::INFINITY;
    }
    let cross_sq = dp_box.cross(ddp_box).norm_sq();
    let cross_norm = cross_sq.sqrt();
    let speed = speed_sq.sqrt();
    let denom = speed_sq * speed;
    if !(denom.lo > 1e-24) {
        return f64::INFINITY;
    }
    let kappa = cross_norm / denom;
    if kappa.hi.is_finite() { kappa.hi.max(0.0) } else { f64::INFINITY }
}

/// Priority-queue node for branch-and-bound curvature maximization.
struct Node {
    upper_kappa: f64,
    t0: f64,
    t1: f64,
    ctrl: [Vec3; 4],
}

impl PartialEq for Node {
    fn eq(&self, other: &Self) -> bool {
        self.upper_kappa.to_bits() == other.upper_kappa.to_bits()
    }
}
impl Eq for Node {}
impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        self.upper_kappa.total_cmp(&other.upper_kappa)
    }
}

/// Certify the exact minimum bend radius on a cubic Bézier span `ctrl`.
pub fn certify_cubic_bend_radius(ctrl: &[Vec3; 4]) -> BendCertification {
    // Check endpoints and midpoint first to get an immediate lower bound on max curvature.
    let mut best_kappa = 0.0_f64;
    let mut best_t = 0.5_f64;
    let mut has_cusp = false;

    for &t in &[0.0_f64, 0.25, 0.5, 0.75, 1.0] {
        match point_curvature(ctrl, t) {
            Some(k) if k > best_kappa => {
                best_kappa = k;
                best_t = t;
            }
            None => has_cusp = true,
            _ => {}
        }
    }

    let root_upper = curvature_upper_bound(ctrl);
    if root_upper <= STRAIGHT_KAPPA {
        let (pt, _, _) = eval_cubic(ctrl, 0.5);
        return BendCertification { min_radius_mm: f64::INFINITY, attained_radius_mm: f64::INFINITY, worst_t: 0.5, worst_point: pt, has_cusp: false };
    }

    let mut heap = BinaryHeap::new();
    heap.push(Node { upper_kappa: root_upper, t0: 0.0, t1: 1.0, ctrl: *ctrl });

    let mut certified_upper = root_upper;
    let mut iters = 0_usize;

    while let Some(top) = heap.pop() {
        certified_upper = top.upper_kappa;
        if top.upper_kappa <= best_kappa {
            certified_upper = best_kappa;
            break;
        }
        // Check if radius gap is already within RADIUS_TOL_MM.
        if top.upper_kappa.is_finite() && best_kappa > STRAIGHT_KAPPA {
            let r_lo = 1.0 / top.upper_kappa;
            let r_hi = 1.0 / best_kappa;
            if (r_hi - r_lo) <= RADIUS_TOL_MM {
                break;
            }
        }
        if iters >= MAX_SUBDIVISIONS || (top.t1 - top.t0) < 1e-10 {
            if !top.upper_kappa.is_finite() {
                has_cusp = true;
            }
            break;
        }
        iters += 1;

        let mid = 0.5 * (top.t0 + top.t1);
        match point_curvature(ctrl, mid) {
            Some(k) if k > best_kappa => {
                best_kappa = k;
                best_t = mid;
            }
            None => has_cusp = true,
            _ => {}
        }

        let (left, right) = split_cubic_mid(&top.ctrl);
        let ul = curvature_upper_bound(&left);
        if ul > best_kappa {
            heap.push(Node { upper_kappa: ul, t0: top.t0, t1: mid, ctrl: left });
        }
        let ur = curvature_upper_bound(&right);
        if ur > best_kappa {
            heap.push(Node { upper_kappa: ur, t0: mid, t1: top.t1, ctrl: right });
        }
    }

    let worst_kappa = certified_upper.max(best_kappa);
    let min_radius_mm = if has_cusp && !worst_kappa.is_finite() {
        0.0
    } else if worst_kappa <= STRAIGHT_KAPPA {
        f64::INFINITY
    } else {
        1.0 / worst_kappa
    };
    let attained_radius_mm = if best_kappa <= STRAIGHT_KAPPA { f64::INFINITY } else { 1.0 / best_kappa };
    let (worst_point, _, _) = eval_cubic(ctrl, best_t);

    BendCertification { min_radius_mm, attained_radius_mm, worst_t: best_t, worst_point, has_cusp }
}

/// Certify minimum bend radius across a sequence of cubic Bézier spans (straight lines are ignored).
pub fn certify_spans_bend_radius(beziers: &[[Vec3; 4]]) -> BendCertification {
    let mut worst =
        BendCertification { min_radius_mm: f64::INFINITY, attained_radius_mm: f64::INFINITY, worst_t: 0.0, worst_point: Vec3::ZERO, has_cusp: false };
    for span in beziers {
        let cert = certify_cubic_bend_radius(span);
        if cert.min_radius_mm < worst.min_radius_mm || (cert.has_cusp && !worst.has_cusp) {
            worst = cert;
        }
    }
    worst
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_cubic_is_infinite_radius() {
        let ctrl = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 0.0, 0.0)];
        let cert = certify_cubic_bend_radius(&ctrl);
        assert!(cert.min_radius_mm.is_infinite());
        assert!(!cert.has_cusp);
    }

    #[test]
    fn quarter_circle_approximation_radius_certified() {
        // Standard kappa = 4*(sqrt(2)-1)/3 ≈ 0.5522847498 for a quarter-circle of radius R = 50 mm.
        let r = 50.0;
        let k = 4.0 * (2.0_f64.sqrt() - 1.0) / 3.0;
        let ctrl = [Vec3::new(r, 0.0, 0.0), Vec3::new(r, r * k, 0.0), Vec3::new(r * k, r, 0.0), Vec3::new(0.0, r, 0.0)];
        let cert = certify_cubic_bend_radius(&ctrl);
        assert!((cert.min_radius_mm - r).abs() < 0.6, "got {}", cert.min_radius_mm);
        assert!(cert.min_radius_mm <= cert.attained_radius_mm + 1e-6);
    }

    #[test]
    fn tight_hairpin_caught_accurately() {
        // Sharp U-turn with 10 mm width -> bend radius ~5 mm.
        let ctrl = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 15.0, 0.0), Vec3::new(10.0, 15.0, 0.0), Vec3::new(10.0, 0.0, 0.0)];
        let cert = certify_cubic_bend_radius(&ctrl);
        assert!(cert.min_radius_mm < 10.0, "expected tight hairpin < 10 mm, got {}", cert.min_radius_mm);
        assert!(cert.min_radius_mm > 1.0);
    }
}
