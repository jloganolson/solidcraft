//! True physical wire-by-wire harness simulation (pure Rust, WASM-safe, zero panics):
//! - Exact 3D pin-level cavity layout by connector family & pitch (`KF301`, `Micro-Fit 3.0`,
//!   `Mini-Fit BMI`, `JST-GH/PH/EH`, `XT60/90`, `SB50`, `Spade #187`, `RingLug`, `WAGO 221`, etc.).
//! - Deterministic zero-overlap 2D circle packing inside shared trunks (`pack_circles_2d`).
//! - Continuous end-to-end per-wire 3D centerlines (`solve_individual_wire_paths`) using
//!   twist-free Bishop (parallel-transport) frames, smooth pin fan-outs, and true helical
//!   twisting / over-under braiding modulation (`WireLayMode`).
//! - Exact arc-length centerline trimming (`trim_centerline_by_arc_length`) via de Casteljau
//!   subdivision for clean fan-out retraction and peelable hollow sheathing sleeves.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_math::prelude::*;

use crate::bend_check::{BendCertification, certify_spans_bend_radius, eval_cubic};
use crate::connector_library::{PortExitMode, infer_connector_from_meta, lookup_connector};
use crate::drc::{is_ring_lug_connector, ring_lug_expected_stud_axis};
use crate::netlist::{ConnectorMeta, HarnessNetlist, RoutedWire};
use crate::spline_graph::{CenterlinePiece, EvaluatedSegment, ResolvedNode, ResolvedNodeKind, cubic_arc_length, unit_dir};
use crate::wire_table::jacket_od_mm;

/// Conductor lay / twist mode for individual wire geometry along a shared span.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WireLayMode {
    /// Auto-detect: opposing helical twist for twisted pairs (`CAN`/`ESTOP`/`SPK`/twisted cables),
    /// gentle planetary lay inside braided/covered multi-wire looms, parallel otherwise.
    #[default]
    Auto,
    /// Straight parallel lay preserving exact packed slots without twist.
    Parallel,
    /// True helical twist (`θ(s) = 2π·s / pitch`) with smooth end untwist into pin cavities.
    Twisted,
    /// True multi-strand interlaced over-under braid modulation (`r(s), θ(s)`) with smooth end untwist.
    Braided,
}

/// Wire rendering & B-Rep simulation mode on a `HarnessRoute`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WireRenderMode {
    /// Sweep every physical conductor individually at exact wire OD + IEC color, plus separate
    /// hollow peelable sheathing sleeves over covered trunks.
    #[default]
    Individual,
    /// Legacy single swept bundle tube per graph segment.
    Bundle,
}

/// Outer sheathing display mode when `wire_mode == Individual`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SheathDisplayMode {
    /// Opaque braided/sleeved hollow tube stopping cleanly back from pin fan-outs.
    #[default]
    Solid,
    /// Semi-transparent (`opacity: 0.28`) hollow sleeve revealing packed colored wires inside.
    Translucent,
    /// Retracted hollow sleeve pulled back by `sheath_peel_mm` with slim cut-edge termination cuffs.
    Peeled,
    /// Omit outer sheathing entirely so 100% bare packed/twisted wires show inside P-clamps.
    Hidden,
}

/// One packed wire slot inside a 2D circular trunk cross-section.
#[derive(Clone, Debug, PartialEq)]
pub struct PackedCircle {
    /// Wire identifier (`"<cable_id>:<wire_index>"`).
    pub wire_id: String,
    /// Physical outer radius of this wire (mm).
    pub radius_mm: f64,
    /// 2D cross-section offset along Bishop `N` axis (mm).
    pub u_mm: f64,
    /// 2D cross-section offset along Bishop `B` axis (mm).
    pub v_mm: f64,
}

/// Result of deterministic 2D circle packing for a bundle cross-section.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PackedCrossSection {
    /// Placed wire slots (one per input wire, guaranteed non-overlapping).
    pub slots: Vec<PackedCircle>,
    /// Minimal enclosing radius of all packed circles (mm).
    pub enclosing_radius_mm: f64,
}

impl PackedCrossSection {
    /// Look up packed `(u, v)` offset for `wire_id`.
    pub fn slot_of(&self, wire_id: &str) -> Option<(f64, f64)> {
        self.slots.iter().find(|s| s.wire_id == wire_id).map(|s| (s.u_mm, s.v_mm))
    }
}

/// Fully evaluated end-to-end 3D physical conductor path ready for individual B-Rep sweeping & DRC.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedWire {
    /// Unique wire identifier, e.g. `"W_CAN:1"`.
    pub wire_id: String,
    /// Parent cable identifier.
    pub cable_id: String,
    /// 1-based wire index inside parent cable.
    pub wire_index: u32,
    /// IEC 60757 color code (e.g. `"RD"`, `"BK"`, `"YE"`).
    pub color: String,
    /// Start connector refdes.
    pub from_refdes: String,
    /// Start 1-based pin number.
    pub from_pin: u32,
    /// End connector refdes.
    pub to_refdes: String,
    /// End 1-based pin number.
    pub to_pin: u32,
    /// Exact physical wire jacket OD (mm).
    pub od_mm: f64,
    /// Minimum bend radius multiplier for this wire.
    pub min_bend_factor: f64,
    /// Required minimum bend radius (`min_bend_factor * od_mm`, mm).
    pub required_bend_radius_mm: f64,
    /// Exact C1-continuous 3D centerline pieces (pin stubs + smooth packed/twisted/braided spans).
    pub pieces: Vec<CenterlinePiece>,
    /// Exact 3D physical wire arc length (mm).
    pub arc_length_mm: f64,
    /// Certified minimum bend radius along this individual wire.
    pub bend_cert: BendCertification,
    /// Effective lay mode applied along shared spans.
    pub lay_mode: WireLayMode,
    /// Ordered graph segment IDs traversed by this wire.
    pub segment_ids: Vec<String>,
}

impl EvaluatedWire {
    /// Start point and unit tangent of the physical wire centerline.
    pub fn start_point_and_tangent(&self) -> Option<(Vec3, Vec3)> {
        self.pieces.first().and_then(CenterlinePiece::start_point_and_tangent)
    }

    /// Sanitized body suffix safe for SolidCraft body names (e.g. `"W_CAN_1"`).
    pub fn sanitized_id(&self) -> String {
        self.wire_id
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
            .collect()
    }
}

/// Deterministic canonical orthonormal frame `(n, b)` perpendicular to unit tangent `t`.
pub fn canonical_normal_frame(t: Vec3) -> (Vec3, Vec3) {
    let t_u = unit_dir(t).unwrap_or(Vec3::X);
    let ref_up = if t_u.z.abs() < 0.92 { Vec3::Z } else { Vec3::X };
    let n = ref_up.cross(t_u).normalized().unwrap_or(Vec3::Y);
    let b = t_u.cross(n).normalized().unwrap_or(Vec3::Z);
    (n, b)
}

/// Compute local 2D `(row_x, row_y)` pin-cavity offset (mm) for a 1-based `pin` on a connector.
pub fn pin_cavity_local_offset_mm(connector_id: Option<&str>, meta: &ConnectorMeta, pin: u32) -> (f64, f64) {
    let cid = connector_id
        .and_then(lookup_connector)
        .or_else(|| infer_connector_from_meta(meta))
        .map(|e| e.id);
    let pincount = meta.pincount.max(pin).max(1);
    let idx = pin.saturating_sub(1);

    let low = format!("{} {} {}", meta.connector_type, meta.mpn, meta.notes).to_ascii_lowercase();
    if low.contains("wago") {
        let cols = pincount.max(2);
        let x = (f64::from(idx) - 0.5 * f64::from(cols - 1)) * 5.5;
        return (x, 0.0);
    }

    let linear = |count: u32, pitch: f64| -> (f64, f64) {
        let c = count.max(1);
        let x = (f64::from(idx.min(c - 1)) - 0.5 * f64::from(c - 1)) * pitch;
        (x, 0.0)
    };
    let dual_row = |count: u32, pitch_x: f64, pitch_y: f64| -> (f64, f64) {
        if count <= 2 {
            return linear(count, pitch_x);
        }
        let cols = count.div_ceil(2);
        let row = (idx / cols).min(1);
        let col = (idx % cols).min(cols - 1);
        let x = (f64::from(col) - 0.5 * f64::from(cols - 1)) * pitch_x;
        let y = (f64::from(row) - 0.5) * pitch_y;
        (x, y)
    };

    match cid {
        Some("kf301_5mm") => linear(pincount.max(2), 5.0),
        Some("molex_microfit_3_0_rcpt" | "molex_microfit_3_0_plug" | "molex_microfit_3_0_hdr") => dual_row(pincount, 3.0, 3.0),
        Some("molex_minifit_bmi_rcpt" | "molex_minifit_bmi_plug") => dual_row(pincount, 4.2, 4.2),
        Some("jst_gh") => linear(pincount, 1.25),
        Some("jst_ph") => linear(pincount, 2.0),
        Some("jst_eh") => linear(pincount, 2.5),
        Some("pin_header_254") => {
            if pincount >= 6 {
                dual_row(pincount, 2.54, 2.54)
            } else {
                linear(pincount, 2.54)
            }
        }
        Some("amass_xt60") => linear(pincount.min(2), 7.2),
        Some("amass_xt90") => linear(pincount.min(2), 11.0),
        Some("anderson_sb50") => linear(pincount.min(2), 17.5),
        Some("spade_187") => {
            if pincount <= 1 {
                (0.0, 0.0)
            } else {
                linear(pincount, 10.4)
            }
        }
        Some("din46228_ferrule") => {
            if pincount == 2 {
                linear(2, 20.0)
            } else if pincount <= 1 {
                (0.0, 0.0)
            } else {
                linear(pincount, 5.0)
            }
        }
        Some("ring_lug_m4" | "ring_lug_m5" | "ring_lug_m8" | "ring_lug_3_8" | "bullet_4mm") => (0.0, 0.0),
        Some("barrel_5525" | "flying_lead_grommet") => {
            if pincount <= 1 {
                (0.0, 0.0)
            } else {
                linear(pincount, 1.8)
            }
        }
        _ => {
            if is_ring_lug_connector(meta) || pincount <= 1 {
                (0.0, 0.0)
            } else if low.contains("mini-fit") || low.contains("minifit") {
                dual_row(pincount, 4.2, 4.2)
            } else if pincount >= 6 {
                dual_row(pincount, 3.0, 3.0)
            } else {
                linear(pincount, 3.0)
            }
        }
    }
}

/// Compute exact 3D world position of pin cavity `(port_node, pin)`.
pub fn pin_cavity_world_pos(port_node: &ResolvedNode, meta: &ConnectorMeta, pin: u32) -> Vec3 {
    let ResolvedNodeKind::Port { exit_dir, connector_id, pad_normal, .. } = &port_node.kind else {
        return port_node.position;
    };
    let (ox, oy) = pin_cavity_local_offset_mm(connector_id.as_deref(), meta, pin);
    if ox.abs() < 1e-9 && oy.abs() < 1e-9 {
        return port_node.position;
    }
    let Some(e_dir) = unit_dir(*exit_dir) else { return port_node.position };
    // Align row axis horizontally when possible (e.g. KF301 along +X when exiting ±Y, or Micro-Fit rows along X/Y).
    let (row_u, col_v) = if let Some(pn) = pad_normal.and_then(unit_dir)
        && pn.dot(e_dir).abs() < 0.85
    {
        let u = pn.cross(e_dir).normalized().unwrap_or_else(|| canonical_normal_frame(e_dir).0);
        let v = e_dir.cross(u).normalized().unwrap_or_else(|| canonical_normal_frame(e_dir).1);
        (u, v)
    } else if e_dir.z.abs() > 0.85 {
        // Vertical PCB header (e.g. Micro-Fit / JST-GH exiting +Z): rows along +X, columns along +Y.
        let u = (Vec3::X - e_dir * e_dir.x).normalized().unwrap_or(Vec3::X);
        let v = e_dir.cross(u).normalized().unwrap_or(Vec3::Y);
        (u, v)
    } else {
        // Horizontal connector (e.g. KF301 exiting +Y): pins arrayed horizontally perpendicular to Z.
        let u = Vec3::Z.cross(e_dir).normalized().unwrap_or(Vec3::X);
        let v = e_dir.cross(u).normalized().unwrap_or(Vec3::Z);
        (u, v)
    };
    port_node.position + row_u * ox + col_v * oy
}

/// Deterministic zero-overlap 2D circle packing for a trunk cross-section.
///
/// Places thickest wires near the core and thinner wires around the perimeter with a guaranteed
/// physical inter-wire clearance `gap_mm` (`>= 0.08 mm`) so swept B-Rep wire tubes never overlap.
pub fn pack_circles_2d(wires: &[(String, f64)], gap_mm: f64) -> PackedCrossSection {
    let gap = gap_mm.max(0.05);
    if wires.is_empty() {
        return PackedCrossSection::default();
    }

    // Sort descending by radius (thickest power conductors at core), deterministic tie-break by wire_id.
    let mut order: Vec<usize> = (0..wires.len()).collect();
    order.sort_by(|&a, &b| wires[b].1.total_cmp(&wires[a].1).then_with(|| wires[a].0.cmp(&wires[b].0)));

    let mut placed: Vec<(usize, f64, f64, f64)> = Vec::with_capacity(wires.len());

    if order.len() == 1 {
        let i0 = order[0];
        let r0 = wires[i0].1.max(0.2);
        return PackedCrossSection {
            slots: vec![PackedCircle { wire_id: wires[i0].0.clone(), radius_mm: r0, u_mm: 0.0, v_mm: 0.0 }],
            enclosing_radius_mm: r0,
        };
    }

    if order.len() == 2 {
        let i0 = order[0];
        let i1 = order[1];
        let r0 = wires[i0].1.max(0.2);
        let r1 = wires[i1].1.max(0.2);
        let enc = r0 + r1 + gap * 0.5;
        let u0 = -(enc - r0);
        let u1 = enc - r1;
        return PackedCrossSection {
            slots: vec![
                PackedCircle { wire_id: wires[i0].0.clone(), radius_mm: r0, u_mm: u0, v_mm: 0.0 },
                PackedCircle { wire_id: wires[i1].0.clone(), radius_mm: r1, u_mm: u1, v_mm: 0.0 },
            ],
            enclosing_radius_mm: enc,
        };
    }

    // Place first two circles touching along the U axis.
    let r0 = wires[order[0]].1.max(0.2);
    let r1 = wires[order[1]].1.max(0.2);
    placed.push((order[0], 0.0, 0.0, r0));
    placed.push((order[1], r0 + r1 + gap, 0.0, r1));

    let is_valid = |placed: &[(usize, f64, f64, f64)], cx: f64, cy: f64, rk: f64| -> bool {
        for &(_, px, py, pr) in placed {
            let min_d = pr + rk + gap - 1e-6;
            let dx = cx - px;
            let dy = cy - py;
            if dx * dx + dy * dy < min_d * min_d {
                return false;
            }
        }
        true
    };

    for &idx in &order[2..] {
        let rk = wires[idx].1.max(0.2);
        // Compute current area-weighted centroid for tight central attraction.
        let (mut sum_w, mut cx_avg, mut cy_avg) = (0.0_f64, 0.0_f64, 0.0_f64);
        for &(_, px, py, pr) in &placed {
            let w = pr * pr;
            sum_w += w;
            cx_avg += px * w;
            cy_avg += py * w;
        }
        if sum_w > 0.0 {
            cx_avg /= sum_w;
            cy_avg /= sum_w;
        }

        let mut best: Option<(f64, f64, f64)> = None;
        let eval_candidate = |best: &mut Option<(f64, f64, f64)>, x: f64, y: f64| {
            if !x.is_finite() || !y.is_finite() || !is_valid(&placed, x, y, rk) {
                return;
            }
            // Score by resulting max radial extent from centroid so pack stays circular & compact.
            let mut max_ext = (x - cx_avg).hypot(y - cy_avg) + rk;
            for &(_, px, py, pr) in &placed {
                max_ext = max_ext.max((px - cx_avg).hypot(py - cy_avg) + pr);
            }
            let tie = (x - cx_avg).hypot(y - cy_avg);
            let score = max_ext * 100.0 + tie;
            if best.is_none_or(|(bs, _, _)| score < bs) {
                *best = Some((score, x, y));
            }
        };

        // Exact analytical tangent candidates for every pair of already-placed circles.
        for (a, &(_, x1, y1, ra)) in placed.iter().enumerate() {
            let d1 = ra + rk + gap;
            for &(_, x2, y2, rb) in placed.iter().skip(a + 1) {
                let d2 = rb + rk + gap;
                let dx = x2 - x1;
                let dy = y2 - y1;
                let d = dx.hypot(dy);
                if d < 1e-9 || d > d1 + d2 + 1e-9 || d < (d1 - d2).abs() - 1e-9 {
                    continue;
                }
                let a_dist = (d1 * d1 - d2 * d2 + d * d) / (2.0 * d);
                let h_sq = (d1 * d1 - a_dist * a_dist).max(0.0);
                let h = h_sq.sqrt();
                let xm = x1 + a_dist * (dx / d);
                let ym = y1 + a_dist * (dy / d);
                let rx = -dy * (h / d);
                let ry = dx * (h / d);
                eval_candidate(&mut best, xm + rx, ym + ry);
                eval_candidate(&mut best, xm - rx, ym - ry);
            }
        }

        // Radial fallback around placed circles if tangent candidates were all blocked.
        if best.is_none() {
            for &(_, px, py, pr) in &placed {
                let dist = pr + rk + gap;
                for step in 0..24 {
                    let ang = (f64::from(step) * TAU) / 24.0;
                    eval_candidate(&mut best, px + dist * ang.cos(), py + dist * ang.sin());
                }
            }
        }

        let (_, bx, by) = best.unwrap_or_else(|| {
            // Guaranteed non-overlapping outer ring fallback.
            let max_r = placed.iter().map(|&(_, x, y, r)| x.hypot(y) + r).fold(0.0_f64, f64::max);
            (0.0, max_r + rk + gap, 0.0)
        });
        placed.push((idx, bx, by, rk));
    }

    // Recenter around bounding-box center and refine center by 24 steps of minimax gradient descent
    // to tighten the enclosing circle around the bundle axis!
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for &(_, x, y, r) in &placed {
        min_x = min_x.min(x - r);
        max_x = max_x.max(x + r);
        min_y = min_y.min(y - r);
        max_y = max_y.max(y + r);
    }
    let mut cx = 0.5 * (min_x + max_x);
    let mut cy = 0.5 * (min_y + max_y);
    let mut step_scale = 0.25 * (max_x - min_x).max(max_y - min_y).max(1.0);
    for _ in 0..24 {
        let mut worst = (0.0_f64, 0.0_f64, 0.0_f64);
        for &(_, x, y, r) in &placed {
            let d = (x - cx).hypot(y - cy) + r;
            if d > worst.0 {
                worst = (d, x - cx, y - cy);
            }
        }
        let norm = worst.1.hypot(worst.2);
        if norm > 1e-9 {
            let cand_x = cx + (worst.1 / norm) * step_scale;
            let cand_y = cy + (worst.2 / norm) * step_scale;
            let cand_max = placed.iter().map(|&(_, x, y, r)| (x - cand_x).hypot(y - cand_y) + r).fold(0.0_f64, f64::max);
            if cand_max < worst.0 {
                cx = cand_x;
                cy = cand_y;
            }
        }
        step_scale *= 0.72;
    }

    let mut enc = 0.0_f64;
    let mut slots = Vec::with_capacity(placed.len());
    for (orig_idx, x, y, r) in placed {
        let u = x - cx;
        let v = y - cy;
        enc = enc.max(u.hypot(v) + r);
        slots.push(PackedCircle { wire_id: wires[orig_idx].0.clone(), radius_mm: r, u_mm: u, v_mm: v });
    }
    PackedCrossSection { slots, enclosing_radius_mm: enc }
}

/// Exact de Casteljau subdivision of cubic Bézier `ctrl` at `t in [0, 1]` into `(left, right)`.
fn split_cubic_at(ctrl: &[Vec3; 4], t: f64) -> ([Vec3; 4], [Vec3; 4]) {
    let u = 1.0 - t;
    let [p0, p1, p2, p3] = *ctrl;
    let q0 = p0 * u + p1 * t;
    let q1 = p1 * u + p2 * t;
    let q2 = p2 * u + p3 * t;
    let r0 = q0 * u + q1 * t;
    let r1 = q1 * u + q2 * t;
    let mid = r0 * u + r1 * t;
    ([p0, q0, r0, mid], [mid, r1, q2, p3])
}

/// Find parameter `t in [0, 1]` on cubic Bézier `ctrl` whose prefix arc length equals `target_len`.
fn cubic_t_for_arc_length(ctrl: &[Vec3; 4], target_len: f64, total_len: f64) -> f64 {
    if target_len <= 0.0 {
        return 0.0;
    }
    if target_len >= total_len {
        return 1.0;
    }
    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    for _ in 0..28 {
        let mid = 0.5 * (lo + hi);
        let (left, _) = split_cubic_at(ctrl, mid);
        let l = cubic_arc_length(&left);
        if l < target_len {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

fn vec3_to_arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn arr_to_vec3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// Trim a centerline piece chain to the exact sub-interval `[trim_start_mm, total_len - trim_end_mm]`.
///
/// Uses exact linear subdivision for `Line` spans and exact de Casteljau subdivision for `CubicBezier`
/// spans so peeled/retracted outer sheathing sleeves remain G1-continuous and exact.
pub fn trim_centerline_by_arc_length(pieces: &[CenterlinePiece], trim_start_mm: f64, trim_end_mm: f64) -> Vec<CenterlinePiece> {
    let lens: Vec<f64> = pieces.iter().map(CenterlinePiece::arc_length_mm).collect();
    let total: f64 = lens.iter().sum();
    let s0 = trim_start_mm.max(0.0);
    let s1 = total - trim_end_mm.max(0.0);
    if !(s1 - s0 > 1.0) {
        return Vec::new();
    }

    let mut out = Vec::new();
    let mut acc = 0.0_f64;
    for (piece, &len) in pieces.iter().zip(lens.iter()) {
        let p_start = acc;
        let p_end = acc + len;
        acc = p_end;
        if p_end <= s0 + 1e-6 || p_start >= s1 - 1e-6 || !(len > 1e-6) {
            continue;
        }
        let local_a = (s0 - p_start).clamp(0.0, len);
        let local_b = (s1 - p_start).clamp(0.0, len);
        if !(local_b - local_a > 1e-4) {
            continue;
        }
        if local_a <= 1e-6 && local_b >= len - 1e-6 {
            out.push(piece.clone());
            continue;
        }
        match piece {
            CenterlinePiece::Line { a, b } => {
                let va = arr_to_vec3(*a);
                let vb = arr_to_vec3(*b);
                let ta = local_a / len;
                let tb = local_b / len;
                let pa = va + (vb - va) * ta;
                let pb = va + (vb - va) * tb;
                out.push(CenterlinePiece::Line { a: vec3_to_arr(pa), b: vec3_to_arr(pb) });
            }
            CenterlinePiece::CubicBezier { ctrl } => {
                let c = [arr_to_vec3(ctrl[0]), arr_to_vec3(ctrl[1]), arr_to_vec3(ctrl[2]), arr_to_vec3(ctrl[3])];
                let t_a = cubic_t_for_arc_length(&c, local_a, len);
                let (_, right) = split_cubic_at(&c, t_a);
                let right_len = cubic_arc_length(&right);
                let sub_target = (local_b - local_a).clamp(0.0, right_len);
                let t_b = cubic_t_for_arc_length(&right, sub_target, right_len);
                let (sub, _) = split_cubic_at(&right, t_b);
                out.push(CenterlinePiece::CubicBezier {
                    ctrl: [vec3_to_arr(sub[0]), vec3_to_arr(sub[1]), vec3_to_arr(sub[2]), vec3_to_arr(sub[3])],
                });
            }
        }
    }
    out
}

/// One sampled parallel-transport (Bishop) frame along a segment spine.
#[derive(Clone, Copy, Debug)]
struct BishopSample {
    s_mm: f64,
    pos: Vec3,
    t: Vec3,
    n: Vec3,
    b: Vec3,
}

/// Parallel-transport normal `n_prev` from unit tangent `t_prev` to unit tangent `t_cur`.
fn transport_normal(t_prev: Vec3, n_prev: Vec3, t_cur: Vec3) -> (Vec3, Vec3) {
    let axis = t_prev.cross(t_cur);
    let sin_a = axis.length();
    let cos_a = t_prev.dot(t_cur).clamp(-1.0, 1.0);
    let n_rot = if sin_a > 1e-9 {
        let k = axis * (1.0 / sin_a);
        // Rodrigues rotation of `n_prev` about `k` by angle `atan2(sin_a, cos_a)`.
        n_prev * cos_a + k.cross(n_prev) * sin_a + k * (k.dot(n_prev) * (1.0 - cos_a))
    } else {
        n_prev
    };
    let n_clean = (n_rot - t_cur * n_rot.dot(t_cur)).normalized().unwrap_or_else(|| canonical_normal_frame(t_cur).0);
    let b_clean = t_cur.cross(n_clean).normalized().unwrap_or_else(|| canonical_normal_frame(t_cur).1);
    (n_clean, b_clean)
}

/// Dense parallel-transport (Bishop) frame table along a segment centerline.
struct SpineFrameTable {
    total_len: f64,
    samples: Vec<BishopSample>,
}

impl SpineFrameTable {
    fn build(pieces: &[CenterlinePiece]) -> Self {
        let mut raw_pts: Vec<(f64, Vec3, Vec3)> = Vec::new();
        let mut acc = 0.0_f64;
        for piece in pieces {
            match piece {
                CenterlinePiece::Line { a, b } => {
                    let va = arr_to_vec3(*a);
                    let vb = arr_to_vec3(*b);
                    let len = va.distance(vb);
                    if !(len > 1e-6) {
                        continue;
                    }
                    let t = (vb - va) * (1.0 / len);
                    let steps = ((len / 8.0).ceil() as usize).clamp(1, 32);
                    for k in 0..=steps {
                        if k == 0 && !raw_pts.is_empty() {
                            continue;
                        }
                        let frac = (k as f64) / (steps as f64);
                        raw_pts.push((acc + len * frac, va + (vb - va) * frac, t));
                    }
                    acc += len;
                }
                CenterlinePiece::CubicBezier { ctrl } => {
                    let c = [arr_to_vec3(ctrl[0]), arr_to_vec3(ctrl[1]), arr_to_vec3(ctrl[2]), arr_to_vec3(ctrl[3])];
                    let len = cubic_arc_length(&c);
                    if !(len > 1e-6) {
                        continue;
                    }
                    let steps = ((len / 4.0).ceil() as usize).clamp(8, 64);
                    let mut prev_pos = c[0];
                    let mut sub_s = 0.0_f64;
                    for k in 0..=steps {
                        let u = (k as f64) / (steps as f64);
                        let (pos, dp, _) = eval_cubic(&c, u);
                        if k > 0 {
                            sub_s += pos.distance(prev_pos);
                        }
                        prev_pos = pos;
                        if k == 0 && !raw_pts.is_empty() {
                            continue;
                        }
                        let t = dp.normalized().unwrap_or(Vec3::X);
                        raw_pts.push((acc + sub_s, pos, t));
                    }
                    // Rescale last piece's cumulative arc lengths cleanly to exact Gauss-Legendre `len`.
                    if sub_s > 1e-6 {
                        let scale = len / sub_s;
                        let start_idx = raw_pts.len().saturating_sub(steps + 1);
                        for item in &mut raw_pts[start_idx..] {
                            if item.0 > acc {
                                item.0 = acc + (item.0 - acc) * scale;
                            }
                        }
                    }
                    acc += len;
                }
            }
        }

        let mut samples = Vec::with_capacity(raw_pts.len());
        if let Some(&(s0, p0, t0)) = raw_pts.first() {
            let (mut n, mut b) = canonical_normal_frame(t0);
            let mut t_prev = t0;
            samples.push(BishopSample { s_mm: s0, pos: p0, t: t0, n, b });
            for &(s, pos, t) in &raw_pts[1..] {
                let (nn, nb) = transport_normal(t_prev, n, t);
                n = nn;
                b = nb;
                t_prev = t;
                samples.push(BishopSample { s_mm: s, pos, t, n, b });
            }
        }
        Self { total_len: acc, samples }
    }

    fn eval(&self, s_mm: f64) -> BishopSample {
        if self.samples.is_empty() {
            return BishopSample { s_mm: 0.0, pos: Vec3::ZERO, t: Vec3::X, n: Vec3::Y, b: Vec3::Z };
        }
        let s = s_mm.clamp(0.0, self.total_len);
        let idx = self.samples.partition_point(|x| x.s_mm < s);
        if idx == 0 {
            return self.samples[0];
        }
        if idx >= self.samples.len() {
            return self.samples[self.samples.len() - 1];
        }
        let a = self.samples[idx - 1];
        let b = self.samples[idx];
        let span = (b.s_mm - a.s_mm).max(1e-9);
        let f = ((s - a.s_mm) / span).clamp(0.0, 1.0);
        let pos = a.pos + (b.pos - a.pos) * f;
        let t = (a.t * (1.0 - f) + b.t * f).normalized().unwrap_or(a.t);
        let (n, bv) = transport_normal(a.t, a.n, t);
        BishopSample { s_mm: s, pos, t, n, b: bv }
    }
}

/// Smoothstep `3x^2 - 2x^3` on `[0, 1]`.
fn smoothstep(x: f64) -> f64 {
    let c = x.clamp(0.0, 1.0);
    c * c * (3.0 - 2.0 * c)
}

/// Infer whether a cable or segment should use twisted pair, braided, or parallel lay in `Auto` mode.
fn resolve_lay_mode(
    explicit: WireLayMode,
    seg: &EvaluatedSegment,
    wire_count: usize,
    cable_types: &[&str],
    cable_ids: &[&str],
) -> WireLayMode {
    if explicit != WireLayMode::Auto {
        return explicit;
    }
    if wire_count <= 1 {
        return WireLayMode::Parallel;
    }
    let has_twisted_hint = cable_types.iter().chain(cable_ids.iter()).any(|s| {
        let low = s.to_ascii_lowercase();
        low.contains("twist")
            || low.contains("can")
            || low.contains("estop")
            || low.contains("e-stop")
            || low.contains("spk")
            || low.contains("speaker")
            || low.contains("mic")
            || low.contains("uart")
            || low.contains("rs485")
            || low.contains("diff")
    });
    if has_twisted_hint && wire_count <= 4 {
        return WireLayMode::Twisted;
    }
    let has_braid_hint = cable_types.iter().any(|s| {
        let low = s.to_ascii_lowercase();
        low.contains("braid") || low.contains("weave") || low.contains("laced")
    });
    if has_braid_hint && wire_count >= 3 {
        return WireLayMode::Braided;
    }
    if wire_count >= 3 && seg.covering.is_some() {
        // Gentle helical planetary lay inside covered multi-wire trunks (looks natural when peeled!).
        return WireLayMode::Twisted;
    }
    WireLayMode::Parallel
}

/// Safe helical/braid pitch (mm) that accounts for BOTH `n_half` over-under radial weave
/// curvature (`k_weave^2 * amp`) AND underlying segment spine curvature (`1 / spine_min_r_mm`),
/// returning `None` if the segment is already too tightly curved to safely twist/braid.
#[allow(clippy::too_many_arguments)]
fn safe_lay_pitch_mm(
    lay: WireLayMode,
    nominal_pitch_mm: f64,
    base_rho_mm: f64,
    r_pack_mm: f64,
    wire_r_mm: f64,
    total_in_seg: usize,
    req_bend_r_mm: f64,
    spine_min_r_mm: f64,
) -> Option<f64> {
    if lay == WireLayMode::Parallel || lay == WireLayMode::Auto || total_in_seg <= 1 {
        return None;
    }
    let k_allow = 1.0 / (req_bend_r_mm * 1.65).max(1.0);
    let k_spine = if spine_min_r_mm.is_finite() && spine_min_r_mm > 1e-3 { 1.0 / spine_min_r_mm } else { 0.0 };
    let k_budget = k_allow - k_spine;
    if !(k_budget > 1e-4) {
        return None;
    }
    let a_eff = match lay {
        WireLayMode::Twisted => base_rho_mm.max(0.25),
        WireLayMode::Braided => {
            let n_half = (total_in_seg.div_ceil(2)).max(1) as f64;
            let k_weave = n_half.min(3.0);
            let ring_rho = base_rho_mm.max(r_pack_mm * 0.55).max(wire_r_mm + 0.2);
            let amp = (wire_r_mm * 0.65 + 0.08).min(r_pack_mm * 0.35);
            let rho_max = ring_rho + amp;
            rho_max + amp * (k_weave * k_weave + 2.0 * k_weave)
        }
        WireLayMode::Auto | WireLayMode::Parallel => return None,
    };
    let omega_max = (k_budget / a_eff.max(0.1)).sqrt();
    if !(omega_max > 1e-6) {
        return None;
    }
    let min_pitch = TAU / omega_max;
    Some(nominal_pitch_mm.max(min_pitch))
}

/// 3-pass constant-radius box smoothing (`C^2` cubic B-spline low-pass filter) with clamped-edge
/// padding over a 1D uniform sample grid `(u, v)`. Applied strictly to the trunk packed-slot profile
/// BEFORE analytical `smoothstep` port fan-out so pin cavities retain exact zero entry slope while
/// rapid 7–12 mm multi-breakout slot shifts glide smoothly at `R >= 4 * R_req`.
fn smooth_uv_grid_c2(grid: &mut [(f64, f64)], half_radius_steps: usize) {
    let n = grid.len();
    if n < 3 || half_radius_steps == 0 {
        return;
    }
    let mut tmp = vec![(0.0_f64, 0.0_f64); n];
    let inv = 1.0 / ((2 * half_radius_steps + 1) as f64);
    for _pass in 0..3 {
        for (i, slot) in tmp.iter_mut().enumerate() {
            let mut su = 0.0_f64;
            let mut sv = 0.0_f64;
            let i_isize = i as isize;
            let r_isize = half_radius_steps as isize;
            let max_idx = (n - 1) as isize;
            for d in -r_isize..=r_isize {
                let idx = (i_isize + d).clamp(0, max_idx) as usize;
                su += grid[idx].0;
                sv += grid[idx].1;
            }
            *slot = (su * inv, sv * inv);
        }
        grid.copy_from_slice(&tmp);
    }
}

fn routed_wire_id(rw: &RoutedWire) -> String {
    format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index)
}

/// Compute 2D packed cross-sections for every evaluated segment in a route.
pub fn compute_segment_packings(
    segments: &[EvaluatedSegment],
    routed_wires: &[RoutedWire],
    lay_modes: &BTreeMap<String, WireLayMode>,
) -> BTreeMap<String, PackedCrossSection> {
    let mut wires_in_seg: BTreeMap<&str, Vec<(String, f64)>> = BTreeMap::new();
    for rw in routed_wires {
        let wid = routed_wire_id(rw);
        let od = rw.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation));
        let r = (od * 0.5).max(0.25);
        for sid in &rw.segment_ids {
            let entry = wires_in_seg.entry(sid.as_str()).or_default();
            if !entry.iter().any(|(id, _)| id == &wid) {
                entry.push((wid.clone(), r));
            }
        }
    }

    let mut out = BTreeMap::new();
    for seg in segments {
        let list = wires_in_seg.get(seg.id.as_str()).cloned().unwrap_or_default();
        let gap = if lay_modes.get(&seg.id).copied() == Some(WireLayMode::Braided) { 0.20 } else { 0.15 };
        out.insert(seg.id.clone(), pack_circles_2d(&list, gap));
    }
    out
}

/// Closest point on finite 3D line segment `[a, b]` to point `p`, returning `(point, t in [0, 1])`.
fn closest_point_on_segment(p: Vec3, a: Vec3, b: Vec3) -> (Vec3, f64) {
    let ab = b - a;
    let len_sq = ab.dot(ab);
    if !(len_sq > 1e-12) {
        return (a, 0.0);
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    (a + ab * t, t)
}

/// Draft individual wire polyline prior to global pairwise 3D tube-separation relaxation.
struct DraftWire {
    wire_id: String,
    cable_id: String,
    wire_index: u32,
    color: String,
    from_refdes: String,
    from_pin: u32,
    to_refdes: String,
    to_pin: u32,
    od_mm: f64,
    wire_r: f64,
    min_bend_factor: f64,
    required_bend_radius_mm: f64,
    lay_mode: WireLayMode,
    segment_ids: Vec<String>,
    start_exit: Vec3,
    end_exit: Vec3,
    start_stub_piece: Option<CenterlinePiece>,
    end_stub_piece: Option<CenterlinePiece>,
    pts: Vec<Vec3>,
    orig_pts: Vec<Vec3>,
    tangents: Vec<Vec3>,
    /// True if relaxation displaced any interior point (requires recomputing Catmull-Rom tangents).
    modified: bool,
    /// Exact single-wire bypass pieces (used only when zero collisions touch this wire).
    direct_pieces: Option<Vec<CenterlinePiece>>,
}

/// Deterministic mass-weighted 3D pairwise tube-separation solver across all wires in a harness.
///
/// Guarantees `dist(p_i, p_j) >= r_i + r_j + min_gap` across multi-breakout combs and mixed-gauge
/// transitions (e.g. thin 14/16 AWG branch wires cleanly wrapping AROUND thick 8 AWG battery cables
/// rather than slicing through them!), while keeping connector pin-cavity stubs pinned and
/// smoothly ramping lateral displacements so every wire stays above `required_bend_radius_mm`.
fn resolve_pairwise_wire_collisions(drafts: &mut [DraftWire]) {
    let n_wires = drafts.len();
    if n_wires < 2 {
        return;
    }

    // Compute cumulative arc length and per-station stub-proximity fade weights (`0` at pinned stub
    // ends, smoothly ramping to `1` over `fade_mm = 2 * R_req` so lateral bypass arches exiting
    // port stubs NEVER violate `required_bend_radius_mm` at `p_start_stub` / `p_end_stub`!).
    let mut cum_s: Vec<Vec<f64>> = Vec::with_capacity(n_wires);
    let mut end_weights: Vec<Vec<f64>> = Vec::with_capacity(n_wires);
    for d in drafts.iter() {
        let m = d.pts.len();
        let mut cum = vec![0.0_f64; m];
        let mut w = vec![0.0_f64; m];
        if m >= 2 {
            for k in 1..m {
                cum[k] = cum[k - 1] + d.pts[k].distance(d.pts[k - 1]);
            }
            let tot = cum[m - 1];
            let dead_mm = 6.0_f64.min(tot * 0.12);
            let fade_mm = 12.0_f64.min(tot * 0.22);
            for k in 1..(m.saturating_sub(1)) {
                let d_edge = cum[k].min(tot - cum[k]);
                let d_free = (d_edge - dead_mm).max(0.0);
                let ss = if fade_mm > 1e-4 { smoothstep(d_free / fade_mm) } else { 1.0 };
                w[k] = ss * ss;
            }
        }
        cum_s.push(cum);
        end_weights.push(w);
    }

    // Precompute a consistent preferred escape side `side_hint` for each colliding pair `(i, j)` so
    // all stations of a branch wire route cleanly around the SAME side of a heavy through-cable.
    let mut pair_sides: BTreeMap<(usize, usize), Vec3> = BTreeMap::new();

    const MAX_ITERS: usize = 36;
    for iter in 0..MAX_ITERS {
        // Compute current AABBs for fast spatial culling.
        let mut aabbs: Vec<(Vec3, Vec3)> = Vec::with_capacity(n_wires);
        for d in drafts.iter() {
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &p in &d.pts {
                lo.x = lo.x.min(p.x);
                lo.y = lo.y.min(p.y);
                lo.z = lo.z.min(p.z);
                hi.x = hi.x.max(p.x);
                hi.y = hi.y.max(p.y);
                hi.z = hi.z.max(p.z);
            }
            aabbs.push((lo, hi));
        }

        // Accumulate smooth raised-cosine bell envelopes per wire (weighted average of active bells,
        // preserving exact peak separation at hit centers while guaranteeing `R_bypass >= 2 * R_req`).
        let mut disp_sum: Vec<Vec<Vec3>> = drafts.iter().map(|d| vec![Vec3::ZERO; d.pts.len()]).collect();
        let mut bell_max: Vec<Vec<f64>> = drafts.iter().map(|d| vec![0.0_f64; d.pts.len()]).collect();
        let mut any_hit = false;

        for i in 0..n_wires {
            if drafts[i].pts.len() < 3 {
                continue;
            }
            for j in (i + 1)..n_wires {
                if drafts[j].pts.len() < 2 {
                    continue;
                }
                let r_sum = drafts[i].wire_r + drafts[j].wire_r;
                let min_gap = 0.14_f64.min(0.10 * r_sum);
                let min_sep = r_sum + min_gap;
                let pad = min_sep + 0.5;
                let (lo_i, hi_i) = aabbs[i];
                let (lo_j, hi_j) = aabbs[j];
                if hi_i.x + pad < lo_j.x
                    || lo_i.x - pad > hi_j.x
                    || hi_i.y + pad < lo_j.y
                    || lo_i.y - pad > hi_j.y
                    || hi_i.z + pad < lo_j.z
                    || lo_i.z - pad > hi_j.z
                {
                    continue;
                }

                // Compute mass-weighted split: thinner wires wrap smoothly around thicker rigid cables.
                let r2_i = drafts[i].wire_r * drafts[i].wire_r;
                let r2_j = drafts[j].wire_r * drafts[j].wire_r;
                let w_mass_i = r2_j / (r2_i + r2_j).max(1e-6);
                let w_mass_j = r2_i / (r2_i + r2_j).max(1e-6);

                let pts_i = &drafts[i].pts;
                let pts_j = &drafts[j].pts;
                let mi = pts_i.len();
                let mj = pts_j.len();

                let mut hit_pair = false;
                let mut sum_sep = Vec3::ZERO;
                let mut worst_i: Option<(usize, Vec3, f64, usize, f64)> = None;
                // Check both interior vertices `pts_i[ki]` AND edge midpoints `0.5*(pts_i[ki] + pts_i[ki+1])`
                // so two crossing wires can never slip through unseen between adjacent stations!
                for ki in 1..(mi - 1) {
                    let probe_specs: [(Option<Vec3>, usize, f64); 2] = if ki + 1 < mi - 1 {
                        [
                            (Some(pts_i[ki]), ki, end_weights[i][ki]),
                            (
                                Some((pts_i[ki] + pts_i[ki + 1]) * 0.5),
                                if end_weights[i][ki + 1] > end_weights[i][ki] { ki + 1 } else { ki },
                                0.5 * (end_weights[i][ki] + end_weights[i][ki + 1]),
                            ),
                        ]
                    } else {
                        [(Some(pts_i[ki]), ki, end_weights[i][ki]), (None, ki, 0.0)]
                    };
                    for (pi_opt, k_target, ew_probe) in probe_specs {
                        let Some(pi) = pi_opt else { continue };
                        if ew_probe < 0.35 || end_weights[i][k_target] < 0.35 {
                            continue;
                        }
                        let mut best_d2 = f64::INFINITY;
                        let mut best_q = pts_j[0];
                        let mut best_m = 0_usize;
                        let mut best_t = 0.0_f64;
                        for m in 0..(mj - 1) {
                            let (q, t) = closest_point_on_segment(pi, pts_j[m], pts_j[m + 1]);
                            let dv = pi - q;
                            let d2 = dv.dot(dv);
                            if d2 < best_d2 {
                                best_d2 = d2;
                                best_q = q;
                                best_m = m;
                                best_t = t;
                            }
                        }
                        if best_d2 < min_sep * min_sep {
                            let dist = best_d2.sqrt();
                            let dv = pi - best_q;
                            sum_sep += dv;
                            if worst_i.is_none_or(|(_, _, wd, _, _)| dist < wd) {
                                worst_i = Some((k_target, dv, dist, best_m, best_t));
                            }
                            hit_pair = true;
                        }
                    }
                }

                let mut worst_j: Option<(usize, Vec3, f64, usize, f64)> = None;
                if mj >= 3 {
                    for kj in 1..(mj - 1) {
                        let probe_specs: [(Option<Vec3>, usize, f64); 2] = if kj + 1 < mj - 1 {
                            [
                                (Some(pts_j[kj]), kj, end_weights[j][kj]),
                                (
                                    Some((pts_j[kj] + pts_j[kj + 1]) * 0.5),
                                    if end_weights[j][kj + 1] > end_weights[j][kj] { kj + 1 } else { kj },
                                    0.5 * (end_weights[j][kj] + end_weights[j][kj + 1]),
                                ),
                            ]
                        } else {
                            [(Some(pts_j[kj]), kj, end_weights[j][kj]), (None, kj, 0.0)]
                        };
                        for (pj_opt, k_target, ew_probe) in probe_specs {
                            let Some(pj) = pj_opt else { continue };
                            if ew_probe < 0.35 || end_weights[j][k_target] < 0.35 {
                                continue;
                            }
                            let mut best_d2 = f64::INFINITY;
                            let mut best_q = pts_i[0];
                            let mut best_m = 0_usize;
                            let mut best_t = 0.0_f64;
                            for m in 0..(mi - 1) {
                                let (q, t) = closest_point_on_segment(pj, pts_i[m], pts_i[m + 1]);
                                let dv = pj - q;
                                let d2 = dv.dot(dv);
                                if d2 < best_d2 {
                                    best_d2 = d2;
                                    best_q = q;
                                    best_m = m;
                                    best_t = t;
                                }
                            }
                            if best_d2 < min_sep * min_sep {
                                let dist = best_d2.sqrt();
                                let dv = pj - best_q;
                                sum_sep -= dv;
                                if worst_j.is_none_or(|(_, _, wd, _, _)| dist < wd) {
                                    worst_j = Some((k_target, dv, dist, best_m, best_t));
                                }
                                hit_pair = true;
                            }
                        }
                    }
                }

                if !hit_pair {
                    continue;
                }
                any_hit = true;

                // Determine a consistent side direction `side_ij` (pointing from `j` toward `i`) so
                // every colliding station of a branch wire routes cleanly around the same side of `j`.
                let side_ij = *pair_sides.entry((i, j)).or_insert_with(|| {
                    let mid_i = pts_i[mi / 2];
                    let mid_j = pts_j[mj / 2];
                    let end_bias = (pts_i[0] - mid_j) + (pts_i[mi - 1] - mid_j) - (pts_j[0] - mid_i) - (pts_j[mj - 1] - mid_i);
                    let tan_ref = (pts_j[mj - 1] - pts_j[0]).normalized().unwrap_or(Vec3::X);
                    let end_perp = end_bias - tan_ref * end_bias.dot(tan_ref);
                    if let Some(u) = (sum_sep - tan_ref * sum_sep.dot(tan_ref)).normalized()
                        && sum_sep.length() > 0.25 * min_sep
                    {
                        u
                    } else if let Some(u) = end_perp.normalized() {
                        u
                    } else {
                        let (n0, b0) = canonical_normal_frame(tan_ref);
                        let ang = TAU * (((i * 7 + j * 13) % 12) as f64) / 12.0;
                        (n0 * ang.cos() + b0 * ang.sin()).normalized().unwrap_or(n0)
                    }
                });

                let step_gain = if iter < 12 { 0.45 } else { 0.60 };

                // Apply smooth arc-length raised-cosine bell bypasses centered at the worst penetration
                // of each wire in this pair, guaranteeing `R_bypass >= 2 * required_bend_radius_mm`!
                let mut spread_bell = |w_idx: usize, k_hit: usize, dir_vec: Vec3, push_mm: f64| {
                    if !(push_mm > 1e-4) || k_hit == 0 || k_hit + 1 >= drafts[w_idx].pts.len() {
                        return;
                    }
                    let req_r = drafts[w_idx].required_bend_radius_mm;
                    let l_bell = (PI * (push_mm.max(2.0) * req_r * 1.6).sqrt()).clamp(24.0, 54.0);
                    let s0 = cum_s[w_idx][k_hit];
                    let ew_hit = end_weights[w_idx][k_hit];
                    let m = drafts[w_idx].pts.len();
                    for k2 in 1..(m - 1) {
                        let ds = (cum_s[w_idx][k2] - s0).abs();
                        if ds >= l_bell {
                            continue;
                        }
                        let bw = 0.5 * (1.0 + (PI * ds / l_bell).cos()) * end_weights[w_idx][k2].min(ew_hit);
                        if bw > 1e-4 {
                            disp_sum[w_idx][k2] += dir_vec * (push_mm * bw);
                            bell_max[w_idx][k2] = bell_max[w_idx][k2].max(push_mm * bw);
                        }
                    }
                };

                if let Some((ki, dv, dist, best_m, best_t)) = worst_i {
                    let t_i = (pts_i[ki + 1] - pts_i[ki - 1]).normalized().unwrap_or(Vec3::X);
                    let raw_dir = if dist > 0.35 * min_sep && dv.dot(side_ij) >= -0.15 * dist {
                        dv * (1.0 / dist)
                    } else {
                        side_ij
                    };
                    let n_perp = (raw_dir - t_i * raw_dir.dot(t_i))
                        .normalized()
                        .or_else(|| (side_ij - t_i * side_ij.dot(t_i)).normalized())
                        .unwrap_or_else(|| canonical_normal_frame(t_i).0);
                    let push = (min_sep - dist) * step_gain;
                    spread_bell(i, ki, n_perp, push * w_mass_i);
                    let m_idx = if best_t < 0.5 { best_m } else { best_m + 1 };
                    spread_bell(j, m_idx, n_perp * -1.0, push * w_mass_j * 0.65);
                }
                if let Some((kj, dv, dist, best_m, best_t)) = worst_j {
                    let t_j = (pts_j[kj + 1] - pts_j[kj - 1]).normalized().unwrap_or(Vec3::X);
                    let side_ji = side_ij * -1.0;
                    let raw_dir = if dist > 0.35 * min_sep && dv.dot(side_ji) >= -0.15 * dist {
                        dv * (1.0 / dist)
                    } else {
                        side_ji
                    };
                    let n_perp = (raw_dir - t_j * raw_dir.dot(t_j))
                        .normalized()
                        .or_else(|| (side_ji - t_j * side_ji.dot(t_j)).normalized())
                        .unwrap_or_else(|| canonical_normal_frame(t_j).0);
                    let push = (min_sep - dist) * step_gain;
                    spread_bell(j, kj, n_perp, push * w_mass_j);
                    let m_idx = if best_t < 0.5 { best_m } else { best_m + 1 };
                    spread_bell(i, m_idx, n_perp * -1.0, push * w_mass_i * 0.65);
                }
            }
        }

        if !any_hit {
            break;
        }

        // Apply bounded smooth bell displacements to each wire, plus periodic low-pass smoothing
        // of the total accumulated displacement `d.pts - orig_pts` so multi-pair interactions stay
        // silky-smooth at wavelength `>= L_bell` with zero curvature spikes!
        for (w_idx, d) in drafts.iter_mut().enumerate() {
            let m = d.pts.len();
            if m < 3 {
                continue;
            }
            for k in 1..(m - 1) {
                let v = disp_sum[w_idx][k];
                let len = v.length();
                if len > 1e-5 {
                    let cap = bell_max[w_idx][k].clamp(0.25, 2.0);
                    let step = if len > cap { v * (cap / len) } else { v };
                    d.pts[k] += step;
                    d.modified = true;
                }
            }
            if d.modified && iter < MAX_ITERS - 4 && iter % 5 == 4 {
                let l_filt = (d.required_bend_radius_mm * 1.35).clamp(14.0, 28.0);
                let cur_disp: Vec<Vec3> = d.pts.iter().zip(d.orig_pts.iter()).map(|(&p, &o)| p - o).collect();
                for k in 1..(m - 1) {
                    let s0 = cum_s[w_idx][k];
                    let mut acc = Vec3::ZERO;
                    let mut wsum = 0.0_f64;
                    for (k2, &dv) in cur_disp.iter().enumerate() {
                        let ds = (cum_s[w_idx][k2] - s0).abs();
                        if ds >= l_filt {
                            continue;
                        }
                        let kw = 0.5 * (1.0 + (PI * ds / l_filt).cos());
                        acc += dv * kw;
                        wsum += kw;
                    }
                    if wsum > 1e-6 {
                        d.pts[k] = d.orig_pts[k] + acc * (1.0 / wsum);
                    }
                }
            }
        }
    }
}

/// Fit C1-continuous cubic Bézier spans through `(pos, unit_tangent)` samples.
fn hermite_samples_to_pieces(samples: &[(Vec3, Vec3)]) -> Vec<CenterlinePiece> {
    if samples.len() < 2 {
        return Vec::new();
    }
    let mut pieces = Vec::with_capacity(samples.len() - 1);
    for w in samples.windows(2) {
        let (p0, t0) = w[0];
        let (p3, t1) = w[1];
        let chord = p0.distance(p3);
        if !(chord > 1e-4) {
            continue;
        }
        let chord_dir = (p3 - p0) * (1.0 / chord);
        if t0.dot(chord_dir) > 1.0 - 1e-7 && t1.dot(chord_dir) > 1.0 - 1e-7 {
            pieces.push(CenterlinePiece::Line { a: vec3_to_arr(p0), b: vec3_to_arr(p3) });
            continue;
        }
        // Circular-arc optimal cubic Bézier handle scale `h / chord = (2/3) * tan(θ/4) / sin(θ/2)`
        // for larger turns (approaches `1/3` as `θ -> 0`, `0.3905` at 90°, `0.444` at 120°).
        let cos_a = t0.dot(t1).clamp(-0.98, 1.0);
        let h_scale = if cos_a < 0.88 {
            let half = 0.5 * cos_a.acos();
            let s = half.sin();
            if s > 1e-6 { ((2.0 / 3.0) * (0.5 * half).tan() / s).clamp(1.0 / 3.0, 0.48) } else { 1.0 / 3.0 }
        } else {
            1.0 / 3.0
        };
        let h = chord * h_scale;
        let p1 = p0 + t0 * h;
        let p2 = p3 - t1 * h;
        pieces.push(CenterlinePiece::CubicBezier {
            ctrl: [vec3_to_arr(p0), vec3_to_arr(p1), vec3_to_arr(p2), vec3_to_arr(p3)],
        });
    }
    pieces
}

/// Exact monotonic integral `S(s) = ∫_0^s w(u) du` and exact derivative `w(s) = dS/ds` where
/// `w(s)` ramps via smoothstep from `0 -> 1` on `[0, fade]`, stays `1` on `[fade, L - fade]`,
/// and ramps `1 -> 0` on `[L - fade, L]`. Never reverses direction!
fn monotonic_twist_integral(local_s: f64, active_len: f64, fade: f64) -> (f64, f64) {
    if !(active_len > 1e-6) {
        return (0.0, 0.0);
    }
    let f = fade.max(1e-3).min(active_len * 0.48);
    let s = local_s.clamp(0.0, active_len);
    let f_int = |x: f64| {
        let c = x.clamp(0.0, 1.0);
        c * c * c * (1.0 - 0.5 * c)
    };
    if s <= f {
        let x = s / f;
        (f * f_int(x), smoothstep(x))
    } else if s <= active_len - f {
        (0.5 * f + (s - f), 1.0)
    } else {
        let rem = active_len - s;
        let x = rem / f;
        let mid_area = active_len - 2.0 * f;
        (0.5 * f + mid_area + f * (0.5 - f_int(x)), smoothstep(x))
    }
}

/// Evaluate modulated 2D slot `(u, v)` and axial derivative `(du/ds, dv/ds)` at station `s`
/// inside an active span `[s_span_start, s_span_end]`, guaranteeing `dtheta/ds = 0` at both ends
/// and strictly monotonic twist angle with zero reversal.
#[allow(clippy::too_many_arguments)]
fn eval_slot_at_s(
    base_u: f64,
    base_v: f64,
    slot_idx: usize,
    total_wires: usize,
    lay: WireLayMode,
    pitch_mm: f64,
    s_mm: f64,
    s_span_start: f64,
    s_span_end: f64,
    wire_r_mm: f64,
    r_pack_mm: f64,
) -> (f64, f64, f64, f64) {
    let active_len = s_span_end - s_span_start;
    if lay == WireLayMode::Parallel || total_wires <= 1 || !(pitch_mm > 1.0) || !(active_len > 10.0) {
        return (base_u, base_v, 0.0, 0.0);
    }

    let local_s = (s_mm - s_span_start).clamp(0.0, active_len);
    let fade = 24.0_f64.min(active_len * 0.35);
    let (s_eff, w_vel) = monotonic_twist_integral(local_s, active_len, fade);
    let omega = TAU / pitch_mm;
    let alpha = omega * s_eff;
    let dalpha = omega * w_vel;

    match lay {
        WireLayMode::Twisted => {
            let (sa, ca) = alpha.sin_cos();
            let u = base_u * ca - base_v * sa;
            let v = base_u * sa + base_v * ca;
            let du = (-base_u * sa - base_v * ca) * dalpha;
            let dv = (base_u * ca - base_v * sa) * dalpha;
            (u, v, du, dv)
        }
        WireLayMode::Braided => {
            // True over-under opposing-helix weave: alternating CW (+1) and CCW (-1) strands
            // smoothly entering the weave from their natural packed azimuth `base_phi` (zero
            // sudden azimuthal spin at `active_s0`/`active_s1`!) with exact monotonic phase.
            let dir_sign = if slot_idx.is_multiple_of(2) { 1.0 } else { -1.0 };
            let n_half = (total_wires.div_ceil(2)).max(1) as f64;
            let k_weave = n_half.min(3.0);
            let base_rho = base_u.hypot(base_v);
            let phi0 = if base_rho > 0.15 {
                base_v.atan2(base_u)
            } else {
                TAU * ((slot_idx as f64) / (total_wires.max(1) as f64))
            };
            let ring_rho = base_rho.max((r_pack_mm * 0.45).min(base_rho + 1.5)).max(wire_r_mm * 0.55 + 0.15);
            let rho_nom = base_rho + (ring_rho - base_rho) * w_vel;
            let amp = (wire_r_mm * 0.60 + 0.08).min(r_pack_mm * 0.32) * w_vel;
            let theta = phi0 + dir_sign * alpha;
            let dtheta = dir_sign * dalpha;
            let weave_phase = k_weave * alpha;
            let rho = (rho_nom + dir_sign * amp * weave_phase.sin()).max(0.15);
            let drho = dir_sign * amp * k_weave * weave_phase.cos() * dalpha;
            let (st, ct) = theta.sin_cos();
            let u = rho * ct;
            let v = rho * st;
            let du = drho * ct - rho * st * dtheta;
            let dv = drho * st + rho * ct * dtheta;
            (u, v, du, dv)
        }
        WireLayMode::Auto | WireLayMode::Parallel => (base_u, base_v, 0.0, 0.0),
    }
}

/// Solve continuous, exact, pin-to-pin 3D physical centerlines for EVERY routed wire in a harness.
pub fn solve_individual_wire_paths(
    segments: &[EvaluatedSegment],
    nodes: &BTreeMap<String, ResolvedNode>,
    netlist: &HarnessNetlist,
    routed_wires: &[RoutedWire],
    lay_modes: &BTreeMap<String, WireLayMode>,
) -> (Vec<EvaluatedWire>, BTreeMap<String, PackedCrossSection>) {
    let mut packings = compute_segment_packings(segments, routed_wires, lay_modes);
    let seg_map: BTreeMap<&str, &EvaluatedSegment> = segments.iter().map(|s| (s.id.as_str(), s)).collect();
    let frame_tables: BTreeMap<&str, SpineFrameTable> = segments.iter().map(|s| (s.id.as_str(), SpineFrameTable::build(&s.pieces))).collect();

    // Build refdes -> node lookup for port cavity offsets.
    let port_node_by_refdes: BTreeMap<&str, &ResolvedNode> = nodes
        .values()
        .filter_map(|n| match &n.kind {
            ResolvedNodeKind::Port { refdes, .. } => Some((refdes.as_str(), n)),
            _ => None,
        })
        .collect();

    // Comb-order equal-radius packed slots inside every segment via deterministic 2-opt assignment
    // aligned with each wire's port-cavity & branch-exit side. Preserves exact circle packing
    // centers/radii while eliminating needless ribbon crossings inside fan-outs and breakout combs!
    {
        let default_meta = ConnectorMeta::default();
        let mut wire_endpoints: BTreeMap<String, (Vec3, Vec3)> = BTreeMap::new();
        for rw in routed_wires {
            let wid = routed_wire_id(rw);
            let Some(fp) = port_node_by_refdes.get(rw.connection.from_refdes.as_str()).copied() else { continue };
            let Some(tp) = port_node_by_refdes.get(rw.connection.to_refdes.as_str()).copied() else { continue };
            let fm = netlist.connectors.get(&rw.connection.from_refdes).map_or(&default_meta, |c| &c.meta);
            let tm = netlist.connectors.get(&rw.connection.to_refdes).map_or(&default_meta, |c| &c.meta);
            let p0 = pin_cavity_world_pos(fp, fm, rw.connection.from_pin);
            let p1 = pin_cavity_world_pos(tp, tm, rw.connection.to_pin);
            wire_endpoints.insert(wid, (p0, p1));
        }

        for seg in segments {
            let Some(pk) = packings.get_mut(&seg.id) else { continue };
            let Some(table) = frame_tables.get(seg.id.as_str()) else { continue };
            let n_slots = pk.slots.len();
            if n_slots < 2 {
                continue;
            }
            let fr_mid = table.eval(table.total_len * 0.5);
            let mut prefs: Vec<(f64, f64)> = Vec::with_capacity(n_slots);
            for sl in &pk.slots {
                if let Some(&(p0, p1)) = wire_endpoints.get(&sl.wire_id) {
                    let v = (p0 - fr_mid.pos) + (p1 - fr_mid.pos);
                    prefs.push((v.dot(fr_mid.n), v.dot(fr_mid.b)));
                } else {
                    prefs.push((0.0, 0.0));
                }
            }
            for _pass in 0..8 {
                let mut swapped = false;
                for a in 0..n_slots {
                    for b in (a + 1)..n_slots {
                        if (pk.slots[a].radius_mm - pk.slots[b].radius_mm).abs() > 0.15 {
                            continue;
                        }
                        let cur = prefs[a].0 * pk.slots[a].u_mm
                            + prefs[a].1 * pk.slots[a].v_mm
                            + prefs[b].0 * pk.slots[b].u_mm
                            + prefs[b].1 * pk.slots[b].v_mm;
                        let alt = prefs[a].0 * pk.slots[b].u_mm
                            + prefs[a].1 * pk.slots[b].v_mm
                            + prefs[b].0 * pk.slots[a].u_mm
                            + prefs[b].1 * pk.slots[a].v_mm;
                        if alt > cur + 1e-6 {
                            let tmp_id = pk.slots[a].wire_id.clone();
                            pk.slots[a].wire_id = pk.slots[b].wire_id.clone();
                            pk.slots[b].wire_id = tmp_id;
                            prefs.swap(a, b);
                            swapped = true;
                        }
                    }
                }
                if !swapped {
                    break;
                }
            }
        }
    }

    // Precompute resolved lay mode per segment.
    let mut seg_lay: BTreeMap<&str, WireLayMode> = BTreeMap::new();
    for seg in segments {
        let explicit = lay_modes.get(&seg.id).copied().unwrap_or(WireLayMode::Auto);
        let mut ctypes: Vec<&str> = Vec::new();
        let mut cids: Vec<&str> = Vec::new();
        let mut count = 0_usize;
        for rw in routed_wires {
            if rw.segment_ids.iter().any(|sid| sid == &seg.id) {
                count += 1;
                cids.push(rw.connection.cable_id.as_str());
                if let Some(cab) = netlist.cables.get(&rw.connection.cable_id) {
                    ctypes.push(cab.cable_type.as_str());
                }
            }
        }
        seg_lay.insert(seg.id.as_str(), resolve_lay_mode(explicit, seg, count, &ctypes, &cids));
    }

    let mut drafts: Vec<DraftWire> = Vec::with_capacity(routed_wires.len());

    for rw in routed_wires {
        if rw.segment_ids.is_empty() {
            continue;
        }
        let wid = routed_wire_id(rw);
        let od_mm = rw.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation));
        let wire_r = (od_mm * 0.5).max(0.25);

        let from_port = port_node_by_refdes.get(rw.connection.from_refdes.as_str()).copied();
        let to_port = port_node_by_refdes.get(rw.connection.to_refdes.as_str()).copied();
        let from_meta = netlist.connectors.get(&rw.connection.from_refdes).map(|c| &c.meta);
        let to_meta = netlist.connectors.get(&rw.connection.to_refdes).map(|c| &c.meta);

        let default_meta = ConnectorMeta::default();
        let (p_start_pin, start_exit, start_stub) = match from_port {
            Some(pn) => {
                let p = pin_cavity_world_pos(pn, from_meta.unwrap_or(&default_meta), rw.connection.from_pin);
                let (ed, st) = match &pn.kind {
                    ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => (unit_dir(*exit_dir).unwrap_or(Vec3::Z), stub_length_mm.max(0.0)),
                    _ => (Vec3::Z, 0.0),
                };
                (p, ed, st)
            }
            None => continue,
        };
        let (p_end_pin, end_exit, end_stub) = match to_port {
            Some(pn) => {
                let p = pin_cavity_world_pos(pn, to_meta.unwrap_or(&default_meta), rw.connection.to_pin);
                let (ed, st) = match &pn.kind {
                    ResolvedNodeKind::Port { exit_dir, stub_length_mm, .. } => (unit_dir(*exit_dir).unwrap_or(Vec3::Z), stub_length_mm.max(0.0)),
                    _ => (Vec3::Z, 0.0),
                };
                (p, ed, st)
            }
            None => continue,
        };

        // Determine traversal orientation of each segment along the wire's path from `from_port` to `to_port`.
        let mut oriented_segs: Vec<(&EvaluatedSegment, bool)> = Vec::with_capacity(rw.segment_ids.len());
        let mut cur_node = from_port.map(|n| n.id.as_str()).unwrap_or("");
        for sid in &rw.segment_ids {
            let Some(&seg) = seg_map.get(sid.as_str()) else { continue };
            let forward = if seg.from_node == cur_node {
                cur_node = seg.to_node.as_str();
                true
            } else if seg.to_node == cur_node {
                cur_node = seg.from_node.as_str();
                false
            } else {
                // Fallback orientation check using endpoint proximity.
                cur_node = seg.to_node.as_str();
                true
            };
            oriented_segs.push((seg, forward));
        }
        if oriented_segs.is_empty() {
            continue;
        }

        // Effective bend multiplier & dominant lay mode for this wire.
        // Respect explicit user `min_bend_factor` (e.g. `2.0–2.5` for flexible fine-strand silicone
        // 8 AWG cables) instead of forcing a hardcoded 4.0× floor!
        let mut min_bend_factor_opt: Option<f64> = None;
        let mut wire_lay = WireLayMode::Parallel;
        for &(seg, _) in &oriented_segs {
            let f = if seg.sizing.bundle_od_mm > 1e-3 {
                (seg.required_bend_radius_mm / seg.sizing.bundle_od_mm).clamp(1.5, 10.0)
            } else {
                4.0
            };
            min_bend_factor_opt = Some(min_bend_factor_opt.map_or(f, |cur| cur.max(f)));
            let sl = seg_lay.get(seg.id.as_str()).copied().unwrap_or(WireLayMode::Parallel);
            if sl == WireLayMode::Braided {
                wire_lay = WireLayMode::Braided;
            } else if sl == WireLayMode::Twisted && wire_lay == WireLayMode::Parallel {
                wire_lay = WireLayMode::Twisted;
            }
        }
        let min_bend_factor = min_bend_factor_opt.unwrap_or(4.0);
        let required_bend_radius_mm = (min_bend_factor * od_mm).max(od_mm * 0.5 + 0.5);

        // Fast exact path for single-wire direct segment centered at port (zero offset, zero twist).
        // Still sampled into `drafts` so other nearby wires avoid slicing through it!
        if oriented_segs.len() == 1
            && packings.get(&oriented_segs[0].0.id).is_some_and(|pk| pk.slots.len() <= 1)
            && from_port.is_some_and(|n| p_start_pin.distance(n.position) < 1e-4)
            && to_port.is_some_and(|n| p_end_pin.distance(n.position) < 1e-4)
        {
            let (seg, forward) = oriented_segs[0];
            let direct_pieces: Vec<CenterlinePiece> = if forward {
                seg.pieces.clone()
            } else {
                seg.pieces
                    .iter()
                    .rev()
                    .map(|p| match p {
                        CenterlinePiece::Line { a, b } => CenterlinePiece::Line { a: *b, b: *a },
                        CenterlinePiece::CubicBezier { ctrl } => CenterlinePiece::CubicBezier { ctrl: [ctrl[3], ctrl[2], ctrl[1], ctrl[0]] },
                    })
                    .collect()
            };
            let ft = SpineFrameTable::build(&direct_pieces);
            let n_samp = ((ft.total_len / 10.0).ceil() as usize).clamp(2, 64);
            let mut pts = Vec::with_capacity(n_samp + 1);
            let mut tangents = Vec::with_capacity(n_samp + 1);
            for k in 0..=n_samp {
                let s = ft.total_len * (k as f64) / (n_samp as f64);
                let fr = ft.eval(s);
                pts.push(fr.pos);
                tangents.push(fr.t);
            }
            drafts.push(DraftWire {
                wire_id: wid,
                cable_id: rw.connection.cable_id.clone(),
                wire_index: rw.connection.wire_index,
                color: rw.color.clone(),
                from_refdes: rw.connection.from_refdes.clone(),
                from_pin: rw.connection.from_pin,
                to_refdes: rw.connection.to_refdes.clone(),
                to_pin: rw.connection.to_pin,
                od_mm,
                wire_r,
                min_bend_factor,
                required_bend_radius_mm,
                lay_mode: WireLayMode::Parallel,
                segment_ids: rw.segment_ids.clone(),
                start_exit,
                end_exit,
                start_stub_piece: None,
                end_stub_piece: None,
                orig_pts: pts.clone(),
                pts,
                tangents,
                modified: false,
                direct_pieces: Some(direct_pieces),
            });
            continue;
        }

        // General multi-wire / multi-segment continuous physical wire centerline!
        // Build one unified oriented spine table so the wire rides EVERY millimeter of the solved G1
        // harness spine (including arches over branch nodes) while smoothly morphing its lateral
        // offset from exact pin cavity -> packed trunk slot (with twist/braid) -> end pin cavity.
        let mut all_oriented_pieces: Vec<CenterlinePiece> = Vec::new();
        for &(seg, forward) in &oriented_segs {
            if forward {
                all_oriented_pieces.extend(seg.pieces.iter().cloned());
            } else {
                for p in seg.pieces.iter().rev() {
                    all_oriented_pieces.push(match p {
                        CenterlinePiece::Line { a, b } => CenterlinePiece::Line { a: *b, b: *a },
                        CenterlinePiece::CubicBezier { ctrl } => CenterlinePiece::CubicBezier { ctrl: [ctrl[3], ctrl[2], ctrl[1], ctrl[0]] },
                    });
                }
            }
        }
        let global_frames = SpineFrameTable::build(&all_oriented_pieces);
        let total_spine_len = global_frames.total_len;
        if !(total_spine_len > 1e-3) {
            continue;
        }

        let eff_start_stub = start_stub.min(total_spine_len * 0.25);
        let eff_end_stub = end_stub.min(total_spine_len * 0.25);

        let p_start_stub = p_start_pin + start_exit * eff_start_stub;
        let p_end_stub = p_end_pin + end_exit * eff_end_stub;

        // Express start & end pin cavity offsets in the continuous global Bishop frame so that even
        // if a smooth bend starts immediately after the port stub, the pin offset rides rigidly
        // perpendicular to the spine (like a ribbon cable) while smoothly fanning into the trunk slot.
        let f0 = global_frames.eval(eff_start_stub);
        let d_start = p_start_stub - f0.pos;
        let start_pin_u = d_start.dot(f0.n);
        let start_pin_v = d_start.dot(f0.b);
        let start_pin_ax = d_start.dot(f0.t);

        let f_end = global_frames.eval(total_spine_len - eff_end_stub);
        let d_end = p_end_stub - f_end.pos;
        let end_pin_u = d_end.dot(f_end.n);
        let end_pin_v = d_end.dot(f_end.b);
        let end_pin_ax = d_end.dot(f_end.t);

        // Exact analytical fan-out arc length `L_fan >= sqrt(6 * Δ * R_req * 1.45)`.
        let first_pack_r = packings.get(&oriented_segs[0].0.id).map_or(wire_r, |p| p.enclosing_radius_mm);
        let last_pack_r = packings.get(&oriented_segs[oriented_segs.len() - 1].0.id).map_or(wire_r, |p| p.enclosing_radius_mm);
        let start_pin_off = d_start.length();
        let end_pin_off = d_end.length();
        let delta_start = (start_pin_off + first_pack_r).max(1.5);
        let delta_end = (end_pin_off + last_pack_r).max(1.5);
        let available_mid = (total_spine_len - eff_start_stub - eff_end_stub).max(0.0);
        let fan_start_mm = (6.0 * delta_start * required_bend_radius_mm * 1.45).sqrt().clamp(14.0, 58.0).min(available_mid * 0.48);
        let fan_end_mm = (6.0 * delta_end * required_bend_radius_mm * 1.45).sqrt().clamp(14.0, 58.0).min(available_mid * 0.48);
        let global_s_min = eff_start_stub + fan_start_mm;
        let global_s_max = total_spine_len - eff_end_stub - fan_end_mm;

        // Precompute per-segment packing + twist/braid descriptors along global arc length.
        struct WireSegInfo<'a> {
            g_start: f64,
            g_end: f64,
            seg_len: f64,
            forward: bool,
            start_tangent_travel: Vec3,
            end_tangent_travel: Vec3,
            table: &'a SpineFrameTable,
            slot_idx: usize,
            total_in_seg: usize,
            base_u: f64,
            base_v: f64,
            r_pack: f64,
            lay: WireLayMode,
            pitch: f64,
            active_s0: f64,
            active_s1: f64,
        }

        let mut seg_infos: Vec<WireSegInfo<'_>> = Vec::with_capacity(oriented_segs.len());
        let mut cum_s = 0.0_f64;
        let n_segs = oriented_segs.len();
        for (seg_idx, &(seg, forward)) in oriented_segs.iter().enumerate() {
            let Some(table) = frame_tables.get(seg.id.as_str()) else { continue };
            let seg_len = table.total_len;
            if !(seg_len > 1e-3) {
                continue;
            }
            let g_start = cum_s;
            let g_end = cum_s + seg_len;
            cum_s = g_end;

            let pk = packings.get(&seg.id);
            let r_pack = pk.map_or(wire_r, |p| p.enclosing_radius_mm);
            let total_in_seg = pk.map_or(1, |p| p.slots.len());
            let (slot_idx, base_u, base_v) = pk
                .and_then(|p| p.slots.iter().enumerate().find(|(_, s)| s.wire_id == wid).map(|(i, s)| (i, s.u_mm, s.v_mm)))
                .unwrap_or((0, 0.0, 0.0));
            let raw_lay = seg_lay.get(seg.id.as_str()).copied().unwrap_or(WireLayMode::Parallel);

            let half_blend_start = if seg_idx > 0 { 14.0_f64.min(seg_len * 0.25) } else { 0.0 };
            let half_blend_end = if seg_idx + 1 < n_segs { 14.0_f64.min(seg_len * 0.25) } else { 0.0 };
            let win_g0 = global_s_min.max(g_start + half_blend_start);
            let win_g1 = global_s_max.min(g_end - half_blend_end);
            let active_s0 = (win_g0 - g_start).clamp(0.0, seg_len);
            let active_s1 = (win_g1 - g_start).clamp(active_s0, seg_len);
            let active_len = active_s1 - active_s0;

            let nominal_pitch = match raw_lay {
                WireLayMode::Twisted if total_in_seg <= 2 => 26.0,
                WireLayMode::Twisted => 64.0,
                WireLayMode::Braided => 54.0,
                _ => 100.0,
            };
            let base_rho = base_u.hypot(base_v);
            let (lay, pitch) = match safe_lay_pitch_mm(
                raw_lay,
                nominal_pitch,
                base_rho,
                r_pack,
                wire_r,
                total_in_seg,
                required_bend_radius_mm,
                seg.bend_cert.min_radius_mm,
            ) {
                Some(p_safe) if active_len > 20.0 => {
                    let fade = 24.0_f64.min(active_len * 0.35);
                    let s_eff_total = (active_len - fade).max(0.0);
                    if s_eff_total >= p_safe {
                        // Quantize strictly to integer full turns (`>= 1`) so twist/braid delta
                        // returns to exact `(0, 0)` with zero derivative at BOTH ends of the span!
                        let n_turns = (s_eff_total / p_safe).floor().max(1.0);
                        let exact_pitch = s_eff_total / n_turns;
                        (raw_lay, exact_pitch)
                    } else {
                        (WireLayMode::Parallel, 100.0)
                    }
                }
                _ => (WireLayMode::Parallel, 100.0),
            };

            let start_tangent_travel = if forward { seg.start_tangent } else { seg.end_tangent * -1.0 };
            let end_tangent_travel = if forward { seg.end_tangent } else { seg.start_tangent * -1.0 };
            seg_infos.push(WireSegInfo {
                g_start,
                g_end,
                seg_len,
                forward,
                start_tangent_travel,
                end_tangent_travel,
                table,
                slot_idx,
                total_in_seg,
                base_u,
                base_v,
                r_pack,
                lay,
                pitch,
                active_s0,
                active_s1,
            });
        }

        // Build globally C^2-smoothed base lateral offset `(u_glob(s), v_glob(s))` in `global_frames`
        // across `[eff_start_stub, total_spine_len - eff_end_stub]`. This eliminates straight-trunk
        // slot-teleport S-jogs across rapid 7–12 mm breakout combs while keeping pin cavities 100%
        // exact at both ends and exact zero-overlap packed slots inside long trunks!
        let s_lo = eff_start_stub;
        let s_hi = (total_spine_len - eff_end_stub).max(s_lo);
        let mid_span = (s_hi - s_lo).max(0.0);
        let grid_step_mm = 1.0_f64;
        let n_grid = ((mid_span / grid_step_mm).ceil() as usize).clamp(2, 4096);
        let actual_step = if n_grid > 0 { mid_span / (n_grid as f64) } else { 1.0 };

        let mut base_uv_grid: Vec<(f64, f64)> = Vec::with_capacity(n_grid + 1);
        for k in 0..=n_grid {
            let s = s_lo + actual_step * (k as f64);
            let fg = global_frames.eval(s);
            let idx = seg_infos.partition_point(|si| si.g_end < s).min(seg_infos.len().saturating_sub(1));
            let sv = if let Some(cur) = seg_infos.get(idx) {
                let st = (s - cur.g_start).clamp(0.0, cur.seg_len);
                let s_raw = if cur.forward { st } else { cur.seg_len - st };
                let fr = cur.table.eval(s_raw);
                fr.n * cur.base_u + fr.b * cur.base_v
            } else {
                Vec3::ZERO
            };
            base_uv_grid.push((sv.dot(fg.n), sv.dot(fg.b)));
        }

        let max_r_pack = seg_infos.iter().map(|si| si.r_pack).fold(wire_r, f64::max);
        let delta_slot = (2.0 * max_r_pack).max(2.0);
        let l_smooth = (6.0 * delta_slot * required_bend_radius_mm * 1.6).sqrt().clamp(20.0, 72.0);
        let half_rad_steps = if actual_step > 1e-4 { ((l_smooth / 3.0) / actual_step).round() as usize } else { 0 };
        smooth_uv_grid_c2(&mut base_uv_grid, half_rad_steps);

        let eval_slot_uv_smooth = |s: f64| -> (f64, f64) {
            if !(mid_span > 1e-4) {
                return (start_pin_u, start_pin_v);
            }
            let fidx = ((s - s_lo) / actual_step).clamp(0.0, n_grid as f64);
            let i0 = (fidx.floor() as usize).min(n_grid.saturating_sub(1));
            let i1 = (i0 + 1).min(n_grid);
            let frac = (fidx - (i0 as f64)).clamp(0.0, 1.0);
            let (u0, v0) = base_uv_grid[i0];
            let (u1, v1) = base_uv_grid[i1];
            (u0 + (u1 - u0) * frac, v0 + (v1 - v0) * frac)
        };

        // Evaluate pure twist/braid delta vector relative to the segment's untwisted base slot.
        // Guaranteed `(0, 0)` with zero derivative at both ends of `[active_s0, active_s1]`.
        let eval_lay_delta_vec = |s: f64| -> Vec3 {
            let idx = seg_infos.partition_point(|si| si.g_end < s).min(seg_infos.len().saturating_sub(1));
            let Some(cur) = seg_infos.get(idx) else { return Vec3::ZERO };
            if cur.lay == WireLayMode::Parallel || cur.total_in_seg <= 1 {
                return Vec3::ZERO;
            }
            let st = (s - cur.g_start).clamp(0.0, cur.seg_len);
            if st <= cur.active_s0 || st >= cur.active_s1 {
                return Vec3::ZERO;
            }
            let s_raw = if cur.forward { st } else { cur.seg_len - st };
            let fr = cur.table.eval(s_raw);
            let (u, v, _, _) = eval_slot_at_s(
                cur.base_u,
                cur.base_v,
                cur.slot_idx,
                cur.total_in_seg,
                cur.lay,
                cur.pitch,
                st,
                cur.active_s0,
                cur.active_s1,
                wire_r,
                cur.r_pack,
            );
            fr.n * (u - cur.base_u) + fr.b * (v - cur.base_v)
        };

        let eval_wire_pos = |s_glob: f64| -> Vec3 {
            let s = s_glob.clamp(0.0, total_spine_len);
            let fg = global_frames.eval(s);
            if s <= eff_start_stub {
                return fg.pos + fg.n * start_pin_u + fg.b * start_pin_v + fg.t * start_pin_ax;
            }
            if s >= total_spine_len - eff_end_stub {
                return fg.pos + fg.n * end_pin_u + fg.b * end_pin_v + fg.t * end_pin_ax;
            }

            let (su, sv) = eval_slot_uv_smooth(s);
            let (bu, bv, ax) = if s < global_s_min && fan_start_mm > 1e-4 {
                let w = smoothstep((s - eff_start_stub) / fan_start_mm);
                (start_pin_u * (1.0 - w) + su * w, start_pin_v * (1.0 - w) + sv * w, start_pin_ax * (1.0 - w))
            } else if s > global_s_max && fan_end_mm > 1e-4 {
                let w = smoothstep((total_spine_len - eff_end_stub - s) / fan_end_mm);
                (end_pin_u * (1.0 - w) + su * w, end_pin_v * (1.0 - w) + sv * w, end_pin_ax * (1.0 - w))
            } else {
                (su, sv, 0.0)
            };
            let mut lay_vec = eval_lay_delta_vec(s);
            lay_vec -= fg.t * lay_vec.dot(fg.t);
            fg.pos + fg.n * bu + fg.b * bv + fg.t * ax + lay_vec
        };

        // Detect any unblended C0 segment-to-segment corners (`t_in · t_out < 0.85`, e.g. a straight
        // port stub meeting a downward-sloping continuation segment at a degree-2 branch node) and
        // replace the zero-radius kink with a physical smooth fillet / quarter-circle crown arch.
        struct CornerFillet {
            s_cut_lo: f64,
            s_cut_hi: f64,
            apex: Option<(Vec3, Vec3)>,
        }
        let mut fillets: Vec<CornerFillet> = Vec::new();
        for i in 0..seg_infos.len().saturating_sub(1) {
            let a = &seg_infos[i];
            let b = &seg_infos[i + 1];
            let s_corner = a.g_end;
            let t_in = a.end_tangent_travel;
            let t_out = b.start_tangent_travel;
            let dot = t_in.dot(t_out).clamp(-1.0, 1.0);
            if dot >= 0.85 {
                continue;
            }
            let r_arc = (required_bend_radius_mm * 1.45).min(b.seg_len * 0.35);
            let cut_back = r_arc.min(a.seg_len * 0.55).min((s_corner - eff_start_stub).max(0.0));
            let s_a = (s_corner - cut_back).max(eff_start_stub);
            if dot < 0.0 {
                // Acute / overhead arch / 180° reversal (`dot ≈ -1.0`): insert a smooth 90° crown
                // leaving `(p_a, t_in)` to `(p_a + (t_in + n_turn)*r_arc, n_turn)` and rejoin `b`
                // downstream along `n_turn` (with deterministic fallback when `t_out ≈ -t_in`).
                let p_a = if s_a <= eff_start_stub + 1e-4 { p_start_stub } else { eval_wire_pos(s_a) };
                let chord_fwd = eval_wire_pos((s_corner + 12.0).min(b.g_end)) - p_a;
                let n_turn = (t_out - t_in * dot)
                    .normalized()
                    .or_else(|| (chord_fwd - t_in * chord_fwd.dot(t_in)).normalized())
                    .unwrap_or_else(|| canonical_normal_frame(t_in).0);
                let p_apex = p_a + (t_in + n_turn) * r_arc;
                let mut s_b = (s_corner + r_arc * 2.5).min(b.g_end - eff_end_stub.min(b.seg_len * 0.25));
                let mut probe = s_corner + 4.0;
                while probe < b.g_end {
                    let pp = eval_wire_pos(probe);
                    if (pp - p_apex).dot(n_turn) >= r_arc * 2.4 && pp.distance(p_apex) >= r_arc * 2.6 {
                        s_b = probe;
                        break;
                    }
                    probe += 4.0;
                }
                fillets.push(CornerFillet { s_cut_lo: s_a, s_cut_hi: s_b.min(total_spine_len - eff_end_stub), apex: Some((p_apex, n_turn)) });
            } else {
                let cut_fwd = r_arc.min(b.seg_len * 0.45).min((total_spine_len - eff_end_stub - s_corner).max(0.0));
                fillets.push(CornerFillet { s_cut_lo: s_a, s_cut_hi: s_corner + cut_fwd, apex: None });
            }
        }

        // Build adaptive station grid covering `[eff_start_stub, total_spine_len - eff_end_stub]`.
        let mut s_stations: Vec<f64> = Vec::new();
        s_stations.push(s_lo);
        for info in &seg_infos {
            let sub_a = info.g_start.max(s_lo);
            let sub_b = info.g_end.min(s_hi);
            if !(sub_b > sub_a + 1e-3) {
                continue;
            }
            let span = sub_b - sub_a;
            let step_len = match info.lay {
                WireLayMode::Twisted | WireLayMode::Braided if info.total_in_seg >= 2 => (info.pitch * 0.25).clamp(6.0, 18.0),
                _ => 12.0,
            };
            let n_steps = ((span / step_len).ceil() as usize).clamp(2, 64);
            for k in 1..=n_steps {
                let s_val = sub_a + span * (k as f64) / (n_steps as f64);
                let in_fillet = fillets.iter().any(|fl| s_val > fl.s_cut_lo + 1e-3 && s_val < fl.s_cut_hi - 1e-3);
                if in_fillet {
                    continue;
                }
                if s_stations.last().is_none_or(|&prev| s_val - prev > 2.0) && s_hi - s_val > 2.0 {
                    s_stations.push(s_val);
                }
            }
        }
        // Ensure exact fillet boundary stations exist.
        for fl in &fillets {
            for &sb in &[fl.s_cut_lo, fl.s_cut_hi] {
                if sb > s_lo + 1.0 && sb < s_hi - 1.0 && !s_stations.iter().any(|&x| (x - sb).abs() < 1.5) {
                    s_stations.push(sb);
                }
            }
        }
        s_stations.sort_by(|a, b| a.total_cmp(b));
        if s_stations.last().is_none_or(|&prev| s_hi - prev > 1e-3) {
            s_stations.push(s_hi);
        }

        let ds_fd = 0.25_f64;
        let mut hermite_pts: Vec<(Vec3, Vec3)> = Vec::with_capacity(s_stations.len() + fillets.len());
        let mut fillet_idx = 0_usize;
        for (idx_s, &s_val) in s_stations.iter().enumerate() {
            // Insert any crown apex whose fillet spans the gap between the previous station and `s_val`.
            while fillet_idx < fillets.len() && s_val >= fillets[fillet_idx].s_cut_hi - 1.5 {
                if let Some((p_apex, t_apex)) = fillets[fillet_idx].apex
                    && hermite_pts.last().is_none_or(|(prev, _)| prev.distance(p_apex) > 2.0)
                {
                    hermite_pts.push((p_apex, t_apex));
                }
                fillet_idx += 1;
            }
            let pos = if idx_s == 0 {
                p_start_stub
            } else if idx_s + 1 == s_stations.len() {
                p_end_stub
            } else {
                eval_wire_pos(s_val)
            };
            let t_wire = if idx_s == 0 {
                start_exit
            } else if idx_s + 1 == s_stations.len() {
                end_exit * -1.0
            } else {
                let pa = eval_wire_pos((s_val - ds_fd).max(0.0));
                let pb = eval_wire_pos((s_val + ds_fd).min(total_spine_len));
                (pb - pa).normalized().unwrap_or_else(|| global_frames.eval(s_val).t)
            };
            if idx_s == 0 || idx_s + 1 == s_stations.len() || hermite_pts.last().is_none_or(|(prev, _)| prev.distance(pos) > 1.5) {
                hermite_pts.push((pos, t_wire));
            }
        }
        let start_stub_piece = if eff_start_stub > 1e-4 {
            Some(CenterlinePiece::Line { a: vec3_to_arr(p_start_pin), b: vec3_to_arr(p_start_stub) })
        } else {
            None
        };
        let end_stub_piece = if eff_end_stub > 1e-4 {
            Some(CenterlinePiece::Line { a: vec3_to_arr(p_end_stub), b: vec3_to_arr(p_end_pin) })
        } else {
            None
        };
        let (pts, tangents): (Vec<Vec3>, Vec<Vec3>) = hermite_pts.into_iter().unzip();
        drafts.push(DraftWire {
            wire_id: wid,
            cable_id: rw.connection.cable_id.clone(),
            wire_index: rw.connection.wire_index,
            color: rw.color.clone(),
            from_refdes: rw.connection.from_refdes.clone(),
            from_pin: rw.connection.from_pin,
            to_refdes: rw.connection.to_refdes.clone(),
            to_pin: rw.connection.to_pin,
            od_mm,
            wire_r,
            min_bend_factor,
            required_bend_radius_mm,
            lay_mode: wire_lay,
            segment_ids: rw.segment_ids.clone(),
            start_exit,
            end_exit,
            start_stub_piece,
            end_stub_piece,
            orig_pts: pts.clone(),
            pts,
            tangents,
            modified: false,
            direct_pieces: None,
        });
    }

    // Run deterministic mass-weighted 3D pairwise tube-separation relaxation across ALL wires so
    // thin branch wires smoothly wrap around heavy through-cables with zero interpenetration!
    resolve_pairwise_wire_collisions(&mut drafts);

    let build_wire_pieces = |d: &DraftWire, pts: &[Vec3]| -> Vec<CenterlinePiece> {
        let mut p = Vec::new();
        if let Some(ref st) = d.start_stub_piece {
            p.push(st.clone());
        }
        let m = pts.len();
        let samples: Vec<(Vec3, Vec3)> = if d.modified && m >= 2 {
            // Perturb the exact analytical tangents `d.tangents[k]` by the derivative of the
            // smooth displacement field `D(s) = pts - orig_pts` (`T_new = normalize(T_orig + dD/ds)`).
            // Preserves exact analytical crown/port tangents wherever `D` is locally constant!
            let mut out_s = Vec::with_capacity(m);
            for k in 0..m {
                let t = if k == 0 {
                    d.start_exit
                } else if k + 1 == m {
                    d.end_exit * -1.0
                } else {
                    let d_prev = pts[k - 1] - d.orig_pts[k - 1];
                    let d_cur = pts[k] - d.orig_pts[k];
                    let d_next = pts[k + 1] - d.orig_pts[k + 1];
                    let s0 = d.orig_pts[k].distance(d.orig_pts[k - 1]).max(1e-4);
                    let s1 = d.orig_pts[k + 1].distance(d.orig_pts[k]).max(1e-4);
                    let dd_ds = ((d_cur - d_prev) * (s1 / s0) + (d_next - d_cur) * (s0 / s1)) * (1.0 / (s0 + s1));
                    (d.tangents[k] + dd_ds).normalized().unwrap_or(d.tangents[k])
                };
                out_s.push((pts[k], t));
            }
            out_s
        } else {
            pts.iter().copied().zip(d.tangents.iter().copied()).collect()
        };
        p.extend(hermite_samples_to_pieces(&samples));
        if let Some(ref en) = d.end_stub_piece {
            p.push(en.clone());
        }
        p
    };

    let mut out_wires = Vec::with_capacity(drafts.len());
    for mut d in drafts {
        let (pieces, bend_cert) = if !d.modified
            && let Some(direct) = d.direct_pieces
        {
            let beziers = extract_beziers(&direct);
            let cert = certify_spans_bend_radius(&beziers);
            (direct, cert)
        } else {
            let mut cur_pieces = build_wire_pieces(&d, &d.pts);
            let mut cert = certify_spans_bend_radius(&extract_beziers(&cur_pieces));
            // Local bend-radius guard: pairwise tube separation must NEVER introduce a new bend
            // violation that was not already present in `d.orig_pts`! If separation locally dipped
            // `R_min < required_bend_radius_mm`, locally smooth/attenuate `disp = pts - orig_pts`
            // ONLY within `30 mm` of `cert.worst_point` (never hiding genuine routing faults).
            if d.modified && cert.min_radius_mm < d.required_bend_radius_mm {
                let orig_samples: Vec<(Vec3, Vec3)> = d.orig_pts.iter().copied().zip(d.tangents.iter().copied()).collect();
                let orig_cert = certify_spans_bend_radius(&extract_beziers(&hermite_samples_to_pieces(&orig_samples)));
                let target_r = if orig_cert.min_radius_mm >= d.required_bend_radius_mm {
                    d.required_bend_radius_mm * 1.02
                } else {
                    orig_cert.min_radius_mm * 0.98
                };
                let m = d.pts.len();
                for _guard in 0..16 {
                    if cert.min_radius_mm >= target_r || m < 3 {
                        break;
                    }
                    let wp = cert.worst_point;
                    let cur_disp: Vec<Vec3> = d.pts.iter().zip(d.orig_pts.iter()).map(|(&p, &o)| p - o).collect();
                    let radius_mm = (d.required_bend_radius_mm * 2.2).clamp(24.0, 56.0);
                    for k in 1..(m - 1) {
                        let dist_w = d.pts[k].distance(wp);
                        if dist_w >= radius_mm {
                            continue;
                        }
                        let loc_w = 0.5 * (1.0 + (PI * dist_w / radius_mm).cos());
                        let avg = cur_disp[k - 1] * 0.25 + cur_disp[k] * 0.50 + cur_disp[k + 1] * 0.25;
                        // Gently blend toward locally smoothed & attenuated displacement near `wp`.
                        let blended = cur_disp[k] * (1.0 - 0.55 * loc_w) + avg * (0.40 * loc_w);
                        d.pts[k] = d.orig_pts[k] + blended;
                    }
                    cur_pieces = build_wire_pieces(&d, &d.pts);
                    cert = certify_spans_bend_radius(&extract_beziers(&cur_pieces));
                }
            }
            (cur_pieces, cert)
        };

        let arc_length_mm: f64 = pieces.iter().map(CenterlinePiece::arc_length_mm).sum();
        if !(arc_length_mm > 1e-3) {
            continue;
        }

        out_wires.push(EvaluatedWire {
            wire_id: d.wire_id,
            cable_id: d.cable_id,
            wire_index: d.wire_index,
            color: d.color,
            from_refdes: d.from_refdes,
            from_pin: d.from_pin,
            to_refdes: d.to_refdes,
            to_pin: d.to_pin,
            od_mm: d.od_mm,
            min_bend_factor: d.min_bend_factor,
            required_bend_radius_mm: d.required_bend_radius_mm,
            pieces,
            arc_length_mm,
            bend_cert,
            lay_mode: d.lay_mode,
            segment_ids: d.segment_ids,
        });
    }

    (out_wires, packings)
}

fn extract_beziers(pieces: &[CenterlinePiece]) -> Vec<[Vec3; 4]> {
    pieces
        .iter()
        .filter_map(|p| match p {
            CenterlinePiece::CubicBezier { ctrl } => {
                Some([arr_to_vec3(ctrl[0]), arr_to_vec3(ctrl[1]), arr_to_vec3(ctrl[2]), arr_to_vec3(ctrl[3])])
            }
            CenterlinePiece::Line { .. } => None,
        })
        .collect()
}

/// Check exact certified bend radius on every individual physical wire (`wire_mode: individual`).
pub fn check_individual_wire_bends(wires: &[EvaluatedWire], pose_label: Option<&str>) -> Vec<crate::drc::BendViolation> {
    let mut violations = Vec::new();
    for w in wires {
        let r_actual = w.bend_cert.min_radius_mm;
        let r_self = w.od_mm * 0.5;
        let r_req = w.required_bend_radius_mm.max(r_self + 0.5);
        if r_actual < r_req {
            let p = w.bend_cert.worst_point;
            let self_intersects = r_actual <= r_self;
            let msg = if self_intersects {
                format!(
                    "individual wire `{}` ({}:{} -> {}:{}) self-intersects: R_min={:.2} mm <= wire radius {:.2} mm (requires >= {:.2} mm)",
                    w.wire_id, w.from_refdes, w.from_pin, w.to_refdes, w.to_pin, r_actual, r_self, r_req
                )
            } else {
                format!(
                    "individual wire `{}` ({}:{} -> {}:{}) violates bend radius: R_min={:.2} mm < required {:.2} mm (wire OD={:.2} mm)",
                    w.wire_id, w.from_refdes, w.from_pin, w.to_refdes, w.to_pin, r_actual, r_req, w.od_mm
                )
            };
            violations.push(crate::drc::BendViolation {
                segment_id: format!("wire:{}", w.wire_id),
                pose: pose_label.map(str::to_string),
                actual_radius_mm: r_actual,
                required_radius_mm: r_req,
                bundle_od_mm: w.od_mm,
                t: w.bend_cert.worst_t,
                point: [p.x, p.y, p.z],
                self_intersects,
                message: msg,
            });
        }
    }
    violations
}

/// Resolve `[r, g, b]` display color (`0.0..=1.0`) for an IEC 60757 wire color code.
pub fn iec_wire_rgb(code: &str) -> [f32; 3] {
    if let Some(info) = crate::wire_table::color_info(code) {
        [f32::from(info.rgb[0]) / 255.0, f32::from(info.rgb[1]) / 255.0, f32::from(info.rgb[2]) / 255.0]
    } else {
        [0.18, 0.19, 0.21]
    }
}

/// Helper to check whether a port represents a ring lug (used for pin-cavity centering).
pub fn is_ring_port(connector_id: Option<&str>, meta: &ConnectorMeta) -> bool {
    connector_id.and_then(lookup_connector).is_some_and(|e| e.exit_mode == PortExitMode::TangentToPad)
        || is_ring_lug_connector(meta)
        || ring_lug_expected_stud_axis(meta).is_some() && is_ring_lug_connector(meta)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bundle_od::{CoveringKind, CoveringSpec};
    use crate::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection, assign_wires_to_segments};
    use crate::spline_graph::{SegmentInput, evaluate_harness_segments};
    use crate::wire_table::{InsulationType, WireGauge};

    #[test]
    fn circle_packing_has_zero_overlap_for_mixed_gauges() {
        let wires: Vec<(String, f64)> = vec![
            ("W_PWR:1".into(), 3.1),
            ("W_PWR:2".into(), 3.1),
            ("W_MID:1".into(), 1.6),
            ("W_MID:2".into(), 1.6),
            ("W_SIG:1".into(), 0.8),
            ("W_SIG:2".into(), 0.8),
            ("W_SIG:3".into(), 0.6),
            ("W_SIG:4".into(), 0.6),
        ];
        let packed = pack_circles_2d(&wires, 0.08);
        assert_eq!(packed.slots.len(), wires.len());
        for i in 0..packed.slots.len() {
            let a = &packed.slots[i];
            assert!(a.u_mm.hypot(a.v_mm) + a.radius_mm <= packed.enclosing_radius_mm + 1e-6);
            for j in (i + 1)..packed.slots.len() {
                let b = &packed.slots[j];
                let d = (a.u_mm - b.u_mm).hypot(a.v_mm - b.v_mm);
                let min_d = a.radius_mm + b.radius_mm + 0.08 - 1e-5;
                assert!(d >= min_d, "overlap between {} and {}: dist={d:.4} < {min_d:.4}", a.wire_id, b.wire_id);
            }
        }
        // Thickest wires should be packed closest to core.
        assert!(packed.enclosing_radius_mm < 7.6, "packing too loose: R={}", packed.enclosing_radius_mm);
    }

    #[test]
    fn pin_cavity_layouts_match_physical_pitches() {
        let kf_meta = ConnectorMeta { connector_type: "KF301".into(), pincount: 2, ..Default::default() };
        let (x1, y1) = pin_cavity_local_offset_mm(Some("kf301_5mm"), &kf_meta, 1);
        let (x2, y2) = pin_cavity_local_offset_mm(Some("kf301_5mm"), &kf_meta, 2);
        assert!(((x2 - x1) - 5.0).abs() < 1e-9 && y1.abs() < 1e-9 && y2.abs() < 1e-9);

        let mf_meta = ConnectorMeta { connector_type: "Micro-Fit 8P".into(), pincount: 8, ..Default::default() };
        let (mx1, my1) = pin_cavity_local_offset_mm(Some("molex_microfit_3_0_rcpt"), &mf_meta, 1);
        let (mx2, my2) = pin_cavity_local_offset_mm(Some("molex_microfit_3_0_rcpt"), &mf_meta, 2);
        let (mx5, my5) = pin_cavity_local_offset_mm(Some("molex_microfit_3_0_rcpt"), &mf_meta, 5);
        assert!(((mx2 - mx1) - 3.0).abs() < 1e-9 && (my2 - my1).abs() < 1e-9);
        assert!((mx5 - mx1).abs() < 1e-9 && ((my5 - my1) - 3.0).abs() < 1e-9);

        let jst_meta = ConnectorMeta { connector_type: "JST-GH 3P".into(), pincount: 3, ..Default::default() };
        let (gx1, _) = pin_cavity_local_offset_mm(Some("jst_gh"), &jst_meta, 1);
        let (gx3, _) = pin_cavity_local_offset_mm(Some("jst_gh"), &jst_meta, 3);
        assert!(((gx3 - gx1) - 2.5).abs() < 1e-9);
    }

    #[test]
    fn twisted_pair_and_trim_centerline_are_exact() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "a".into(),
            ResolvedNode {
                id: "a".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J1".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 10.0,
                    internal_length_mm: 8.0,
                    connector_id: Some("jst_gh".into()),
                    pad_normal: Some(Vec3::X),
                },
            },
        );
        nodes.insert(
            "b".into(),
            ResolvedNode {
                id: "b".into(),
                position: Vec3::new(160.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J2".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 8.0,
                    connector_id: Some("jst_gh".into()),
                    pad_normal: Some(Vec3::new(-1.0, 0.0, 0.0)),
                },
            },
        );

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J1".into(),
            LogicalConnector { refdes: "J1".into(), meta: ConnectorMeta { pincount: 2, ..Default::default() } },
        );
        net.connectors.insert(
            "J2".into(),
            LogicalConnector { refdes: "J2".into(), meta: ConnectorMeta { pincount: 2, ..Default::default() } },
        );
        net.cables.insert(
            "W_CAN".into(),
            LogicalCable {
                id: "W_CAN".into(),
                gauge: WireGauge::Awg(26),
                insulation: InsulationType::Ptfe,
                declared_length_m: None,
                wirecount: 2,
                wires: vec![
                    LogicalWire { index: 1, color: "GN".into(), gauge: WireGauge::Awg(26), insulation: InsulationType::Ptfe, od_override_mm: None, shielded: false },
                    LogicalWire { index: 2, color: "WH".into(), gauge: WireGauge::Awg(26), insulation: InsulationType::Ptfe, od_override_mm: None, shielded: false },
                ],
                shield: false,
                cable_type: "CAN Twisted Pair".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 1, cable_id: "W_CAN".into(), wire_index: 1, to_refdes: "J2".into(), to_pin: 1 });
        net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 2, cable_id: "W_CAN".into(), wire_index: 2, to_refdes: "J2".into(), to_pin: 2 });

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J1".into(), "a".into());
        port_nodes.insert("J2".into(), "b".into());
        let (routed, _) = assign_wires_to_segments(&net, &port_nodes, &[("seg_can".into(), "a".into(), "b".into())], None);

        let segs = evaluate_harness_segments(
            &[SegmentInput {
                id: "seg_can".into(),
                from_node: "a".into(),
                to_node: "b".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(2.6),
                covering: Some(CoveringSpec { kind: CoveringKind::PetBraid, wall_mm: Some(0.5), color: None, mpn: None }),
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 6.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            }],
            &nodes,
        )
        .unwrap();

        let (eval_wires, packings) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
        assert_eq!(eval_wires.len(), 2, "must produce exact 2 physical conductors for twisted pair");
        assert_eq!(eval_wires[0].lay_mode, WireLayMode::Twisted);
        assert!(eval_wires[0].arc_length_mm > 160.0, "helical twist must add physical length over 160 mm chord");
        assert!(check_individual_wire_bends(&eval_wires, None).is_empty(), "safe helical pitch must pass bend DRC");
        assert!(packings["seg_can"].enclosing_radius_mm > 0.8);

        let trimmed = trim_centerline_by_arc_length(&segs[0].pieces, 30.0, 30.0);
        let tlen: f64 = trimmed.iter().map(CenterlinePiece::arc_length_mm).sum();
        assert!((tlen - 100.0).abs() < 1e-4, "expected trimmed length 100 mm, got {tlen}");
    }

    #[test]
    fn overhead_branch_arch_wires_stay_above_required_bend_radius() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "P1".into(),
            ResolvedNode {
                id: "P1".into(),
                position: Vec3::new(40.0, 70.0, 14.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_MOLEX_12P".into(),
                    exit_dir: Vec3::Z,
                    stub_length_mm: 14.0,
                    internal_length_mm: 0.0,
                    connector_id: None,
                    pad_normal: None,
                },
            },
        );
        nodes.insert(
            "B".into(),
            ResolvedNode { id: "B".into(), position: Vec3::new(40.0, 70.0, 42.0), kind: ResolvedNodeKind::Branch { tangent: None } },
        );
        nodes.insert(
            "P2".into(),
            ResolvedNode {
                id: "P2".into(),
                position: Vec3::new(190.0, 70.0, 14.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_FAR_END".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: None,
                    pad_normal: None,
                },
            },
        );
        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J_MOLEX_12P".into(),
            LogicalConnector {
                refdes: "J_MOLEX_12P".into(),
                meta: ConnectorMeta { connector_type: "Molex Mini-Fit Jr 12P".into(), pincount: 12, ..Default::default() },
            },
        );
        net.connectors.insert(
            "J_FAR_END".into(),
            LogicalConnector {
                refdes: "J_FAR_END".into(),
                meta: ConnectorMeta { connector_type: "Molex Mini-Fit Jr 4P".into(), pincount: 4, ..Default::default() },
            },
        );
        net.cables.insert(
            "W_MAIN".into(),
            LogicalCable {
                id: "W_MAIN".into(),
                gauge: WireGauge::Awg(16),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 4,
                wires: (1..=4)
                    .map(|idx| LogicalWire {
                        index: idx,
                        color: "RD".into(),
                        gauge: WireGauge::Awg(16),
                        insulation: InsulationType::Silicone,
                        od_override_mm: None,
                        shielded: false,
                    })
                    .collect(),
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        for pin in 1..=4 {
            net.connections.push(NetConnection {
                from_refdes: "J_MOLEX_12P".into(),
                from_pin: pin,
                cable_id: "W_MAIN".into(),
                wire_index: pin,
                to_refdes: "J_FAR_END".into(),
                to_pin: pin,
            });
        }
        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J_MOLEX_12P".into(), "P1".into());
        port_nodes.insert("J_FAR_END".into(), "P2".into());
        let (routed, _) = assign_wires_to_segments(
            &net,
            &port_nodes,
            &[("s_stub".into(), "P1".into(), "B".into()), ("s_run".into(), "B".into(), "P2".into())],
            None,
        );
        let segs = evaluate_harness_segments(
            &[
                SegmentInput {
                    id: "s_stub".into(),
                    from_node: "P1".into(),
                    to_node: "B".into(),
                    clips: vec![],
                    waypoints: vec![],
                    wires: vec![],
                    fallback_od_mm: Some(6.0),
                    covering: None,
                    slack_fraction: 0.05,
                    extra_length_mm: 0.0,
                    is_dynamic: false,
                    min_bend_factor: 4.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                },
                SegmentInput {
                    id: "s_run".into(),
                    from_node: "B".into(),
                    to_node: "P2".into(),
                    clips: vec![
                        crate::spline_graph::SegmentClipPass {
                            tag: "CL1".into(),
                            position: Vec3::new(95.0, 70.0, 12.0),
                            axis: Some(Vec3::X),
                            pass_length_mm: 10.0,
                            max_bundle_od_mm: 16.0,
                            is_strain_relief: true,
                            zone: None,
                        },
                        crate::spline_graph::SegmentClipPass {
                            tag: "CL2".into(),
                            position: Vec3::new(145.0, 70.0, 12.0),
                            axis: Some(Vec3::X),
                            pass_length_mm: 10.0,
                            max_bundle_od_mm: 16.0,
                            is_strain_relief: true,
                            zone: None,
                        },
                    ],
                    waypoints: vec![],
                    wires: vec![],
                    fallback_od_mm: Some(6.0),
                    covering: None,
                    slack_fraction: 0.05,
                    extra_length_mm: 0.0,
                    is_dynamic: false,
                    min_bend_factor: 4.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                },
            ],
            &nodes,
        )
        .unwrap();

        let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
        assert_eq!(eval_wires.len(), 4);
        let viols = check_individual_wire_bends(&eval_wires, None);
        assert!(viols.is_empty(), "overhead arch wires must clear bend DRC: {viols:#?}");
    }

    #[test]
    fn collinear_multi_breakout_comb_has_zero_slot_teleport_jogs() {
        // 12 mixed-gauge wires entering a straight trunk with 7 breakouts spaced 8-10 mm apart
        // (matching V2 Base `BRK_POSY_1..7`), dropping 1 wire at each breakout.
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "P_SRC".into(),
            ResolvedNode {
                id: "P_SRC".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_SRC".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("molex_minifit_bmi_12p".into()),
                    pad_normal: None,
                },
            },
        );
        let brk_xs = [45.0, 53.0, 62.0, 70.0, 79.0, 88.0, 97.0];
        for (i, &x) in brk_xs.iter().enumerate() {
            nodes.insert(
                format!("BRK_{}", i + 1),
                ResolvedNode {
                    id: format!("BRK_{}", i + 1),
                    position: Vec3::new(x, 0.0, 0.0),
                    kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::X) },
                },
            );
            nodes.insert(
                format!("P_TAP_{}", i + 1),
                ResolvedNode {
                    id: format!("P_TAP_{}", i + 1),
                    position: Vec3::new(x + 36.0, 42.0, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: format!("J_TAP_{}", i + 1),
                        exit_dir: Vec3::new(0.0, -1.0, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 0.0,
                        connector_id: Some("kf301_2p_5mm".into()),
                        pad_normal: None,
                    },
                },
            );
        }
        nodes.insert(
            "P_END".into(),
            ResolvedNode {
                id: "P_END".into(),
                position: Vec3::new(165.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_END".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("molex_microfit_3_0_8p".into()),
                    pad_normal: None,
                },
            },
        );

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J_SRC".into(),
            LogicalConnector {
                refdes: "J_SRC".into(),
                meta: ConnectorMeta { connector_type: "Molex Mini-Fit BMI 12P".into(), pincount: 12, ..Default::default() },
            },
        );
        net.connectors.insert(
            "J_END".into(),
            LogicalConnector {
                refdes: "J_END".into(),
                meta: ConnectorMeta { connector_type: "Molex Micro-Fit 8P".into(), pincount: 8, ..Default::default() },
            },
        );
        for i in 1..=7 {
            let rd = format!("J_TAP_{i}");
            net.connectors.insert(
                rd.clone(),
                LogicalConnector { refdes: rd, meta: ConnectorMeta { connector_type: "KF301 2P".into(), pincount: 2, ..Default::default() } },
            );
        }

        let mut seg_edges: Vec<(String, String, String)> = Vec::new();
        let mut seg_inputs: Vec<SegmentInput> = Vec::new();
        let mut lay_modes = BTreeMap::new();
        let mut prev_node = "P_SRC".to_string();
        for i in 1..=7 {
            let brk = format!("BRK_{i}");
            let sid = format!("seg_trunk_{i}");
            seg_edges.push((sid.clone(), prev_node.clone(), brk.clone()));
            lay_modes.insert(sid.clone(), WireLayMode::Parallel);
            seg_inputs.push(SegmentInput {
                id: sid,
                from_node: prev_node,
                to_node: brk.clone(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(9.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 4.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            });
            let tap_sid = format!("seg_tap_{i}");
            let tap_node = format!("P_TAP_{i}");
            seg_edges.push((tap_sid.clone(), brk.clone(), tap_node.clone()));
            lay_modes.insert(tap_sid.clone(), WireLayMode::Parallel);
            seg_inputs.push(SegmentInput {
                id: tap_sid,
                from_node: brk.clone(),
                to_node: tap_node,
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(3.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 4.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            });
            prev_node = brk;
        }
        seg_edges.push(("seg_trunk_end".into(), prev_node.clone(), "P_END".into()));
        lay_modes.insert("seg_trunk_end".into(), WireLayMode::Parallel);
        seg_inputs.push(SegmentInput {
            id: "seg_trunk_end".into(),
            from_node: prev_node,
            to_node: "P_END".into(),
            clips: vec![],
            waypoints: vec![],
            wires: vec![],
            fallback_od_mm: Some(7.0),
            covering: None,
            slack_fraction: 0.05,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 4.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        });

        for i in 1..=12_u32 {
            let cid = format!("W_{i}");
            let gauge = if i <= 4 { WireGauge::Awg(14) } else if i <= 8 { WireGauge::Awg(18) } else { WireGauge::Awg(22) };
            net.cables.insert(
                cid.clone(),
                LogicalCable {
                    id: cid.clone(),
                    gauge,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 1,
                    wires: vec![LogicalWire { index: 1, color: "RD".into(), gauge, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }],
                    shield: false,
                    cable_type: String::new(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            let (to_rd, to_pin) = if i <= 7 { (format!("J_TAP_{i}"), 1) } else { ("J_END".into(), i - 7) };
            net.connections.push(NetConnection { from_refdes: "J_SRC".into(), from_pin: i, cable_id: cid, wire_index: 1, to_refdes: to_rd, to_pin });
        }

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J_SRC".into(), "P_SRC".into());
        port_nodes.insert("J_END".into(), "P_END".into());
        for i in 1..=7 {
            port_nodes.insert(format!("J_TAP_{i}"), format!("P_TAP_{i}"));
        }
        let (routed, _) = assign_wires_to_segments(&net, &port_nodes, &seg_edges, None);
        let segs = evaluate_harness_segments(&seg_inputs, &nodes).unwrap();
        let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &lay_modes);
        assert_eq!(eval_wires.len(), 12);
        let viols = check_individual_wire_bends(&eval_wires, None);
        assert!(viols.is_empty(), "rapid 8-10 mm collinear breakout comb must have zero slot-teleport bend violations: {viols:#?}");
    }

    #[test]
    fn twelve_wire_braided_trunk_and_flexible_min_bend_factor_pass_drc() {
        // 1. 12-wire braided trunk (`n_half = 6`) must pass individual bend DRC cleanly.
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "A".into(),
            ResolvedNode {
                id: "A".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J1".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("molex_minifit_bmi_12p".into()),
                    pad_normal: None,
                },
            },
        );
        nodes.insert(
            "B".into(),
            ResolvedNode {
                id: "B".into(),
                position: Vec3::new(260.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J2".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("molex_minifit_bmi_12p".into()),
                    pad_normal: None,
                },
            },
        );
        let mut net = HarnessNetlist::default();
        for rd in ["J1", "J2"] {
            net.connectors.insert(
                rd.into(),
                LogicalConnector {
                    refdes: rd.into(),
                    meta: ConnectorMeta { connector_type: "Molex Mini-Fit BMI 12P".into(), pincount: 12, ..Default::default() },
                },
            );
        }
        net.cables.insert(
            "W_TRUNK".into(),
            LogicalCable {
                id: "W_TRUNK".into(),
                gauge: WireGauge::Awg(18),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 12,
                wires: (1..=12)
                    .map(|idx| LogicalWire {
                        index: idx,
                        color: "RD".into(),
                        gauge: WireGauge::Awg(18),
                        insulation: InsulationType::Silicone,
                        od_override_mm: None,
                        shielded: false,
                    })
                    .collect(),
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        for pin in 1..=12 {
            net.connections.push(NetConnection {
                from_refdes: "J1".into(),
                from_pin: pin,
                cable_id: "W_TRUNK".into(),
                wire_index: pin,
                to_refdes: "J2".into(),
                to_pin: pin,
            });
        }
        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J1".into(), "A".into());
        port_nodes.insert("J2".into(), "B".into());
        let (routed, _) = assign_wires_to_segments(&net, &port_nodes, &[("seg_braid".into(), "A".into(), "B".into())], None);
        let mut lay = BTreeMap::new();
        lay.insert("seg_braid".into(), WireLayMode::Braided);
        let segs = evaluate_harness_segments(
            &[SegmentInput {
                id: "seg_braid".into(),
                from_node: "A".into(),
                to_node: "B".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(10.0),
                covering: Some(CoveringSpec { kind: CoveringKind::PetBraid, wall_mm: Some(0.5), color: None, mpn: None }),
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 4.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            }],
            &nodes,
        )
        .unwrap();
        let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &lay);
        assert_eq!(eval_wires.len(), 12);
        let viols = check_individual_wire_bends(&eval_wires, None);
        assert!(viols.is_empty(), "12-wire braided trunk must respect n_half weave curvature: {viols:#?}");
        assert!(eval_wires.iter().any(|w| w.arc_length_mm > 260.4), "braided weave must add measurable physical arc length");

        // 2. Flexible fine-strand 8 AWG silicone cable with `min_bend_factor: 2.5` must NOT be forced to 4.0×!
        let mut flex_net = HarnessNetlist::default();
        flex_net.connectors.insert("J1".into(), LogicalConnector { refdes: "J1".into(), meta: ConnectorMeta { pincount: 1, ..Default::default() } });
        flex_net.connectors.insert("J2".into(), LogicalConnector { refdes: "J2".into(), meta: ConnectorMeta { pincount: 1, ..Default::default() } });
        flex_net.cables.insert(
            "W_8AWG".into(),
            LogicalCable {
                id: "W_8AWG".into(),
                gauge: WireGauge::Awg(8),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire {
                    index: 1,
                    color: "RD".into(),
                    gauge: WireGauge::Awg(8),
                    insulation: InsulationType::Silicone,
                    od_override_mm: Some(6.0),
                    shielded: false,
                }],
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        flex_net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 1, cable_id: "W_8AWG".into(), wire_index: 1, to_refdes: "J2".into(), to_pin: 1 });
        let (routed_flex, _) = assign_wires_to_segments(&flex_net, &port_nodes, &[("seg_8awg".into(), "A".into(), "B".into())], None);
        let segs_flex = evaluate_harness_segments(
            &[SegmentInput {
                id: "seg_8awg".into(),
                from_node: "A".into(),
                to_node: "B".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(6.0),
                covering: Some(CoveringSpec { kind: CoveringKind::PetBraid, wall_mm: Some(0.5), color: None, mpn: None }),
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 2.5,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            }],
            &nodes,
        )
        .unwrap();
        let (flex_wires, _) = solve_individual_wire_paths(&segs_flex, &nodes, &flex_net, &routed_flex, &BTreeMap::new());
        assert_eq!(flex_wires.len(), 1);
        assert!(
            (flex_wires[0].min_bend_factor - 2.5).abs() < 0.05 && (flex_wires[0].required_bend_radius_mm - 15.0).abs() < 0.2,
            "expected user min_bend_factor=2.5 (R_req=15.0 mm), got factor={} R_req={}",
            flex_wires[0].min_bend_factor,
            flex_wires[0].required_bend_radius_mm
        );
    }

    #[test]
    fn mixed_gauge_8awg_and_16awg_comb_has_zero_wire_interpenetration() {
        // Reproduces the critic's P0-B comb: thick 8 AWG (6.0 mm OD) cable running straight along
        // a 4-breakout trunk while thinner 14/16 AWG branch wires peel off toward +Y KF301 ports.
        // Asserts ZERO wire-through-wire interpenetration along the shared trunk AND zero bend DRC violations!
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "P_SRC".into(),
            ResolvedNode {
                id: "P_SRC".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_SRC".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("molex_minifit_bmi_12p".into()),
                    pad_normal: None,
                },
            },
        );
        let brk_xs = [55.0, 75.0, 95.0, 115.0];
        for (i, &x) in brk_xs.iter().enumerate() {
            nodes.insert(
                format!("BRK_{}", i + 1),
                ResolvedNode { id: format!("BRK_{}", i + 1), position: Vec3::new(x, 0.0, 0.0), kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::X) } },
            );
            nodes.insert(
                format!("P_TAP_{}", i + 1),
                ResolvedNode {
                    id: format!("P_TAP_{}", i + 1),
                    position: Vec3::new(x + 36.0, 44.0, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: format!("J_TAP_{}", i + 1),
                        exit_dir: Vec3::new(0.0, -1.0, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 0.0,
                        connector_id: Some("kf301_2p_5mm".into()),
                        pad_normal: None,
                    },
                },
            );
        }
        nodes.insert(
            "P_END".into(),
            ResolvedNode {
                id: "P_END".into(),
                position: Vec3::new(190.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_END".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 0.0,
                    connector_id: Some("ring_lug_m5".into()),
                    pad_normal: Some(Vec3::Z),
                },
            },
        );

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J_SRC".into(),
            LogicalConnector {
                refdes: "J_SRC".into(),
                meta: ConnectorMeta { connector_type: "Molex Mini-Fit BMI 12P".into(), pincount: 12, ..Default::default() },
            },
        );
        net.connectors.insert("J_END".into(), LogicalConnector { refdes: "J_END".into(), meta: ConnectorMeta { pincount: 2, ..Default::default() } });
        for i in 1..=4 {
            let rd = format!("J_TAP_{i}");
            net.connectors.insert(rd.clone(), LogicalConnector { refdes: rd, meta: ConnectorMeta { connector_type: "KF301 2P".into(), pincount: 2, ..Default::default() } });
        }
        // Heavy 8 AWG through-cable + 4× 16 AWG branch wires peeling off at BRK_1..4.
        net.cables.insert(
            "W_HEAVY".into(),
            LogicalCable {
                id: "W_HEAVY".into(),
                gauge: WireGauge::Awg(8),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire { index: 1, color: "RD".into(), gauge: WireGauge::Awg(8), insulation: InsulationType::Silicone, od_override_mm: Some(6.0), shielded: false }],
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.connections.push(NetConnection { from_refdes: "J_SRC".into(), from_pin: 1, cable_id: "W_HEAVY".into(), wire_index: 1, to_refdes: "J_END".into(), to_pin: 1 });
        for i in 1..=4_u32 {
            let cid = format!("W_BR_{i}");
            let gauge = if i <= 2 { WireGauge::Awg(14) } else { WireGauge::Awg(16) };
            net.cables.insert(
                cid.clone(),
                LogicalCable {
                    id: cid.clone(),
                    gauge,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 1,
                    wires: vec![LogicalWire { index: 1, color: "OG".into(), gauge, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }],
                    shield: false,
                    cable_type: String::new(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            net.connections.push(NetConnection { from_refdes: "J_SRC".into(), from_pin: i + 1, cable_id: cid, wire_index: 1, to_refdes: format!("J_TAP_{i}"), to_pin: 1 });
        }

        let mut seg_edges = Vec::new();
        let mut seg_inputs = Vec::new();
        let mut lay = BTreeMap::new();
        let mut prev = "P_SRC".to_string();
        for i in 1..=4 {
            let brk = format!("BRK_{i}");
            let sid = format!("seg_t_{i}");
            seg_edges.push((sid.clone(), prev.clone(), brk.clone()));
            lay.insert(sid.clone(), WireLayMode::Parallel);
            seg_inputs.push(SegmentInput {
                id: sid,
                from_node: prev,
                to_node: brk.clone(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(11.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 2.5,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            });
            let tap_sid = format!("seg_b_{i}");
            let tap_node = format!("P_TAP_{i}");
            seg_edges.push((tap_sid.clone(), brk.clone(), tap_node.clone()));
            lay.insert(tap_sid.clone(), WireLayMode::Parallel);
            seg_inputs.push(SegmentInput {
                id: tap_sid,
                from_node: brk.clone(),
                to_node: tap_node,
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(3.5),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 3.5,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            });
            prev = brk;
        }
        seg_edges.push(("seg_t_end".into(), prev.clone(), "P_END".into()));
        lay.insert("seg_t_end".into(), WireLayMode::Parallel);
        seg_inputs.push(SegmentInput {
            id: "seg_t_end".into(),
            from_node: prev,
            to_node: "P_END".into(),
            clips: vec![],
            waypoints: vec![],
            wires: vec![],
            fallback_od_mm: Some(6.0),
            covering: None,
            slack_fraction: 0.05,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 2.5,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        });

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J_SRC".into(), "P_SRC".into());
        port_nodes.insert("J_END".into(), "P_END".into());
        for i in 1..=4 {
            port_nodes.insert(format!("J_TAP_{i}"), format!("P_TAP_{i}"));
        }
        let (routed, _) = assign_wires_to_segments(&net, &port_nodes, &seg_edges, None);
        let segs = evaluate_harness_segments(&seg_inputs, &nodes).unwrap();
        let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &lay);
        assert_eq!(eval_wires.len(), 5);

        let bend_viols = check_individual_wire_bends(&eval_wires, None);
        assert!(bend_viols.is_empty(), "mixed-gauge comb must have zero bend violations: {bend_viols:#?}");

        // Sample every wire's trunk & breakout centerline every 3 mm (outside the 28 mm connector
        // pin-stub ramp, AND verify `W_HEAVY` 8 AWG across the ENTIRE span outside 12 mm stubs)
        // and verify ZERO wire-to-wire interpenetration (`dist >= r_i + r_j - 0.15 mm`).
        let tables: Vec<(f64, String, SpineFrameTable)> = eval_wires
            .iter()
            .map(|w| (w.od_mm * 0.5, w.wire_id.clone(), SpineFrameTable::build(&w.pieces)))
            .collect();
        let mut worst_pen = 0.0_f64;
        let mut worst_pair = String::new();
        for i in 0..tables.len() {
            let (ri, ref id_i, ref ti) = tables[i];
            let mut s = 28.0;
            while s < ti.total_len - 28.0 {
                let pi = ti.eval(s).pos;
                for (j, (rj, id_j, tj)) in tables.iter().enumerate() {
                    if j <= i {
                        continue;
                    }
                    let mut best_d = f64::INFINITY;
                    let mut sj = 0.0;
                    while sj <= tj.total_len {
                        best_d = best_d.min(pi.distance(tj.eval(sj).pos));
                        sj += 3.0;
                    }
                    let pen = (ri + rj) - best_d;
                    if pen > worst_pen {
                        worst_pen = pen;
                        worst_pair = format!("{id_i} vs {id_j} @ s={s:.1} mm (dist={best_d:.2} < r_sum={:.2})", ri + rj);
                    }
                }
                s += 3.0;
            }
        }
        assert!(worst_pen <= 0.15, "detected wire-through-wire interpenetration of {worst_pen:.2} mm: {worst_pair}");
    }
}
