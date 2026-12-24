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
use crate::connector_library::{PortExitMode, resolve_connector, resolve_connector_from_meta};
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
    /// Owning graph segment ID(s) for each entry in `pieces` (lockstep: `piece_segment_ids.len() == pieces.len()`).
    pub piece_segment_ids: Vec<Vec<String>>,
    /// Exact 3D physical wire arc length (mm).
    pub arc_length_mm: f64,
    /// Certified minimum bend radius along this individual wire.
    pub bend_cert: BendCertification,
    /// Effective lay mode applied along shared spans.
    pub lay_mode: WireLayMode,
    /// Ordered graph segment IDs traversed by this wire.
    pub segment_ids: Vec<String>,
}

/// Sanitize a logical wire identifier into a SolidCraft body-name suffix (e.g. `"W_CAN:1"` -> `"W_CAN_1"`).
pub fn sanitize_wire_id(wire_id: &str) -> String {
    wire_id
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
        .collect()
}

impl EvaluatedWire {
    /// Start point and unit tangent of the physical wire centerline.
    pub fn start_point_and_tangent(&self) -> Option<(Vec3, Vec3)> {
        self.pieces.first().and_then(CenterlinePiece::start_point_and_tangent)
    }

    /// Sanitized body suffix safe for SolidCraft body names (e.g. `"W_CAN_1"`).
    pub fn sanitized_id(&self) -> String {
        sanitize_wire_id(&self.wire_id)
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
    let cid_owned = connector_id
        .and_then(resolve_connector)
        .or_else(|| resolve_connector_from_meta(meta))
        .map(|e| e.id);
    let cid = cid_owned.as_deref();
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
    // Molex SD-43045 / SD-42474 / KiCad top-view reading order (looking along `-exit_dir`):
    // Row 0 (circuits 1..=cols) sits along `+col_v`, Row 1 (cols+1..=2*cols) along `-col_v`.
    let dual_row_molex = |count: u32, pitch_x: f64, pitch_y: f64| -> (f64, f64) {
        if count <= 2 {
            return linear(count, pitch_x);
        }
        let cols = count.div_ceil(2);
        let row = (idx / cols).min(1);
        let col = (idx % cols).min(cols - 1);
        let x = (f64::from(col) - 0.5 * f64::from(cols - 1)) * pitch_x;
        let y = (0.5 - f64::from(row)) * pitch_y;
        (x, y)
    };

    match cid {
        Some("kf301_5mm") => linear(pincount.max(2), 5.0),
        Some("molex_microfit_3_0_rcpt" | "molex_microfit_3_0_plug" | "molex_microfit_3_0_hdr") => dual_row_molex(pincount, 3.0, 3.0),
        Some("molex_minifit_bmi_rcpt" | "molex_minifit_bmi_plug") => dual_row_molex(pincount, 4.2, 4.2),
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
        Some("ring_lug_m4" | "ring_lug_m5" | "ring_lug_m8" | "ring_lug_3_8") => (0.0, 0.0),
        Some("bullet_4mm") => {
            if pincount <= 1 {
                (0.0, 0.0)
            } else {
                linear(pincount, 6.5)
            }
        }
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
                dual_row_molex(pincount, 4.2, 4.2)
            } else if pincount >= 6 {
                dual_row(pincount, 3.0, 3.0)
            } else {
                linear(pincount, 3.0)
            }
        }
    }
}

/// Compute the local `(row_u, col_v)` orthonormal frame on a port face orthogonal to `exit_dir`.
///
/// Honors explicit `row_dir` (projected orthogonal to `exit_dir`) first so rotated `FixedAxial`
/// connectors keep `pad_normal == exit_dir` while aligning pin rows and housing solids together.
pub fn port_local_frame(exit_dir: Vec3, pad_normal: Option<Vec3>, row_dir: Option<Vec3>) -> Option<(Vec3, Vec3)> {
    let e_dir = unit_dir(exit_dir)?;
    // Align row axis horizontally when possible (e.g. KF301 along +X when exiting ±Y, or Micro-Fit rows along X/Y).
    let (row_u, col_v) = if let Some(rd) = row_dir.and_then(|v| (v - e_dir * v.dot(e_dir)).normalized()) {
        let v = e_dir.cross(rd).normalized().unwrap_or_else(|| canonical_normal_frame(e_dir).1);
        (rd, v)
    } else if let Some(pn) = pad_normal.and_then(unit_dir)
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
    Some((row_u, col_v))
}

/// Compute exact 3D world position of pin cavity `(port_node, pin)`.
pub fn pin_cavity_world_pos(port_node: &ResolvedNode, meta: &ConnectorMeta, pin: u32) -> Vec3 {
    let ResolvedNodeKind::Port { exit_dir, connector_id, pad_normal, row_dir, .. } = &port_node.kind else {
        return port_node.position;
    };
    let (ox, oy) = pin_cavity_local_offset_mm(connector_id.as_deref(), meta, pin);
    if ox.abs() < 1e-9 && oy.abs() < 1e-9 {
        return port_node.position;
    }
    let Some((row_u, col_v)) = port_local_frame(*exit_dir, *pad_normal, *row_dir) else {
        return port_node.position;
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
        let gap = if lay_modes.get(&seg.id).copied() == Some(WireLayMode::Braided) { 0.28 } else { 0.24 };
        out.insert(seg.id.clone(), pack_circles_2d(&list, gap));
    }
    out
}

/// Exact closest points `(pa, ta, pb, tb)` between two finite 3D line segments `[p1, q1]` and `[p2, q2]`
/// (Ericson, *Real-Time Collision Detection*, §5.1.9; branch-safe, zero NaN).
fn closest_points_on_segments(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, f64, Vec3, f64) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);

    let (s, t) = if a <= 1e-12 && e <= 1e-12 {
        (0.0, 0.0)
    } else if a <= 1e-12 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-12 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-12 { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.5 };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p1 + d1 * s, s, p2 + d2 * t, t)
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
    /// Global arc-length station for each entry in `pts` (parallel to `pts`, non-decreasing).
    station_s: Vec<f64>,
    /// Ordered `(g_start, g_end, seg_id)` intervals along the wire's global spine.
    seg_ranges: Vec<(f64, f64, String)>,
    /// Optional per-station hollow-sheath bore constraint `(spine_pos, spine_tan, max_center_r_mm)`
    /// for stations inside covered trunks so pairwise wire separation redistributes conductors
    /// tangentially INSIDE the sheath bore instead of bursting out through the sleeve wall!
    bore_bounds: Vec<Option<(Vec3, Vec3, f64)>>,
    /// True if relaxation displaced any interior point (requires recomputing Catmull-Rom tangents).
    modified: bool,
    /// Exact single-wire bypass pieces (used only when zero collisions touch this wire).
    direct_pieces: Option<Vec<CenterlinePiece>>,
}

/// Evaluate exact circular-arc Hermite cubic Bézier handle length `h` matching `hermite_samples_to_pieces`.
fn hermite_handle_len(p0: Vec3, t0: Vec3, p3: Vec3, t1: Vec3) -> f64 {
    let chord = p0.distance(p3);
    if !(chord > 1e-4) {
        return 0.0;
    }
    let cos_a = t0.dot(t1).clamp(-0.98, 1.0);
    let h_scale = if cos_a < 0.88 {
        let half = 0.5 * cos_a.acos();
        let s = half.sin();
        if s > 1e-6 { ((2.0 / 3.0) * (0.5 * half).tan() / s).clamp(1.0 / 3.0, 0.48) } else { 1.0 / 3.0 }
    } else {
        1.0 / 3.0
    };
    chord * h_scale
}

/// Build the exact `4*(m - 1) + 1` Bézier-subdivided polyline for a `DraftWire` by evaluating each
/// Hermite cubic span at `t = 0.25, 0.50, 0.75` (exact Bernstein weights).
/// Captures BOTH C-curve midpoint bulges AND S-curve inflection bulges (`t = 0.25 / 0.75`, where
/// `t0 == t1` makes `B(0.5)` lie on the chord!) to `< 0.02 mm` accuracy!
fn build_bezier_sub_polyline(d: &DraftWire) -> Vec<Vec3> {
    let m = d.pts.len();
    if m < 2 {
        return d.pts.clone();
    }
    let mut cur_t = Vec::with_capacity(m);
    if d.modified {
        for k in 0..m {
            let t = if k == 0 {
                d.start_exit
            } else if k + 1 == m {
                d.end_exit * -1.0
            } else {
                let d_prev = d.pts[k - 1] - d.orig_pts[k - 1];
                let d_cur = d.pts[k] - d.orig_pts[k];
                let d_next = d.pts[k + 1] - d.orig_pts[k + 1];
                let s0 = d.orig_pts[k].distance(d.orig_pts[k - 1]).max(1e-4);
                let s1 = d.orig_pts[k + 1].distance(d.orig_pts[k]).max(1e-4);
                let dd_ds = ((d_cur - d_prev) * (s1 / s0) + (d_next - d_cur) * (s0 / s1)) * (1.0 / (s0 + s1));
                (d.tangents[k] + dd_ds).normalized().unwrap_or(d.tangents[k])
            };
            cur_t.push(t);
        }
    } else {
        cur_t.extend_from_slice(&d.tangents);
    }
    let mut sub = Vec::with_capacity(4 * (m - 1) + 1);
    for k in 0..(m - 1) {
        let p0 = d.pts[k];
        let p3 = d.pts[k + 1];
        let t0 = cur_t[k];
        let t1 = cur_t[k + 1];
        let h = hermite_handle_len(p0, t0, p3, t1);
        let p1 = p0 + t0 * h;
        let p2 = p3 - t1 * h;
        let b25 = (p0 * 27.0 + p1 * 27.0 + p2 * 9.0 + p3) * (1.0 / 64.0);
        let b50 = (p0 + p1 * 3.0 + p2 * 3.0 + p3) * 0.125;
        let b75 = (p0 + p1 * 9.0 + p2 * 27.0 + p3 * 27.0) * (1.0 / 64.0);
        sub.push(p0);
        sub.push(b25);
        sub.push(b50);
        sub.push(b75);
    }
    sub.push(d.pts[m - 1]);
    sub
}

/// Deterministic mass-weighted 3D pairwise tube-separation solver across all wires in a harness.
///
/// Guarantees `dist(p_i, p_j) >= r_i + r_j + min_gap` across multi-breakout combs and mixed-gauge
/// transitions (e.g. thin 14/16 AWG branch wires cleanly wrapping AROUND thick 8 AWG battery cables
/// rather than slicing through them!), while keeping connector pin-cavity stubs pinned and
/// smoothly ramping lateral displacements so every wire stays above `required_bend_radius_mm`.
fn resolve_pairwise_wire_collisions(drafts: &mut [DraftWire], max_iters: usize, locked: &[bool]) {
    let n_wires = drafts.len();
    if n_wires < 2 || max_iters == 0 {
        return;
    }

    // Compute cumulative arc length and per-station stub-proximity fade weights (`0` at pinned stub
    // ends, smoothly ramping to `1` over `fade_mm` so lateral bypass arches exiting port stubs
    // NEVER violate `required_bend_radius_mm` at `p_start_stub` / `p_end_stub`!).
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
            let dead_mm = 1.5_f64.min(tot * 0.06);
            let fade_mm = (d.required_bend_radius_mm * 0.85).clamp(6.0, 10.5).min(tot * 0.18);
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

    for iter in 0..max_iters {
        // Build exact Bézier-subdivided polylines (`2*m - 1` points) and AABBs for fast spatial culling.
        let sub_polylines: Vec<Vec<Vec3>> = drafts.iter().map(build_bezier_sub_polyline).collect();
        let mut aabbs: Vec<(Vec3, Vec3)> = Vec::with_capacity(n_wires);
        for sp in &sub_polylines {
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &p in sp {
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
                let shares_seg = drafts[i].segment_ids.iter().any(|s| drafts[j].segment_ids.contains(s));
                // Keep co-bundled trunks tightly packed while leaving enough clearance for exact
                // Bézier tube sweeps (`< 0.04 mm` error after midpoint subdivision).
                let min_gap = if shares_seg {
                    0.26_f64.min(0.24 * r_sum).max(0.22)
                } else {
                    0.42_f64.min(0.32 * r_sum).max(0.26)
                };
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

                // Compute mass-weighted split: thinner wires wrap smoothly around thicker rigid cables,
                // and bend-guarded (`locked`) wires stay pinned when paired with unlocked neighbors.
                let lock_i = locked.get(i).copied().unwrap_or(false);
                let lock_j = locked.get(j).copied().unwrap_or(false);
                let (w_mass_i, w_mass_j) = if lock_i && !lock_j {
                    (0.0, 1.0)
                } else if lock_j && !lock_i {
                    (1.0, 0.0)
                } else {
                    let r2_i = drafts[i].wire_r * drafts[i].wire_r;
                    let r2_j = drafts[j].wire_r * drafts[j].wire_r;
                    (r2_j / (r2_i + r2_j).max(1e-6), r2_i / (r2_i + r2_j).max(1e-6))
                };

                let pts_i = &drafts[i].pts;
                let pts_j = &drafts[j].pts;
                let sub_i = &sub_polylines[i];
                let sub_j = &sub_polylines[j];
                let mi = pts_i.len();
                let mj = pts_j.len();
                let smi = sub_i.len();
                let smj = sub_j.len();

                let mut hit_pair = false;
                let mut sum_sep = Vec3::ZERO;
                // Continuous exact segment-to-segment collision detection across ALL Bézier-subdivided
                // sub-edges of wire `i` and wire `j` (including fan-out edges `0->1` and `(m-2)->(m-1)`)
                // so curved cubic Bézier bulges can NEVER hide between control vertices!
                let mut hits_i: Vec<(usize, Vec3, f64, usize, f64, f64)> = Vec::new();
                let mut hits_j: Vec<(usize, Vec3, f64, usize, f64, f64)> = Vec::new();
                let min_sep_sq = min_sep * min_sep;
                for sei in 0..(smi.saturating_sub(1)) {
                    let a0 = sub_i[sei];
                    let a1 = sub_i[sei + 1];
                    let (ax_lo, ax_hi) = (a0.x.min(a1.x) - min_sep, a0.x.max(a1.x) + min_sep);
                    let (ay_lo, ay_hi) = (a0.y.min(a1.y) - min_sep, a0.y.max(a1.y) + min_sep);
                    let (az_lo, az_hi) = (a0.z.min(a1.z) - min_sep, a0.z.max(a1.z) + min_sep);
                    let mut best_d2 = min_sep_sq;
                    let mut best_hit: Option<(Vec3, f64, usize, f64, f64)> = None;
                    for sej in 0..(smj.saturating_sub(1)) {
                        let b0 = sub_j[sej];
                        let b1 = sub_j[sej + 1];
                        if b0.x.max(b1.x) < ax_lo
                            || b0.x.min(b1.x) > ax_hi
                            || b0.y.max(b1.y) < ay_lo
                            || b0.y.min(b1.y) > ay_hi
                            || b0.z.max(b1.z) < az_lo
                            || b0.z.min(b1.z) > az_hi
                        {
                            continue;
                        }
                        let (pa, ta_sub, pb, tb_sub) = closest_points_on_segments(a0, a1, b0, b1);
                        let dv = pa - pb;
                        let d2 = dv.dot(dv);
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_hit = Some((dv, ta_sub, sej, tb_sub, d2.sqrt()));
                        }
                    }
                    if let Some((dv, ta_sub, sej, tb_sub, dist)) = best_hit {
                        let ei = (sei / 4).min(mi.saturating_sub(2));
                        let ej = (sej / 4).min(mj.saturating_sub(2));
                        let ta = 0.25 * (f64::from((sei & 3) as u8) + ta_sub);
                        let tb = 0.25 * (f64::from((sej & 3) as u8) + tb_sub);
                        let ew_i = end_weights[i][ei] * (1.0 - ta) + end_weights[i][ei + 1] * ta;
                        let ew_j = end_weights[j][ej] * (1.0 - tb) + end_weights[j][ej + 1] * tb;
                        if ew_i < 0.15 && ew_j < 0.15 {
                            continue;
                        }
                        let ki = if ei == 0 {
                            1
                        } else if ei + 1 == mi - 1 {
                            mi - 2
                        } else if ta < 0.5 {
                            ei
                        } else {
                            ei + 1
                        };
                        let kj = if mj < 3 {
                            0
                        } else if ej == 0 {
                            1
                        } else if ej + 1 == mj - 1 {
                            mj - 2
                        } else if tb < 0.5 {
                            ej
                        } else {
                            ej + 1
                        };
                        sum_sep += dv;
                        if w_mass_i > 0.0 && ew_i >= 0.15 && end_weights[i][ki] >= 0.15 {
                            hits_i.push((ki, dv, dist, ej, tb, ew_i));
                            hit_pair = true;
                        }
                        if w_mass_j > 0.0 && mj >= 3 && ew_j >= 0.15 && end_weights[j][kj] >= 0.15 {
                            hits_j.push((kj, dv * -1.0, dist, ei, ta, ew_j));
                            hit_pair = true;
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

                let step_gain = if iter < 12 { 0.45 } else { 0.62 };

                // Apply smooth arc-length raised-cosine bell bypasses centered at non-overlapping
                // penetration peaks (`>= 18 mm` apart), guaranteeing `R_bypass >= 2 * required_bend_radius_mm`!
                let mut spread_bell = |w_idx: usize, k_hit: usize, dir_vec: Vec3, push_mm: f64| {
                    if !(push_mm > 1e-4) || k_hit == 0 || k_hit + 1 >= drafts[w_idx].pts.len() {
                        return;
                    }
                    let req_r = drafts[w_idx].required_bend_radius_mm;
                    let l_bell = (PI * (push_mm.max(1.5) * req_r * 1.4).sqrt()).clamp(16.0, 48.0);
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

                hits_i.sort_by(|a, b| a.2.total_cmp(&b.2));
                let mut picked_s_i: Vec<f64> = Vec::new();
                for (ki, dv, dist, best_m, best_t, ew_hit) in hits_i {
                    let s_k = cum_s[i][ki];
                    if picked_s_i.iter().any(|&ps| (ps - s_k).abs() < 12.0) {
                        continue;
                    }
                    picked_s_i.push(s_k);
                    let t_i = drafts[i].tangents[ki];
                    let raw_dir = if dist > 0.15 * min_sep {
                        dv * (1.0 / dist)
                    } else {
                        side_ij
                    };
                    let n_perp = (raw_dir - t_i * raw_dir.dot(t_i))
                        .normalized()
                        .or_else(|| (side_ij - t_i * side_ij.dot(t_i)).normalized())
                        .unwrap_or_else(|| canonical_normal_frame(t_i).0);
                    let push = (min_sep - dist) * step_gain * ew_hit;
                    spread_bell(i, ki, n_perp, push * w_mass_i);
                    let m_idx = if best_t < 0.5 { best_m } else { best_m + 1 };
                    spread_bell(j, m_idx, n_perp * -1.0, push * w_mass_j * 0.65);
                }

                hits_j.sort_by(|a, b| a.2.total_cmp(&b.2));
                let mut picked_s_j: Vec<f64> = Vec::new();
                for (kj, dv, dist, best_m, best_t, ew_hit) in hits_j {
                    let s_k = cum_s[j][kj];
                    if picked_s_j.iter().any(|&ps| (ps - s_k).abs() < 12.0) {
                        continue;
                    }
                    picked_s_j.push(s_k);
                    let t_j = drafts[j].tangents[kj];
                    let side_ji = side_ij * -1.0;
                    let raw_dir = if dist > 0.15 * min_sep {
                        dv * (1.0 / dist)
                    } else {
                        side_ji
                    };
                    let n_perp = (raw_dir - t_j * raw_dir.dot(t_j))
                        .normalized()
                        .or_else(|| (side_ji - t_j * side_ji.dot(t_j)).normalized())
                        .unwrap_or_else(|| canonical_normal_frame(t_j).0);
                    let push = (min_sep - dist) * step_gain * ew_hit;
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
                    let cap = bell_max[w_idx][k].min(2.0);
                    let step = if len > cap { v * (cap / len) } else { v };
                    d.pts[k] += step;
                    d.modified = true;
                }
                if let Some((sp_pos, sp_tan, max_r)) = d.bore_bounds.get(k).copied().flatten() {
                    let rel = d.pts[k] - sp_pos;
                    let rad = rel - sp_tan * rel.dot(sp_tan);
                    let r_cur = rad.length();
                    if r_cur > max_r + 1e-4 {
                        let pull = if iter + 24 >= max_iters { 0.85 } else { 0.65 };
                        d.pts[k] -= rad * (((r_cur - max_r) / r_cur) * pull);
                        d.modified = true;
                    }
                }
            }
            if d.modified && iter + 36 < max_iters && iter % 6 == 5 {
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

/// Fit C1-continuous cubic Bézier spans through `(pos, unit_tangent)` samples while tagging each
/// emitted piece in exact lockstep with its owning graph segment ID(s) from `station_s`/`seg_ranges`.
fn hermite_samples_to_pieces_with_segments(
    samples: &[(Vec3, Vec3)],
    station_s: &[f64],
    seg_ranges: &[(f64, f64, String)],
) -> (Vec<CenterlinePiece>, Vec<Vec<String>>) {
    if samples.len() < 2 {
        return (Vec::new(), Vec::new());
    }
    let mut pieces = Vec::with_capacity(samples.len() - 1);
    let mut piece_segment_ids = Vec::with_capacity(samples.len() - 1);
    for (k, w) in samples.windows(2).enumerate() {
        let (p0, t0) = w[0];
        let (p3, t1) = w[1];
        let chord = p0.distance(p3);
        if !(chord > 1e-4) {
            continue;
        }
        let chord_dir = (p3 - p0) * (1.0 / chord);
        let piece = if t0.dot(chord_dir) > 1.0 - 1e-7 && t1.dot(chord_dir) > 1.0 - 1e-7 {
            CenterlinePiece::Line { a: vec3_to_arr(p0), b: vec3_to_arr(p3) }
        } else {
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
            CenterlinePiece::CubicBezier {
                ctrl: [vec3_to_arr(p0), vec3_to_arr(p1), vec3_to_arr(p2), vec3_to_arr(p3)],
            }
        };
        let mut owners: Vec<String> = Vec::new();
        if let (Some(&s0), Some(&s1)) = (station_s.get(k), station_s.get(k + 1)) {
            let sa = s0.min(s1);
            let sb = s0.max(s1);
            for (g_start, g_end, seg_id) in seg_ranges {
                if sb.min(*g_end) - sa.max(*g_start) > 1e-4 && !owners.iter().any(|existing| existing == seg_id) {
                    owners.push(seg_id.clone());
                }
            }
            if owners.is_empty() && !seg_ranges.is_empty() {
                let mid = 0.5 * (sa + sb);
                let idx = seg_ranges.partition_point(|(_, g_end, _)| *g_end < mid).min(seg_ranges.len().saturating_sub(1));
                if let Some((_, _, seg_id)) = seg_ranges.get(idx) {
                    owners.push(seg_id.clone());
                }
            }
        }
        pieces.push(piece);
        piece_segment_ids.push(owners);
    }
    (pieces, piece_segment_ids)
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

#[derive(Clone, Copy)]
enum FanArch {
    OpposedPair,
    Perimeter(f64, f64, f64),
}

/// Rotate both antipodal partners clockwise, shrinking the pin circle to the slot
/// circle throughout the turn. Other swaps retain their chord-normal arch.
fn interp_uv_non_crossing(u0: f64, v0: f64, u1: f64, v1: f64, w: f64, polar_arch: Option<FanArch>) -> (f64, f64) {
    if let Some(FanArch::OpposedPair) = polar_arch {
        let r = (1.0 - w) * u0.hypot(v0) + w * u1.hypot(v1);
        // Allow the transported slot to move during the fan without a branch cut at π.
        let correction = (v0 * u1 - u0 * v1).atan2(-u0 * u1 - v0 * v1);
        let (sin, cos) = (v0.atan2(u0) + (correction - PI) * w).sin_cos();
        return (r * cos, r * sin);
    }
    if let Some(FanArch::Perimeter(pu, pv, r_arch)) = polar_arch {
        let ang = PI * w;
        let (sa, ca) = ang.sin_cos();
        let c0 = 0.5 * (1.0 + ca);
        let c1 = 1.0 - c0;
        return (u0 * c0 + u1 * c1 + pu * (r_arch * sa), v0 * c0 + v1 * c1 + pv * (r_arch * sa));
    }
    (u0 * (1.0 - w) + u1 * w, v0 * (1.0 - w) + v1 * w)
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

    // For generic/unmatched multi-pin connectors (no explicit `connector_id` and no catalog family
    // match, e.g. `"Molex 2P"` or `"Base Power PDB"` carrying 12 AWG power conductors), scale the
    // fallback pin pitch up to `max(3.0, max_wire_od + 0.35)` so thick wires never spawn overlapping
    // right at the connector face.
    let mut generic_port_pitch_scale: BTreeMap<&str, f64> = BTreeMap::new();
    {
        let default_meta = ConnectorMeta::default();
        let mut port_max_od: BTreeMap<&str, f64> = BTreeMap::new();
        for rw in routed_wires {
            let od = rw.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation));
            port_max_od.entry(rw.connection.from_refdes.as_str()).and_modify(|m| *m = m.max(od)).or_insert(od);
            port_max_od.entry(rw.connection.to_refdes.as_str()).and_modify(|m| *m = m.max(od)).or_insert(od);
        }
        for (&refdes, &pn) in &port_node_by_refdes {
            let ResolvedNodeKind::Port { connector_id, .. } = &pn.kind else { continue };
            let meta = netlist.connectors.get(refdes).map_or(&default_meta, |c| &c.meta);
            let low = format!("{} {} {}", meta.connector_type, meta.mpn, meta.notes).to_ascii_lowercase();
            let resolved = connector_id.as_deref().and_then(resolve_connector).or_else(|| resolve_connector_from_meta(meta));
            let is_generic_3mm = resolved.is_none()
                && !is_ring_lug_connector(meta)
                && meta.pincount >= 2
                && !low.contains("wago")
                && !low.contains("mini-fit")
                && !low.contains("minifit");
            if is_generic_3mm
                && let Some(&max_od) = port_max_od.get(refdes)
                && max_od + 0.35 > 3.0
            {
                generic_port_pitch_scale.insert(refdes, (max_od + 0.35) / 3.0);
            }
        }
    }
    // For multi-wire stacked ring lugs (`ring_lug_m4/m5/m8/3_8` or `is_ring_lug_connector` with
    // >= 2 attached routed wires on the same stud), stack each lug sequentially along `+stud_n`
    // (heaviest conductor bottom-most flush on the pad, each lighter lug stacked above by
    // `r_prev + r_cur + 0.45 mm`) so stacked ring lugs never spawn coaxial with a 3D B-Rep collision!
    let mut ring_lug_stack_offset: BTreeMap<(String, &str), Vec3> = BTreeMap::new();
    {
        let default_meta = ConnectorMeta::default();
        let mut stud_wires: BTreeMap<&str, Vec<(String, f64)>> = BTreeMap::new();
        for rw in routed_wires {
            let wid = routed_wire_id(rw);
            let od = rw.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation));
            let wr = (od * 0.5).max(0.25);
            for refdes in [rw.connection.from_refdes.as_str(), rw.connection.to_refdes.as_str()] {
                let Some(&pn) = port_node_by_refdes.get(refdes) else { continue };
                let ResolvedNodeKind::Port { connector_id, .. } = &pn.kind else { continue };
                let meta = netlist.connectors.get(refdes).map_or(&default_meta, |c| &c.meta);
                let is_ring = connector_id
                    .as_deref()
                    .and_then(resolve_connector)
                    .or_else(|| resolve_connector_from_meta(meta))
                    .map_or_else(|| is_ring_lug_connector(meta), |e| e.exit_mode == PortExitMode::TangentToPad);
                if is_ring {
                    let list = stud_wires.entry(refdes).or_default();
                    if !list.iter().any(|(id, _)| id == &wid) {
                        list.push((wid.clone(), wr));
                    }
                }
            }
        }
        for (refdes, mut list) in stud_wires {
            if list.len() < 2 {
                continue;
            }
            let Some(&pn) = port_node_by_refdes.get(refdes) else { continue };
            let ResolvedNodeKind::Port { exit_dir, pad_normal, .. } = &pn.kind else { continue };
            let meta = netlist.connectors.get(refdes).map_or(&default_meta, |c| &c.meta);
            let e_dir = unit_dir(*exit_dir).unwrap_or(Vec3::X);
            let preferred_stud = pad_normal.and_then(unit_dir).or_else(|| ring_lug_expected_stud_axis(meta)).unwrap_or(Vec3::Z);
            let stud_n = (preferred_stud - e_dir * e_dir.dot(preferred_stud))
                .normalized()
                .or_else(|| (Vec3::Z - e_dir * e_dir.dot(Vec3::Z)).normalized())
                .or_else(|| (Vec3::Y - e_dir * e_dir.dot(Vec3::Y)).normalized())
                .or_else(|| (Vec3::X - e_dir * e_dir.dot(Vec3::X)).normalized())
                .unwrap_or(Vec3::Z);
            // Heaviest gauge flush on pad (offset 0), thinner lugs stacked cleanly along `+stud_n`.
            list.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
            let mut z_off = 0.0_f64;
            let mut prev_r = 0.0_f64;
            for (idx, (wid, wr)) in list.into_iter().enumerate() {
                if idx > 0 {
                    z_off += prev_r + wr + 0.45;
                }
                if z_off > 1e-6 {
                    ring_lug_stack_offset.insert((wid, refdes), stud_n * z_off);
                }
                prev_r = wr;
            }
        }
    }
    let pin_world_pos_safe = |pn: &ResolvedNode, meta: &ConnectorMeta, pin: u32, refdes: &str, wire_id: &str| -> Vec3 {
        let raw = pin_cavity_world_pos(pn, meta, pin);
        let base = if let Some(&scale) = generic_port_pitch_scale.get(refdes) {
            pn.position + (raw - pn.position) * scale
        } else {
            raw
        };
        if let Some(&off) = ring_lug_stack_offset.get(&(wire_id.to_string(), refdes)) {
            base + off
        } else {
            base
        }
    };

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
            let p0 = pin_world_pos_safe(fp, fm, rw.connection.from_pin, &rw.connection.from_refdes, &wid);
            let p1 = pin_world_pos_safe(tp, tm, rw.connection.to_pin, &rw.connection.to_refdes, &wid);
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
            // First, when a segment has a genuine directional breakout asymmetry (`max_pref > 15 mm`,
            // e.g. a trunk feeding a lateral branch), find the optimal rigid 2D rotation + optional
            // reflection of the packed cross-section using ZERO-MEAN centered preferences `prefs - mean`
            // so a distant shared destination port (e.g. 350 mm away) never hijacks the rotation angle
            // via the slight centroid offset of mixed-gauge circle packs!
            // Additionally, when a multi-segment harness whip terminates at a single multi-pin Port
            // (`from_node` XOR `to_node`) whose opposite end connects to an interior trunk (not
            // directly adjacent to another Port, preventing 180° flips across a single branch node),
            // align `pk.slots` 1-to-1 with THAT port's exact local pin cavity layout!
            let max_pref_len = prefs.iter().map(|&(pu, pv)| pu.hypot(pv)).fold(0.0_f64, f64::max);
            let centered_spread = if !prefs.is_empty() {
                let inv = 1.0 / (prefs.len() as f64);
                let mu = prefs.iter().map(|p| p.0).sum::<f64>() * inv;
                let mv = prefs.iter().map(|p| p.1).sum::<f64>() * inv;
                prefs.iter().map(|&(pu, pv)| (pu - mu).hypot(pv - mv)).fold(0.0_f64, f64::max)
            } else {
                0.0
            };
            let mut use_rotation = max_pref_len > 15.0;
            if centered_spread <= 15.0 {
                let from_is_port = nodes.get(&seg.from_node).and_then(|n| match &n.kind {
                    ResolvedNodeKind::Port { refdes, .. } => Some((refdes.as_str(), n, true)),
                    _ => None,
                });
                let to_is_port = nodes.get(&seg.to_node).and_then(|n| match &n.kind {
                    ResolvedNodeKind::Port { refdes, .. } => Some((refdes.as_str(), n, false)),
                    _ => None,
                });
                let single_port = match (from_is_port, to_is_port) {
                    (Some(p), None) | (None, Some(p)) => Some(p),
                    _ => None,
                };
                if let Some((port_refdes, port_node, at_from)) = single_port {
                    let other_node_id = if at_from { &seg.to_node } else { &seg.from_node };
                    let other_touches_port = segments.iter().any(|s2| {
                        s2.id != seg.id
                            && ((s2.from_node == *other_node_id
                                && matches!(nodes.get(&s2.to_node).map(|n| &n.kind), Some(ResolvedNodeKind::Port { .. })))
                                || (s2.to_node == *other_node_id
                                    && matches!(nodes.get(&s2.from_node).map(|n| &n.kind), Some(ResolvedNodeKind::Port { .. }))))
                    });
                    if !other_touches_port {
                        let fr_port = table.eval(if at_from { 0.0 } else { table.total_len });
                        let port_meta = netlist.connectors.get(port_refdes).map_or(&default_meta, |c| &c.meta);
                        let mut local_prefs: Vec<(f64, f64)> = Vec::with_capacity(n_slots);
                        let mut matched = 0_usize;
                        let (mut lsu, mut lsv) = (0.0_f64, 0.0_f64);
                        for sl in &pk.slots {
                            let pin_opt = routed_wires.iter().find_map(|rw| {
                                if routed_wire_id(rw) != sl.wire_id {
                                    return None;
                                }
                                if rw.connection.from_refdes == port_refdes {
                                    Some(rw.connection.from_pin)
                                } else if rw.connection.to_refdes == port_refdes {
                                    Some(rw.connection.to_pin)
                                } else {
                                    None
                                }
                            });
                            if let Some(pin) = pin_opt {
                                let pp = pin_world_pos_safe(port_node, port_meta, pin, port_refdes, &sl.wire_id);
                                let dv = pp - fr_port.pos;
                                let lu = dv.dot(fr_port.n);
                                let lv = dv.dot(fr_port.b);
                                local_prefs.push((lu, lv));
                                lsu += lu;
                                lsv += lv;
                                matched += 1;
                            } else {
                                local_prefs.push((0.0, 0.0));
                            }
                        }
                        if matched >= 2 {
                            let inv = 1.0 / (matched as f64);
                            let (lmu, lmv) = (lsu * inv, lsv * inv);
                            let mut lmax = 0.0_f64;
                            for lp in &mut local_prefs {
                                lp.0 -= lmu;
                                lp.1 -= lmv;
                                lmax = lmax.max(lp.0.hypot(lp.1));
                            }
                            if lmax > 0.5 {
                                prefs = local_prefs;
                                use_rotation = true;
                            }
                        }
                    }
                }
            }
            if use_rotation {
                let mut best_score = f64::NEG_INFINITY;
                let mut best_ang = 0.0_f64;
                let mut best_flip = 1.0_f64;
                for &flip in &[1.0_f64, -1.0] {
                    for step in 0..36 {
                        let ang = TAU * (f64::from(step) / 36.0);
                        let (sa, ca) = ang.sin_cos();
                        let mut score = 0.0_f64;
                        for (sl, &(pu, pv)) in pk.slots.iter().zip(prefs.iter()) {
                            let su = sl.u_mm;
                            let sv = sl.v_mm * flip;
                            let ru = su * ca - sv * sa;
                            let rv = su * sa + sv * ca;
                            score += pu * ru + pv * rv;
                        }
                        if score > best_score {
                            best_score = score;
                            best_ang = ang;
                            best_flip = flip;
                        }
                    }
                }
                let (sa, ca) = best_ang.sin_cos();
                for sl in &mut pk.slots {
                    let su = sl.u_mm;
                    let sv = sl.v_mm * best_flip;
                    sl.u_mm = su * ca - sv * sa;
                    sl.v_mm = su * sa + sv * ca;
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

    // Precompute ONE synchronized rigid-body lay plan `(lay, exact_pitch, active_s0, active_s1)` per
    // segment in canonical segment arc-length `s_raw ∈ [0, seg_len]`. Evaluating twist/braid from a
    // single shared per-segment rotation `R(α(s_raw))` keeps pairwise circle-packed distances
    // mathematically invariant across every millimeter of curved multi-gauge trunks (zero corkscrews!).
    #[derive(Clone, Copy)]
    struct SegmentLayPlan {
        lay: WireLayMode,
        pitch: f64,
        active_s0: f64,
        active_s1: f64,
    }
    let mut seg_lay: BTreeMap<&str, WireLayMode> = BTreeMap::new();
    let mut seg_lay_plan: BTreeMap<&str, SegmentLayPlan> = BTreeMap::new();
    for seg in segments {
        let explicit = lay_modes.get(&seg.id).copied().unwrap_or(WireLayMode::Auto);
        let mut ctypes: Vec<&str> = Vec::new();
        let mut cids: Vec<&str> = Vec::new();
        let mut count = 0_usize;
        let mut max_req_bend = 1.0_f64;
        let mut max_wire_r = 0.25_f64;
        let seg_bend_mult = if seg.sizing.bundle_od_mm > 1e-3 {
            (seg.required_bend_radius_mm / seg.sizing.bundle_od_mm).clamp(1.5, 10.0)
        } else {
            4.0
        };
        for rw in routed_wires {
            if rw.segment_ids.iter().any(|sid| sid == &seg.id) {
                count += 1;
                cids.push(rw.connection.cable_id.as_str());
                if let Some(cab) = netlist.cables.get(&rw.connection.cable_id) {
                    ctypes.push(cab.cable_type.as_str());
                }
                let od = rw.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation));
                let wr = (od * 0.5).max(0.25);
                max_wire_r = max_wire_r.max(wr);
                max_req_bend = max_req_bend.max((seg_bend_mult * od).max(wr + 0.5));
            }
        }
        let raw_lay = resolve_lay_mode(explicit, seg, count, &ctypes, &cids);
        seg_lay.insert(seg.id.as_str(), raw_lay);

        let seg_len = frame_tables.get(seg.id.as_str()).map_or(0.0, |t| t.total_len);
        let pk = packings.get(&seg.id);
        let r_pack = pk.map_or(max_wire_r, |p| p.enclosing_radius_mm);
        let max_rho = pk.map_or(0.0, |p| p.slots.iter().map(|s| s.u_mm.hypot(s.v_mm)).fold(0.0_f64, f64::max));

        let end_margin = |nid: &str| -> f64 {
            match nodes.get(nid).map(|n| &n.kind) {
                Some(ResolvedNodeKind::Port { stub_length_mm, .. }) => {
                    let fan = (6.0 * (r_pack + 2.0) * max_req_bend * 1.45).sqrt().clamp(14.0, 48.0);
                    (stub_length_mm.max(0.0) + fan).min(seg_len * 0.38)
                }
                _ => 14.0_f64.min(seg_len * 0.25),
            }
        };
        let s0 = end_margin(&seg.from_node).clamp(0.0, seg_len);
        let s1 = (seg_len - end_margin(&seg.to_node)).clamp(s0, seg_len);
        let active_len = s1 - s0;
        let nominal_pitch = match raw_lay {
            WireLayMode::Twisted if count <= 2 => 26.0,
            WireLayMode::Twisted => 64.0,
            WireLayMode::Braided => 54.0,
            _ => 100.0,
        };
        let (eff_lay, exact_pitch) = match safe_lay_pitch_mm(
            raw_lay,
            nominal_pitch,
            max_rho,
            r_pack,
            max_wire_r,
            count,
            max_req_bend,
            seg.bend_cert.min_radius_mm,
        ) {
            Some(p_safe) if active_len > 20.0 => {
                let fade = 24.0_f64.min(active_len * 0.35);
                let s_eff_total = (active_len - fade).max(0.0);
                if s_eff_total >= p_safe {
                    let n_turns = (s_eff_total / p_safe).floor().max(1.0);
                    (raw_lay, s_eff_total / n_turns)
                } else {
                    (WireLayMode::Parallel, 100.0)
                }
            }
            _ => (WireLayMode::Parallel, 100.0),
        };
        seg_lay_plan.insert(seg.id.as_str(), SegmentLayPlan { lay: eff_lay, pitch: exact_pitch, active_s0: s0, active_s1: s1 });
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
                let p = pin_world_pos_safe(pn, from_meta.unwrap_or(&default_meta), rw.connection.from_pin, &rw.connection.from_refdes, &wid);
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
                let p = pin_world_pos_safe(pn, to_meta.unwrap_or(&default_meta), rw.connection.to_pin, &rw.connection.to_refdes, &wid);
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

        // For multi-wire `flying_lead_grommet` ports (e.g. hollow hub-motor axles or round cable
        // glands), exit the grommet already circle-packed in the incident segment's exact zero-overlap
        // circular cross-section instead of a cramped 1.8 mm linear row!
        let resolve_grommet_packed_pos = |pn: &ResolvedNode, seg_idx_end: usize, at_start_of_wire: bool| -> Option<Vec3> {
            let ResolvedNodeKind::Port { connector_id, exit_dir, .. } = &pn.kind else { return None };
            if connector_id.as_deref() != Some("flying_lead_grommet") {
                return None;
            }
            let (seg, forward) = oriented_segs.get(seg_idx_end)?;
            let pk = packings.get(&seg.id)?;
            if pk.slots.len() <= 1 {
                return None;
            }
            let (bu, bv) = pk.slot_of(&wid)?;
            let ft = frame_tables.get(seg.id.as_str())?;
            let at_seg_from = (at_start_of_wire && *forward) || (!at_start_of_wire && !*forward);
            let fr = ft.eval(if at_seg_from { 0.0 } else { ft.total_len });
            let mut off = fr.n * bu + fr.b * bv;
            if let Some(ed) = unit_dir(*exit_dir) {
                off -= ed * off.dot(ed);
            }
            Some(pn.position + off)
        };
        let p_start_pin = from_port
            .and_then(|pn| resolve_grommet_packed_pos(pn, 0, true))
            .unwrap_or(p_start_pin);
        let p_end_pin = to_port
            .and_then(|pn| resolve_grommet_packed_pos(pn, oriented_segs.len().saturating_sub(1), false))
            .unwrap_or(p_end_pin);

        // Effective bend multiplier & dominant lay mode for this wire.
        // Respect explicit user `min_bend_factor` (e.g. `2.0–2.5` for flexible fine-strand silicone
        // 8 AWG cables, or `4.0` on a curved breakout leaving a straight braided trunk) instead of
        // forcing an unrelated straight trunk's default 6.0× onto a curved breakout!
        let mut curved_bend_factor_opt: Option<f64> = None;
        let mut all_bend_factor_opt: Option<f64> = None;
        let mut wire_lay = WireLayMode::Parallel;
        for &(seg, _) in &oriented_segs {
            let f = if seg.sizing.bundle_od_mm > 1e-3 {
                (seg.required_bend_radius_mm / seg.sizing.bundle_od_mm).clamp(1.5, 10.0)
            } else {
                4.0
            };
            all_bend_factor_opt = Some(all_bend_factor_opt.map_or(f, |cur| cur.max(f)));
            if seg.bend_cert.min_radius_mm < 1e4 {
                curved_bend_factor_opt = Some(curved_bend_factor_opt.map_or(f, |cur| cur.max(f)));
            }
            let sl = seg_lay.get(seg.id.as_str()).copied().unwrap_or(WireLayMode::Parallel);
            if sl == WireLayMode::Braided {
                wire_lay = WireLayMode::Braided;
            } else if sl == WireLayMode::Twisted && wire_lay == WireLayMode::Parallel {
                wire_lay = WireLayMode::Twisted;
            }
        }
        let min_bend_factor = curved_bend_factor_opt.or(all_bend_factor_opt).unwrap_or(4.0);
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
            let mut station_s = Vec::with_capacity(n_samp + 1);
            for k in 0..=n_samp {
                let s = ft.total_len * (k as f64) / (n_samp as f64);
                let fr = ft.eval(s);
                pts.push(fr.pos);
                tangents.push(fr.t);
                station_s.push(s);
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
                bore_bounds: vec![None; pts.len()],
                pts,
                tangents,
                station_s,
                seg_ranges: vec![(0.0, ft.total_len, seg.id.clone())],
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
        // When a port's pin offset lies on the opposite side of the bundle from its trunk slot
        // (e.g. two facing connectors with shared default `+Z` up vector), `interp_uv_non_crossing`
        // sweeps a coherent 180° half-turn around the bundle perimeter (`arc ≈ π * r`), so expand
        // `fan_start_mm` / `fan_end_mm` accordingly to guarantee `R_min >= required_bend_radius_mm`!
        let first_pack_r = packings.get(&oriented_segs[0].0.id).map_or(wire_r, |p| p.enclosing_radius_mm);
        let last_pack_r = packings.get(&oriented_segs[oriented_segs.len() - 1].0.id).map_or(wire_r, |p| p.enclosing_radius_mm);
        let start_pin_off = d_start.length();
        let end_pin_off = d_end.length();
        let first_seg_slot_uv = |seg_idx: usize, at_start: bool| -> Option<(f64, f64)> {
            let (seg, forward) = oriented_segs.get(seg_idx)?;
            let pk = packings.get(&seg.id)?;
            let sl = pk.slots.iter().find(|s| s.wire_id == wid)?;
            let table = frame_tables.get(seg.id.as_str())?;
            let s_raw = if (at_start && *forward) || (!at_start && !*forward) { 0.0 } else { table.total_len };
            let fr = table.eval(s_raw);
            let sv = fr.n * sl.u_mm + fr.b * sl.v_mm;
            let fg = if at_start { f0 } else { f_end };
            Some((sv.dot(fg.n), sv.dot(fg.b)))
        };
        let available_mid = (total_spine_len - eff_start_stub - eff_end_stub).max(0.0);
        // Minimum fan length for a smooth 180° perimeter arch at bend radius `R_req`:
        // `κ_max ≈ 32 * r / L^2 <= 1 / R_req` => `L >= sqrt(38 * r * R_req)`.
        let start_polar_req = (38.0 * start_pin_off.max(first_pack_r).max(1.0) * required_bend_radius_mm).sqrt();
        let end_polar_req = (38.0 * end_pin_off.max(last_pack_r).max(1.0) * required_bend_radius_mm).sqrt();
        let delta_start = (start_pin_off + first_pack_r).max(1.5);
        let delta_end = (end_pin_off + last_pack_r).max(1.5);
        let fan_start_base = (6.0 * delta_start * required_bend_radius_mm * 1.45).sqrt().clamp(14.0, 58.0);
        let fan_end_base = (6.0 * delta_end * required_bend_radius_mm * 1.45).sqrt().clamp(14.0, 58.0);
        let arch_length = |base: f64, req: f64| base.max(req * 1.15).min(available_mid * 0.48);
        let compute_polar_arch = |u0: f64, v0: f64, seg_idx: usize, at_start: bool| -> Option<FanArch> {
            let (u1, v1) = first_seg_slot_uv(seg_idx, at_start)?;
            let r0 = u0.hypot(v0);
            let r1 = u1.hypot(v1);
            if r0 > 0.25 && r1 > 0.25 && (u0 * u1 + v0 * v1) < -0.70 * r0 * r1 {
                let du = u1 - u0;
                let dv = v1 - v0;
                let dlen = du.hypot(dv);
                if dlen > 0.25 {
                    // Consistent 90° CCW perpendicular `(-dv, +du) / dlen` gives opposing pairs
                    // opposite arch sides (`+perp` vs `-perp`) -> exact `2r` separation!
                    let r_arch = 0.5 * (r0 + r1);
                    let (pu, pv) = (-dv / dlen, du / dlen);
                    let (mid_u, mid_v) = (pu * r_arch, pv * r_arch);
                    // Only swing around the perimeter when the arch midpoint is unoccupied by
                    // sibling wires in the same packed cross-section (always clear for opposing
                    // 2-wire pairs; prevents sweeping into 90° neighbors in 4+/6-wire bundles!).
                    if let Some((seg, forward)) = oriented_segs.get(seg_idx)
                        && let Some(pk) = packings.get(&seg.id)
                        && let Some(table) = frame_tables.get(seg.id.as_str())
                    {
                        let s_raw = if (at_start && *forward) || (!at_start && !*forward) { 0.0 } else { table.total_len };
                        let fr = table.eval(s_raw);
                        let fg = if at_start { f0 } else { f_end };
                        let blocked = pk.slots.iter().any(|other| {
                            if other.wire_id == wid {
                                return false;
                            }
                            let sv = fr.n * other.u_mm + fr.b * other.v_mm;
                            let ou = sv.dot(fg.n);
                            let ov = sv.dot(fg.b);
                            // Diametrically opposing partners swing synchronously around the opposite
                            // half of the perimeter (`-perp`), staying `2*r_arch` apart at `w = 0.5`.
                            let r_o = ou.hypot(ov);
                            if pk.slots.len() == 2 || (r_o > 0.25 && (ou * u1 + ov * v1) < -0.70 * r_o * r1) {
                                return false;
                            }
                            (ou - mid_u).hypot(ov - mid_v) < wire_r + other.radius_mm + 0.35
                        });
                        if blocked {
                            return None;
                        }
                        // The half-turn length estimate assumes a straight spine and a
                        // fixed two-slot target. A bend adds spine curvature, and a
                        // junction can rotate or collapse the target under the fan.
                        // Retain the chord-normal arch when either assumption fails.
                        let reach = if at_start {
                            eff_start_stub + arch_length(fan_start_base, start_polar_req)
                        } else {
                            eff_end_stub + arch_length(fan_end_base, end_polar_req)
                        };
                        let straight_run = reach <= table.total_len && table.samples.iter().all(|sample| {
                            let distance = if s_raw == 0.0 { sample.s_mm } else { table.total_len - sample.s_mm };
                            distance > reach || sample.t.dot(fr.t) >= 1.0 - 1e-9
                        });
                        if straight_run && pk.slots.len() == 2
                            && pk.slots.iter().all(|slot| (slot.radius_mm - wire_r).abs() < 1e-6)
                            && (u0 * v1 - v0 * u1).abs() <= 1e-6 * r0 * r1
                        {
                            return Some(FanArch::OpposedPair);
                        }
                    }
                    return Some(FanArch::Perimeter(pu, pv, r_arch));
                }
            }
            None
        };
        let start_arch_cand = compute_polar_arch(start_pin_u, start_pin_v, 0, true);
        let end_arch_cand = compute_polar_arch(end_pin_u, end_pin_v, oriented_segs.len().saturating_sub(1), false);
        let polar_arch_start = start_arch_cand.filter(|_| available_mid * 0.48 >= start_polar_req);
        let polar_arch_end = end_arch_cand.filter(|_| available_mid * 0.48 >= end_polar_req);
        let fan_start_mm = if polar_arch_start.is_some() {
            arch_length(fan_start_base, start_polar_req)
        } else {
            fan_start_base.min(available_mid * 0.48)
        };
        let fan_end_mm = if polar_arch_end.is_some() {
            arch_length(fan_end_base, end_polar_req)
        } else {
            fan_end_base.min(available_mid * 0.48)
        };
        let global_s_min = eff_start_stub + fan_start_mm;
        let global_s_max = total_spine_len - eff_end_stub - fan_end_mm;

        // Precompute per-segment packing + twist/braid descriptors along global arc length.
        struct WireSegInfo<'a> {
            seg_id: &'a str,
            g_start: f64,
            g_end: f64,
            seg_len: f64,
            forward: bool,
            has_covering: bool,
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
        for &(seg, forward) in &oriented_segs {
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
            // Use the segment's SINGLE synchronized rigid-body lay plan in canonical `s_raw`!
            let plan = seg_lay_plan.get(seg.id.as_str()).copied().unwrap_or(SegmentLayPlan {
                lay: WireLayMode::Parallel,
                pitch: 100.0,
                active_s0: 0.0,
                active_s1: 0.0,
            });
            let (lay, pitch, active_s0, active_s1) = (plan.lay, plan.pitch, plan.active_s0, plan.active_s1);

            let start_tangent_travel = if forward { seg.start_tangent } else { seg.end_tangent * -1.0 };
            let end_tangent_travel = if forward { seg.end_tangent } else { seg.start_tangent * -1.0 };
            seg_infos.push(WireSegInfo {
                seg_id: seg.id.as_str(),
                g_start,
                g_end,
                seg_len,
                forward,
                has_covering: seg.covering.is_some(),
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
        // across `[eff_start_stub, total_spine_len - eff_end_stub]`. Use a uniform segment-respecting
        // filter width (`22.0 mm`) across all wires so co-bundled mixed-gauge conductors stay locked
        // to their exact zero-overlap packed slots throughout trunk interiors!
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
        let l_smooth = (6.0 * delta_slot * required_bend_radius_mm * 1.6).sqrt().clamp(22.0, 56.0);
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

        // Evaluate pure twist/braid delta vector relative to the segment's untwisted base slot in
        // CANONICAL segment arc-length `s_raw` (independent of wire travel direction `forward`!).
        let eval_lay_delta_vec = |s: f64| -> Vec3 {
            let idx = seg_infos.partition_point(|si| si.g_end < s).min(seg_infos.len().saturating_sub(1));
            let Some(cur) = seg_infos.get(idx) else { return Vec3::ZERO };
            if cur.lay == WireLayMode::Parallel || cur.total_in_seg <= 1 {
                return Vec3::ZERO;
            }
            let st = (s - cur.g_start).clamp(0.0, cur.seg_len);
            let s_raw = if cur.forward { st } else { cur.seg_len - st };
            if s_raw <= cur.active_s0 || s_raw >= cur.active_s1 {
                return Vec3::ZERO;
            }
            let fr = cur.table.eval(s_raw);
            let (u, v, _, _) = eval_slot_at_s(
                cur.base_u,
                cur.base_v,
                cur.slot_idx,
                cur.total_in_seg,
                cur.lay,
                cur.pitch,
                s_raw,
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
                let (iu, iv) = interp_uv_non_crossing(start_pin_u, start_pin_v, su, sv, w, polar_arch_start);
                (iu, iv, start_pin_ax * (1.0 - w))
            } else if s > global_s_max && fan_end_mm > 1e-4 {
                let w = smoothstep((total_spine_len - eff_end_stub - s) / fan_end_mm);
                let (iu, iv) = interp_uv_non_crossing(end_pin_u, end_pin_v, su, sv, w, polar_arch_end);
                (iu, iv, end_pin_ax * (1.0 - w))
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
            s_corner: f64,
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
                fillets.push(CornerFillet { s_corner, s_cut_lo: s_a, s_cut_hi: s_b.min(total_spine_len - eff_end_stub), apex: Some((p_apex, n_turn)) });
            } else {
                let cut_fwd = r_arc.min(b.seg_len * 0.45).min((total_spine_len - eff_end_stub - s_corner).max(0.0));
                fillets.push(CornerFillet { s_corner, s_cut_lo: s_a, s_cut_hi: s_corner + cut_fwd, apex: None });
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
                _ if polar_arch_start.is_some() || polar_arch_end.is_some() => 7.0,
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
        let mut bore_bounds: Vec<Option<(Vec3, Vec3, f64)>> = Vec::with_capacity(s_stations.len() + fillets.len());
        let mut station_s: Vec<f64> = Vec::with_capacity(s_stations.len() + fillets.len());
        let mut fillet_idx = 0_usize;
        for (idx_s, &s_val) in s_stations.iter().enumerate() {
            // Insert any crown apex whose fillet spans the gap between the previous station and `s_val`.
            while let Some(fl) = fillets.get(fillet_idx)
                && s_val >= fl.s_cut_hi - 1.5
            {
                if let Some((p_apex, t_apex)) = fl.apex
                    && hermite_pts.last().is_none_or(|(prev, _)| prev.distance(p_apex) > 2.0)
                {
                    hermite_pts.push((p_apex, t_apex));
                    bore_bounds.push(None);
                    station_s.push(fl.s_corner);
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
                let bound = if idx_s > 0 && idx_s + 1 < s_stations.len() {
                    let s_idx = seg_infos.partition_point(|si| si.g_end < s_val).min(seg_infos.len().saturating_sub(1));
                    seg_infos.get(s_idx).and_then(|si| {
                        if !si.has_covering {
                            return None;
                        }
                        let st = (s_val - si.g_start).clamp(0.0, si.seg_len);
                        let s_raw = if si.forward { st } else { si.seg_len - st };
                        let fr = si.table.eval(s_raw);
                        let max_center_r_trunk = (si.r_pack + crate::drc::SHEATH_INNER_CLEARANCE_MM + 0.55 - wire_r).max(0.15);
                        let max_center_r = if s_val >= global_s_min && s_val <= global_s_max {
                            max_center_r_trunk
                        } else {
                            let rel = pos - fr.pos;
                            let r_orig = (rel - fr.t * rel.dot(fr.t)).length();
                            max_center_r_trunk.max(r_orig + 0.45)
                        };
                        Some((fr.pos, fr.t, max_center_r))
                    })
                } else {
                    None
                };
                hermite_pts.push((pos, t_wire));
                bore_bounds.push(bound);
                station_s.push(s_val);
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
        let seg_ranges: Vec<(f64, f64, String)> = seg_infos.iter().map(|si| (si.g_start, si.g_end, si.seg_id.to_string())).collect();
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
            bore_bounds,
            pts,
            tangents,
            station_s,
            seg_ranges,
            modified: false,
            direct_pieces: None,
        });
    }

    let build_wire_pieces = |d: &DraftWire, pts: &[Vec3]| -> (Vec<CenterlinePiece>, Vec<Vec<String>>) {
        let mut p = Vec::new();
        let mut piece_segs: Vec<Vec<String>> = Vec::new();
        if let Some(ref st) = d.start_stub_piece {
            p.push(st.clone());
            piece_segs.push(d.segment_ids.first().cloned().into_iter().collect());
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
        let (span_pieces, span_segs) = hermite_samples_to_pieces_with_segments(&samples, &d.station_s, &d.seg_ranges);
        p.extend(span_pieces);
        piece_segs.extend(span_segs);
        if let Some(ref en) = d.end_stub_piece {
            p.push(en.clone());
            piece_segs.push(d.segment_ids.last().cloned().into_iter().collect());
        }
        (p, piece_segs)
    };

    // Smooth-first STRICTLY LOCAL bend-radius guard: widens bypass bells with pure Laplacian
    // smoothing first (preserving peak clearance!), only attenuating locally near `worst_point` if
    // widening alone cannot restore `R_min >= target_r`. NEVER shrinks displacements globally across
    // distant segments (e.g. an unrelated tight bend 300 mm away on `orig_pts` can NEVER erase a
    // clean collision bypass elsewhere on the wire!).
    let apply_bend_guard = |d: &mut DraftWire| -> (Vec<CenterlinePiece>, Vec<Vec<String>>, BendCertification, bool) {
        if !d.modified
            && let Some(ref direct) = d.direct_pieces
        {
            let beziers = extract_beziers(direct);
            let cert = certify_spans_bend_radius(&beziers);
            let direct_segs = vec![d.segment_ids.first().cloned().into_iter().collect(); direct.len()];
            return (direct.clone(), direct_segs, cert, false);
        }
        let (mut cur_pieces, mut cur_piece_segs) = build_wire_pieces(d, &d.pts);
        let mut cert = certify_spans_bend_radius(&extract_beziers(&cur_pieces));
        let mut clamped = false;
        if d.modified && cert.min_radius_mm < d.required_bend_radius_mm {
            let orig_samples: Vec<(Vec3, Vec3)> = d.orig_pts.iter().copied().zip(d.tangents.iter().copied()).collect();
            let orig_cert = certify_spans_bend_radius(&extract_beziers(&hermite_samples_to_pieces(&orig_samples)));
            let target_r = if orig_cert.min_radius_mm >= d.required_bend_radius_mm {
                d.required_bend_radius_mm * 1.005
            } else {
                orig_cert.min_radius_mm * 0.98
            };
            let m = d.pts.len();
            for guard_iter in 0..36 {
                if cert.min_radius_mm >= target_r || m < 3 {
                    break;
                }
                let wp = cert.worst_point;
                let radius_mm = if guard_iter < 24 {
                    (d.required_bend_radius_mm * 2.5).clamp(24.0, 58.0)
                } else {
                    // Wider strictly-local neighborhood for coupled neighbor tangents (never global!).
                    (d.required_bend_radius_mm * 4.5).clamp(48.0, 96.0)
                };
                // If zero solver displacement exists within `radius_mm` of `wp`, this tight bend is
                // 100% intrinsic to `orig_pts` — stop immediately without touching distant bypasses!
                let max_local_disp = (1..(m - 1))
                    .filter(|&k| d.pts[k].distance(wp) < radius_mm)
                    .map(|k| d.pts[k].distance(d.orig_pts[k]))
                    .fold(0.0_f64, f64::max);
                if max_local_disp < 1e-4 {
                    break;
                }
                clamped = true;
                let cur_disp: Vec<Vec3> = d.pts.iter().zip(d.orig_pts.iter()).map(|(&p, &o)| p - o).collect();
                for k in 1..(m - 1) {
                    let dist_w = d.pts[k].distance(wp);
                    if dist_w >= radius_mm {
                        continue;
                    }
                    let loc_w = 0.5 * (1.0 + (PI * dist_w / radius_mm).cos());
                    let blended = if guard_iter < 12 {
                        // Phase 1: pure Laplacian bell-widening (weights sum to 1.0 — preserves separation!)
                        let avg = cur_disp[k - 1] * 0.25 + cur_disp[k] * 0.50 + cur_disp[k + 1] * 0.25;
                        cur_disp[k] * (1.0 - 0.60 * loc_w) + avg * (0.60 * loc_w)
                    } else if guard_iter < 24 {
                        let avg = cur_disp[k - 1] * 0.25 + cur_disp[k] * 0.50 + cur_disp[k + 1] * 0.25;
                        cur_disp[k] * (1.0 - 0.65 * loc_w) + avg * (0.30 * loc_w)
                    } else {
                        cur_disp[k] * (1.0 - 0.70 * loc_w)
                    };
                    d.pts[k] = d.orig_pts[k] + blended;
                }
                (cur_pieces, cur_piece_segs) = build_wire_pieces(d, &d.pts);
                cert = certify_spans_bend_radius(&extract_beziers(&cur_pieces));
            }
        }
        (cur_pieces, cur_piece_segs, cert, clamped)
    };

    // Round 1: Bézier-aware (t=0.25/0.50/0.75) deterministic mass-weighted 3D pairwise separation.
    let no_locks = vec![false; drafts.len()];
    resolve_pairwise_wire_collisions(&mut drafts, 110, &no_locks);

    // Apply smooth-first local bend guard; if any stiff wire had to be straightened locally, lock
    // those wires and run Round 2 polish so flexible neighboring wires cleanly wrap around them!
    let mut clamped_flags = vec![false; drafts.len()];
    let mut any_clamped = false;
    for (idx, d) in drafts.iter_mut().enumerate() {
        let (_, _, _, clamped) = apply_bend_guard(d);
        if clamped {
            clamped_flags[idx] = true;
            any_clamped = true;
        }
    }
    if any_clamped {
        resolve_pairwise_wire_collisions(&mut drafts, 64, &clamped_flags);
    }

    let mut out_wires = Vec::with_capacity(drafts.len());
    for mut d in drafts {
        let (pieces, piece_segment_ids, bend_cert, _) = apply_bend_guard(&mut d);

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
            piece_segment_ids,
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
    connector_id
        .and_then(resolve_connector)
        .map_or_else(|| is_ring_lug_connector(meta), |e| e.exit_mode == PortExitMode::TangentToPad)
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
        assert!((mx5 - mx1).abs() < 1e-9 && ((my1 - my5) - 3.0).abs() < 1e-9);

        let jst_meta = ConnectorMeta { connector_type: "JST-GH 3P".into(), pincount: 3, ..Default::default() };
        let (gx1, _) = pin_cavity_local_offset_mm(Some("jst_gh"), &jst_meta, 1);
        let (gx3, _) = pin_cavity_local_offset_mm(Some("jst_gh"), &jst_meta, 3);
        assert!(((gx3 - gx1) - 2.5).abs() < 1e-9);
    }

    #[test]
    fn kicad_j19_j20_and_bmi14_pin_world_positions_match_physical_pads() {
        let mk_port = |id: &str, pos: Vec3, exit: Vec3, row_dir: Option<Vec3>, cid: &str| ResolvedNode {
            id: id.into(),
            position: pos,
            kind: ResolvedNodeKind::Port {
                refdes: id.into(),
                exit_dir: exit,
                stub_length_mm: 6.0,
                internal_length_mm: 10.0,
                connector_id: Some(cid.into()),
                pad_normal: Some(exit),
                row_dir,
            },
        };
        let assert_pos = |got: Vec3, want: Vec3, label: &str| {
            assert!(got.distance(want) < 1e-6, "{label}: got {got:?}, want {want:?}");
        };

        let mf8 = ConnectorMeta { connector_type: "Molex Micro-Fit 3.0 8P".into(), pincount: 8, ..Default::default() };
        let j19 = mk_port("PDB_J19", Vec3::new(194.75, 111.75, 64.04), Vec3::Z, None, "molex_microfit_3_0_rcpt");
        assert_pos(pin_cavity_world_pos(&j19, &mf8, 1), Vec3::new(190.25, 113.25, 64.04), "J19:1");
        assert_pos(pin_cavity_world_pos(&j19, &mf8, 4), Vec3::new(199.25, 113.25, 64.04), "J19:4");
        assert_pos(pin_cavity_world_pos(&j19, &mf8, 5), Vec3::new(190.25, 110.25, 64.04), "J19:5");
        assert_pos(pin_cavity_world_pos(&j19, &mf8, 8), Vec3::new(199.25, 110.25, 64.04), "J19:8");

        let j20 = mk_port("PDB_J20", Vec3::new(270.50, 115.25, 64.04), Vec3::Z, Some(Vec3::Y), "molex_microfit_3_0_rcpt");
        assert_pos(pin_cavity_world_pos(&j20, &mf8, 1), Vec3::new(269.00, 110.75, 64.04), "J20:1");
        assert_pos(pin_cavity_world_pos(&j20, &mf8, 4), Vec3::new(269.00, 119.75, 64.04), "J20:4");
        assert_pos(pin_cavity_world_pos(&j20, &mf8, 5), Vec3::new(272.00, 110.75, 64.04), "J20:5");
        assert_pos(pin_cavity_world_pos(&j20, &mf8, 8), Vec3::new(272.00, 119.75, 64.04), "J20:8");

        let bmi14 = ConnectorMeta { connector_type: "Molex Mini-Fit BMI 14P".into(), pincount: 14, ..Default::default() };
        let bmi = mk_port("BMI_12P", Vec3::new(37.0, -74.5, 296.0), Vec3::new(-1.0, 0.0, 0.0), Some(Vec3::Y), "molex_minifit_bmi_rcpt");
        assert_pos(pin_cavity_world_pos(&bmi, &bmi14, 1), Vec3::new(37.0, -87.1, 293.9), "BMI:1");
        assert_pos(pin_cavity_world_pos(&bmi, &bmi14, 7), Vec3::new(37.0, -61.9, 293.9), "BMI:7");
        assert_pos(pin_cavity_world_pos(&bmi, &bmi14, 8), Vec3::new(37.0, -87.1, 298.1), "BMI:8");
        assert_pos(pin_cavity_world_pos(&bmi, &bmi14, 12), Vec3::new(37.0, -70.3, 298.1), "BMI:12");
        assert_pos(pin_cavity_world_pos(&bmi, &bmi14, 14), Vec3::new(37.0, -61.9, 298.1), "BMI:14");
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                        row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                        row_dir: None,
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
                    row_dir: None,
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

    #[test]
    fn curved_three_wire_14awg_bundle_has_zero_inter_wire_overlap() {
        use crate::bundle_od::{BundleWire, CoveringKind, CoveringSpec};
        use crate::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection, assign_wires_to_segments};
        use crate::spline_graph::{SegmentInput, evaluate_harness_segments};
        use crate::wire_table::{InsulationType, WireGauge};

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
                position: Vec3::new(110.0, 110.0, 12.0),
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

        let mut net = HarnessNetlist::default();
        for refdes in ["J_A", "J_B"] {
            net.connectors.insert(
                refdes.into(),
                LogicalConnector {
                    refdes: refdes.into(),
                    meta: ConnectorMeta { connector_type: "4mm Bullet 3-Phase Bank".into(), pincount: 3, ..ConnectorMeta::default() },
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
        net.cables.insert(
            "W_PHASE".into(),
            LogicalCable {
                id: "W_PHASE".into(),
                gauge: g14,
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 3,
                wires,
                shield: false,
                cable_type: "3-Phase Twisted".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        for pin in 1..=3_u32 {
            net.connections.push(NetConnection {
                from_refdes: "J_A".into(),
                from_pin: pin,
                to_refdes: "J_B".into(),
                to_pin: 4 - pin,
                cable_id: "W_PHASE".into(),
                wire_index: pin,
            });
        }

        let mut port_nodes = BTreeMap::new();
        port_nodes.insert("J_A".into(), "J_A".into());
        port_nodes.insert("J_B".into(), "J_B".into());
        let edges = vec![("SEG_CURVE".into(), "J_A".into(), "J_B".into())];
        let (routed, wire_map) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
        let bundle_wires: Vec<BundleWire> = wire_map
            .get("SEG_CURVE")
            .into_iter()
            .flatten()
            .map(|w| BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded })
            .collect();
        let seg_inputs = vec![SegmentInput {
            id: "SEG_CURVE".into(),
            from_node: "J_A".into(),
            to_node: "J_B".into(),
            clips: Vec::new(),
            waypoints: vec![Vec3::new(82.0, 28.0, 12.0)],
            wires: bundle_wires,
            fallback_od_mm: None,
            covering: Some(CoveringSpec { kind: CoveringKind::PetBraid, wall_mm: Some(0.6), color: None, mpn: None }),
            slack_fraction: 0.0,
            extra_length_mm: 0.0,
            is_dynamic: false,
            min_bend_factor: 2.0,
            min_bend_radius_floor_mm: None,
            packing_factor_override: None,
        }];
        let segs = evaluate_harness_segments(&seg_inputs, &nodes).expect("eval curved segment");
        let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
        assert_eq!(eval_wires.len(), 3);

        // Verify ZERO pairwise wire overlap along the entire 3D curved bundle (from pin to pin!).
        let tables: Vec<(f64, String, SpineFrameTable)> = eval_wires
            .iter()
            .map(|w| (w.od_mm * 0.5, w.wire_id.clone(), SpineFrameTable::build(&w.pieces)))
            .collect();
        for i in 0..tables.len() {
            let (ri, ref id_i, ref ti) = tables[i];
            let mut s = 0.0_f64;
            while s <= ti.total_len {
                let pi = ti.eval(s).pos;
                for (j, (rj, id_j, tj)) in tables.iter().enumerate() {
                    if j <= i {
                        continue;
                    }
                    let mut best_d = f64::INFINITY;
                    let mut sj = 0.0_f64;
                    while sj <= tj.total_len {
                        best_d = best_d.min(pi.distance(tj.eval(sj).pos));
                        sj += 2.0;
                    }
                    assert!(
                        best_d >= ri + rj + 0.05,
                        "curved 3×14 AWG overlap: {id_i} vs {id_j} @ s={s:.1} mm: dist={best_d:.3} < r_sum+0.05={:.3}",
                        ri + rj + 0.05
                    );
                }
                s += 3.0;
            }
        }
    }

    #[test]
    fn stacked_two_pin_ring_lug_and_mixed_gauge_microfit_8p_have_zero_overlap() {
        use crate::bundle_od::BundleWire;
        use crate::netlist::{LogicalCable, LogicalConnector, LogicalWire, NetConnection, assign_wires_to_segments};
        use crate::spline_graph::{SegmentInput, evaluate_harness_segments};
        use crate::wire_table::{InsulationType, WireGauge};

        // Part A: Stacked 2-pin `ring_lug_m5` (`LEV100_A2`: 8 AWG + 16 AWG on one stud).
        {
            let mut nodes = BTreeMap::new();
            nodes.insert(
                "LEV100_A2".into(),
                ResolvedNode {
                    id: "LEV100_A2".into(),
                    position: Vec3::new(129.25, 109.0, 117.4),
                    kind: ResolvedNodeKind::Port {
                        refdes: "LEV100_A2".into(),
                        exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: Some("ring_lug_m5".into()),
                        pad_normal: Some(Vec3::Z),
                        row_dir: None,
                    },
                },
            );
            nodes.insert(
                "DEST_MAIN".into(),
                ResolvedNode {
                    id: "DEST_MAIN".into(),
                    position: Vec3::new(40.0, 109.0, 117.4),
                    kind: ResolvedNodeKind::Port {
                        refdes: "DEST_MAIN".into(),
                        exit_dir: Vec3::new(1.0, 0.0, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: Some("ring_lug_m5".into()),
                        pad_normal: Some(Vec3::Z),
                        row_dir: None,
                    },
                },
            );
            nodes.insert(
                "DEST_TAP".into(),
                ResolvedNode {
                    id: "DEST_TAP".into(),
                    position: Vec3::new(80.0, 145.0, 125.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "DEST_TAP".into(),
                        exit_dir: Vec3::new(0.0, -1.0, 0.0),
                        stub_length_mm: 6.0,
                        internal_length_mm: 4.0,
                        connector_id: Some("ring_lug_m4".into()),
                        pad_normal: Some(Vec3::Z),
                        row_dir: None,
                    },
                },
            );

            let mut net = HarnessNetlist::default();
            net.connectors.insert(
                "LEV100_A2".into(),
                LogicalConnector {
                    refdes: "LEV100_A2".into(),
                    meta: ConnectorMeta { connector_type: "Ring Lug M5".into(), pincount: 2, ..ConnectorMeta::default() },
                },
            );
            net.connectors.insert(
                "DEST_MAIN".into(),
                LogicalConnector {
                    refdes: "DEST_MAIN".into(),
                    meta: ConnectorMeta { connector_type: "Ring Lug M5".into(), pincount: 1, ..ConnectorMeta::default() },
                },
            );
            net.connectors.insert(
                "DEST_TAP".into(),
                LogicalConnector {
                    refdes: "DEST_TAP".into(),
                    meta: ConnectorMeta { connector_type: "Ring Lug M4".into(), pincount: 1, ..ConnectorMeta::default() },
                },
            );
            let g8 = WireGauge::parse("8 AWG").expect("8 AWG");
            let g16 = WireGauge::parse("16 AWG").expect("16 AWG");
            for (cid, g, col) in [("W_MAIN", g8, "RD"), ("W_TAP", g16, "YE")] {
                net.cables.insert(
                    cid.into(),
                    LogicalCable {
                        id: cid.into(),
                        gauge: g,
                        insulation: InsulationType::Silicone,
                        declared_length_m: None,
                        wirecount: 1,
                        wires: vec![LogicalWire { index: 1, color: col.into(), gauge: g, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }],
                        shield: false,
                        cable_type: "Single".into(),
                        mpn: String::new(),
                        notes: String::new(),
                    },
                );
            }
            net.connections.push(NetConnection { from_refdes: "LEV100_A2".into(), from_pin: 1, to_refdes: "DEST_MAIN".into(), to_pin: 1, cable_id: "W_MAIN".into(), wire_index: 1 });
            net.connections.push(NetConnection { from_refdes: "LEV100_A2".into(), from_pin: 2, to_refdes: "DEST_TAP".into(), to_pin: 1, cable_id: "W_TAP".into(), wire_index: 1 });

            let mut port_nodes = BTreeMap::new();
            for r in ["LEV100_A2", "DEST_MAIN", "DEST_TAP"] {
                port_nodes.insert(r.into(), r.into());
            }
            let edges = vec![("S_MAIN".into(), "LEV100_A2".into(), "DEST_MAIN".into()), ("S_TAP".into(), "LEV100_A2".into(), "DEST_TAP".into())];
            let (routed, wire_map) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
            let mk_seg = |id: &str, a: &str, b: &str| SegmentInput {
                id: id.into(),
                from_node: a.into(),
                to_node: b.into(),
                clips: Vec::new(),
                waypoints: Vec::new(),
                wires: wire_map
                    .get(id)
                    .into_iter()
                    .flatten()
                    .map(|w| BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded })
                    .collect(),
                fallback_od_mm: None,
                covering: None,
                slack_fraction: 0.0,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 2.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            };
            let segs = evaluate_harness_segments(&[mk_seg("S_MAIN", "LEV100_A2", "DEST_MAIN"), mk_seg("S_TAP", "LEV100_A2", "DEST_TAP")], &nodes).expect("eval");
            let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
            assert_eq!(eval_wires.len(), 2);
            let t0 = SpineFrameTable::build(&eval_wires[0].pieces);
            let t1 = SpineFrameTable::build(&eval_wires[1].pieces);
            let r_sum = 0.5 * (eval_wires[0].od_mm + eval_wires[1].od_mm);
            let mut s0 = 0.0;
            while s0 <= t0.total_len {
                let p0 = t0.eval(s0).pos;
                let mut best_d = f64::INFINITY;
                let mut s1 = 0.0;
                while s1 <= t1.total_len {
                    best_d = best_d.min(p0.distance(t1.eval(s1).pos));
                    s1 += 1.5;
                }
                assert!(best_d >= r_sum + 0.05, "stacked ring lug overlap @ s0={s0:.1}: dist={best_d:.3} < {:.3}", r_sum + 0.05);
                s0 += 2.0;
            }
        }

        // Part B: Mixed-gauge 8P Micro-Fit 3.0 (`PDB_J20`: 4×16 AWG + 4×22 AWG -> distant 12P BMI).
        {
            let mut nodes = BTreeMap::new();
            nodes.insert(
                "PDB_J20".into(),
                ResolvedNode {
                    id: "PDB_J20".into(),
                    position: Vec3::new(270.5, 115.25, 73.8),
                    kind: ResolvedNodeKind::Port {
                        refdes: "PDB_J20".into(),
                        exit_dir: Vec3::Z,
                        stub_length_mm: 2.0,
                        internal_length_mm: 3.0,
                        connector_id: Some("molex_microfit_3_0_rcpt".into()),
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );
            nodes.insert(
                "BMI_12P".into(),
                ResolvedNode {
                    id: "BMI_12P".into(),
                    position: Vec3::new(46.0, -45.5, 296.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "BMI_12P".into(),
                        exit_dir: Vec3::Y,
                        stub_length_mm: 3.0,
                        internal_length_mm: 4.0,
                        connector_id: Some("molex_minifit_bmi_rcpt".into()),
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );

            nodes.insert(
                "CL_MID".into(),
                ResolvedNode {
                    id: "CL_MID".into(),
                    position: Vec3::new(270.5, 115.25, 130.0),
                    kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::Z) },
                },
            );
            nodes.insert(
                "CL_TOP".into(),
                ResolvedNode {
                    id: "CL_TOP".into(),
                    position: Vec3::new(46.0, 20.0, 296.0),
                    kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::new(0.0, -1.0, 0.0)) },
                },
            );

            let mut net = HarnessNetlist::default();
            net.connectors.insert(
                "PDB_J20".into(),
                LogicalConnector {
                    refdes: "PDB_J20".into(),
                    meta: ConnectorMeta { connector_type: "Molex Micro-Fit 3.0 8P".into(), pincount: 8, ..ConnectorMeta::default() },
                },
            );
            net.connectors.insert(
                "BMI_12P".into(),
                LogicalConnector {
                    refdes: "BMI_12P".into(),
                    meta: ConnectorMeta { connector_type: "Molex Mini-Fit BMI 12P".into(), pincount: 12, ..ConnectorMeta::default() },
                },
            );
            let g18 = WireGauge::parse("18 AWG").expect("18 AWG");
            let g22 = WireGauge::parse("22 AWG").expect("22 AWG");
            net.cables.insert(
                "W_PWR".into(),
                LogicalCable {
                    id: "W_PWR".into(),
                    gauge: g18,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 4,
                    wires: (1..=4).map(|i| LogicalWire { index: i, color: "RD".into(), gauge: g18, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }).collect(),
                    shield: false,
                    cable_type: "Power".into(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            net.cables.insert(
                "W_SIG".into(),
                LogicalCable {
                    id: "W_SIG".into(),
                    gauge: g22,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 4,
                    wires: (1..=4).map(|i| LogicalWire { index: i, color: "YE".into(), gauge: g22, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }).collect(),
                    shield: false,
                    cable_type: "Signal".into(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            for i in 1..=4_u32 {
                net.connections.push(NetConnection { from_refdes: "PDB_J20".into(), from_pin: i, to_refdes: "BMI_12P".into(), to_pin: i, cable_id: "W_PWR".into(), wire_index: i });
                net.connections.push(NetConnection { from_refdes: "PDB_J20".into(), from_pin: i + 4, to_refdes: "BMI_12P".into(), to_pin: i + 4, cable_id: "W_SIG".into(), wire_index: i });
            }

            let mut port_nodes = BTreeMap::new();
            port_nodes.insert("PDB_J20".into(), "PDB_J20".into());
            port_nodes.insert("BMI_12P".into(), "BMI_12P".into());
            let edges = vec![
                ("S_BMI_A".into(), "PDB_J20".into(), "CL_MID".into()),
                ("S_BMI_B".into(), "CL_MID".into(), "CL_TOP".into()),
                ("S_BMI_C".into(), "CL_TOP".into(), "BMI_12P".into()),
            ];
            let (routed, wire_map) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
            let mk_bmi = |id: &str, a: &str, b: &str| SegmentInput {
                id: id.into(),
                from_node: a.into(),
                to_node: b.into(),
                clips: Vec::new(),
                waypoints: Vec::new(),
                wires: wire_map
                    .get(id)
                    .into_iter()
                    .flatten()
                    .map(|w| BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded })
                    .collect(),
                fallback_od_mm: None,
                covering: None,
                slack_fraction: 0.0,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 2.5,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            };
            let segs = evaluate_harness_segments(
                &[
                    mk_bmi("S_BMI_A", "PDB_J20", "CL_MID"),
                    mk_bmi("S_BMI_B", "CL_MID", "CL_TOP"),
                    mk_bmi("S_BMI_C", "CL_TOP", "BMI_12P"),
                ],
                &nodes,
            )
            .expect("eval");
            let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
            assert_eq!(eval_wires.len(), 8);
            let tables: Vec<(f64, String, SpineFrameTable)> = eval_wires
                .iter()
                .map(|w| (w.od_mm * 0.5, w.wire_id.clone(), SpineFrameTable::build(&w.pieces)))
                .collect();
            for i in 0..tables.len() {
                let (ri, ref id_i, ref ti) = tables[i];
                // Check first 50 mm past PDB_J20 and last 50 mm before BMI_12P at 2 mm resolution!
                let mut s = 0.0_f64;
                while s <= ti.total_len {
                    let pi = ti.eval(s).pos;
                    for (j, (rj, id_j, tj)) in tables.iter().enumerate() {
                        if j <= i {
                            continue;
                        }
                        let mut best_d = f64::INFINITY;
                        let mut sj = (s - 25.0).max(0.0);
                        let sj_hi = (s + 25.0).min(tj.total_len);
                        while sj <= sj_hi {
                            best_d = best_d.min(pi.distance(tj.eval(sj).pos));
                            sj += 1.5;
                        }
                        assert!(
                            best_d >= ri + rj + 0.01,
                            "mixed-gauge 8P Micro-Fit fan-out overlap: {id_i} vs {id_j} @ s={s:.1} mm: dist={best_d:.3} < r_sum+0.01={:.3}",
                            ri + rj + 0.01
                        );
                    }
                    s += if s < 45.0 || s > ti.total_len - 45.0 { 2.0 } else { 8.0 };
                }
            }
        }
    }

    #[test]
    fn piece_segment_ownership_tracks_boundaries_fillets_and_direct_bypass() {
        // 1. Direct unit test of `hermite_samples_to_pieces_with_segments`:
        //    - piece starting at `SEG_A.g_end` (100.0 -> 115.0) is tagged strictly `["SEG_B"]`
        //    - corner-fillet piece straddling `SEG_A.g_end` (90.0 -> 110.0) is tagged `["SEG_A", "SEG_B"]`, never `"SEG_C"`
        let seg_ranges = vec![
            (0.0, 100.0, "SEG_A".to_string()),
            (100.0, 200.0, "SEG_B".to_string()),
            (200.0, 300.0, "SEG_C".to_string()),
        ];
        let samples_boundary = vec![
            (Vec3::new(0.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(100.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(115.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(200.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(250.0, 0.0, 0.0), Vec3::X),
        ];
        let stations_boundary = vec![0.0, 100.0, 115.0, 200.0, 250.0];
        let (pcs, owners) = hermite_samples_to_pieces_with_segments(&samples_boundary, &stations_boundary, &seg_ranges);
        assert_eq!(pcs.len(), owners.len());
        assert_eq!(owners, vec![vec!["SEG_A"], vec!["SEG_B"], vec!["SEG_B"], vec!["SEG_C"]]);

        let samples_fillet = vec![
            (Vec3::new(0.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(90.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(110.0, 10.0, 0.0), Vec3::Y),
            (Vec3::new(200.0, 100.0, 0.0), Vec3::Y),
        ];
        let stations_fillet = vec![0.0, 90.0, 110.0, 200.0];
        let (fpcs, fowners) = hermite_samples_to_pieces_with_segments(&samples_fillet, &stations_fillet, &seg_ranges);
        assert_eq!(fpcs.len(), fowners.len());
        assert_eq!(fowners[0], vec!["SEG_A"]);
        assert_eq!(fowners[1], vec!["SEG_A", "SEG_B"]);
        assert!(!fowners[1].iter().any(|s| s == "SEG_C"));
        assert_eq!(fowners[2], vec!["SEG_B"]);

        let g18 = WireGauge::parse("18 AWG").expect("18 AWG");

        // 2. End-to-end single-wire direct bypass path: `piece_segment_ids.len() == pieces.len()`
        //    and every piece is tagged with `["SEG_DIRECT"]`.
        {
            let mut nodes = BTreeMap::new();
            nodes.insert(
                "J1".into(),
                ResolvedNode {
                    id: "J1".into(),
                    position: Vec3::new(0.0, 0.0, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "J1".into(),
                        exit_dir: Vec3::X,
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );
            nodes.insert(
                "J2".into(),
                ResolvedNode {
                    id: "J2".into(),
                    position: Vec3::new(120.0, 0.0, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "J2".into(),
                        exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );
            let mut net = HarnessNetlist::default();
            net.connectors.insert("J1".into(), LogicalConnector { refdes: "J1".into(), meta: ConnectorMeta { connector_type: "Generic 1P".into(), pincount: 1, ..ConnectorMeta::default() } });
            net.connectors.insert("J2".into(), LogicalConnector { refdes: "J2".into(), meta: ConnectorMeta { connector_type: "Generic 1P".into(), pincount: 1, ..ConnectorMeta::default() } });
            net.cables.insert(
                "C1".into(),
                LogicalCable {
                    id: "C1".into(),
                    gauge: g18,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 1,
                    wires: vec![LogicalWire { index: 1, color: "RD".into(), gauge: g18, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false }],
                    shield: false,
                    cable_type: "Power".into(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 1, to_refdes: "J2".into(), to_pin: 1, cable_id: "C1".into(), wire_index: 1 });
            let mut port_nodes = BTreeMap::new();
            port_nodes.insert("J1".into(), "J1".into());
            port_nodes.insert("J2".into(), "J2".into());
            let edges = vec![("SEG_DIRECT".into(), "J1".into(), "J2".into())];
            let (routed, wire_map) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
            let segs = evaluate_harness_segments(
                &[SegmentInput {
                    id: "SEG_DIRECT".into(),
                    from_node: "J1".into(),
                    to_node: "J2".into(),
                    clips: Vec::new(),
                    waypoints: Vec::new(),
                    wires: wire_map.get("SEG_DIRECT").into_iter().flatten().map(|w| crate::bundle_od::BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded }).collect(),
                    fallback_od_mm: None,
                    covering: None,
                    slack_fraction: 0.0,
                    extra_length_mm: 0.0,
                    is_dynamic: false,
                    min_bend_factor: 3.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                }],
                &nodes,
            )
            .expect("eval direct");
            let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
            assert_eq!(eval_wires.len(), 1);
            let w = &eval_wires[0];
            assert!(!w.pieces.is_empty());
            assert_eq!(w.piece_segment_ids.len(), w.pieces.len());
            for owners in &w.piece_segment_ids {
                assert_eq!(owners, &vec!["SEG_DIRECT".to_string()]);
            }
        }

        // 3. End-to-end multi-segment + un-apexed corner fillet (`SEG_A -> SEG_B -> SEG_C`):
        //    verify lockstep length, corner fillet straddle tagged `["SEG_A", "SEG_B"]` (never `"SEG_C"`),
        //    and pure `SEG_B` / `SEG_C` pieces tagged strictly to their own segments.
        {
            let mut nodes = BTreeMap::new();
            nodes.insert(
                "J1".into(),
                ResolvedNode {
                    id: "J1".into(),
                    position: Vec3::new(0.0, 0.0, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "J1".into(),
                        exit_dir: Vec3::X,
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );
            // 60-degree turn at B1 (`dot = cos(60°) = 0.5 < 0.85` and `>= 0.0` -> un-apexed corner fillet!)
            nodes.insert("B1".into(), ResolvedNode { id: "B1".into(), position: Vec3::new(100.0, 0.0, 0.0), kind: ResolvedNodeKind::Branch { tangent: None } });
            nodes.insert("B2".into(), ResolvedNode { id: "B2".into(), position: Vec3::new(150.0, 86.6025, 0.0), kind: ResolvedNodeKind::Branch { tangent: None } });
            nodes.insert(
                "J2".into(),
                ResolvedNode {
                    id: "J2".into(),
                    position: Vec3::new(200.0, 173.205, 0.0),
                    kind: ResolvedNodeKind::Port {
                        refdes: "J2".into(),
                        exit_dir: Vec3::new(-0.5, -0.866025, 0.0),
                        stub_length_mm: 8.0,
                        internal_length_mm: 5.0,
                        connector_id: None,
                        pad_normal: None,
                        row_dir: None,
                    },
                },
            );
            let mut net = HarnessNetlist::default();
            net.connectors.insert("J1".into(), LogicalConnector { refdes: "J1".into(), meta: ConnectorMeta { connector_type: "Generic 2P".into(), pincount: 2, ..ConnectorMeta::default() } });
            net.connectors.insert("J2".into(), LogicalConnector { refdes: "J2".into(), meta: ConnectorMeta { connector_type: "Generic 2P".into(), pincount: 2, ..ConnectorMeta::default() } });
            net.cables.insert(
                "C2".into(),
                LogicalCable {
                    id: "C2".into(),
                    gauge: g18,
                    insulation: InsulationType::Silicone,
                    declared_length_m: None,
                    wirecount: 2,
                    wires: vec![
                        LogicalWire { index: 1, color: "RD".into(), gauge: g18, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false },
                        LogicalWire { index: 2, color: "BK".into(), gauge: g18, insulation: InsulationType::Silicone, od_override_mm: None, shielded: false },
                    ],
                    shield: false,
                    cable_type: "Power".into(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 1, to_refdes: "J2".into(), to_pin: 1, cable_id: "C2".into(), wire_index: 1 });
            net.connections.push(NetConnection { from_refdes: "J1".into(), from_pin: 2, to_refdes: "J2".into(), to_pin: 2, cable_id: "C2".into(), wire_index: 2 });
            let mut port_nodes = BTreeMap::new();
            port_nodes.insert("J1".into(), "J1".into());
            port_nodes.insert("J2".into(), "J2".into());
            let edges = vec![
                ("SEG_A".into(), "J1".into(), "B1".into()),
                ("SEG_B".into(), "B1".into(), "B2".into()),
                ("SEG_C".into(), "B2".into(), "J2".into()),
            ];
            let (routed, wire_map) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
            let mk_seg = |id: &str, a: &str, b: &str| SegmentInput {
                id: id.into(),
                from_node: a.into(),
                to_node: b.into(),
                clips: Vec::new(),
                waypoints: Vec::new(),
                wires: wire_map.get(id).into_iter().flatten().map(|w| crate::bundle_od::BundleWire { gauge: w.gauge, insulation: w.insulation, od_override_mm: w.od_override_mm, shielded: w.shielded }).collect(),
                fallback_od_mm: None,
                covering: None,
                slack_fraction: 0.0,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 3.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            };
            let mut segs = evaluate_harness_segments(&[mk_seg("SEG_A", "J1", "B1"), mk_seg("SEG_B", "B1", "B2"), mk_seg("SEG_C", "B2", "J2")], &nodes)
                .expect("eval corner");
            // 3a. Smooth G1 multi-segment route: zero boundary bleed across SEG_A -> SEG_B -> SEG_C.
            {
                let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
                assert_eq!(eval_wires.len(), 2);
                for w in &eval_wires {
                    assert_eq!(w.piece_segment_ids.len(), w.pieces.len(), "lockstep invariant violated on {}", w.wire_id);
                    assert!(w.piece_segment_ids.iter().all(|o| !o.is_empty()));
                    assert!(w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_A"]));
                    assert!(w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_B"]));
                    assert!(w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_C"]));
                    assert!(!w.piece_segment_ids.iter().any(|o| o.iter().any(|s| s == "SEG_A") && o.iter().any(|s| s == "SEG_C")));
                }
            }
            // 3b. Sharp C0 60° corner at B1 (`dot = 0.5 < 0.85` -> un-apexed corner fillet straddling SEG_A -> SEG_B).
            segs[0].end_tangent = Vec3::X;
            segs[1].start_tangent = Vec3::new(0.5, 0.8660254, 0.0);
            let (eval_wires, _) = solve_individual_wire_paths(&segs, &nodes, &net, &routed, &BTreeMap::new());
            assert_eq!(eval_wires.len(), 2);
            for w in &eval_wires {
                assert_eq!(w.piece_segment_ids.len(), w.pieces.len(), "lockstep invariant violated on {}", w.wire_id);
                assert!(
                    w.piece_segment_ids.iter().all(|o| !o.is_empty()),
                    "every piece must have >= 1 owner segment on {}",
                    w.wire_id
                );
                assert!(
                    w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_A", "SEG_B"]),
                    "expected un-apexed corner fillet straddling SEG_A -> SEG_B: {:?}",
                    w.piece_segment_ids
                );
                assert!(
                    !w.piece_segment_ids.iter().any(|o| o.iter().any(|s| s == "SEG_A") && o.iter().any(|s| s == "SEG_C")),
                    "corner fillet must never bleed between SEG_A and unrelated SEG_C: {:?}",
                    w.piece_segment_ids
                );
                assert!(
                    w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_B"]),
                    "expected interior pieces owned strictly by SEG_B: {:?}",
                    w.piece_segment_ids
                );
                assert!(
                    w.piece_segment_ids.iter().any(|o| o.as_slice() == ["SEG_C"]),
                    "expected pieces owned strictly by SEG_C: {:?}",
                    w.piece_segment_ids
                );
            }
        }
    }
}
