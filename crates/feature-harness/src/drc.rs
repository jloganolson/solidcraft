//! Harness Design Rule Checks (DRC):
//! 1. Exact certified minimum bend radius (`R_min >= max(k_bend * OD, floor)` and `R_min > OD / 2`).
//! 2. Clip aperture fill ratio (`bundle_od <= max_bundle_od`).
//! 3. Dynamic segment strain-relief bracketing (moving spans must be clamped by `is_strain_relief`
//!    clips on both sides so flex never reaches connector crimps).
//! 4. Contact plating parity (forbids Tin↔Gold mating across `ConnectorMate` or paired ports).
//! 5. Connector mate co-location & opposing-axis alignment (`[A, ===, B]`).
//! 6. Dynamic joint-sweep over-stretch check (posed arc length must not exceed nominal cut length).

use std::collections::BTreeMap;

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_math::prelude::*;

use crate::netlist::HarnessNetlist;
use crate::spline_graph::{EvaluatedSegment, ResolvedNode, ResolvedNodeKind};

/// Bend-radius violation on a segment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BendViolation {
    /// Segment ID.
    pub segment_id: String,
    /// Optional joint pose description (for kinematic sweep checks).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose: Option<String>,
    /// Certified minimum bend radius (mm).
    pub actual_radius_mm: f64,
    /// Required minimum bend radius (mm).
    pub required_radius_mm: f64,
    /// Bundle OD (mm).
    pub bundle_od_mm: f64,
    /// Parameter `t in [0, 1]` on the offending Bézier span.
    pub t: f64,
    /// 3D world point where sharpest bend occurs (mm).
    pub point: [f64; 3],
    /// True if bend also violates the geometric self-intersection floor (`R_min <= OD / 2`).
    pub self_intersects: bool,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Clip aperture overfill violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipFillViolation {
    /// Clip tag.
    pub clip_tag: String,
    /// Segment IDs passing through this clip.
    pub segments: Vec<String>,
    /// Combined bundle OD inside the clip (mm).
    pub actual_od_mm: f64,
    /// Clip maximum allowed OD (mm).
    pub max_bundle_od_mm: f64,
    /// Fill ratio (`actual / max`).
    pub fill_ratio: f64,
    /// Human-readable cause.
    pub message: String,
}

/// Missing mechanical strain-relief clamp on a dynamic/flexing segment.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct StrainReliefViolation {
    /// Dynamic segment ID.
    pub segment_id: String,
    /// Which end lacks strain relief (`"start"`, `"end"`, or `"both"`).
    pub missing_side: String,
    /// Human-readable cause and fix.
    pub message: String,
}

/// Tin ↔ Gold contact plating mismatch between mated connectors.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PlatingMismatch {
    /// First connector refdes.
    pub a_refdes: String,
    /// Plating on connector A.
    pub a_plating: String,
    /// Second connector refdes.
    pub b_refdes: String,
    /// Plating on connector B.
    pub b_plating: String,
    /// Human-readable cause.
    pub message: String,
}

/// Direct connector mate `[A, ===, B]` alignment/distance violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MateViolation {
    /// First connector refdes.
    pub a_refdes: String,
    /// Second connector refdes.
    pub b_refdes: String,
    /// Measured 3D center distance between ports (mm).
    pub distance_mm: f64,
    /// Angle between opposing exit axes (degrees; 0° means perfectly aligned opposite exits).
    pub axis_error_deg: f64,
    /// Human-readable cause.
    pub message: String,
}

/// Dynamic joint-sweep over-stretch violation (cable pulled taut beyond built length).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OverStretchViolation {
    /// Segment ID.
    pub segment_id: String,
    /// Pose label where over-stretch occurred.
    pub pose: String,
    /// Arc length required at this pose (mm).
    pub posed_arc_length_mm: f64,
    /// Available built length (nominal arc length * (1 + slack) + extra) (mm).
    pub available_length_mm: f64,
    /// Deficit (mm).
    pub stretch_mm: f64,
    /// Human-readable cause.
    pub message: String,
}

/// Geometric clearance or interference hit against chassis/other bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearanceHit {
    /// Harness segment body name.
    pub harness_body: String,
    /// Colliding or too-close chassis body name.
    pub other_body: String,
    /// Optional pose description for kinematic sweeps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose: Option<String>,
    /// Measured gap (`0.0` for overlap/contact).
    pub distance_mm: f64,
    /// Required clearance threshold (mm).
    pub required_clearance_mm: f64,
    /// True if solid overlap occurred.
    pub overlap: bool,
}

/// Options controlling which DRC checks run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrcOptions {
    /// Check minimum bend radius.
    pub check_bend_radius: bool,
    /// Check clip aperture fill.
    pub check_clip_fill: bool,
    /// Check strain relief bracketing on dynamic segments.
    pub check_strain_relief: bool,
    /// Check Tin↔Gold plating parity on mated connectors.
    pub check_plating_parity: bool,
    /// Check physical co-location of mated connectors (`===`).
    pub check_mates: bool,
    /// Maximum allowed center separation for mated connectors (mm).
    pub max_mate_distance_mm: f64,
    /// Maximum allowed axis angular mismatch for mated connectors (deg).
    pub max_mate_axis_deg: f64,
    /// Clip fill limit ratio (default `1.0` against `max_bundle_od`).
    pub max_clip_fill_ratio: f64,
}

impl Default for DrcOptions {
    fn default() -> Self {
        Self {
            check_bend_radius: true,
            check_clip_fill: true,
            check_strain_relief: true,
            check_plating_parity: true,
            check_mates: true,
            max_mate_distance_mm: 25.0,
            max_mate_axis_deg: 15.0,
            max_clip_fill_ratio: 1.0,
        }
    }
}

/// Aggregated DRC report for a harness.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DrcReport {
    /// True when zero violations exist across all enabled checks.
    pub ok: bool,
    /// Certified bend-radius violations.
    pub bend_violations: Vec<BendViolation>,
    /// Clip aperture overfill violations.
    pub clip_fill_violations: Vec<ClipFillViolation>,
    /// Missing strain-relief clamps on dynamic segments.
    pub dynamic_strain_violations: Vec<StrainReliefViolation>,
    /// Tin↔Gold plating mismatches.
    pub plating_mismatches: Vec<PlatingMismatch>,
    /// Direct connector mate alignment violations.
    pub mate_violations: Vec<MateViolation>,
    /// Dynamic joint-sweep over-stretch violations.
    pub over_stretch_violations: Vec<OverStretchViolation>,
    /// 3D B-Rep clearance / interference hits (populated by engine `inspect.clearance`).
    pub clearance_hits: Vec<ClearanceHit>,
}

impl DrcReport {
    /// Recompute `self.ok` from all violation lists.
    pub fn recompute_ok(&mut self) {
        self.ok = self.bend_violations.is_empty()
            && self.clip_fill_violations.is_empty()
            && self.dynamic_strain_violations.is_empty()
            && self.plating_mismatches.is_empty()
            && self.mate_violations.is_empty()
            && self.over_stretch_violations.is_empty()
            && self.clearance_hits.is_empty();
    }

    /// Merge violations from another report (e.g. a kinematic sweep pose).
    pub fn extend(&mut self, other: DrcReport) {
        self.bend_violations.extend(other.bend_violations);
        self.clip_fill_violations.extend(other.clip_fill_violations);
        self.dynamic_strain_violations.extend(other.dynamic_strain_violations);
        self.plating_mismatches.extend(other.plating_mismatches);
        self.mate_violations.extend(other.mate_violations);
        self.over_stretch_violations.extend(other.over_stretch_violations);
        self.clearance_hits.extend(other.clearance_hits);
        self.recompute_ok();
    }
}

/// Run pure L1 electrical & mechanical DRC on evaluated segments, nodes, and logical netlist.
pub fn run_drc(
    segments: &[EvaluatedSegment],
    nodes: &BTreeMap<String, ResolvedNode>,
    netlist: &HarnessNetlist,
    opts: DrcOptions,
    pose_label: Option<&str>,
) -> DrcReport {
    let mut report = DrcReport::default();

    // 1. Exact bend radius certification.
    if opts.check_bend_radius {
        for seg in segments {
            let r_actual = seg.bend_cert.min_radius_mm;
            let r_self = seg.sizing.bundle_od_mm * 0.5;
            let r_req = seg.required_bend_radius_mm.max(r_self + 0.5);
            if r_actual < r_req {
                let p = seg.bend_cert.worst_point;
                let self_intersects = r_actual <= r_self;
                let msg = if self_intersects {
                    format!(
                        "segment `{}` self-intersects: certified R_min={:.2} mm <= bundle radius {:.2} mm (requires >= {:.2} mm)",
                        seg.id, r_actual, r_self, r_req
                    )
                } else {
                    format!(
                        "segment `{}` violates bend radius: certified R_min={:.2} mm < required {:.2} mm (OD={:.2} mm)",
                        seg.id, r_actual, r_req, seg.sizing.bundle_od_mm
                    )
                };
                report.bend_violations.push(BendViolation {
                    segment_id: seg.id.clone(),
                    pose: pose_label.map(str::to_string),
                    actual_radius_mm: r_actual,
                    required_radius_mm: r_req,
                    bundle_od_mm: seg.sizing.bundle_od_mm,
                    t: seg.bend_cert.worst_t,
                    point: [p.x, p.y, p.z],
                    self_intersects,
                    message: msg,
                });
            }
        }
    }

    // 2. Clip aperture fill check (combine cross-sectional areas when multiple segments share a clip).
    if opts.check_clip_fill {
        let mut clip_usage: BTreeMap<String, (f64, Vec<String>, f64)> = BTreeMap::new();
        for seg in segments {
            let d = seg.sizing.bundle_od_mm;
            for cs in &seg.clip_stations {
                let entry = clip_usage.entry(cs.tag.clone()).or_insert((cs.max_bundle_od_mm, Vec::new(), 0.0));
                if !entry.1.contains(&seg.id) {
                    entry.1.push(seg.id.clone());
                    entry.2 += d * d;
                }
            }
            // Also check start/end nodes if they are Clip nodes.
            for nid in [&seg.from_node, &seg.to_node] {
                if let Some(node) = nodes.get(nid)
                    && let ResolvedNodeKind::Clip { tag, max_bundle_od_mm, .. } = &node.kind
                {
                    let entry = clip_usage.entry(tag.clone()).or_insert((*max_bundle_od_mm, Vec::new(), 0.0));
                    if !entry.1.contains(&seg.id) {
                        entry.1.push(seg.id.clone());
                        entry.2 += d * d;
                    }
                }
            }
        }
        for (clip_tag, (max_od, seg_ids, sum_d_sq)) in clip_usage {
            if !(max_od > 0.0) {
                continue;
            }
            let effective_od = if seg_ids.len() <= 1 { sum_d_sq.sqrt() } else { 1.2 * sum_d_sq.sqrt() };
            let ratio = effective_od / max_od;
            if ratio > opts.max_clip_fill_ratio + 1e-6 {
                report.clip_fill_violations.push(ClipFillViolation {
                    clip_tag: clip_tag.clone(),
                    segments: seg_ids,
                    actual_od_mm: effective_od,
                    max_bundle_od_mm: max_od,
                    fill_ratio: ratio,
                    message: format!(
                        "clip `{clip_tag}` overfilled: bundle OD {effective_od:.2} mm exceeds max {max_od:.2} mm ({:.0}%)",
                        ratio * 100.0
                    ),
                });
            }
        }
    }

    // 3. Dynamic segment strain-relief bracketing check.
    if opts.check_strain_relief {
        for seg in segments {
            if !seg.is_dynamic {
                continue;
            }
            let start_is_sr_node = nodes.get(&seg.from_node).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Clip { is_strain_relief: true, .. }));
            let end_is_sr_node = nodes.get(&seg.to_node).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Clip { is_strain_relief: true, .. }));
            let sr_clips_count = seg.clip_stations.iter().filter(|c| c.is_strain_relief).count();

            let has_start_sr = start_is_sr_node || sr_clips_count >= 1;
            let has_end_sr = end_is_sr_node || sr_clips_count >= 2 || (start_is_sr_node && sr_clips_count >= 1);

            if !has_start_sr || !has_end_sr {
                let missing_side = match (has_start_sr, has_end_sr) {
                    (false, false) => "both",
                    (false, true) => "start",
                    (true, false) => "end",
                    (true, true) => continue,
                };
                report.dynamic_strain_violations.push(StrainReliefViolation {
                    segment_id: seg.id.clone(),
                    missing_side: missing_side.to_string(),
                    message: format!(
                        "dynamic segment `{}` is missing strain-relief clamp (`is_strain_relief: true`) on {} side(s): add P-clamps bracketing the flexing zone so bend fatigue cannot reach connector crimps",
                        seg.id, missing_side
                    ),
                });
            }
        }
    }

    // 4. Tin <-> Gold contact plating parity on mated connectors (`===`).
    if opts.check_plating_parity {
        for mate in &netlist.mates {
            let pa = netlist.connectors.get(&mate.a_refdes).and_then(|c| c.meta.plating);
            let pb = netlist.connectors.get(&mate.b_refdes).and_then(|c| c.meta.plating);
            if let (Some(a), Some(b)) = (pa, pb)
                && a.mismatches(b)
            {
                report.plating_mismatches.push(PlatingMismatch {
                    a_refdes: mate.a_refdes.clone(),
                    a_plating: a.label().to_string(),
                    b_refdes: mate.b_refdes.clone(),
                    b_plating: b.label().to_string(),
                    message: format!(
                        "plating mismatch between mated connectors `{}` ({}) and `{}` ({}): mixing Tin and Gold causes galvanic fretting corrosion",
                        mate.a_refdes,
                        a.label(),
                        mate.b_refdes,
                        b.label()
                    ),
                });
            }
        }
    }

    // 5. Physical connector mate co-location check (when both ports are placed in 3D).
    if opts.check_mates {
        let port_by_refdes: BTreeMap<&str, (Vec3, Vec3)> = nodes
            .values()
            .filter_map(|n| match &n.kind {
                ResolvedNodeKind::Port { refdes, exit_dir, .. } => Some((refdes.as_str(), (n.position, *exit_dir))),
                _ => None,
            })
            .collect();
        for mate in &netlist.mates {
            if let (Some(&(pa, da)), Some(&(pb, db))) = (port_by_refdes.get(mate.a_refdes.as_str()), port_by_refdes.get(mate.b_refdes.as_str())) {
                let dist = pa.distance(pb);
                // Mated connectors exit wires in opposite directions (da · db ≈ -1).
                let cos_opp = match (da.normalized(), db.normalized()) {
                    (Some(ua), Some(ub)) => (-ua.dot(ub)).clamp(-1.0, 1.0),
                    _ => 1.0,
                };
                let axis_err_deg = cos_opp.acos().to_degrees();
                if dist > opts.max_mate_distance_mm || axis_err_deg > opts.max_mate_axis_deg {
                    report.mate_violations.push(MateViolation {
                        a_refdes: mate.a_refdes.clone(),
                        b_refdes: mate.b_refdes.clone(),
                        distance_mm: dist,
                        axis_error_deg: axis_err_deg,
                        message: format!(
                            "mated connectors `{}` and `{}` misaligned: distance={dist:.2} mm (max {:.1} mm), axis error={axis_err_deg:.1}° (max {:.1}°)",
                            mate.a_refdes, mate.b_refdes, opts.max_mate_distance_mm, opts.max_mate_axis_deg
                        ),
                    });
                }
            }
        }
        // 5b. Illegal double-crimp cavity check (IPC/WHMA-A-620 Class 2: max 1 wire per connector cavity).
        let mut cavity_wires: BTreeMap<(&str, u32), Vec<String>> = BTreeMap::new();
        for conn in &netlist.connections {
            let wid = format!("{}:{}", conn.cable_id, conn.wire_index);
            cavity_wires.entry((conn.from_refdes.as_str(), conn.from_pin)).or_default().push(wid.clone());
            cavity_wires.entry((conn.to_refdes.as_str(), conn.to_pin)).or_default().push(wid);
        }
        for ((refdes, pin), wires) in cavity_wires {
            if wires.len() > 1 {
                report.mate_violations.push(MateViolation {
                    a_refdes: format!("{refdes}:{pin}"),
                    b_refdes: wires.join(" + "),
                    distance_mm: 0.0,
                    axis_error_deg: 0.0,
                    message: format!(
                        "illegal double-crimp on cavity `{refdes}:{pin}`: {} wires ({}) share one terminal cavity — split onto dedicated pins or an approved splice",
                        wires.len(),
                        wires.join(", ")
                    ),
                });
            }
        }
    }

    report.recompute_ok();
    report
}

/// Check whether posed segments over-stretch beyond their nominal built lengths.
pub fn check_dynamic_overstretch(
    nominal_segments: &[EvaluatedSegment],
    posed_segments: &[EvaluatedSegment],
    pose_label: &str,
) -> Vec<OverStretchViolation> {
    let nominal_map: BTreeMap<&str, &EvaluatedSegment> = nominal_segments.iter().map(|s| (s.id.as_str(), s)).collect();
    let mut violations = Vec::new();
    for posed in posed_segments {
        if let Some(nom) = nominal_map.get(posed.id.as_str()) {
            let available = nom.arc_length_mm * (1.0 + nom.slack_fraction.max(0.0)) + nom.extra_length_mm.max(0.0);
            if posed.arc_length_mm > available + 0.5 {
                let stretch = posed.arc_length_mm - available;
                violations.push(OverStretchViolation {
                    segment_id: posed.id.clone(),
                    pose: pose_label.to_string(),
                    posed_arc_length_mm: posed.arc_length_mm,
                    available_length_mm: available,
                    stretch_mm: stretch,
                    message: format!(
                        "segment `{}` over-stretched at pose `{pose_label}`: needs {:.1} mm but nominal+slack only provides {:.1} mm (increase slack by at least {:.1} mm)",
                        posed.id, posed.arc_length_mm, available, stretch
                    ),
                });
            }
        }
    }
    violations
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::netlist::{ConnectorMate, ConnectorMeta, ContactPlating, LogicalConnector};
    use crate::spline_graph::{SegmentInput, evaluate_segment};

    #[test]
    fn catches_missing_strain_relief_and_plating_mismatch() {
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "p1".into(),
            ResolvedNode {
                id: "p1".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port { refdes: "J1".into(), exit_dir: Vec3::Z, stub_length_mm: 10.0, internal_length_mm: 10.0 },
            },
        );
        nodes.insert(
            "p2".into(),
            ResolvedNode {
                id: "p2".into(),
                position: Vec3::new(0.0, 0.0, 120.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J2".into(),
                    exit_dir: Vec3::new(0.0, 0.0, -1.0),
                    stub_length_mm: 10.0,
                    internal_length_mm: 10.0,
                },
            },
        );
        let seg = evaluate_segment(
            &SegmentInput {
                id: "dyn".into(),
                from_node: "p1".into(),
                to_node: "p2".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(8.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: true,
                min_bend_factor: 8.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            },
            &nodes,
        )
        .unwrap();

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J_A".into(),
            LogicalConnector { refdes: "J_A".into(), meta: ConnectorMeta { plating: Some(ContactPlating::Tin), ..Default::default() } },
        );
        net.connectors.insert(
            "J_B".into(),
            LogicalConnector { refdes: "J_B".into(), meta: ConnectorMeta { plating: Some(ContactPlating::Gold), ..Default::default() } },
        );
        net.mates.push(ConnectorMate { a_refdes: "J_A".into(), a_pins: vec![1, 2], b_refdes: "J_B".into(), b_pins: vec![1, 2] });

        let rep = run_drc(&[seg], &nodes, &net, DrcOptions::default(), None);
        assert!(!rep.ok);
        assert_eq!(rep.dynamic_strain_violations.len(), 1);
        assert_eq!(rep.plating_mismatches.len(), 1);
    }
}
