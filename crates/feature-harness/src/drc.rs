//! Harness Design Rule Checks (DRC):
//! 1. Exact certified minimum bend radius (`R_min >= max(k_bend * OD, floor)` and `R_min > OD / 2`).
//! 2. Clip aperture fill ratio (`bundle_od <= max_bundle_od`).
//! 3. Dynamic segment strain-relief bracketing (moving spans must be clamped by `is_strain_relief`
//!    clips on both sides so flex never reaches connector crimps).
//! 4. Contact plating parity (forbids Tin↔Gold mating across `ConnectorMate` or paired ports).
//! 5. Connector mate co-location & opposing-axis alignment (`[A, ===, B]`) + double-crimp cavity check.
//! 6. Port straight-exit / breakout turn clearance (forbids cramped 90° T-bone turns right behind plugs).
//! 7. Maximum unsupported static cable span spacing (catches free-floating / unclamped runs).
//! 8. Dynamic joint-sweep over-stretch check (posed arc length must not exceed nominal cut length).
//! 9. Engine-level exact B-Rep clearance, clip-to-frame anchoring (catches floating clips & sheet-metal
//!    edge/cutout overhangs), and automatic frame mounting-hole reporting.
//! 10. Mid-span floating-wire standoff, keepout/envelope containment, sheet-metal cutout edge
//!     protection, power-vs-signal EMI proximity, and netlist-to-3D completeness checks.

use std::collections::BTreeMap;

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_math::prelude::*;

use crate::connector_library::{PortExitMode, resolve_connector, resolve_connector_from_meta};
use crate::netlist::{ConnectorMeta, HarnessNetlist, RoutedWire, assign_wires_to_segments};
use crate::spline_graph::{EvaluatedSegment, ResolvedNode, ResolvedNodeKind};
use crate::wire_table::jacket_od_mm;

/// True when connector metadata represents a bolted ring-lug / stud terminal.
/// Uses token matching for `lug`/`lugs` so words like `plug` are never misclassified as ring lugs.
pub fn is_ring_lug_connector(meta: &ConnectorMeta) -> bool {
    let low = format!("{} {} {}", meta.connector_type, meta.mpn, meta.subtype.as_deref().unwrap_or("")).to_ascii_lowercase();
    if low.contains("ring") || low.contains("stud") {
        return true;
    }
    low.split(|c: char| !c.is_ascii_alphanumeric()).any(|tok| tok == "lug" || tok == "lugs")
}

/// Expected bolt / stud axis normal to the flat ring-lug pad, or `None` when a generic
/// side-mounted stud allows arbitrary exit directions without a fixed axis.
///
/// - Default top-mounted horizontal stud pads (contactor, fuse, diode, battery): `Some(Vec3::Z)`.
/// - Side-mounted Y-facing studs (`stud_axis:y`): `Some(Vec3::Y)`.
/// - Side-mounted X-facing studs (`stud_axis:x`): `Some(Vec3::X)`.
pub fn ring_lug_expected_stud_axis(meta: &ConnectorMeta) -> Option<Vec3> {
    let low = format!("{} {} {} {}", meta.connector_type, meta.mpn, meta.subtype.as_deref().unwrap_or(""), meta.notes).to_ascii_lowercase();
    if low.contains("stud_axis:x") || low.contains("stud_axis:-x") {
        return Some(Vec3::X);
    }
    if low.contains("stud_axis:y") || low.contains("stud_axis:-y") {
        return Some(Vec3::Y);
    }
    if low.contains("stud_axis:z") || low.contains("stud_axis:-z") {
        return Some(Vec3::Z);
    }
    if low.contains("side_mount")
        || low.contains("side-mount")
        || low.contains("side mount")
        || low.contains("side_stud")
        || low.contains("side-stud")
        || low.contains("side stud")
        || low.contains("horizontal_stud")
        || low.contains("horizontal stud")
    {
        return None;
    }
    Some(Vec3::Z)
}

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

/// Geometric clearance or interference hit against chassis/other bodies (or foreign harness sheaths).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearanceHit {
    /// Harness segment body name.
    pub harness_body: String,
    /// Colliding or too-close chassis body (or foreign sheath) name.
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
    /// Exact shared B-Rep volume (mm³) when `overlap == true`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume_mm3: Option<f64>,
    /// Approximate 3D world center of the collision/near-miss (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub point: Option<[f64; 3]>,
}

/// Port wire-exit strain-relief, cramped branch-turn, or unplug-clearance violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PortExitViolation {
    /// Connector refdes.
    pub refdes: String,
    /// Segment ID attached to this port.
    pub segment_id: String,
    /// Optional pose description for kinematic sweeps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pose: Option<String>,
    /// Violation kind (`"short_breakout_turn"`, `"short_stub"`, `"unplug_blocked"`,
    /// `"ring_lug_non_tangent_exit"`, `"exit_into_owner_body"`, `"ring_lug_bolt_access_blocked"`,
    /// `"port_floating"`, or `"wire_exits_side_of_housing"`).
    pub kind: String,
    /// Measured straight exit run or unplug clearance (mm).
    pub actual_mm: f64,
    /// Required straight exit run or clearance (mm).
    pub required_mm: f64,
    /// Breakout turn angle at the adjacent branch node (degrees), if applicable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn_angle_deg: Option<f64>,
    /// 3D world point of the violation (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Free-floating / unsupported cable run exceeding maximum clip spacing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UnsupportedSpanViolation {
    /// Segment ID (or longest segment in an unclamped harness).
    pub segment_id: String,
    /// Measured unsupported span length between consecutive clips/ports (mm).
    pub span_length_mm: f64,
    /// Maximum allowed unsupported span (mm).
    pub max_span_mm: f64,
    /// 3D midpoint where a frame-bolted P-clamp should be added (mm).
    pub midpoint: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// P-clamp / clip anchoring failure against real frame/chassis B-Rep solids.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipAnchorViolation {
    /// Clip tag.
    pub clip_tag: String,
    /// Failure kind (`"floating"`, `"edge_overhang"`, or `"floating_breakout"`).
    pub kind: String,
    /// Measured distance from clip center to nearest frame solid (mm).
    pub distance_to_frame_mm: f64,
    /// Maximum allowed structural reach (mm).
    pub max_reach_mm: f64,
    /// Nearest frame body name, if any solid was found.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nearest_body: Option<String>,
    /// Clip 3D centerline position (mm).
    pub clip_point: [f64; 3],
    /// Attempted fastener hole 3D position (mm), if evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bolt_point: Option<[f64; 3]>,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Verified frame-bolted P-clamp mounting hole coordinate (1:1 link to sheet metal DXF / frame CAD).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipMountingHole {
    /// Clip tag.
    pub clip_tag: String,
    /// Exact frame / sheet-metal body name the clamp bolts onto.
    pub frame_body: String,
    /// Closest point on the frame face directly beneath the bundle centerline (mm).
    pub surface_point_mm: [f64; 3],
    /// Verified M4 fastener hole center on the frame face (mm).
    pub hole_xyz_mm: [f64; 3],
    /// Unit outward normal of the frame mounting face.
    pub surface_normal: [f64; 3],
    /// Perpendicular offset from frame face to bundle centerline (mm).
    pub clip_offset_mm: f64,
    /// Recommended laser-cut / drilled clearance hole diameter (mm, default `4.5` for M4).
    pub hole_diameter_mm: f64,
    /// True when solid frame material backs the full `4.0 mm` edge-margin ring around the hole.
    pub edge_margin_ok: bool,
}

/// Axis-aligned 3D keepout or stay-inside envelope zone (mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct KeepoutZone {
    /// Human-readable label (e.g. `"PCB_PDB_TOP_SERVICE"`, `"MOTOR_DRIVER_HEATSINK_THERMAL"`, `"CHASSIS_FLOOR"`).
    pub name: String,
    /// Minimum corner `[x, y, z]` (mm).
    pub min: [f64; 3],
    /// Maximum corner `[x, y, z]` (mm).
    pub max: [f64; 3],
    /// Optional rationale shown in violation messages.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Static cable mid-span floating too far off chassis/wall structure without clamping.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FloatingWireViolation {
    /// Segment ID.
    pub segment_id: String,
    /// Worst measured distance from wire centerline to nearest solid structure (mm).
    pub max_standoff_mm: f64,
    /// Continuous arc length spent floating beyond `max_allowed_standoff_mm` (mm).
    pub floating_run_mm: f64,
    /// Allowed standoff threshold (mm).
    pub max_allowed_standoff_mm: f64,
    /// Worst 3D point along the floating span (mm).
    pub worst_point: [f64; 3],
    /// Nearest solid structure body name, if found.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nearest_body: Option<String>,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Keepout intrusion (e.g. over PCB/heatsink) or chassis envelope escape violation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct KeepoutViolation {
    /// Segment ID.
    pub segment_id: String,
    /// Keepout or envelope name.
    pub zone_name: String,
    /// `"keepout_intrusion"` or `"outside_envelope"`.
    pub kind: String,
    /// Depth of intrusion or escape distance beyond boundary (mm).
    pub penetration_mm: f64,
    /// Worst offending 3D point (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Wire passing close to / through a sharp thin sheet-metal cutout edge without grommet/edge protection.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeProtectionViolation {
    /// Segment ID.
    pub segment_id: String,
    /// Thin sheet-metal body name.
    pub sheet_body: String,
    /// Measured clearance from wire outer jacket to sheet edge (mm).
    pub clearance_mm: f64,
    /// 3D crossing/grazing point (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// High-current power conductor running parallel too close to a low-level signal wire (EMI coupling).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EmiViolation {
    /// Sensitive signal segment ID (e.g. CAN, USB, Hall, Ethernet).
    pub signal_segment_id: String,
    /// High-current power segment ID (`<= 12 AWG`).
    pub power_segment_id: String,
    /// Minimum measured surface-to-surface gap (mm).
    pub min_gap_mm: f64,
    /// Required minimum parallel gap (mm).
    pub required_gap_mm: f64,
    /// Parallel co-routed run length violating the gap (mm).
    pub parallel_run_mm: f64,
    /// 3D point of closest parallel approach (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Logical netlist item missing from physical 3D harness geometry.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CompletenessViolation {
    /// `"unrouted_wire"` or `"unplaced_port"`.
    pub kind: String,
    /// Wire ID (`cable:wire`) or connector refdes.
    pub item_id: String,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Two non-shared harness segments colliding or crossing too closely (e.g. coplanar bulkhead X-crossing).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WireCrossingViolation {
    /// First harness segment ID.
    pub segment_a: String,
    /// Second harness segment ID.
    pub segment_b: String,
    /// Minimum surface-to-surface clearance (negative = solid overlap) in mm.
    pub min_gap_mm: f64,
    /// Minimum required separation between non-shared segments (mm).
    pub required_gap_mm: f64,
    /// True when bundle envelopes physically penetrate each other (`min_gap_mm < 0`).
    pub overlap: bool,
    /// World `[x, y, z]` coordinate of closest approach (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Two P-clamps placed closer than realistic fastener / socket-wrench tool clearance.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipCrowdingViolation {
    /// First clip tag.
    pub clip_a: String,
    /// Second clip tag.
    pub clip_b: String,
    /// Center-to-center spacing between the two clamps (mm).
    pub distance_mm: f64,
    /// Required minimum clamp-to-clamp spacing (mm).
    pub min_spacing_mm: f64,
    /// Midpoint `[x, y, z]` between the crowded clamps (mm).
    pub point: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Lightweight clip placement descriptor passed to [`check_clip_crowding`].
#[derive(Clone, Debug, PartialEq)]
pub struct ClipPlacementRef {
    /// Unique clip tag.
    pub tag: String,
    /// Clip centerline world origin (mm).
    pub origin: Vec3,
    /// Optional mounting-face unit normal (when known).
    pub normal: Option<Vec3>,
    /// Optional host structural body name.
    pub frame_body: Option<String>,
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
    /// Check straight exit / breakout turn clearance at every connector port.
    pub check_port_exit: bool,
    /// Check maximum unsupported cable span between clamps.
    pub check_unsupported_spans: bool,
    /// Check power-vs-signal parallel EMI proximity.
    pub check_emi: bool,
    /// Check netlist-to-3D completeness (all scoped wires routed & ports placed).
    pub check_completeness: bool,
    /// Check unbundled non-shared harness segments colliding or crossing too closely.
    pub check_wire_crossings: bool,
    /// Check minimum bolt/wrench spacing between adjacent P-clamps.
    pub check_clip_crowding: bool,
    /// Maximum allowed center separation for mated connectors (mm).
    pub max_mate_distance_mm: f64,
    /// Maximum allowed axis angular mismatch for mated connectors (deg).
    pub max_mate_axis_deg: f64,
    /// Clip fill limit ratio (default `1.0` against `max_bundle_od`).
    pub max_clip_fill_ratio: f64,
    /// Maximum allowed unsupported static span without a clamp (mm, default `150.0` per robotics best practice).
    pub max_unsupported_span_mm: f64,
    /// Stricter unsupported span cap for heavy-gauge (`<= 10 AWG`) power segments (mm, default `120.0`).
    pub heavy_power_max_span_mm: f64,
    /// Maximum allowed branch turn angle (deg) immediately behind a port when run < required exit (default `45.0`).
    pub max_short_port_turn_deg: f64,
    /// Minimum parallel separation between `<= 12 AWG` power and sensitive signal bundles (mm, default `10.0`).
    pub min_emi_gap_mm: f64,
    /// Maximum allowed parallel run length violating `min_emi_gap_mm` before flagging (mm, default `50.0`).
    pub max_emi_parallel_run_mm: f64,
    /// Minimum surface-to-surface clearance between non-shared harness segments (mm, default `1.5`).
    pub min_wire_crossing_gap_mm: f64,
    /// Minimum center-to-center spacing between adjacent P-clamps on the same surface (mm, default `26.0`).
    pub min_clip_spacing_mm: f64,
}

impl Default for DrcOptions {
    fn default() -> Self {
        Self {
            check_bend_radius: true,
            check_clip_fill: true,
            check_strain_relief: true,
            check_plating_parity: true,
            check_mates: true,
            check_port_exit: true,
            check_unsupported_spans: true,
            check_emi: true,
            check_completeness: true,
            check_wire_crossings: true,
            check_clip_crowding: true,
            max_mate_distance_mm: 25.0,
            max_mate_axis_deg: 15.0,
            max_clip_fill_ratio: 1.0,
            max_unsupported_span_mm: 150.0,
            heavy_power_max_span_mm: 120.0,
            max_short_port_turn_deg: 45.0,
            min_emi_gap_mm: 10.0,
            max_emi_parallel_run_mm: 50.0,
            min_wire_crossing_gap_mm: 1.5,
            min_clip_spacing_mm: 26.0,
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
    /// Port wire-exit, cramped branch turn, and unplug-clearance violations.
    #[serde(default)]
    pub port_exit_violations: Vec<PortExitViolation>,
    /// Unsupported free-floating cable span violations.
    #[serde(default)]
    pub unsupported_span_violations: Vec<UnsupportedSpanViolation>,
    /// Floating or edge-overhanging clip anchoring violations (populated by engine B-Rep check).
    #[serde(default)]
    pub clip_anchor_violations: Vec<ClipAnchorViolation>,
    /// Static cable mid-spans floating too far off structure without clamping.
    #[serde(default)]
    pub floating_wire_violations: Vec<FloatingWireViolation>,
    /// Keepout intrusion (PCB/heatsink) or outside-chassis-envelope violations.
    #[serde(default)]
    pub keepout_violations: Vec<KeepoutViolation>,
    /// Sharp sheet-metal pass-through crossings lacking grommet/edge protection.
    #[serde(default)]
    pub edge_protection_violations: Vec<EdgeProtectionViolation>,
    /// Power-vs-signal parallel EMI proximity violations.
    #[serde(default)]
    pub emi_violations: Vec<EmiViolation>,
    /// Netlist-to-3D completeness violations (unrouted wires / unplaced ports).
    #[serde(default)]
    pub completeness_violations: Vec<CompletenessViolation>,
    /// Unbundled non-shared harness segments colliding or crossing too closely.
    #[serde(default)]
    pub wire_crossing_violations: Vec<WireCrossingViolation>,
    /// Adjacent P-clamps spaced too closely for realistic fastener / wrench installation.
    #[serde(default)]
    pub clip_crowding_violations: Vec<ClipCrowdingViolation>,
    /// Verified frame-bolted P-clamp mounting holes (1:1 link to sheet metal DXF / frame CAD).
    #[serde(default)]
    pub mounting_holes: Vec<ClipMountingHole>,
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
            && self.clearance_hits.is_empty()
            && self.port_exit_violations.is_empty()
            && self.unsupported_span_violations.is_empty()
            && self.clip_anchor_violations.is_empty()
            && self.floating_wire_violations.is_empty()
            && self.keepout_violations.is_empty()
            && self.edge_protection_violations.is_empty()
            && self.emi_violations.is_empty()
            && self.completeness_violations.is_empty()
            && self.wire_crossing_violations.is_empty()
            && self.clip_crowding_violations.is_empty();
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
        self.port_exit_violations.extend(other.port_exit_violations);
        self.unsupported_span_violations.extend(other.unsupported_span_violations);
        self.clip_anchor_violations.extend(other.clip_anchor_violations);
        self.floating_wire_violations.extend(other.floating_wire_violations);
        self.keepout_violations.extend(other.keepout_violations);
        self.edge_protection_violations.extend(other.edge_protection_violations);
        self.emi_violations.extend(other.emi_violations);
        self.completeness_violations.extend(other.completeness_violations);
        self.wire_crossing_violations.extend(other.wire_crossing_violations);
        self.clip_crowding_violations.extend(other.clip_crowding_violations);
        for hole in other.mounting_holes {
            if !self.mounting_holes.iter().any(|h| h.clip_tag == hole.clip_tag) {
                self.mounting_holes.push(hole);
            }
        }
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

    // 6. Port straight-exit & cramped branch-turn check (prevents hard 90° turns right behind plugs).
    if opts.check_port_exit {
        for seg in segments {
            let endpoints = [(&seg.from_node, &seg.to_node, true), (&seg.to_node, &seg.from_node, false)];
            for &(port_nid, far_nid, port_is_from) in &endpoints {
                let Some(port_node) = nodes.get(port_nid) else { continue };
                let ResolvedNodeKind::Port { refdes, stub_length_mm, .. } = &port_node.kind else { continue };

                let pincount = netlist.connectors.get(refdes).map_or(0, |c| c.meta.pincount);
                let is_multipin = pincount >= 4 || seg.sizing.wire_count >= 4;
                let od = seg.sizing.bundle_od_mm;

                // 6a. Multi-pin plug must have enough straight strain-relief stub before spline curvature.
                let min_stub_mm = if is_multipin { (0.5 * od).clamp(4.0, 10.0) } else { 0.0 };
                if is_multipin && *stub_length_mm + 1e-6 < min_stub_mm {
                    let p = port_node.position;
                    report.port_exit_violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg.id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "short_stub".into(),
                        actual_mm: *stub_length_mm,
                        required_mm: min_stub_mm,
                        turn_angle_deg: None,
                        point: [p.x, p.y, p.z],
                        message: format!(
                            "port `{refdes}` straight exit stub {:.1} mm is too short for multi-pin bundle OD {:.1} mm (requires >= {:.1} mm straight exit before bending)",
                            stub_length_mm, od, min_stub_mm
                        ),
                    });
                }

                // 6b. Catch hard T-bone / right-angle branch turns placed immediately behind a connector.
                let Some(far_node) = nodes.get(far_nid) else { continue };
                if !matches!(far_node.kind, ResolvedNodeKind::Branch { .. }) {
                    continue;
                }
                let required_exit_mm = (1.5 * od).max(if is_multipin { 14.0 } else { 8.0 });
                if seg.arc_length_mm + 1e-6 >= required_exit_mm {
                    continue;
                }
                // Incoming tangent along `seg` arriving at `far_node`.
                let in_dir = if port_is_from { seg.end_tangent } else { seg.start_tangent * -1.0 };
                let Some(in_unit) = in_dir.normalized() else { continue };

                let mut worst_turn_deg = 0.0_f64;
                for sib in segments {
                    if sib.id == seg.id {
                        continue;
                    }
                    let out_dir = if sib.from_node == *far_nid {
                        Some(sib.start_tangent)
                    } else if sib.to_node == *far_nid {
                        Some(sib.end_tangent * -1.0)
                    } else {
                        None
                    };
                    if let Some(ov) = out_dir.and_then(|v| v.normalized()) {
                        let angle = in_unit.dot(ov).clamp(-1.0, 1.0).acos().to_degrees();
                        if angle > worst_turn_deg {
                            worst_turn_deg = angle;
                        }
                    }
                }
                if worst_turn_deg > opts.max_short_port_turn_deg {
                    let bp = far_node.position;
                    report.port_exit_violations.push(PortExitViolation {
                        refdes: refdes.clone(),
                        segment_id: seg.id.clone(),
                        pose: pose_label.map(str::to_string),
                        kind: "short_breakout_turn".into(),
                        actual_mm: seg.arc_length_mm,
                        required_mm: required_exit_mm,
                        turn_angle_deg: Some(worst_turn_deg),
                        point: [bp.x, bp.y, bp.z],
                        message: format!(
                            "port `{refdes}` hits a {:.1}° turn at branch `{}` after only {:.1} mm (requires >= {:.1} mm straight exit for OD {:.1} mm bundle — move branch back or use a vertical top-entry header)",
                            worst_turn_deg, far_nid, seg.arc_length_mm, required_exit_mm, od
                        ),
                    });
                }
            }
        }

        // 6c. Two-sided connector library validation: exit_mode + pad_normal kinematics,
        //     horizontal/tangent RingLug exit rule, and wire AWG / jacket OD cavity checks.
        let mut checked_ports = std::collections::BTreeSet::new();
        for node in nodes.values() {
            let ResolvedNodeKind::Port { refdes, exit_dir, connector_id, pad_normal, .. } = &node.kind else { continue };
            if !checked_ports.insert(refdes.as_str()) {
                continue;
            }
            let meta_opt = netlist.connectors.get(refdes).map(|c| &c.meta);
            let lib_entry = connector_id
                .as_deref()
                .and_then(resolve_connector)
                .or_else(|| meta_opt.and_then(resolve_connector_from_meta));
            let seg_id = segments
                .iter()
                .find(|s| s.from_node == node.id || s.to_node == node.id)
                .map_or_else(|| refdes.clone(), |s| s.id.clone());
            let p = node.position;

            // 6c-i. Exit-direction kinematics against `pad_normal` + `exit_mode`.
            if let Some(exit_u) = exit_dir.normalized() {
                let is_ring = lib_entry
                    .as_ref()
                    .map_or_else(|| meta_opt.is_some_and(is_ring_lug_connector), |e| e.exit_mode == PortExitMode::TangentToPad);

                if let Some(pn_raw) = pad_normal
                    && let Some(pn) = pn_raw.normalized()
                {
                    let mode = lib_entry.as_ref().map(|e| e.exit_mode).unwrap_or(if is_ring {
                        PortExitMode::TangentToPad
                    } else {
                        PortExitMode::FixedAxial
                    });
                    match mode {
                        PortExitMode::TangentToPad => {
                            let axial = exit_u.dot(pn).abs().clamp(0.0, 1.0);
                            if axial > 0.174 {
                                let off_deg = axial.asin().to_degrees();
                                report.port_exit_violations.push(PortExitViolation {
                                    refdes: refdes.clone(),
                                    segment_id: seg_id.clone(),
                                    pose: pose_label.map(str::to_string),
                                    kind: "ring_lug_non_tangent_exit".into(),
                                    actual_mm: 0.0,
                                    required_mm: 0.0,
                                    turn_angle_deg: Some(off_deg),
                                    point: [p.x, p.y, p.z],
                                    message: format!(
                                        "tangent-to-pad port `{refdes}` exits {:.1}° off pad plane (|dot(exit_dir, pad_normal)|={axial:.3} > 0.174) — exit tangent/perpendicular to pad_normal [{:.2}, {:.2}, {:.2}]",
                                        off_deg, pn.x, pn.y, pn.z
                                    ),
                                });
                            }
                        }
                        PortExitMode::FixedAxial => {
                            let cos_err = exit_u.dot(pn).clamp(-1.0, 1.0);
                            if cos_err < 0.966 {
                                let err_deg = cos_err.acos().to_degrees();
                                report.port_exit_violations.push(PortExitViolation {
                                    refdes: refdes.clone(),
                                    segment_id: seg_id.clone(),
                                    pose: pose_label.map(str::to_string),
                                    kind: "port_non_axial_exit".into(),
                                    actual_mm: 0.0,
                                    required_mm: 0.0,
                                    turn_angle_deg: Some(err_deg),
                                    point: [p.x, p.y, p.z],
                                    message: format!(
                                        "fixed-axial port `{refdes}` exit_dir diverges {:.1}° from pad_normal (dot={cos_err:.3} < 0.966) — align exit_dir with pad_normal [{:.2}, {:.2}, {:.2}]",
                                        err_deg, pn.x, pn.y, pn.z
                                    ),
                                });
                            }
                        }
                    }
                } else if is_ring {
                    let stud_axis = meta_opt.and_then(ring_lug_expected_stud_axis).or(Some(Vec3::Z));
                    if let Some(sa) = stud_axis {
                        let axial = exit_u.dot(sa).abs().clamp(0.0, 1.0);
                        if axial > std::f64::consts::FRAC_1_SQRT_2 {
                            let off_plane_deg = axial.asin().to_degrees();
                            report.port_exit_violations.push(PortExitViolation {
                                refdes: refdes.clone(),
                                segment_id: seg_id.clone(),
                                pose: pose_label.map(str::to_string),
                                kind: "ring_lug_non_tangent_exit".into(),
                                actual_mm: 0.0,
                                required_mm: 0.0,
                                turn_angle_deg: Some(off_plane_deg),
                                point: [p.x, p.y, p.z],
                                message: format!(
                                    "ring-lug port `{refdes}` exits {:.1}° off the stud pad plane (exit_dir=[{:.2}, {:.2}, {:.2}], stud_axis=[{:.0}, {:.0}, {:.0}]) — real bolted ring lugs lie flat on the stud pad and exit horizontally/tangentially (<= 45° off pad plane)",
                                    off_plane_deg, exit_u.x, exit_u.y, exit_u.z, sa.x, sa.y, sa.z
                                ),
                            });
                        }
                    }
                }
            }

            // 6c-ii. Crimp contact AWG & jacket OD cavity validation for every wire terminating at this port.
            if let Some(entry) = lib_entry {
                let mut seen_wires = std::collections::BTreeSet::new();
                for conn in &netlist.connections {
                    if conn.from_refdes != *refdes && conn.to_refdes != *refdes {
                        continue;
                    }
                    let wid = format!("{}:{}", conn.cable_id, conn.wire_index);
                    if !seen_wires.insert(wid.clone()) {
                        continue;
                    }
                    let Some(cable) = netlist.cables.get(&conn.cable_id) else { continue };
                    let wire = cable.wires.iter().find(|w| w.index == conn.wire_index);
                    let gauge = wire.map_or(cable.gauge, |w| w.gauge);
                    let ins = wire.map_or(cable.insulation, |w| w.insulation);
                    let od_override = wire.and_then(|w| w.od_override_mm);
                    let awg = gauge.nearest_awg();
                    let wire_od = od_override.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(gauge, ins));

                    if !entry.accepts_awg(awg) {
                        let (lo, hi) = entry.awg_range().unwrap_or((0, 0));
                        report.port_exit_violations.push(PortExitViolation {
                            refdes: refdes.clone(),
                            segment_id: seg_id.clone(),
                            pose: pose_label.map(str::to_string),
                            kind: "crimp_awg_mismatch".into(),
                            actual_mm: f64::from(awg),
                            required_mm: f64::from(lo),
                            turn_angle_deg: None,
                            point: [p.x, p.y, p.z],
                            message: format!(
                                "wire `{wid}` ({}) is outside legal crimp AWG range ({lo}-{hi} AWG) for `{}` (`{refdes}`)",
                                gauge.display_label(),
                                entry.id
                            ),
                        });
                    } else if let Some(max_od) = entry.max_od_for_awg(awg)
                        && wire_od > max_od + 1e-6
                    {
                        report.port_exit_violations.push(PortExitViolation {
                            refdes: refdes.clone(),
                            segment_id: seg_id.clone(),
                            pose: pose_label.map(str::to_string),
                            kind: "wire_od_exceeds_cavity".into(),
                            actual_mm: wire_od,
                            required_mm: max_od,
                            turn_angle_deg: None,
                            point: [p.x, p.y, p.z],
                            message: format!(
                                "wire `{wid}` jacket OD {wire_od:.2} mm exceeds max cavity/crimp OD {max_od:.2} mm for `{}` (`{refdes}`)",
                                entry.id
                            ),
                        });
                    }
                }
            }
        }
    }

    // Map per-segment routed wires once for heavy-power clamping & EMI checks.
    let port_nodes: BTreeMap<String, String> = nodes
        .iter()
        .filter_map(|(nid, n)| match &n.kind {
            ResolvedNodeKind::Port { refdes, .. } => Some((refdes.clone(), nid.clone())),
            _ => None,
        })
        .collect();
    let seg_edges: Vec<(String, String, String)> = segments.iter().map(|s| (s.id.clone(), s.from_node.clone(), s.to_node.clone())).collect();
    let (routed_wires, per_segment_wires) = assign_wires_to_segments(netlist, &port_nodes, &seg_edges, None);

    // 7. Maximum unsupported static cable span check (catches free-floating unclamped runs).
    //    Heavy-gauge copper (<= 10 AWG) gets a tighter clamp-spacing limit to avoid lug fatigue.
    if opts.check_unsupported_spans && opts.max_unsupported_span_mm.is_finite() && opts.max_unsupported_span_mm > 0.0 {
        for seg in segments {
            if seg.is_dynamic {
                continue;
            }
            let seg_wires = per_segment_wires.get(&seg.id).map(Vec::as_slice).unwrap_or(&[]);
            let has_heavy_power = segment_min_awg(seg_wires).is_some_and(|awg| awg <= 10);
            let seg_max_span = if has_heavy_power && opts.heavy_power_max_span_mm.is_finite() && opts.heavy_power_max_span_mm > 0.0 {
                opts.max_unsupported_span_mm.min(opts.heavy_power_max_span_mm)
            } else {
                opts.max_unsupported_span_mm
            };
            let mut stations = Vec::with_capacity(seg.clip_stations.len() + 2);
            stations.push(0.0_f64);
            for cs in &seg.clip_stations {
                if cs.arc_length_mm.is_finite() && cs.arc_length_mm > 0.0 && cs.arc_length_mm < seg.arc_length_mm {
                    stations.push(cs.arc_length_mm);
                }
            }
            stations.push(seg.arc_length_mm);
            stations.sort_by(|a, b| a.total_cmp(b));

            for w in stations.windows(2) {
                let span = w[1] - w[0];
                if span > seg_max_span + 1e-6 {
                    let frac = ((w[0] + w[1]) * 0.5 / seg.arc_length_mm.max(1e-6)).clamp(0.0, 1.0);
                    let mid = sample_segment_midpoint(seg, frac);
                    report.unsupported_span_violations.push(UnsupportedSpanViolation {
                        segment_id: seg.id.clone(),
                        span_length_mm: span,
                        max_span_mm: seg_max_span,
                        midpoint: [mid.x, mid.y, mid.z],
                        message: format!(
                            "segment `{}` has an unsupported {:.1} mm cable span without a frame clamp (max {:.0} mm{}) — add a bolted P-clamp near [{:.1}, {:.1}, {:.1}]",
                            seg.id,
                            span,
                            seg_max_span,
                            if has_heavy_power { " for <=10 AWG heavy power" } else { "" },
                            mid.x,
                            mid.y,
                            mid.z
                        ),
                    });
                }
            }
        }
    }

    // 8. High-current power vs. sensitive signal parallel EMI proximity check.
    if opts.check_emi && opts.min_emi_gap_mm.is_finite() && opts.min_emi_gap_mm > 0.0 {
        report.emi_violations.extend(check_emi_separation(
            segments,
            &per_segment_wires,
            opts.min_emi_gap_mm,
            opts.max_emi_parallel_run_mm.max(10.0),
        ));
    }

    // 9. Unbundled non-shared harness segment crossing / self-collision check.
    if opts.check_wire_crossings && opts.min_wire_crossing_gap_mm.is_finite() && opts.min_wire_crossing_gap_mm >= 0.0 {
        report.wire_crossing_violations.extend(check_wire_crossings(segments, opts.min_wire_crossing_gap_mm));
    }
    let _ = routed_wires;

    report.recompute_ok();
    report
}

/// Minimum numeric AWG (thickest conductor) carried by a slice of routed wires.
pub fn segment_min_awg(wires: &[RoutedWire]) -> Option<u8> {
    wires.iter().map(|w| w.gauge.nearest_awg()).min()
}

/// True when `wires` carry sensitive low-level signals (CAN, USB, Ethernet, Hall, UART, I2C, TDM,
/// or `>= 24 AWG` twisted/signal conductors) and do NOT also bundle `<= 12 AWG` high-current power.
fn is_sensitive_signal_wires(wires: &[RoutedWire]) -> bool {
    if segment_min_awg(wires).is_some_and(|awg| awg <= 12) {
        return false;
    }
    for rw in wires {
        let low_id = rw.connection.cable_id.to_ascii_lowercase();
        if low_id.contains("can")
            || low_id.contains("usb")
            || low_id.contains("eth")
            || low_id.contains("hall")
            || low_id.contains("tdm")
            || low_id.contains("mic")
            || low_id.contains("i2c")
            || low_id.contains("uart")
            || low_id.contains("lidar")
            || low_id.contains("dxl")
        {
            return true;
        }
        if rw.gauge.nearest_awg() >= 24 {
            return true;
        }
    }
    false
}

/// Sample an evaluated segment's exact 3D centerline at uniform approximate `step_mm` spacing.
/// Returns `(world_point, unit_tangent, cumulative_arc_s_mm)`.
pub fn sample_segment_polyline(seg: &EvaluatedSegment, step_mm: f64) -> Vec<(Vec3, Vec3, f64)> {
    let step = step_mm.clamp(2.0, 50.0);
    let mut out: Vec<(Vec3, Vec3, f64)> = Vec::new();
    let mut acc_s = 0.0_f64;
    for piece in &seg.pieces {
        match piece {
            crate::spline_graph::CenterlinePiece::Line { a, b } => {
                let pa = Vec3::new(a[0], a[1], a[2]);
                let pb = Vec3::new(b[0], b[1], b[2]);
                let len = pa.distance(pb);
                if len < 1e-6 {
                    continue;
                }
                let dir = (pb - pa).normalized().unwrap_or(Vec3::X);
                let n = ((len / step).ceil() as usize).clamp(1, 64);
                let start_k = usize::from(!out.is_empty());
                for k in start_k..=n {
                    let t = (k as f64) / (n as f64);
                    let pt = pa + (pb - pa) * t;
                    out.push((pt, dir, acc_s + len * t));
                }
                acc_s += len;
            }
            crate::spline_graph::CenterlinePiece::CubicBezier { ctrl } => {
                let pts = [
                    Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]),
                    Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]),
                    Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]),
                    Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]),
                ];
                let chord = pts[0].distance(pts[1]) + pts[1].distance(pts[2]) + pts[2].distance(pts[3]);
                let n = ((chord / step).ceil() as usize).clamp(4, 64);
                let mut prev_p = pts[0];
                let start_k = usize::from(!out.is_empty());
                for k in start_k..=n {
                    let t = (k as f64) / (n as f64);
                    let (p, d1, _) = crate::bend_check::eval_cubic(&pts, t);
                    if k > 0 {
                        acc_s += prev_p.distance(p);
                    }
                    prev_p = p;
                    let dir = d1.normalized().unwrap_or(Vec3::X);
                    out.push((p, dir, acc_s));
                }
            }
        }
    }
    out
}

/// Check parallel EMI proximity between `<= 12 AWG` high-current power segments and sensitive signal segments.
/// Perpendicular (`~90°`) crossings are explicitly permitted per IPC/NASA EMI best practice.
pub fn check_emi_separation(
    segments: &[EvaluatedSegment],
    per_segment_wires: &BTreeMap<String, Vec<RoutedWire>>,
    min_emi_gap_mm: f64,
    max_parallel_run_mm: f64,
) -> Vec<EmiViolation> {
    let mut power_segs: Vec<(&EvaluatedSegment, Vec<(Vec3, Vec3, f64)>)> = Vec::new();
    let mut signal_segs: Vec<(&EvaluatedSegment, Vec<(Vec3, Vec3, f64)>)> = Vec::new();
    for seg in segments {
        let wires = per_segment_wires.get(&seg.id).map(Vec::as_slice).unwrap_or(&[]);
        if segment_min_awg(wires).is_some_and(|awg| awg <= 12) {
            power_segs.push((seg, sample_segment_polyline(seg, 10.0)));
        } else if is_sensitive_signal_wires(wires) {
            signal_segs.push((seg, sample_segment_polyline(seg, 10.0)));
        }
    }
    if power_segs.is_empty() || signal_segs.is_empty() {
        return Vec::new();
    }

    let mut violations = Vec::new();
    for (sig_seg, sig_pts) in &signal_segs {
        let r_sig = sig_seg.sizing.bundle_od_mm * 0.5;
        for (pwr_seg, pwr_pts) in &power_segs {
            if sig_seg.id == pwr_seg.id {
                continue;
            }
            let r_pwr = pwr_seg.sizing.bundle_od_mm * 0.5;
            let mut cur_run = 0.0_f64;
            let mut best_run = 0.0_f64;
            let mut min_gap = f64::INFINITY;
            let mut worst_pt = Vec3::ZERO;
            let mut prev_s = 0.0_f64;

            for &(sp, st, ss) in sig_pts {
                let ds = (ss - prev_s).max(0.0);
                prev_s = ss;
                let mut closest_parallel_gap = f64::INFINITY;
                for &(pp, pt, _) in pwr_pts {
                    // Only count roughly parallel co-routing (|cos θ| > 0.70 ≈ within 45°); allow ~90° crossings.
                    if st.dot(pt).abs() <= 0.70 {
                        continue;
                    }
                    let gap = (sp.distance(pp) - r_sig - r_pwr).max(0.0);
                    if gap < closest_parallel_gap {
                        closest_parallel_gap = gap;
                    }
                }
                if closest_parallel_gap < min_emi_gap_mm {
                    cur_run += ds;
                    if closest_parallel_gap < min_gap {
                        min_gap = closest_parallel_gap;
                        worst_pt = sp;
                    }
                    if cur_run > best_run {
                        best_run = cur_run;
                    }
                } else {
                    cur_run = 0.0;
                }
            }

            if best_run > max_parallel_run_mm + 1e-6 && min_gap.is_finite() {
                violations.push(EmiViolation {
                    signal_segment_id: sig_seg.id.clone(),
                    power_segment_id: pwr_seg.id.clone(),
                    min_gap_mm: min_gap,
                    required_gap_mm: min_emi_gap_mm,
                    parallel_run_mm: best_run,
                    point: [worst_pt.x, worst_pt.y, worst_pt.z],
                    message: format!(
                        "sensitive signal segment `{}` runs parallel to high-current power segment `{}` for {:.1} mm with only {:.1} mm gap (requires >= {:.1} mm separation or a ~90° crossing) near [{:.1}, {:.1}, {:.1}]",
                        sig_seg.id, pwr_seg.id, best_run, min_gap, min_emi_gap_mm, worst_pt.x, worst_pt.y, worst_pt.z
                    ),
                });
            }
        }
    }
    violations
}

/// Check exact 3D segment centerlines against declared keepout boxes (e.g. PCB top / ESC heatsink)
/// and an optional stay-inside chassis envelope box.
pub fn check_keepouts_and_envelope(
    segments: &[EvaluatedSegment],
    keepout_zones: &[KeepoutZone],
    keep_inside_bounds: Option<&KeepoutZone>,
) -> Vec<KeepoutViolation> {
    let mut violations = Vec::new();
    for seg in segments {
        let r = seg.sizing.bundle_od_mm * 0.5;
        let samples = sample_segment_polyline(seg, 8.0);
        if samples.is_empty() {
            continue;
        }
        // Check keepout zones (skip 14 mm immediate port seating tip so vertical board plugs aren't false-flagged).
        for kz in keepout_zones {
            let mut max_pen = 0.0_f64;
            let mut worst_pt = Vec3::ZERO;
            for &(pt, _, s) in &samples {
                if s < 14.0 || s > (seg.arc_length_mm - 14.0).max(0.0) {
                    continue;
                }
                let dx = (pt.x + r - kz.min[0]).min(kz.max[0] - (pt.x - r));
                let dy = (pt.y + r - kz.min[1]).min(kz.max[1] - (pt.y - r));
                let dz = (pt.z + r - kz.min[2]).min(kz.max[2] - (pt.z - r));
                let pen = dx.min(dy).min(dz);
                if pen > max_pen {
                    max_pen = pen;
                    worst_pt = pt;
                }
            }
            if max_pen > 0.5 {
                let why = kz.reason.as_deref().map_or(String::new(), |rsn| format!(" ({rsn})"));
                violations.push(KeepoutViolation {
                    segment_id: seg.id.clone(),
                    zone_name: kz.name.clone(),
                    kind: "keepout_intrusion".into(),
                    penetration_mm: max_pen,
                    point: [worst_pt.x, worst_pt.y, worst_pt.z],
                    message: format!(
                        "segment `{}` intrudes {:.1} mm into keepout `{}`{why} at [{:.1}, {:.1}, {:.1}] — reroute around perimeter",
                        seg.id, max_pen, kz.name, worst_pt.x, worst_pt.y, worst_pt.z
                    ),
                });
            }
        }

        // Check stay-inside envelope bounds.
        if let Some(env) = keep_inside_bounds {
            let mut max_out = 0.0_f64;
            let mut worst_pt = Vec3::ZERO;
            for &(pt, _, _) in &samples {
                let ox = (env.min[0] - (pt.x - r)).max((pt.x + r) - env.max[0]).max(0.0);
                let oy = (env.min[1] - (pt.y - r)).max((pt.y + r) - env.max[1]).max(0.0);
                let oz = (env.min[2] - (pt.z - r)).max((pt.z + r) - env.max[2]).max(0.0);
                let out_d = ox.max(oy).max(oz);
                if out_d > max_out {
                    max_out = out_d;
                    worst_pt = pt;
                }
            }
            if max_out > 0.5 {
                violations.push(KeepoutViolation {
                    segment_id: seg.id.clone(),
                    zone_name: env.name.clone(),
                    kind: "outside_envelope".into(),
                    penetration_mm: max_out,
                    point: [worst_pt.x, worst_pt.y, worst_pt.z],
                    message: format!(
                        "segment `{}` protrudes {:.1} mm outside envelope `{}` at [{:.1}, {:.1}, {:.1}] — tuck harness inside chassis perimeter",
                        seg.id, max_out, env.name, worst_pt.x, worst_pt.y, worst_pt.z
                    ),
                });
            }
        }
    }
    violations
}

/// Verify every logical wire and connector in the scoped netlist is physically placed & routed in 3D.
pub fn check_netlist_completeness(
    routed_wires_list: &[RoutedWire],
    nodes: &BTreeMap<String, ResolvedNode>,
    netlist: &HarnessNetlist,
    netlist_filter: Option<&[String]>,
) -> Vec<CompletenessViolation> {
    if netlist.connections.is_empty() {
        return Vec::new();
    }
    let filter_set: Option<std::collections::BTreeSet<&str>> = netlist_filter.map(|f| f.iter().map(String::as_str).collect());
    let placed_ports: std::collections::BTreeSet<&str> = nodes
        .values()
        .filter_map(|n| match &n.kind {
            ResolvedNodeKind::Port { refdes, .. } => Some(refdes.as_str()),
            _ => None,
        })
        .collect();
    let mut routed_wires: std::collections::BTreeSet<(&str, u32)> = std::collections::BTreeSet::new();
    for rw in routed_wires_list {
        if !rw.segment_ids.is_empty() {
            routed_wires.insert((rw.connection.cable_id.as_str(), rw.connection.wire_index));
        }
    }

    let mut missing_ports: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut missing_wires: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    for conn in &netlist.connections {
        if let Some(ref fset) = filter_set
            && !fset.contains(conn.cable_id.as_str())
        {
            continue;
        }
        if !placed_ports.contains(conn.from_refdes.as_str()) {
            missing_ports.insert(conn.from_refdes.clone());
        }
        if !placed_ports.contains(conn.to_refdes.as_str()) {
            missing_ports.insert(conn.to_refdes.clone());
        }
        if !routed_wires.contains(&(conn.cable_id.as_str(), conn.wire_index)) {
            missing_wires.insert(format!("{}:{}", conn.cable_id, conn.wire_index));
        }
    }

    let mut out = Vec::new();
    for refdes in missing_ports {
        out.push(CompletenessViolation {
            kind: "unplaced_port".into(),
            item_id: refdes.clone(),
            message: format!("netlist connector `{refdes}` has no placed 3D HarnessPort in this route"),
        });
    }
    for wid in missing_wires {
        out.push(CompletenessViolation {
            kind: "unrouted_wire".into(),
            item_id: wid.clone(),
            message: format!("netlist wire `{wid}` is not routed along any 3D harness segment"),
        });
    }
    out
}

/// Approximate 3D point along an evaluated segment at fractional position `frac in [0, 1]`.
fn sample_segment_midpoint(seg: &EvaluatedSegment, frac: f64) -> Vec3 {
    let n = seg.pieces.len();
    if n == 0 {
        return Vec3::ZERO;
    }
    let scaled = (frac * (n as f64)).clamp(0.0, n as f64);
    let idx = (scaled.floor() as usize).min(n - 1);
    let local_t = (scaled - (idx as f64)).clamp(0.0, 1.0);
    match &seg.pieces[idx] {
        crate::spline_graph::CenterlinePiece::Line { a, b } => Vec3::new(
            a[0] + (b[0] - a[0]) * local_t,
            a[1] + (b[1] - a[1]) * local_t,
            a[2] + (b[2] - a[2]) * local_t,
        ),
        crate::spline_graph::CenterlinePiece::CubicBezier { ctrl } => {
            let pts = [
                Vec3::new(ctrl[0][0], ctrl[0][1], ctrl[0][2]),
                Vec3::new(ctrl[1][0], ctrl[1][1], ctrl[1][2]),
                Vec3::new(ctrl[2][0], ctrl[2][1], ctrl[2][2]),
                Vec3::new(ctrl[3][0], ctrl[3][1], ctrl[3][2]),
            ];
            crate::bend_check::eval_cubic(&pts, local_t).0
        }
    }
}

/// Exact 3D closest distance & midpoint between two line segments `[p1, q1]` and `[p2, q2]`.
fn segment_segment_distance_3d(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (f64, Vec3) {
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
            let mut s = if denom.abs() > 1e-12 { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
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
    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1.distance(c2), (c1 + c2) * 0.5)
}

/// Check every pair of non-incident, non-clip-sharing harness segments for physical collisions
/// or tight coplanar X-crossings (`surface_gap < min_gap_mm`).
pub fn check_wire_crossings(segments: &[EvaluatedSegment], min_gap_mm: f64) -> Vec<WireCrossingViolation> {
    if segments.len() < 2 {
        return Vec::new();
    }
    struct SegCache<'a> {
        seg: &'a EvaluatedSegment,
        r: f64,
        pts: Vec<(Vec3, f64)>,
        aabb_min: Vec3,
        aabb_max: Vec3,
        clips: std::collections::BTreeSet<&'a str>,
    }

    let mut caches: Vec<SegCache<'_>> = Vec::with_capacity(segments.len());
    for seg in segments {
        let sampled = sample_segment_polyline(seg, 6.0);
        if sampled.len() < 2 {
            continue;
        }
        let r = seg.sizing.bundle_od_mm * 0.5;
        let mut bmin = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut bmax = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut pts = Vec::with_capacity(sampled.len());
        for (p, _, s) in sampled {
            bmin = Vec3::new(bmin.x.min(p.x), bmin.y.min(p.y), bmin.z.min(p.z));
            bmax = Vec3::new(bmax.x.max(p.x), bmax.y.max(p.y), bmax.z.max(p.z));
            pts.push((p, s));
        }
        let clips = seg.clip_stations.iter().map(|c| c.tag.as_str()).collect();
        caches.push(SegCache { seg, r, pts, aabb_min: bmin, aabb_max: bmax, clips });
    }

    let mut violations = Vec::new();
    for i in 0..caches.len() {
        let a = &caches[i];
        let a_start = a.pts.first().map_or(Vec3::ZERO, |x| x.0);
        let a_end = a.pts.last().map_or(Vec3::ZERO, |x| x.0);
        for b in &caches[(i + 1)..] {
            // Skip segments that intentionally share a branch/port node.
            if a.seg.from_node == b.seg.from_node
                || a.seg.from_node == b.seg.to_node
                || a.seg.to_node == b.seg.from_node
                || a.seg.to_node == b.seg.to_node
            {
                continue;
            }
            // Skip segments intentionally co-bundled through a shared clamp.
            if !a.clips.is_disjoint(&b.clips) {
                continue;
            }
            let pad = a.r + b.r + min_gap_mm + 2.0;
            if a.aabb_max.x + pad < b.aabb_min.x
                || b.aabb_max.x + pad < a.aabb_min.x
                || a.aabb_max.y + pad < b.aabb_min.y
                || b.aabb_max.y + pad < a.aabb_min.y
                || a.aabb_max.z + pad < b.aabb_min.z
                || b.aabb_max.z + pad < a.aabb_min.z
            {
                continue;
            }
            let b_start = b.pts.first().map_or(Vec3::ZERO, |x| x.0);
            let b_end = b.pts.last().map_or(Vec3::ZERO, |x| x.0);
            let a_len = a.seg.arc_length_mm.max(1e-6);
            let b_len = b.seg.arc_length_mm.max(1e-6);

            let mut best_gap = f64::INFINITY;
            let mut best_pt = Vec3::ZERO;
            let mut best_req = min_gap_mm;

            for wa in a.pts.windows(2) {
                let (pa0, sa0) = wa[0];
                let (pa1, sa1) = wa[1];
                let sa_mid = 0.5 * (sa0 + sa1);
                let a_near_start = sa_mid < 14.0;
                let a_near_end = (a_len - sa_mid) < 14.0;

                for wb in b.pts.windows(2) {
                    let (pb0, sb0) = wb[0];
                    let (pb1, sb1) = wb[1];
                    let sb_mid = 0.5 * (sb0 + sb1);
                    let b_near_start = sb_mid < 14.0;
                    let b_near_end = (b_len - sb_mid) < 14.0;

                    // Allow closely-spaced adjacent connector headers/branch hubs right at their
                    // shared port/trunk junction (<= 14 mm from both endpoints when endpoints sit
                    // within 16 mm), while still flagging true solid overlap elsewhere.
                    let near_adjacent_ends = (a_near_start && b_near_start && a_start.distance(b_start) < 16.0)
                        || (a_near_start && b_near_end && a_start.distance(b_end) < 16.0)
                        || (a_near_end && b_near_start && a_end.distance(b_start) < 16.0)
                        || (a_near_end && b_near_end && a_end.distance(b_end) < 16.0);
                    if near_adjacent_ends {
                        continue;
                    }

                    let (d, mid) = segment_segment_distance_3d(pa0, pa1, pb0, pb1);
                    let gap = d - a.r - b.r;
                    let req_gap = min_gap_mm;
                    if gap < best_gap {
                        best_gap = gap;
                        best_pt = mid;
                        best_req = req_gap;
                    }
                }
            }

            if best_gap < best_req - 1e-6 {
                let overlap = best_gap < -0.05;
                violations.push(WireCrossingViolation {
                    segment_a: a.seg.id.clone(),
                    segment_b: b.seg.id.clone(),
                    min_gap_mm: best_gap,
                    required_gap_mm: best_req,
                    overlap,
                    point: [best_pt.x, best_pt.y, best_pt.z],
                    message: format!(
                        "unbundled segments `{}` and `{}` {} ({:.1} mm gap < {:.1} mm required) near [{:.1}, {:.1}, {:.1}] — consolidate onto a shared trunk/clamp, separate in depth, or relocate inline hardware to eliminate X-crossing",
                        a.seg.id,
                        b.seg.id,
                        if overlap { "physically collide/cross" } else { "cross too closely" },
                        best_gap,
                        best_req,
                        best_pt.x,
                        best_pt.y,
                        best_pt.z
                    ),
                });
            }
        }
    }
    violations
}

/// Check that placed P-clamps maintain realistic bolt/socket tool spacing (`>= min_spacing_mm`
/// on the same mounting plane/body, or `>= 70%` in 3D across perpendicular faces).
pub fn check_clip_crowding(clips: &[ClipPlacementRef], min_spacing_mm: f64) -> Vec<ClipCrowdingViolation> {
    if clips.len() < 2 || !(min_spacing_mm.is_finite() && min_spacing_mm > 0.0) {
        return Vec::new();
    }
    let mut violations = Vec::new();
    for i in 0..clips.len() {
        let a = &clips[i];
        for b in &clips[(i + 1)..] {
            if a.tag == b.tag {
                continue;
            }
            let d = a.origin.distance(b.origin);
            let same_body = a.frame_body.is_some() && a.frame_body == b.frame_body;
            let coplanar = match (a.normal, b.normal) {
                (Some(na), Some(nb)) => na.dot(nb).abs() > 0.85 && (b.origin - a.origin).dot(na).abs() < 15.0,
                _ => false,
            };
            let req = if same_body || coplanar { min_spacing_mm } else { (min_spacing_mm * 0.70).max(16.0) };
            if d < req - 1e-6 {
                let mid = (a.origin + b.origin) * 0.5;
                violations.push(ClipCrowdingViolation {
                    clip_a: a.tag.clone(),
                    clip_b: b.tag.clone(),
                    distance_mm: d,
                    min_spacing_mm: req,
                    point: [mid.x, mid.y, mid.z],
                    message: format!(
                        "P-clamps `{}` and `{}` are crowded ({:.1} mm center-to-center < {:.0} mm tool/fastener clearance) near [{:.1}, {:.1}, {:.1}] — merge into one shared multi-wire clamp or space clamps >= {:.0} mm apart",
                        a.tag, b.tag, d, req, mid.x, mid.y, mid.z, req
                    ),
                });
            }
        }
    }
    violations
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
                kind: ResolvedNodeKind::Port {
                    refdes: "J1".into(),
                    exit_dir: Vec3::Z,
                    stub_length_mm: 10.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                },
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
                    connector_id: None,
                    pad_normal: None,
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

    #[test]
    fn catches_cramped_molex_right_turn_and_unsupported_long_span() {
        // Reproduce a 12-pin Molex plug hitting a 90° T-bone turn after only 6 mm.
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "p_pdb".into(),
            ResolvedNode {
                id: "p_pdb".into(),
                position: Vec3::new(226.0, 152.0, 58.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_BASE_PDB".into(),
                    exit_dir: Vec3::Y,
                    stub_length_mm: 6.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                },
            },
        );
        nodes.insert(
            "b_hub".into(),
            ResolvedNode { id: "b_hub".into(), position: Vec3::new(226.0, 158.0, 58.0), kind: ResolvedNodeKind::Branch { tangent: None } },
        );
        nodes.insert(
            "p_far".into(),
            ResolvedNode {
                id: "p_far".into(),
                position: Vec3::new(-180.0, 158.0, 58.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_FAR".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 12.0,
                    internal_length_mm: 10.0,
                    connector_id: None,
                    pad_normal: None,
                },
            },
        );
        let seg_drop = evaluate_segment(
            &SegmentInput {
                id: "s_pdb_drop".into(),
                from_node: "p_pdb".into(),
                to_node: "b_hub".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(10.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 4.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            },
            &nodes,
        )
        .unwrap();
        let seg_long = evaluate_segment(
            &SegmentInput {
                id: "s_long_trunk".into(),
                from_node: "b_hub".into(),
                to_node: "p_far".into(),
                clips: vec![],
                waypoints: vec![],
                wires: vec![],
                fallback_od_mm: Some(8.0),
                covering: None,
                slack_fraction: 0.05,
                extra_length_mm: 0.0,
                is_dynamic: false,
                min_bend_factor: 4.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
            },
            &nodes,
        )
        .unwrap();

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "J_BASE_PDB".into(),
            LogicalConnector { refdes: "J_BASE_PDB".into(), meta: ConnectorMeta { pincount: 12, ..Default::default() } },
        );

        let rep = run_drc(&[seg_drop, seg_long], &nodes, &net, DrcOptions::default(), None);
        assert!(!rep.ok);
        assert!(
            rep.port_exit_violations.iter().any(|v| v.refdes == "J_BASE_PDB" && v.kind == "short_breakout_turn"),
            "must catch 90° T-bone turn 6 mm behind Molex 12P: {rep:?}"
        );
        assert!(
            rep.unsupported_span_violations.iter().any(|v| v.segment_id == "s_long_trunk" && v.span_length_mm > 300.0),
            "must catch 406 mm unclamped trunk span: {rep:?}"
        );
    }

    #[test]
    fn catches_vertical_ring_lug_and_library_awg_od_violations() {
        use crate::netlist::{LogicalCable, LogicalWire, NetConnection};
        use crate::wire_table::{InsulationType, WireGauge};

        let mut nodes = BTreeMap::new();
        // 1. Vertical RingLug exit on horizontal M5 stud (ILLEGAL!).
        nodes.insert(
            "p_lug_bad".into(),
            ResolvedNode {
                id: "p_lug_bad".into(),
                position: Vec3::new(0.0, 0.0, 50.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "LUG_BAD".into(),
                    exit_dir: Vec3::Z,
                    stub_length_mm: 12.0,
                    internal_length_mm: 10.0,
                    connector_id: Some("ring_lug_m5".into()),
                    pad_normal: Some(Vec3::Z),
                },
            },
        );
        // 2. Horizontal RingLug exit on horizontal M5 stud (LEGAL!).
        nodes.insert(
            "p_lug_ok".into(),
            ResolvedNode {
                id: "p_lug_ok".into(),
                position: Vec3::new(100.0, 0.0, 50.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "LUG_OK".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 12.0,
                    internal_length_mm: 10.0,
                    connector_id: Some("ring_lug_m5".into()),
                    pad_normal: Some(Vec3::Z),
                },
            },
        );
        // 3. Molex Micro-Fit 3.0 port receiving illegal 16 AWG wire + misaligned exit_dir vs pad_normal!
        nodes.insert(
            "p_microfit".into(),
            ResolvedNode {
                id: "p_microfit".into(),
                position: Vec3::new(100.0, 60.0, 50.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_MF".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 10.0,
                    internal_length_mm: 8.0,
                    connector_id: Some("molex_microfit_3_0_rcpt".into()),
                    pad_normal: Some(Vec3::Y),
                },
            },
        );
        // 4. Side-mounted 3/8" disconnect stud (pad_normal = +Y) exiting vertically -Z (LEGAL!).
        nodes.insert(
            "p_disc".into(),
            ResolvedNode {
                id: "p_disc".into(),
                position: Vec3::new(160.0, 60.0, 120.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "SW_DISC".into(),
                    exit_dir: Vec3::new(0.0, 0.0, -1.0),
                    stub_length_mm: 14.0,
                    internal_length_mm: 10.0,
                    connector_id: Some("ring_lug_3_8".into()),
                    pad_normal: Some(Vec3::Y),
                },
            },
        );

        let mut net = HarnessNetlist::default();
        net.connectors.insert(
            "LUG_BAD".into(),
            LogicalConnector { refdes: "LUG_BAD".into(), meta: ConnectorMeta { connector_type: "M5 Ring Lug".into(), ..Default::default() } },
        );
        net.connectors.insert(
            "LUG_OK".into(),
            LogicalConnector { refdes: "LUG_OK".into(), meta: ConnectorMeta { connector_type: "M5 Ring Lug".into(), ..Default::default() } },
        );
        net.connectors.insert(
            "J_MF".into(),
            LogicalConnector {
                refdes: "J_MF".into(),
                meta: ConnectorMeta { connector_type: "Molex Micro-Fit 3.0".into(), pincount: 2, ..Default::default() },
            },
        );
        net.connectors.insert(
            "SW_DISC".into(),
            LogicalConnector {
                refdes: "SW_DISC".into(),
                meta: ConnectorMeta { connector_type: "Main Disconnect 3/8 Stud".into(), notes: "stud_axis:y".into(), ..Default::default() },
            },
        );
        net.cables.insert(
            "W_TOO_FAT".into(),
            LogicalCable {
                id: "W_TOO_FAT".into(),
                gauge: WireGauge::Awg(16),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire {
                    index: 1,
                    color: "RD".into(),
                    gauge: WireGauge::Awg(16),
                    insulation: InsulationType::Silicone,
                    od_override_mm: None,
                    shielded: false,
                }],
                shield: false,
                cable_type: "Silicone".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.cables.insert(
            "W_FAT_JACKET".into(),
            LogicalCable {
                id: "W_FAT_JACKET".into(),
                gauge: WireGauge::Awg(22),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire {
                    index: 1,
                    color: "YE".into(),
                    gauge: WireGauge::Awg(22),
                    insulation: InsulationType::Silicone,
                    od_override_mm: Some(2.4), // Legal 22 AWG conductor, but jacket OD > 1.85 mm Micro-Fit max!
                    shielded: false,
                }],
                shield: false,
                cable_type: "Thick Jacket".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.connections.push(NetConnection {
            from_refdes: "J_MF".into(),
            from_pin: 1,
            cable_id: "W_TOO_FAT".into(),
            wire_index: 1,
            to_refdes: "LUG_OK".into(),
            to_pin: 1,
        });
        net.connections.push(NetConnection {
            from_refdes: "J_MF".into(),
            from_pin: 2,
            cable_id: "W_FAT_JACKET".into(),
            wire_index: 1,
            to_refdes: "LUG_BAD".into(),
            to_pin: 1,
        });

        let rep = run_drc(&[], &nodes, &net, DrcOptions::default(), None);
        assert!(!rep.ok);
        assert!(
            rep.port_exit_violations.iter().any(|v| v.refdes == "LUG_BAD" && v.kind == "ring_lug_non_tangent_exit"),
            "vertical M5 ring lug must fail: {rep:?}"
        );
        assert!(
            !rep.port_exit_violations.iter().any(|v| v.refdes == "LUG_OK" && v.kind == "ring_lug_non_tangent_exit"),
            "horizontal M5 ring lug must pass: {rep:?}"
        );
        assert!(
            !rep.port_exit_violations.iter().any(|v| v.refdes == "SW_DISC" && v.kind == "ring_lug_non_tangent_exit"),
            "side-mounted disconnect switch exiting -Z tangent to Y-stud pad must pass: {rep:?}"
        );
        assert!(
            rep.port_exit_violations.iter().any(|v| v.refdes == "J_MF" && v.kind == "crimp_awg_mismatch"),
            "16 AWG into Molex Micro-Fit 3.0 must trigger crimp_awg_mismatch: {rep:?}"
        );
        assert!(
            rep.port_exit_violations.iter().any(|v| v.refdes == "J_MF" && v.kind == "wire_od_exceeds_cavity"),
            "2.4 mm jacket into 1.85 mm Micro-Fit cavity must trigger wire_od_exceeds_cavity: {rep:?}"
        );
        assert!(
            rep.port_exit_violations.iter().any(|v| v.refdes == "J_MF" && v.kind == "port_non_axial_exit"),
            "FixedAxial port misaligned with pad_normal must trigger port_non_axial_exit: {rep:?}"
        );
    }

    #[test]
    fn catches_emi_proximity_keepout_envelope_and_netlist_completeness() {
        use crate::netlist::{LogicalCable, LogicalWire, NetConnection};
        use crate::wire_table::{InsulationType, WireGauge};

        let mut nodes = BTreeMap::new();
        for (id, refdes, pos) in [
            ("p_pwr_a", "PWR_A", Vec3::new(0.0, 0.0, 50.0)),
            ("p_pwr_b", "PWR_B", Vec3::new(200.0, 0.0, 50.0)),
            ("p_can_a", "CAN_A", Vec3::new(0.0, 6.0, 50.0)),
            ("p_can_b", "CAN_B", Vec3::new(200.0, 6.0, 50.0)),
        ] {
            nodes.insert(
                id.into(),
                ResolvedNode {
                    id: id.into(),
                    position: pos,
                    kind: ResolvedNodeKind::Port {
                        refdes: refdes.into(),
                        exit_dir: if pos.x < 100.0 { Vec3::X } else { Vec3::new(-1.0, 0.0, 0.0) },
                        stub_length_mm: 8.0,
                        internal_length_mm: 8.0,
                        connector_id: None,
                        pad_normal: None,
                    },
                },
            );
        }

        let seg_pwr = evaluate_segment(
            &SegmentInput {
                id: "seg_pwr".into(),
                from_node: "p_pwr_a".into(),
                to_node: "p_pwr_b".into(),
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
            &nodes,
        )
        .unwrap();
        let seg_can = evaluate_segment(
            &SegmentInput {
                id: "seg_can".into(),
                from_node: "p_can_a".into(),
                to_node: "p_can_b".into(),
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
            },
            &nodes,
        )
        .unwrap();

        let mut net = HarnessNetlist::default();
        net.cables.insert(
            "W_BATT_8AWG".into(),
            LogicalCable {
                id: "W_BATT_8AWG".into(),
                gauge: WireGauge::Awg(8),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire {
                    index: 1,
                    color: "RD".into(),
                    gauge: WireGauge::Awg(8),
                    insulation: InsulationType::Silicone,
                    od_override_mm: None,
                    shielded: false,
                }],
                shield: false,
                cable_type: "Silicone".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.cables.insert(
            "W_MOTOR_CAN".into(),
            LogicalCable {
                id: "W_MOTOR_CAN".into(),
                gauge: WireGauge::Awg(26),
                insulation: InsulationType::Silicone,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![LogicalWire {
                    index: 1,
                    color: "GN".into(),
                    gauge: WireGauge::Awg(26),
                    insulation: InsulationType::Silicone,
                    od_override_mm: None,
                    shielded: false,
                }],
                shield: false,
                cable_type: "Silicone".into(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        net.connections.push(NetConnection {
            from_refdes: "PWR_A".into(),
            from_pin: 1,
            cable_id: "W_BATT_8AWG".into(),
            wire_index: 1,
            to_refdes: "PWR_B".into(),
            to_pin: 1,
        });
        net.connections.push(NetConnection {
            from_refdes: "CAN_A".into(),
            from_pin: 1,
            cable_id: "W_MOTOR_CAN".into(),
            wire_index: 1,
            to_refdes: "CAN_B".into(),
            to_pin: 1,
        });
        // Add an unplaced/unrouted wire to verify completeness DRC.
        net.connections.push(NetConnection {
            from_refdes: "MISSING_PORT".into(),
            from_pin: 1,
            cable_id: "W_MISSING".into(),
            wire_index: 1,
            to_refdes: "PWR_B".into(),
            to_pin: 2,
        });

        let segs = [seg_pwr, seg_can];
        let rep = run_drc(&segs, &nodes, &net, DrcOptions::default(), None);
        assert!(
            !rep.emi_violations.is_empty(),
            "parallel 26 AWG CAN 1.5 mm from 8 AWG power for 200 mm must trigger EMI violation: {rep:?}"
        );
        assert!(
            rep.unsupported_span_violations.iter().any(|v| v.segment_id == "seg_pwr" && v.max_span_mm <= 120.0),
            "8 AWG segment must enforce 120 mm heavy-power clamp span: {rep:?}"
        );

        let keepouts = [KeepoutZone { name: "PCB_TOP".into(), min: [80.0, -10.0, 40.0], max: [120.0, 20.0, 80.0], reason: Some("PCB service".into()) }];
        let env = KeepoutZone { name: "FLOOR".into(), min: [0.0, -50.0, 0.0], max: [180.0, 50.0, 100.0], reason: None };
        let kv = check_keepouts_and_envelope(&segs, &keepouts, Some(&env));
        assert!(kv.iter().any(|v| v.kind == "keepout_intrusion" && v.zone_name == "PCB_TOP"), "must catch keepout intrusion: {kv:?}");
        assert!(kv.iter().any(|v| v.kind == "outside_envelope" && v.zone_name == "FLOOR"), "must catch envelope escape: {kv:?}");

        let port_nodes: BTreeMap<String, String> = nodes
            .iter()
            .filter_map(|(nid, n)| match &n.kind {
                ResolvedNodeKind::Port { refdes, .. } => Some((refdes.clone(), nid.clone())),
                _ => None,
            })
            .collect();
        let edges: Vec<_> = segs.iter().map(|s| (s.id.clone(), s.from_node.clone(), s.to_node.clone())).collect();
        let (routed, _) = assign_wires_to_segments(&net, &port_nodes, &edges, None);
        let comp = check_netlist_completeness(&routed, &nodes, &net, None);
        assert!(comp.iter().any(|v| v.kind == "unplaced_port" && v.item_id == "MISSING_PORT"), "must catch unplaced port: {comp:?}");
        assert!(comp.iter().any(|v| v.kind == "unrouted_wire" && v.item_id == "W_MISSING:1"), "must catch unrouted wire: {comp:?}");
    }

    #[test]
    fn catches_coplanar_wire_x_crossing_and_crowded_clamps() {
        let mut nodes = BTreeMap::new();
        for (id, pos, dir) in [
            ("A1", Vec3::new(0.0, 0.0, 50.0), Vec3::X),
            ("A2", Vec3::new(100.0, 0.0, 50.0), Vec3::new(-1.0, 0.0, 0.0)),
            ("B1", Vec3::new(50.0, 0.0, 0.0), Vec3::Z),
            ("B2", Vec3::new(50.0, 0.0, 100.0), Vec3::new(0.0, 0.0, -1.0)),
            ("C1", Vec3::new(50.0, 20.0, 0.0), Vec3::Z),
            ("C2", Vec3::new(50.0, 20.0, 100.0), Vec3::new(0.0, 0.0, -1.0)),
        ] {
            nodes.insert(
                id.into(),
                ResolvedNode {
                    id: id.into(),
                    position: pos,
                    kind: ResolvedNodeKind::Port {
                        refdes: id.into(),
                        exit_dir: dir,
                        stub_length_mm: 5.0,
                        internal_length_mm: 5.0,
                        connector_id: None,
                        pad_normal: None,
                    },
                },
            );
        }
        let mk_seg = |id: &str, f: &str, t: &str| {
            evaluate_segment(
                &SegmentInput {
                    id: id.into(),
                    from_node: f.into(),
                    to_node: t.into(),
                    waypoints: vec![],
                    clips: vec![],
                    wires: vec![],
                    fallback_od_mm: Some(6.0),
                    min_bend_factor: 3.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                    is_dynamic: false,
                    slack_fraction: 0.0,
                    extra_length_mm: 0.0,
                    covering: None,
                },
                &nodes,
            )
            .unwrap()
        };
        let seg_a = mk_seg("SEG_HORIZ", "A1", "A2");
        let seg_b = mk_seg("SEG_VERT_COPLANAR", "B1", "B2");
        let seg_c = mk_seg("SEG_VERT_SEPARATED", "C1", "C2");

        let hits = check_wire_crossings(&[seg_a.clone(), seg_b], 1.5);
        assert_eq!(hits.len(), 1, "coplanar X-crossing must be caught: {hits:?}");
        assert!(hits[0].overlap, "coplanar centerlines intersect so overlap must be true");

        let clean = check_wire_crossings(&[seg_a, seg_c], 1.5);
        assert!(clean.is_empty(), "20 mm depth-separated crossing must pass: {clean:?}");

        let clips = vec![
            ClipPlacementRef {
                tag: "CL_A".into(),
                origin: Vec3::new(160.0, 92.0, 144.0),
                normal: Some(Vec3::Y),
                frame_body: Some("WALL".into()),
            },
            ClipPlacementRef {
                tag: "CL_B".into(),
                origin: Vec3::new(170.0, 92.0, 155.0),
                normal: Some(Vec3::Y),
                frame_body: Some("WALL".into()),
            },
            ClipPlacementRef {
                tag: "CL_FAR".into(),
                origin: Vec3::new(220.0, 92.0, 155.0),
                normal: Some(Vec3::Y),
                frame_body: Some("WALL".into()),
            },
        ];
        let crowded = check_clip_crowding(&clips, 26.0);
        assert_eq!(crowded.len(), 1, "14.8 mm spaced clamps on same wall must be caught: {crowded:?}");
        assert_eq!(crowded[0].clip_a, "CL_A");
        assert_eq!(crowded[0].clip_b, "CL_B");
    }
}
