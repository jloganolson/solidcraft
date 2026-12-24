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

use std::collections::{BTreeMap, BTreeSet};

use cad_values::Vec3;
use serde::{Deserialize, Serialize};
use solidcraft_math::prelude::*;

use crate::bundle_od::CoveringKind;
use crate::connector_library::{PortExitMode, resolve_connector, resolve_connector_from_meta};
use crate::netlist::{ConnectorMeta, HarnessNetlist, RoutedWire, assign_wires_to_segments};
use crate::spline_graph::{EvaluatedSegment, ResolvedNode, ResolvedNodeKind};
use crate::wire_packing::{EvaluatedWire, WireLayMode};
use crate::wire_table::{InsulationType, jacket_od_mm, wire_mass_g_per_m};

/// Radial air clearance (mm) between packed wire core and hollow `:sheath_*` inner wall.
/// Must match `eval_harness.rs` so DRC, procedural clip sizing, and swept B-Rep sheathing stay 1:1 locked.
pub const SHEATH_INNER_CLEARANCE_MM: f64 = 0.95;
/// Minimum clamped radial wall thickness (mm) for swept hollow `:sheath_*` tubes in `eval_harness.rs`.
pub const SHEATH_MIN_WALL_MM: f64 = 0.65;
/// Maximum clamped radial wall thickness (mm) for swept hollow `:sheath_*` tubes in `eval_harness.rs`.
pub const SHEATH_MAX_WALL_MM: f64 = 2.0;

/// Effective outer diameter (mm) of an evaluated harness segment, accounting for any protective
/// covering/sheath (`PVC Sleeve`, `Expandable PET Braid`, `Heatshrink`, `Corrugated Loom`, etc.).
///
/// - Uncovered (`covering == None`): returns `seg.sizing.bundle_od_mm` (bare wire bundle OD).
/// - Covered (`covering == Some(cov)`): returns `max(bare_bundle_od_mm, swept_sheath_outer_od_mm)`,
///   where `swept_sheath_outer_od_mm = 2 * (max(core_od / 2, 0.6) + 0.95 + clamp(wall_mm, 0.65, 2.0))`,
///   matching the exact hollow `:sheath_*` outer diameter swept in `eval_harness.rs`.
pub fn effective_covered_od_mm(seg: &EvaluatedSegment) -> f64 {
    let bare_od = seg.sizing.bundle_od_mm;
    match &seg.covering {
        None => bare_od,
        Some(cov) => {
            let core_r = (seg.sizing.core_od_mm * 0.5).max(0.6);
            let wall_t = cov.effective_wall_mm().clamp(SHEATH_MIN_WALL_MM, SHEATH_MAX_WALL_MM);
            let sheath_od = 2.0 * (core_r + SHEATH_INNER_CLEARANCE_MM + wall_t);
            bare_od.max(sheath_od)
        }
    }
}

/// Effective outer radius (mm) of an evaluated harness segment (`0.5 * effective_covered_od_mm(seg)`).
pub fn effective_covered_radius_mm(seg: &EvaluatedSegment) -> f64 {
    effective_covered_od_mm(seg) * 0.5
}

/// Maximum allowed `|axis · surface_normal|` for surface-mounted restraints (`0.12` ≈ `6.89°` tilt).
pub const CLIP_AXIS_MAX_SIN_TILT: f64 = 0.12;
/// Multiplicative factor for maximum permitted swept sheath outer radius relative to `effective_covered_radius_mm`.
pub const SHEATH_INFLATION_FACTOR: f64 = 1.45;
/// Additive margin (mm) for maximum permitted swept sheath outer radius relative to `effective_covered_radius_mm`.
pub const SHEATH_INFLATION_MARGIN_MM: f64 = 1.5;

/// Lateral base-footprint half-width (mm) for a surface-mounted restraint of `clip_kind` carrying
/// a bundle/sheath of outer diameter `covered_od_mm` (used for `clip_footprint_overhang` checks).
pub fn clip_footprint_lateral_half_width_mm(clip_kind: ClipKind, covered_od_mm: f64) -> f64 {
    let actual_r = (covered_od_mm * 0.5).clamp(0.75, 22.0);
    match clip_kind {
        ClipKind::Grommet => 0.0,
        ClipKind::PrintedSaddle => actual_r + 3.2,
        ClipKind::FirTree => ((actual_r + 2.0) * 0.75).clamp(3.0, 5.5),
        ClipKind::ZipTieBridge => actual_r + 1.5,
        ClipKind::PClamp => actual_r + 1.5,
    }
}

/// Maximum allowed swept `:sheath_<seg_id>` outer radius (mm) before triggering a hard P0
/// `sheath_inflation_violations` step-cliff error (`effective_covered_radius_mm * 1.45 + 1.5`).
pub fn max_allowed_sheath_radius_mm(seg: &EvaluatedSegment) -> f64 {
    effective_covered_radius_mm(seg) * SHEATH_INFLATION_FACTOR + SHEATH_INFLATION_MARGIN_MM
}

/// Minimum required surface-to-bundle-centerline standoff (mm) for a restraint of `clip_kind`
/// carrying a bundle/sheath of outer diameter `covered_od_mm`.
///
/// - `PrintedSaddle`: requires `covered_od / 2 + 1.0 mm` (integral U-cradle floor beneath the sheath).
/// - `PClamp` / `FirTree` / `ZipTieBridge`: requires `covered_od / 2` (outer sheath clears the deck).
/// - `Grommet`: seated through the panel plane (`0.0`).
pub fn min_clip_standoff_mm(clip_kind: ClipKind, covered_od_mm: f64) -> f64 {
    let r = (covered_od_mm * 0.5).max(0.0);
    match clip_kind {
        ClipKind::Grommet => 0.0,
        ClipKind::PrintedSaddle => r + 1.0,
        ClipKind::PClamp | ClipKind::FirTree | ClipKind::ZipTieBridge => r,
    }
}

/// Physical wire-restraint hardware category for a harness clip.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClipKind {
    /// Flush-bolted cushioned metal P-clamp (e.g. Adel / McMaster 3225T, M4 Ø4.5 mm hole).
    #[default]
    PClamp,
    /// Integral 3D-printed U-cradle / saddle + zip-tie bridge on a printed wall (`0` bolt holes).
    PrintedSaddle,
    /// Push-mount fir-tree cable tie (e.g. HellermannTyton T50RFT6, single Ø6.5 mm hole, `0` bolts).
    FirTree,
    /// Sheet-metal dual-slot zip-tie bridge (`2× 4.5×2.0 mm` laser slots, `0` bolts).
    ZipTieBridge,
    /// Snap-in rubber / EPDM / Heyco passthrough grommet (`ceil(od + 3.0)` bore, edge-protection).
    Grommet,
}

impl ClipKind {
    /// Canonical snake_case identifier used in JSON schemas, DRC reports, and `.sc` files.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::PClamp => "p_clamp",
            Self::PrintedSaddle => "printed_saddle",
            Self::FirTree => "fir_tree",
            Self::ZipTieBridge => "zip_tie_bridge",
            Self::Grommet => "grommet",
        }
    }

    /// Parse a user/JSON string into a [`ClipKind`] (case-insensitive, accepts hyphen or underscore).
    pub fn parse_str(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().replace('-', "_").as_str() {
            "p_clamp" | "pclamp" | "adel" => Some(Self::PClamp),
            "printed_saddle" | "saddle" | "comb" | "printed_comb" => Some(Self::PrintedSaddle),
            "fir_tree" | "firtree" | "push_mount" => Some(Self::FirTree),
            "zip_tie_bridge" | "ziptie_bridge" | "zip_tie" | "tie_bridge" => Some(Self::ZipTieBridge),
            "grommet" | "edge_guard" | "bushing" => Some(Self::Grommet),
            _ => None,
        }
    }

    /// Human-readable hardware category label for BOM & Build Guide tables.
    pub fn display_label(self) -> &'static str {
        match self {
            Self::PClamp => "P-Clamp (M4 Bolted)",
            Self::PrintedSaddle => "Integral Printed Saddle + Zip-Tie",
            Self::FirTree => "Ø6.5 mm Fir-Tree Tie",
            Self::ZipTieBridge => "Dual-Slot Zip-Tie Bridge",
            Self::Grommet => "EPDM Snap-In Grommet",
        }
    }

    /// True when this restraint requires a bolted M4 metal P-clamp fastener.
    pub fn is_bolted(self) -> bool {
        matches!(self, Self::PClamp)
    }

    /// Minimum center-to-center crowding spacing (mm) on the same mounting plane/body.
    pub fn min_crowding_spacing_mm(self, actual_od_mm: f64, p_clamp_spacing_mm: f64) -> f64 {
        match self {
            Self::PClamp => p_clamp_spacing_mm,
            Self::PrintedSaddle => 11.0,
            Self::FirTree => 14.0,
            Self::ZipTieBridge => 12.0,
            Self::Grommet => (actual_od_mm.max(4.0) + 8.0).max(12.0),
        }
    }
}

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
    /// Exact solid-class collision pair bucket (e.g. `"chassis_x_wire"`, `"clip_strap_x_wire"`,
    /// `"port_x_wire"`, `"sheath_x_sheath"`, `"wire_x_wire"`, `"own_clip_bite"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pair_class: Option<String>,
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

/// Verified frame mounting hole / cutout coordinate (1:1 link to sheet metal DXF / frame CAD).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClipMountingHole {
    /// Clip tag.
    pub clip_tag: String,
    /// Exact frame / sheet-metal body name the clamp/restraint anchors onto.
    pub frame_body: String,
    /// Closest point on the frame face directly beneath the bundle centerline (mm).
    pub surface_point_mm: [f64; 3],
    /// Verified fastener/cutout center on the frame face (mm).
    pub hole_xyz_mm: [f64; 3],
    /// Unit outward normal of the frame mounting face.
    pub surface_normal: [f64; 3],
    /// Perpendicular offset from frame face to bundle centerline (mm).
    pub clip_offset_mm: f64,
    /// Recommended laser-cut / drilled clearance hole diameter (mm; `4.5` for M4 P-clamp, `6.5` for fir-tree, `0.0` for dual-slot zip-tie bridge, `ceil(od + 3.0)` for grommet).
    pub hole_diameter_mm: f64,
    /// True when solid frame material backs the required edge-margin ring around the hole/cutout.
    pub edge_margin_ok: bool,
    /// Restraint hardware category (defaults to `PClamp` for backwards compatibility).
    #[serde(default)]
    pub clip_kind: ClipKind,
    /// Optional dual-slot dimensions `[length_mm, width_mm]` for `ZipTieBridge` cutouts (e.g. `[4.5, 2.0]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slot_size_mm: Option<[f64; 2]>,
}

/// Maximum sheet-metal panel thickness (mm) where `4.5 × 2.0 mm` dual laser-cut `ZipTieBridge`
/// slots respect SendCutSend minimum cut-width (`~1:1` slot-width-to-thickness ratio).
pub const ZIP_TIE_BRIDGE_MAX_PLATE_THICKNESS_MM: f64 = 2.05;

/// Minimum center-to-edge margin (mm) for a `Ø6.5 mm` (`r = 3.25 mm`) `FirTree` push-mount hole,
/// guaranteeing `>= 2.25 mm` solid metal wall around the perimeter of the bore.
pub const FIR_TREE_MIN_EDGE_MARGIN_MM: f64 = 5.5;

/// Effective center-to-edge margin (mm) enforced for `ClipKind::FirTree` holes.
pub fn fir_tree_effective_edge_margin_mm(min_edge_margin_mm: f64) -> f64 {
    if min_edge_margin_mm > 0.0 { min_edge_margin_mm.max(FIR_TREE_MIN_EDGE_MARGIN_MM) } else { 0.0 }
}

/// DFM thickness check for `ClipKind::ZipTieBridge` (`4.5 × 2.0 mm` dual laser-cut slots).
/// Returns a [`RestraintAdvisory`] when `plate_thickness_mm > 2.05 mm`.
pub fn check_zip_tie_bridge_thickness(clip_tag: &str, frame_body: &str, segment_id: &str, plate_thickness_mm: f64) -> Option<RestraintAdvisory> {
    if plate_thickness_mm.is_finite() && plate_thickness_mm > ZIP_TIE_BRIDGE_MAX_PLATE_THICKNESS_MM {
        Some(RestraintAdvisory {
            clip_tag: clip_tag.to_string(),
            clip_kind: ClipKind::ZipTieBridge,
            segment_id: segment_id.to_string(),
            reason: "zip_tie_bridge_thick_plate".into(),
            message: format!(
                "zip-tie bridge `{clip_tag}` sits on `{frame_body}` ({plate_thickness_mm:.2} mm thick > 2.05 mm) — 4.5×2.0 mm dual laser-cut slots violate minimum cut-width on > 2.0 mm plates (e.g. 3.43 mm steel / 4.75 mm Al); use `fir_tree` (Ø6.5 mm round hole) instead"
            ),
        })
    } else {
        None
    }
}

/// Non-blocking advisory flagging a restraint kind that may be under-specified for heavy power or dynamic strain relief.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RestraintAdvisory {
    /// Clip tag.
    pub clip_tag: String,
    /// Configured restraint kind.
    pub clip_kind: ClipKind,
    /// Segment ID carrying heavy power or dynamic flex.
    pub segment_id: String,
    /// Advisory reason code (`"heavy_power_light_restraint"`, `"strain_relief_light_restraint"`, or `"zip_tie_bridge_thick_plate"`).
    pub reason: String,
    /// Human-readable engineering advisory.
    pub message: String,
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

/// Hard P0 inter-segment hairpin / back-fold turn at a shared junction node (evaluated on raw
/// segment tangents before `wire_packing.rs` inserts any `CornerFillet` mask).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HairpinJunctionViolation {
    /// Wire identifier (`cable:wire`).
    pub wire_id: String,
    /// Shared junction node ID (`Branch`, `Waypoint`, or `Clip`).
    pub node_id: String,
    /// Incoming segment ID arriving at `node_id`.
    pub from_seg: String,
    /// Outgoing segment ID departing `node_id`.
    pub to_seg: String,
    /// Turn angle in degrees (`0°` = straight through, `180°` = full back-fold hairpin).
    pub turn_angle_deg: f64,
    /// World `[x, y, z]` coordinates of the junction node (mm).
    pub xyz_mm: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Hard P0 unrestrained sharp breakout turn (`> 75°`) at a non-clip `Branch` node lacking a nearby
/// `HarnessClip` (`<= 45 mm`) or connector port (`<= 35 mm`) to capture wire springback.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UnrestrainedBreakoutViolation {
    /// Wire identifier (`cable:wire`).
    pub wire_id: String,
    /// Unrestrained `Branch` node ID.
    pub node_id: String,
    /// Incoming segment ID arriving at `node_id`.
    pub from_seg: String,
    /// Outgoing segment ID departing `node_id`.
    pub to_seg: String,
    /// Turn angle in degrees at the branch junction.
    pub turn_angle_deg: f64,
    /// Distance (mm) along either incident segment to the nearest `HarnessClip`, if any.
    pub nearest_clip_mm: Option<f64>,
    /// World `[x, y, z]` coordinates of the branch node (mm).
    pub xyz_mm: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Non-blocking mechanical retention advisory for port pull-out / whip strain (long run or sharp
/// bend before the first clip) or `60°–75°` unrestrained branch turns.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PortStrainAdvisory {
    /// Representative wire identifier (`cable:wire`).
    pub wire_id: String,
    /// Connector refdes (or branch node ID for `60°–75°` breakout warnings).
    pub port_refdes: String,
    /// Total routed wire length (mm).
    pub wire_length_mm: f64,
    /// Arc length from the port/branch to the first `HarnessClip` along the wire path (mm), if any.
    pub distance_to_first_clip_mm: Option<f64>,
    /// Maximum junction turn angle (deg) encountered before reaching the first clip.
    pub max_turn_deg_before_clip: f64,
    /// Machine-readable reason (`"port_pullout_span"`, `"port_pullout_bent_whip"`, `"port_unclipped_whip"`, or `"unrestrained_breakout_60_75"`).
    pub reason: String,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Hard P0 sheath radius inflation / step-cliff violation when a swept `:sheath_<seg_id>` solid's
/// actual outer radius exceeds `effective_covered_radius_mm(seg) * 1.45 + 1.5 mm` (e.g., when a wide
/// connector pin fan-out inflates an entire trunk sleeve).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheathInflationViolation {
    /// Harness segment ID.
    pub segment_id: String,
    /// Swept sheath body name (`<harness>:sheath_<seg_id>`).
    pub sheath_body: String,
    /// Measured actual swept outer radius (mm).
    pub actual_radius_mm: f64,
    /// Expected nominal covered outer radius from `effective_covered_radius_mm(seg)` (mm).
    pub expected_radius_mm: f64,
    /// Maximum allowed outer radius (`expected_radius_mm * 1.45 + 1.5`, mm).
    pub max_allowed_radius_mm: f64,
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Hard P0 physical overlap between two distinct bare wires (shared-port departure corridor crossover,
/// untwisted intra-segment pin-swap X-crossing, or mid-air bare-wire collision).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WireOverlapViolation {
    /// First wire ID (`cable:wire`).
    pub wire_a: String,
    /// Second wire ID (`cable:wire`).
    pub wire_b: String,
    /// `"shared_port_crossover"`, `"intra_segment_crossover"`, or `"bare_wire_overlap"`.
    pub kind: String,
    /// Minimum center-to-center distance between the two bare wires (mm).
    pub min_center_dist_mm: f64,
    /// Minimum required center-to-center separation (`factor * (r_a + r_b)`, mm).
    pub required_dist_mm: f64,
    /// World `[x, y, z]` coordinate of closest overlap (mm).
    pub xyz_mm: [f64; 3],
    /// Human-readable cause and remedy.
    pub message: String,
}

/// Non-blocking Euler-Bernoulli `3 G` bump-shock deflection / natural-frequency physics advisory
/// for an unsupported static cable span.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VibrationSagAdvisory {
    /// Harness segment ID containing the span.
    pub segment_id: String,
    /// Unsupported span length between adjacent restraints/ports (mm).
    pub span_length_mm: f64,
    /// Mid-span peak deflection under a `3 G` (`29.43 m/s²`) mobile-robot bump shock (mm).
    pub delta_3g_mm: f64,
    /// Estimated fundamental transverse natural frequency `f_n` (Hz).
    pub natural_freq_hz: f64,
    /// Bundle linear mass density `w` (g/m).
    pub linear_mass_g_per_m: f64,
    /// Effective stranded copper + jacket bending stiffness `EI` (N·m²).
    pub bending_stiffness_nm2: f64,
    /// Approximate 3D midpoint `[x, y, z]` of the unsupported span (mm).
    pub midpoint: [f64; 3],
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
    /// Restraint hardware category (controls tool/fastener crowding spacing).
    pub clip_kind: ClipKind,
    /// Routed bundle outer diameter (mm; used for grommet spacing).
    pub bundle_od_mm: f64,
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
    /// Check inter-segment hairpin / back-fold turns (`t_in · t_out < -0.25`, `> 104.5°`) at shared junctions.
    pub check_hairpin_junctions: bool,
    /// Check mechanical retention at sharp `Branch` breakouts (`> 75°` P0 / `60°–75°` advisory) and port pull-out strain.
    pub check_breakout_retention: bool,
    /// Check Euler-Bernoulli `3 G` bump-shock deflection and fundamental natural frequency on static spans.
    pub check_vibration_physics: bool,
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
            check_hairpin_junctions: true,
            check_breakout_retention: true,
            check_vibration_physics: true,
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
    /// Verified frame mounting holes / cutouts (1:1 link to sheet metal DXF / frame CAD).
    #[serde(default)]
    pub mounting_holes: Vec<ClipMountingHole>,
    /// Non-blocking advisories for light restraints (`FirTree` / `ZipTieBridge`) on heavy power (`<= 10 AWG`) or dynamic strain relief.
    #[serde(default)]
    pub restraint_advisories: Vec<RestraintAdvisory>,
    /// Hard P0 inter-segment hairpin / back-fold turns (`> 104.5°`, `t_in · t_out < -0.25`) at shared nodes.
    #[serde(default)]
    pub hairpin_junction_violations: Vec<HairpinJunctionViolation>,
    /// Hard P0 unrestrained sharp breakout turns (`> 75°`) at non-clip `Branch` nodes without a nearby clip (`<= 45 mm`) or port (`<= 35 mm`).
    #[serde(default)]
    pub unrestrained_breakout_violations: Vec<UnrestrainedBreakoutViolation>,
    /// Hard P0 swept sheath radius inflation / step-cliff violations.
    #[serde(default)]
    pub sheath_inflation_violations: Vec<SheathInflationViolation>,
    /// Hard P0 bare wire-to-wire physical overlaps (shared-port crossovers & untwisted pin-swap X-crossings).
    #[serde(default)]
    pub wire_overlap_violations: Vec<WireOverlapViolation>,
    /// Non-blocking port pull-out / whip strain advisories (and `60°–75°` unrestrained branch advisories).
    #[serde(default)]
    pub port_strain_advisories: Vec<PortStrainAdvisory>,
    /// Non-blocking Euler-Bernoulli `3 G` bump-shock sag (`> 6.0 mm`) or low natural-frequency (`< 15.0 Hz`) advisories.
    #[serde(default)]
    pub vibration_sag_advisories: Vec<VibrationSagAdvisory>,
    /// Worst-case mid-span deflection under a `3 G` mobile-robot bump shock across static spans (mm).
    #[serde(default)]
    pub max_bump_sag_3g_mm: f64,
    /// Lowest fundamental transverse natural frequency across static unsupported spans (Hz).
    #[serde(default)]
    pub min_natural_freq_hz: Option<f64>,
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
            && self.clip_crowding_violations.is_empty()
            && self.hairpin_junction_violations.is_empty()
            && self.unrestrained_breakout_violations.is_empty()
            && self.sheath_inflation_violations.is_empty()
            && self.wire_overlap_violations.is_empty();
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
        self.hairpin_junction_violations.extend(other.hairpin_junction_violations);
        self.unrestrained_breakout_violations.extend(other.unrestrained_breakout_violations);
        self.sheath_inflation_violations.extend(other.sheath_inflation_violations);
        self.wire_overlap_violations.extend(other.wire_overlap_violations);
        self.port_strain_advisories.extend(other.port_strain_advisories);
        self.vibration_sag_advisories.extend(other.vibration_sag_advisories);
        if other.max_bump_sag_3g_mm.is_finite() && other.max_bump_sag_3g_mm > self.max_bump_sag_3g_mm {
            self.max_bump_sag_3g_mm = other.max_bump_sag_3g_mm;
        }
        if let Some(f) = other.min_natural_freq_hz
            && f.is_finite()
        {
            self.min_natural_freq_hz = Some(self.min_natural_freq_hz.map_or(f, |cur| cur.min(f)));
        }
        for hole in other.mounting_holes {
            if !self.mounting_holes.iter().any(|h| h.clip_tag == hole.clip_tag) {
                self.mounting_holes.push(hole);
            }
        }
        for adv in other.restraint_advisories {
            if !self.restraint_advisories.iter().any(|a| a.clip_tag == adv.clip_tag && a.segment_id == adv.segment_id && a.reason == adv.reason) {
                self.restraint_advisories.push(adv);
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

    // 2. Clip aperture fill check (combine cross-sectional areas when multiple segments share a clip,
    //    using `effective_covered_od_mm` so sheathing/sleeving OD is never underestimated).
    if opts.check_clip_fill {
        let mut clip_usage: BTreeMap<String, (f64, Vec<String>, f64)> = BTreeMap::new();
        for seg in segments {
            let d = effective_covered_od_mm(seg);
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

    // 10 & 11. Inter-segment hairpin / back-fold P0 check + mechanical breakout retention & port pull-out strain check.
    if opts.check_hairpin_junctions || opts.check_breakout_retention {
        let (hairpins, unrestrained, port_strain) = check_hairpin_and_breakout_retention(
            segments,
            nodes,
            &port_nodes,
            &routed_wires,
            netlist,
            opts.check_hairpin_junctions,
            opts.check_breakout_retention,
        );
        report.hairpin_junction_violations.extend(hairpins);
        report.unrestrained_breakout_violations.extend(unrestrained);
        report.port_strain_advisories.extend(port_strain);
    }

    // 12. Euler-Bernoulli 3 G bump-shock deflection & natural-frequency physics check on static spans.
    if opts.check_vibration_physics {
        let (vib_advisories, max_sag_3g, min_fn_hz) = check_vibration_sag_3g(segments, &per_segment_wires);
        report.vibration_sag_advisories.extend(vib_advisories);
        report.max_bump_sag_3g_mm = max_sag_3g;
        report.min_natural_freq_hz = min_fn_hz;
    }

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

/// Check that placed clips maintain realistic tool / fastener / cutout spacing according to [`ClipKind`]:
/// - `PClamp`: `min_spacing_mm` (default `26 mm` M4 socket-wrench clearance)
/// - `PrintedSaddle`: `11 mm`
/// - `FirTree`: `14 mm`
/// - `ZipTieBridge`: `12 mm`
/// - `Grommet`: `actual_od + 8 mm`
///
/// Across perpendicular faces, spacing relaxes to `70%` (floored at `16 mm` when either clip is a bolted `PClamp`, else `10 mm`).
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
            let pair_base = a
                .clip_kind
                .min_crowding_spacing_mm(a.bundle_od_mm, min_spacing_mm)
                .max(b.clip_kind.min_crowding_spacing_mm(b.bundle_od_mm, min_spacing_mm));
            let cross_floor = if a.clip_kind.is_bolted() || b.clip_kind.is_bolted() { 16.0 } else { 10.0 };
            let req = if same_body || coplanar { pair_base } else { (pair_base * 0.70).max(cross_floor) };
            if d < req - 1e-6 {
                let mid = (a.origin + b.origin) * 0.5;
                let kind_label = if a.clip_kind == ClipKind::PClamp && b.clip_kind == ClipKind::PClamp {
                    "P-clamps".to_string()
                } else {
                    format!("restraints ({} / {})", a.clip_kind.as_str(), b.clip_kind.as_str())
                };
                violations.push(ClipCrowdingViolation {
                    clip_a: a.tag.clone(),
                    clip_b: b.tag.clone(),
                    distance_mm: d,
                    min_spacing_mm: req,
                    point: [mid.x, mid.y, mid.z],
                    message: format!(
                        "{kind_label} `{}` and `{}` are crowded ({:.1} mm center-to-center < {:.0} mm tool/fastener clearance) near [{:.1}, {:.1}, {:.1}] — merge into one shared multi-wire clamp or space >= {:.0} mm apart",
                        a.tag, b.tag, d, req, mid.x, mid.y, mid.z, req
                    ),
                });
            }
        }
    }
    violations
}

/// Non-blocking suitability check: warns when a light tool-free sheet-metal restraint
/// (`FirTree` or `ZipTieBridge`) is used on heavy-gauge power (`<= 10 AWG`) or dynamic strain relief
/// instead of a bolted `PClamp` or bolted-frame `PrintedSaddle`.
pub fn check_restraint_suitability(
    segments: &[EvaluatedSegment],
    routed_wires: &[RoutedWire],
    clip_kinds: &BTreeMap<String, ClipKind>,
) -> Vec<RestraintAdvisory> {
    let mut advisories = Vec::new();
    for seg in segments {
        let seg_wires: Vec<RoutedWire> = routed_wires.iter().filter(|rw| rw.segment_ids.contains(&seg.id)).cloned().collect();
        let min_awg = segment_min_awg(&seg_wires);
        let is_heavy_power = min_awg.is_some_and(|awg| awg <= 10);
        for cs in &seg.clip_stations {
            let kind = clip_kinds.get(&cs.tag).copied().unwrap_or(ClipKind::PClamp);
            if !matches!(kind, ClipKind::FirTree | ClipKind::ZipTieBridge) {
                continue;
            }
            if is_heavy_power {
                advisories.push(RestraintAdvisory {
                    clip_tag: cs.tag.clone(),
                    clip_kind: kind,
                    segment_id: seg.id.clone(),
                    reason: "heavy_power_light_restraint".into(),
                    message: format!(
                        "clip `{}` uses `{}` on heavy-power segment `{}` (<= 10 AWG) — prefer a bolted `p_clamp` (or chassis-bolted `printed_saddle` + 50 lb tie) for mechanical & thermal robustness",
                        cs.tag,
                        kind.as_str(),
                        seg.id
                    ),
                });
            } else if cs.is_strain_relief && seg.is_dynamic {
                advisories.push(RestraintAdvisory {
                    clip_tag: cs.tag.clone(),
                    clip_kind: kind,
                    segment_id: seg.id.clone(),
                    reason: "strain_relief_light_restraint".into(),
                    message: format!(
                        "clip `{}` uses `{}` as dynamic strain relief on moving segment `{}` — prefer a bolted `p_clamp` or bolted `printed_saddle`",
                        cs.tag,
                        kind.as_str(),
                        seg.id
                    ),
                });
            }
        }
    }
    advisories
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

/// Hairpin dot-product threshold (`t_in · t_out < -0.25` ⇔ turn angle `> 104.48°`).
pub const HAIRPIN_MIN_DOT: f64 = -0.25;
/// Maximum distance (mm) from a sharp `Branch` breakout to a capturing `HarnessClip`.
pub const BREAKOUT_CLIP_CAPTURE_MM: f64 = 45.0;
/// Maximum distance (mm) from a sharp `Branch` breakout to a port that exempts breakout clipping.
pub const BREAKOUT_PORT_EXEMPT_MM: f64 = 35.0;
/// Hard P0 turn-angle threshold (deg) for an unrestrained `Branch` breakout (`> 75°`).
pub const BREAKOUT_P0_TURN_DEG: f64 = 75.0;
/// Advisory turn-angle threshold (deg) for an unrestrained `Branch` breakout (`> 60°`).
pub const BREAKOUT_ADVISORY_TURN_DEG: f64 = 60.0;
/// Minimum total wire length (mm) before port pull-out strain advisories apply.
pub const PORT_STRAIN_MIN_WIRE_MM: f64 = 120.0;
/// Maximum distance (mm) from a port to the first clip along a straight/gentle run.
pub const PORT_STRAIN_MAX_STRAIGHT_CLIP_MM: f64 = 120.0;
/// Maximum distance (mm) from a port to the first clip if the wire turns `> 60°` first.
pub const PORT_STRAIN_MAX_BENT_CLIP_MM: f64 = 80.0;

/// Peak bump shock load factor (G) used for Euler-Bernoulli mobile-robot vibration sag.
pub const BUMP_SHOCK_G: f64 = 3.0;
/// Standard gravitational acceleration (`m/s²`).
pub const STANDARD_GRAVITY_MPS2: f64 = 9.81;
/// Conservative effective flexural modulus for stranded copper conductors (`2.0 GPa` in Pa).
pub const STRANDED_COPPER_E_PA: f64 = 2.0e9;
/// Typical flexural modulus for PTFE/PVC/XLPE/TXL/Cat6A/Coax wire jackets (`0.15 GPa` in Pa).
pub const STANDARD_JACKET_E_PA: f64 = 0.15e9;
/// Flexural modulus for soft silicone rubber wire jackets (`20 MPa` in Pa).
pub const SILICONE_JACKET_E_PA: f64 = 0.02e9;
/// Mid-span `3 G` bump deflection advisory threshold (mm).
pub const VIBRATION_MAX_SAG_3G_MM: f64 = 6.0;
/// Fundamental transverse natural-frequency advisory floor (Hz).
pub const VIBRATION_MIN_NATURAL_FREQ_HZ: f64 = 15.0;

#[derive(Clone, Copy)]
struct TraversedStep<'a> {
    seg: &'a EvaluatedSegment,
    forward: bool,
    enter_node: &'a str,
    exit_node: &'a str,
    t_enter: Option<Vec3>,
    t_exit: Option<Vec3>,
}

fn nearest_clip_from_endpoint(seg: &EvaluatedSegment, from_start: bool, nodes: &BTreeMap<String, ResolvedNode>) -> Option<f64> {
    let mut best: Option<f64> = None;
    for cs in &seg.clip_stations {
        if cs.arc_length_mm.is_finite() && cs.arc_length_mm >= -1e-6 && cs.arc_length_mm <= seg.arc_length_mm + 1e-6 {
            let d = if from_start { cs.arc_length_mm.max(0.0) } else { (seg.arc_length_mm - cs.arc_length_mm).max(0.0) };
            best = Some(best.map_or(d, |cur| cur.min(d)));
        }
    }
    let far_nid = if from_start { &seg.to_node } else { &seg.from_node };
    if nodes.get(far_nid).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Clip { .. })) {
        let d = seg.arc_length_mm.max(0.0);
        best = Some(best.map_or(d, |cur| cur.min(d)));
    }
    best
}

fn nearest_port_from_endpoint(seg: &EvaluatedSegment, from_start: bool, nodes: &BTreeMap<String, ResolvedNode>) -> Option<f64> {
    let far_nid = if from_start { &seg.to_node } else { &seg.from_node };
    if nodes.get(far_nid).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Port { .. })) {
        Some(seg.arc_length_mm.max(0.0))
    } else {
        None
    }
}

fn is_unlatched_connector(netlist: &HarnessNetlist, refdes: &str) -> bool {
    let Some(conn) = netlist.connectors.get(refdes) else { return false };
    let low = conn.meta.connector_type.to_ascii_lowercase();
    low.contains("dupont")
        || low.contains("2.54")
        || low.contains("pin_header")
        || low.contains("pin header")
        || low.contains("jst-ph")
        || low.contains("jst_ph")
        || low.contains("header")
}

fn measure_port_to_first_clip(steps: &[TraversedStep<'_>], nodes: &BTreeMap<String, ResolvedNode>) -> (Option<f64>, f64) {
    let mut acc_mm = 0.0_f64;
    let mut max_turn_deg = 0.0_f64;
    let mut prev_exit_t: Option<Vec3> = None;

    for step in steps {
        if let (Some(t_in), Some(t_out)) = (prev_exit_t, step.t_enter) {
            let turn = t_in.dot(t_out).clamp(-1.0, 1.0).acos().to_degrees();
            if turn > max_turn_deg {
                max_turn_deg = turn;
            }
        }
        // Check interior clips along this segment measured from `step.enter_node`.
        let mut best_local: Option<f64> = None;
        for cs in &step.seg.clip_stations {
            if cs.arc_length_mm.is_finite() && cs.arc_length_mm >= -1e-6 && cs.arc_length_mm <= step.seg.arc_length_mm + 1e-6 {
                let d = if step.forward { cs.arc_length_mm.max(0.0) } else { (step.seg.arc_length_mm - cs.arc_length_mm).max(0.0) };
                best_local = Some(best_local.map_or(d, |cur| cur.min(d)));
            }
        }
        if let Some(d_local) = best_local {
            return (Some(acc_mm + d_local), max_turn_deg);
        }
        acc_mm += step.seg.arc_length_mm.max(0.0);
        if nodes.get(step.exit_node).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Clip { .. })) {
            return (Some(acc_mm), max_turn_deg);
        }
        prev_exit_t = step.t_exit;
    }

    (None, max_turn_deg)
}

/// Evaluate inter-segment hairpin / back-fold turns (hard P0), unrestrained `Branch` breakouts
/// (`> 75°` hard P0, `60°–75°` advisory), and port pull-out / whip strain advisories.
pub fn check_hairpin_and_breakout_retention(
    segments: &[EvaluatedSegment],
    nodes: &BTreeMap<String, ResolvedNode>,
    port_nodes: &BTreeMap<String, String>,
    routed_wires: &[RoutedWire],
    netlist: &HarnessNetlist,
    check_hairpins: bool,
    check_breakout_retention: bool,
) -> (Vec<HairpinJunctionViolation>, Vec<UnrestrainedBreakoutViolation>, Vec<PortStrainAdvisory>) {
    let seg_map: BTreeMap<&str, &EvaluatedSegment> = segments.iter().map(|s| (s.id.as_str(), s)).collect();
    let mut hairpins: Vec<HairpinJunctionViolation> = Vec::new();
    let mut unrestrained: Vec<UnrestrainedBreakoutViolation> = Vec::new();
    let mut port_strain: Vec<PortStrainAdvisory> = Vec::new();

    let mut seen_hairpins: BTreeSet<(String, String, String, String)> = BTreeSet::new();
    let mut seen_breakouts: BTreeSet<(String, String, String, String)> = BTreeSet::new();
    let mut seen_advisories: BTreeSet<(String, String, String)> = BTreeSet::new();

    for rw in routed_wires {
        if rw.segment_ids.is_empty() {
            continue;
        }
        let Some(start_nid) = port_nodes.get(&rw.connection.from_refdes) else { continue };
        let wire_id = format!("{}:{}", rw.connection.cable_id, rw.connection.wire_index);

        // Build ordered traversed steps respecting forward vs. reverse segment direction.
        let mut steps: Vec<TraversedStep<'_>> = Vec::with_capacity(rw.segment_ids.len());
        let mut curr = start_nid.as_str();
        let mut valid_chain = true;
        for sid in &rw.segment_ids {
            let Some(&seg) = seg_map.get(sid.as_str()) else {
                valid_chain = false;
                break;
            };
            if seg.from_node == curr {
                steps.push(TraversedStep {
                    seg,
                    forward: true,
                    enter_node: seg.from_node.as_str(),
                    exit_node: seg.to_node.as_str(),
                    t_enter: seg.start_tangent.normalized(),
                    t_exit: seg.end_tangent.normalized(),
                });
                curr = seg.to_node.as_str();
            } else if seg.to_node == curr {
                steps.push(TraversedStep {
                    seg,
                    forward: false,
                    enter_node: seg.to_node.as_str(),
                    exit_node: seg.from_node.as_str(),
                    t_enter: (seg.end_tangent * -1.0).normalized(),
                    t_exit: (seg.start_tangent * -1.0).normalized(),
                });
                curr = seg.from_node.as_str();
            } else {
                valid_chain = false;
                break;
            }
        }
        if !valid_chain || steps.is_empty() {
            continue;
        }

        // Check every consecutive segment pair `(step_a, step_b)` across its shared junction node.
        for pair in steps.windows(2) {
            let step_a = pair[0];
            let step_b = pair[1];
            let shared_nid = step_a.exit_node;
            let (Some(t_in), Some(t_out)) = (step_a.t_exit, step_b.t_enter) else { continue };
            let dot = t_in.dot(t_out).clamp(-1.0, 1.0);
            let turn_angle_deg = dot.acos().to_degrees();
            let xyz_mm = nodes.get(shared_nid).map_or([0.0; 3], |n| [n.position.x, n.position.y, n.position.z]);

            // 1. Hard P0 inter-segment hairpin / back-fold check (`t_in · t_out < -0.25`, > 104.5°).
            if check_hairpins && dot < HAIRPIN_MIN_DOT {
                let key = (wire_id.clone(), shared_nid.to_string(), step_a.seg.id.clone(), step_b.seg.id.clone());
                if seen_hairpins.insert(key) {
                    hairpins.push(HairpinJunctionViolation {
                        wire_id: wire_id.clone(),
                        node_id: shared_nid.to_string(),
                        from_seg: step_a.seg.id.clone(),
                        to_seg: step_b.seg.id.clone(),
                        turn_angle_deg,
                        xyz_mm,
                        message: format!(
                            "wire `{wire_id}` makes a {:.1}° hairpin back-fold at node `{shared_nid}` (`{}` -> `{}`; t_in·t_out={dot:.3} < {HAIRPIN_MIN_DOT:.2}) — break out upstream or reverse the branch tangent so the wire sweeps smoothly instead of doubling back",
                            turn_angle_deg, step_a.seg.id, step_b.seg.id
                        ),
                    });
                }
            }

            // 2a. Breakout springback capture at non-clip `Branch` nodes.
            if check_breakout_retention
                && turn_angle_deg > BREAKOUT_ADVISORY_TURN_DEG
                && nodes.get(shared_nid).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Branch { .. }))
            {
                let clip_a = nearest_clip_from_endpoint(step_a.seg, !step_a.forward, nodes);
                let clip_b = nearest_clip_from_endpoint(step_b.seg, step_b.forward, nodes);
                let nearest_clip_mm = match (clip_a, clip_b) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                };
                let port_a = nearest_port_from_endpoint(step_a.seg, !step_a.forward, nodes);
                let port_b = nearest_port_from_endpoint(step_b.seg, step_b.forward, nodes);
                let nearest_port_mm = match (port_a, port_b) {
                    (Some(a), Some(b)) => Some(a.min(b)),
                    (a, b) => a.or(b),
                };

                let has_clip = nearest_clip_mm.is_some_and(|d| d <= BREAKOUT_CLIP_CAPTURE_MM + 1e-6);
                let has_port = nearest_port_mm.is_some_and(|d| d <= BREAKOUT_PORT_EXEMPT_MM + 1e-6);
                if !has_clip && !has_port {
                    if turn_angle_deg > BREAKOUT_P0_TURN_DEG {
                        let key = (wire_id.clone(), shared_nid.to_string(), step_a.seg.id.clone(), step_b.seg.id.clone());
                        if seen_breakouts.insert(key) {
                            let clip_desc = nearest_clip_mm
                                .map_or_else(|| "no clip on either incident segment".to_string(), |d| format!("nearest clip is {d:.1} mm away"));
                            unrestrained.push(UnrestrainedBreakoutViolation {
                                wire_id: wire_id.clone(),
                                node_id: shared_nid.to_string(),
                                from_seg: step_a.seg.id.clone(),
                                to_seg: step_b.seg.id.clone(),
                                turn_angle_deg,
                                nearest_clip_mm,
                                xyz_mm,
                                message: format!(
                                    "wire `{wire_id}` turns {:.1}° at unrestrained branch `{shared_nid}` (`{}` -> `{}`) with {clip_desc} (requires a clip within {BREAKOUT_CLIP_CAPTURE_MM:.0} mm or port within {BREAKOUT_PORT_EXEMPT_MM:.0} mm to capture wire springback)",
                                    turn_angle_deg, step_a.seg.id, step_b.seg.id
                                ),
                            });
                        }
                    } else {
                        let reason = "unrestrained_breakout_60_75".to_string();
                        if seen_advisories.insert((rw.connection.cable_id.clone(), shared_nid.to_string(), reason.clone())) {
                            let total_len: f64 = steps.iter().map(|s| s.seg.arc_length_mm.max(0.0)).sum();
                            let clip_desc = nearest_clip_mm
                                .map_or_else(|| "none on incident segments".to_string(), |d| format!("{d:.1} mm"));
                            port_strain.push(PortStrainAdvisory {
                                wire_id: wire_id.clone(),
                                port_refdes: shared_nid.to_string(),
                                wire_length_mm: total_len,
                                distance_to_first_clip_mm: nearest_clip_mm,
                                max_turn_deg_before_clip: turn_angle_deg,
                                reason,
                                message: format!(
                                    "branch `{shared_nid}` turns `{wire_id}` by {:.1}° (`60°–75°`) with nearest clip at {clip_desc} — consider adding a retention clip within {BREAKOUT_CLIP_CAPTURE_MM:.0} mm",
                                    turn_angle_deg
                                ),
                            });
                        }
                    }
                }
            }
        }

        // 2b. Port pull-out / whip strain check for wires longer than 120 mm.
        if check_breakout_retention {
            let total_len_mm: f64 = steps.iter().map(|s| s.seg.arc_length_mm.max(0.0)).sum();
            if total_len_mm > PORT_STRAIN_MIN_WIRE_MM + 1e-6 {
                let rev_steps: Vec<TraversedStep<'_>> = steps
                    .iter()
                    .rev()
                    .map(|st| TraversedStep {
                        seg: st.seg,
                        forward: !st.forward,
                        enter_node: st.exit_node,
                        exit_node: st.enter_node,
                        t_enter: st.t_exit.map(|v| v * -1.0),
                        t_exit: st.t_enter.map(|v| v * -1.0),
                    })
                    .collect();

                let endpoints = [
                    (rw.connection.from_refdes.as_str(), steps.as_slice()),
                    (rw.connection.to_refdes.as_str(), rev_steps.as_slice()),
                ];
                for (port_refdes, walk) in endpoints {
                    let (dist_opt, max_turn_deg) = measure_port_to_first_clip(walk, nodes);
                    let eff_dist = dist_opt.unwrap_or(total_len_mm);
                    let exceeds_straight = eff_dist > PORT_STRAIN_MAX_STRAIGHT_CLIP_MM + 1e-6;
                    let exceeds_bent = max_turn_deg > BREAKOUT_ADVISORY_TURN_DEG && eff_dist > PORT_STRAIN_MAX_BENT_CLIP_MM + 1e-6;
                    if exceeds_straight || exceeds_bent {
                        let reason = if dist_opt.is_none() {
                            "port_unclipped_whip"
                        } else if exceeds_bent && !exceeds_straight {
                            "port_pullout_bent_whip"
                        } else {
                            "port_pullout_span"
                        };
                        if seen_advisories.insert((rw.connection.cable_id.clone(), port_refdes.to_string(), reason.to_string())) {
                            let header_warn = if is_unlatched_connector(netlist, port_refdes) {
                                " (unlatched header is especially vulnerable to bump/vibration walk-out)"
                            } else {
                                ""
                            };
                            let dist_desc = dist_opt.map_or_else(
                                || format!("no clip anywhere along its {total_len_mm:.1} mm run"),
                                |d| format!("first clip is {d:.1} mm away"),
                            );
                            let limit_desc = if exceeds_bent && !exceeds_straight {
                                format!(
                                    "exceeds {PORT_STRAIN_MAX_BENT_CLIP_MM:.0} mm limit after a {max_turn_deg:.1}° bend"
                                )
                            } else {
                                format!("exceeds {PORT_STRAIN_MAX_STRAIGHT_CLIP_MM:.0} mm port strain-relief target")
                            };
                            port_strain.push(PortStrainAdvisory {
                                wire_id: wire_id.clone(),
                                port_refdes: port_refdes.to_string(),
                                wire_length_mm: total_len_mm,
                                distance_to_first_clip_mm: dist_opt,
                                max_turn_deg_before_clip: max_turn_deg,
                                reason: reason.to_string(),
                                message: format!(
                                    "port `{port_refdes}` on wire `{wire_id}` has {dist_desc} ({limit_desc}){header_warn} — add a strain-relief restraint closer to the connector"
                                ),
                            });
                        }
                    }
                }
            }
        }
    }

    (hairpins, unrestrained, port_strain)
}

/// Compute effective linear mass density (`g/m`) for an evaluated segment.
pub fn segment_linear_mass_g_per_m(seg: &EvaluatedSegment, seg_wires: &[RoutedWire]) -> f64 {
    if seg.sizing.total_mass_g_per_m.is_finite() && seg.sizing.total_mass_g_per_m > 0.0 {
        return seg.sizing.total_mass_g_per_m;
    }
    if !seg_wires.is_empty() {
        let m: f64 = seg_wires.iter().map(|rw| wire_mass_g_per_m(rw.gauge, rw.insulation, rw.od_override_mm)).sum();
        if m.is_finite() && m > 0.0 {
            return m;
        }
    }
    let od = seg.sizing.bundle_od_mm.max(1.0);
    // Equivalent composite wire density ~2.0 g/cm³ => (pi/4) * od_mm^2 * 2.0 g/m.
    (std::f64::consts::FRAC_PI_4 * od * od * 2.0).max(0.5)
}

/// Compute effective Euler-Bernoulli flexural rigidity `EI` (`N·m²`) for a stranded wire bundle
/// plus any protective sleeve covering.
pub fn segment_bending_stiffness_nm2(seg: &EvaluatedSegment, seg_wires: &[RoutedWire]) -> f64 {
    let pi = std::f64::consts::PI;
    let mut ei_nm2 = 0.0_f64;

    if !seg_wires.is_empty() {
        for rw in seg_wires {
            let area_mm2 = rw.gauge.area_mm2().max(0.01);
            let d_cu_mm = (4.0 * area_mm2 / pi).sqrt();
            let d_od_mm = rw
                .od_override_mm
                .filter(|d| d.is_finite() && *d > 0.0)
                .unwrap_or_else(|| jacket_od_mm(rw.gauge, rw.insulation))
                .max(d_cu_mm + 0.1);
            let d_cu_m = d_cu_mm * 1e-3;
            let d_od_m = d_od_mm * 1e-3;
            let i_cu = (pi / 64.0) * d_cu_m.powi(4);
            let i_jk = (pi / 64.0) * (d_od_m.powi(4) - d_cu_m.powi(4)).max(0.0);
            let e_jk = match rw.insulation {
                InsulationType::Silicone => SILICONE_JACKET_E_PA,
                _ => STANDARD_JACKET_E_PA,
            };
            ei_nm2 += STRANDED_COPPER_E_PA * i_cu + e_jk * i_jk;
        }
    } else {
        // Fallback for synthetic segments without assigned netlist wires: equivalent single conductor.
        let d_od_mm = seg.sizing.bundle_od_mm.max(1.0);
        let d_cu_mm = 0.55 * d_od_mm;
        let d_cu_m = d_cu_mm * 1e-3;
        let d_od_m = d_od_mm * 1e-3;
        let i_cu = (pi / 64.0) * d_cu_m.powi(4);
        let i_jk = (pi / 64.0) * (d_od_m.powi(4) - d_cu_m.powi(4)).max(0.0);
        ei_nm2 += STRANDED_COPPER_E_PA * i_cu + STANDARD_JACKET_E_PA * i_jk;
    }

    if let Some(cov) = &seg.covering {
        let wall_mm = cov.wall_mm.unwrap_or_else(|| cov.kind.default_wall_mm()).max(0.0);
        if wall_mm > 0.0 {
            let d_in_m = seg.sizing.bundle_od_mm.max(1.0) * 1e-3;
            let d_out_m = (seg.sizing.bundle_od_mm.max(1.0) + 2.0 * wall_mm) * 1e-3;
            let i_cov = (pi / 64.0) * (d_out_m.powi(4) - d_in_m.powi(4)).max(0.0);
            let e_cov = match cov.kind {
                CoveringKind::CorrugatedLoom => 80.0e6,
                CoveringKind::Heatshrink => 120.0e6,
                CoveringKind::PvcSleeve => 50.0e6,
                CoveringKind::PetBraid | CoveringKind::Tape | CoveringKind::Custom => 15.0e6,
            };
            ei_nm2 += e_cov * i_cov;
        }
    }

    ei_nm2.max(1e-9)
}

/// Evaluate Euler-Bernoulli `3 G` bump-shock mid-span deflection and fundamental transverse
/// natural frequency across every static unsupported cable span (`>= 15 mm`).
///
/// Formulas (all SI: `L` in m, `w` in kg/m, `EI` in N·m²):
/// - `delta_3g_mm = (5 * (3 * 9.81 * w) * L^4) / (384 * EI) * 1000`
/// - `f_n_hz = (pi / (2 * L^2)) * sqrt(EI / w)`
pub fn check_vibration_sag_3g(
    segments: &[EvaluatedSegment],
    per_segment_wires: &BTreeMap<String, Vec<RoutedWire>>,
) -> (Vec<VibrationSagAdvisory>, f64, Option<f64>) {
    let mut advisories: Vec<VibrationSagAdvisory> = Vec::new();
    let mut max_sag_3g_mm = 0.0_f64;
    let mut min_fn_hz: Option<f64> = None;

    for seg in segments {
        if seg.is_dynamic || !(seg.arc_length_mm.is_finite() && seg.arc_length_mm > 0.0) {
            continue;
        }
        let seg_wires = per_segment_wires.get(&seg.id).map(Vec::as_slice).unwrap_or(&[]);
        let w_g_per_m = segment_linear_mass_g_per_m(seg, seg_wires);
        let w_kg_per_m = (w_g_per_m * 1e-3).max(1e-4);
        let ei_nm2 = segment_bending_stiffness_nm2(seg, seg_wires);

        let mut stations = Vec::with_capacity(seg.clip_stations.len() + 2);
        stations.push(0.0_f64);
        for cs in &seg.clip_stations {
            if cs.arc_length_mm.is_finite() && cs.arc_length_mm > 0.0 && cs.arc_length_mm < seg.arc_length_mm {
                stations.push(cs.arc_length_mm);
            }
        }
        stations.push(seg.arc_length_mm);
        stations.sort_by(|a, b| a.total_cmp(b));

        for win in stations.windows(2) {
            let span_mm = win[1] - win[0];
            if !(span_mm.is_finite() && span_mm >= 15.0) {
                continue;
            }
            let l_m = span_mm * 1e-3;
            let q_3g_n_per_m = BUMP_SHOCK_G * STANDARD_GRAVITY_MPS2 * w_kg_per_m;
            let delta_3g_mm = (5.0 * q_3g_n_per_m * l_m.powi(4)) / (384.0 * ei_nm2) * 1000.0;
            let f_n_hz = (std::f64::consts::PI / (2.0 * l_m * l_m)) * (ei_nm2 / w_kg_per_m).sqrt();
            if !(delta_3g_mm.is_finite() && f_n_hz.is_finite()) {
                continue;
            }

            if delta_3g_mm > max_sag_3g_mm {
                max_sag_3g_mm = delta_3g_mm;
            }
            min_fn_hz = Some(min_fn_hz.map_or(f_n_hz, |cur| cur.min(f_n_hz)));

            if delta_3g_mm > VIBRATION_MAX_SAG_3G_MM || f_n_hz < VIBRATION_MIN_NATURAL_FREQ_HZ {
                let frac = ((win[0] + win[1]) * 0.5 / seg.arc_length_mm.max(1e-6)).clamp(0.0, 1.0);
                let mid = sample_segment_midpoint(seg, frac);
                advisories.push(VibrationSagAdvisory {
                    segment_id: seg.id.clone(),
                    span_length_mm: span_mm,
                    delta_3g_mm,
                    natural_freq_hz: f_n_hz,
                    linear_mass_g_per_m: w_g_per_m,
                    bending_stiffness_nm2: ei_nm2,
                    midpoint: [mid.x, mid.y, mid.z],
                    message: format!(
                        "segment `{}` unsupported {:.1} mm span deflects {:.2} mm under 3 G bump shock (limit <= {VIBRATION_MAX_SAG_3G_MM:.1} mm) with natural frequency f_n={:.1} Hz (target >= {VIBRATION_MIN_NATURAL_FREQ_HZ:.0} Hz) near [{:.1}, {:.1}, {:.1}] — add an intermediate clip or sleeve to stiffen the span",
                        seg.id, span_mm, delta_3g_mm, f_n_hz, mid.x, mid.y, mid.z
                    ),
                });
            }
        }
    }

    (advisories, max_sag_3g_mm, min_fn_hz)
}

/// Sample an `EvaluatedWire`'s exact 3D centerline at uniform approximate `step_mm` spacing.
/// Returns `(world_point, cumulative_arc_s_mm)`.
fn sample_wire_polyline(wire: &EvaluatedWire, step_mm: f64) -> Vec<(Vec3, f64)> {
    let step = step_mm.clamp(1.5, 20.0);
    let mut out: Vec<(Vec3, f64)> = Vec::new();
    let mut acc_s = 0.0_f64;
    for piece in &wire.pieces {
        match piece {
            crate::spline_graph::CenterlinePiece::Line { a, b } => {
                let pa = Vec3::new(a[0], a[1], a[2]);
                let pb = Vec3::new(b[0], b[1], b[2]);
                let len = pa.distance(pb);
                if len < 1e-6 {
                    continue;
                }
                let n = ((len / step).ceil() as usize).clamp(1, 64);
                let start_k = usize::from(!out.is_empty());
                for k in start_k..=n {
                    let t = (k as f64) / (n as f64);
                    let pt = pa + (pb - pa) * t;
                    out.push((pt, acc_s + len * t));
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
                    let (p, _, _) = crate::bend_check::eval_cubic(&pts, t);
                    if k > 0 {
                        acc_s += prev_p.distance(p);
                    }
                    prev_p = p;
                    out.push((p, acc_s));
                }
            }
        }
    }
    out
}

/// Hard P0 bare wire-to-wire physical overlap check on solved individual wire polylines.
///
/// Checks every pair of distinct bare wires `(w_a, w_b)` at points strictly beyond
/// `stub_length + 6.0 mm` from any shared connector port:
/// - **Case A (distinct segments, including segments sharing a port):** fails P0 when
///   `min_center_dist < 0.65 * (r_a + r_b)`.
/// - **Case B (untwisted bare wires sharing a segment — e.g. pin-swap X-crossing):** excludes
///   `WireLayMode::Twisted` and `WireLayMode::Braided`, and fails P0 when
///   `min_center_dist < 0.55 * (r_a + r_b)`.
pub fn check_bare_wire_overlaps(
    wires: &[EvaluatedWire],
    segments: &[EvaluatedSegment],
    nodes: &BTreeMap<String, ResolvedNode>,
) -> Vec<WireOverlapViolation> {
    if wires.len() < 2 {
        return Vec::new();
    }

    // Map port refdes -> stub_length_mm.
    let mut port_stubs: BTreeMap<&str, f64> = BTreeMap::new();
    for node in nodes.values() {
        if let ResolvedNodeKind::Port { refdes, stub_length_mm, .. } = &node.kind {
            port_stubs.insert(refdes.as_str(), stub_length_mm.max(0.0));
        }
    }

    // Pre-sample covered segment centerlines so wires that have BOTH bare whip segments and
    // distant covered trunk segments are checked strictly on their bare spans.
    let mut covered_segs: BTreeMap<&str, (f64, Vec<Vec3>)> = BTreeMap::new();
    let mut seg_endpoints: BTreeMap<&str, (&str, &str)> = BTreeMap::new();
    for seg in segments {
        seg_endpoints.insert(seg.id.as_str(), (seg.from_node.as_str(), seg.to_node.as_str()));
        if seg.covering.is_some() {
            let pts: Vec<Vec3> = sample_segment_polyline(seg, 6.0).into_iter().map(|(p, _, _)| p).collect();
            let cov_r = effective_covered_radius_mm(seg) + 2.0;
            covered_segs.insert(seg.id.as_str(), (cov_r, pts));
        }
    }

    struct WireCache<'a> {
        wire: &'a EvaluatedWire,
        r: f64,
        /// Bare polyline edges `(p0, p1, s_mid)` where both endpoints lie outside covered trunks.
        edges: Vec<(Vec3, Vec3, f64)>,
        aabb_min: Vec3,
        aabb_max: Vec3,
        seg_set: BTreeSet<&'a str>,
        branch_nodes: BTreeSet<&'a str>,
    }

    let mut caches: Vec<WireCache<'_>> = Vec::with_capacity(wires.len());
    for wire in wires {
        let sampled = sample_wire_polyline(wire, 3.0);
        if sampled.len() < 2 {
            continue;
        }
        let wire_cov: Vec<&(f64, Vec<Vec3>)> = wire
            .segment_ids
            .iter()
            .filter_map(|sid| covered_segs.get(sid.as_str()))
            .collect();

        let is_bare_pt = |pt: Vec3| -> bool {
            if wire_cov.is_empty() {
                return true;
            }
            for (cov_r, cpts) in &wire_cov {
                if cpts.iter().any(|&cp| pt.distance(cp) <= *cov_r) {
                    return false;
                }
            }
            true
        };

        let bare_flags: Vec<bool> = sampled.iter().map(|&(p, _)| is_bare_pt(p)).collect();
        let mut edges = Vec::new();
        let mut bmin = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut bmax = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for k in 0..(sampled.len() - 1) {
            if !bare_flags[k] || !bare_flags[k + 1] {
                continue;
            }
            let (p0, s0) = sampled[k];
            let (p1, s1) = sampled[k + 1];
            bmin = Vec3::new(bmin.x.min(p0.x).min(p1.x), bmin.y.min(p0.y).min(p1.y), bmin.z.min(p0.z).min(p1.z));
            bmax = Vec3::new(bmax.x.max(p0.x).max(p1.x), bmax.y.max(p0.y).max(p1.y), bmax.z.max(p0.z).max(p1.z));
            edges.push((p0, p1, 0.5 * (s0 + s1)));
        }
        if edges.is_empty() {
            continue;
        }
        let seg_set: BTreeSet<&str> = wire.segment_ids.iter().map(String::as_str).collect();
        let mut branch_nodes: BTreeSet<&str> = BTreeSet::new();
        for &sid in &seg_set {
            if let Some(&(n0, n1)) = seg_endpoints.get(sid) {
                for nid in [n0, n1] {
                    if nodes.get(nid).is_some_and(|n| matches!(n.kind, ResolvedNodeKind::Branch { .. })) {
                        branch_nodes.insert(nid);
                    }
                }
            }
        }
        caches.push(WireCache {
            wire,
            r: (wire.od_mm * 0.5).max(0.25),
            edges,
            aabb_min: bmin,
            aabb_max: bmax,
            seg_set,
            branch_nodes,
        });
    }

    let mut violations = Vec::new();
    for i in 0..caches.len() {
        let a = &caches[i];
        for b in &caches[(i + 1)..] {
            let sum_r = a.r + b.r;
            let pad = sum_r + 1.0;
            if a.aabb_max.x + pad < b.aabb_min.x
                || b.aabb_max.x + pad < a.aabb_min.x
                || a.aabb_max.y + pad < b.aabb_min.y
                || b.aabb_max.y + pad < a.aabb_min.y
                || a.aabb_max.z + pad < b.aabb_min.z
                || b.aabb_max.z + pad < a.aabb_min.z
            {
                continue;
            }

            let shares_seg = !a.seg_set.is_disjoint(&b.seg_set);
            if shares_seg
                && (matches!(a.wire.lay_mode, WireLayMode::Twisted | WireLayMode::Braided)
                    || matches!(b.wire.lay_mode, WireLayMode::Twisted | WireLayMode::Braided))
            {
                continue;
            }

            // Collect shared connector ports `(stub_length_mm, a_is_from, b_is_from)`.
            let mut shared_ports: Vec<(f64, bool, bool)> = Vec::new();
            for (ap, a_from) in [(&a.wire.from_refdes, true), (&a.wire.to_refdes, false)] {
                for (bp, b_from) in [(&b.wire.from_refdes, true), (&b.wire.to_refdes, false)] {
                    if ap == bp {
                        let stub = port_stubs.get(ap.as_str()).copied().unwrap_or(6.0);
                        shared_ports.push((stub, a_from, b_from));
                    }
                }
            }

            // Collect shared Branch node positions so bare Y-branch merges don't false-fire at the apex.
            let shared_branch_pts: Vec<Vec3> = a
                .branch_nodes
                .intersection(&b.branch_nodes)
                .filter_map(|&nid| nodes.get(nid).map(|n| n.position))
                .collect();

            let req_dist = if shares_seg { 0.55 * sum_r } else { 0.65 * sum_r };
            let mut best_d = f64::INFINITY;
            let mut best_pt = Vec3::ZERO;

            for &(pa0, pa1, sa_mid) in &a.edges {
                let a_mid = (pa0 + pa1) * 0.5;
                for &(pb0, pb1, sb_mid) in &b.edges {
                    // Quick midpoint bounding rejection before exact segment-segment distance.
                    let b_mid = (pb0 + pb1) * 0.5;
                    let half_span = 0.5 * (pa0.distance(pa1) + pb0.distance(pb1));
                    if a_mid.distance(b_mid) > req_dist + half_span + 0.5 {
                        continue;
                    }

                    // Exclude port-stub / fan-in zone around any shared connector port:
                    // - Case A (distinct segments sharing a port): strictly `stub_length + 6.0 mm`.
                    // - Case B (co-bundled wires in the same segment fanning out from stacked lugs or
                    //   opposing-frame headers): `stub_length + 14.0 mm` (matching `wire_packing.rs`'s
                    //   smoothstep fan-in ramp), capped at 35% of wire length so mid-span X-crossings
                    //   are always caught.
                    let mut inside_shared_port = false;
                    for &(stub, a_from, b_from) in &shared_ports {
                        let da = if a_from { sa_mid } else { (a.wire.arc_length_mm - sa_mid).max(0.0) };
                        let db = if b_from { sb_mid } else { (b.wire.arc_length_mm - sb_mid).max(0.0) };
                        let margin_a = if shares_seg {
                            (stub + 14.0).min(a.wire.arc_length_mm * 0.35)
                        } else {
                            stub + 6.0
                        };
                        let margin_b = if shares_seg {
                            (stub + 14.0).min(b.wire.arc_length_mm * 0.35)
                        } else {
                            stub + 6.0
                        };
                        if da <= margin_a || db <= margin_b {
                            inside_shared_port = true;
                            break;
                        }
                    }
                    if inside_shared_port {
                        continue;
                    }

                    // Exclude within 10 mm of a shared Branch junction where distinct segments merge.
                    if !shares_seg
                        && shared_branch_pts
                            .iter()
                            .any(|&bp| a_mid.distance(bp) < 10.0 && b_mid.distance(bp) < 10.0)
                    {
                        continue;
                    }

                    let (d, mid) = segment_segment_distance_3d(pa0, pa1, pb0, pb1);
                    if d < best_d {
                        best_d = d;
                        best_pt = mid;
                    }
                }
            }

            if best_d < req_dist {
                let kind = if shares_seg {
                    "intra_segment_crossover"
                } else if !shared_ports.is_empty() {
                    "shared_port_crossover"
                } else {
                    "bare_wire_overlap"
                };
                let remedy = match kind {
                    "intra_segment_crossover" => "align pin ordering between endpoints so untwisted bare wires run parallel without X-crossing",
                    "shared_port_crossover" => "separate departure corridors from the shared port so segments do not sweep through each other",
                    _ => "offset one bare wire corridor in depth or consolidate both wires into a shared bundled trunk",
                };
                violations.push(WireOverlapViolation {
                    wire_a: a.wire.wire_id.clone(),
                    wire_b: b.wire.wire_id.clone(),
                    kind: kind.to_string(),
                    min_center_dist_mm: best_d,
                    required_dist_mm: req_dist,
                    xyz_mm: [best_pt.x, best_pt.y, best_pt.z],
                    message: format!(
                        "bare wires `{}` and `{}` physically overlap ({kind}: center distance {:.2} mm < required {:.2} mm for OD {:.1}/{:.1} mm) near [{:.1}, {:.1}, {:.1}] — {remedy}",
                        a.wire.wire_id, b.wire.wire_id, best_d, req_dist, a.wire.od_mm, b.wire.od_mm, best_pt.x, best_pt.y, best_pt.z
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                    row_dir: None,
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
                        row_dir: None,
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
                        row_dir: None,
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
                clip_kind: ClipKind::PClamp,
                bundle_od_mm: 8.0,
            },
            ClipPlacementRef {
                tag: "CL_B".into(),
                origin: Vec3::new(170.0, 92.0, 155.0),
                normal: Some(Vec3::Y),
                frame_body: Some("WALL".into()),
                clip_kind: ClipKind::PClamp,
                bundle_od_mm: 8.0,
            },
            ClipPlacementRef {
                tag: "CL_FAR".into(),
                origin: Vec3::new(220.0, 92.0, 155.0),
                normal: Some(Vec3::Y),
                frame_body: Some("WALL".into()),
                clip_kind: ClipKind::PClamp,
                bundle_od_mm: 8.0,
            },
        ];
        let crowded = check_clip_crowding(&clips, 26.0);
        assert_eq!(crowded.len(), 1, "14.8 mm spaced clamps on same wall must be caught: {crowded:?}");
        assert_eq!(crowded[0].clip_a, "CL_A");
        assert_eq!(crowded[0].clip_b, "CL_B");
    }

    #[test]
    fn clip_kind_serde_crowding_and_suitability() {
        // 1. Default deserialization & snake_case round-trip
        #[derive(Deserialize)]
        struct LegacyClip {
            #[serde(default)]
            clip_kind: ClipKind,
        }
        let legacy: LegacyClip = serde_json::from_str("{}").unwrap();
        assert_eq!(legacy.clip_kind, ClipKind::PClamp);
        for (raw, expected) in [
            ("\"p_clamp\"", ClipKind::PClamp),
            ("\"printed_saddle\"", ClipKind::PrintedSaddle),
            ("\"fir_tree\"", ClipKind::FirTree),
            ("\"zip_tie_bridge\"", ClipKind::ZipTieBridge),
            ("\"grommet\"", ClipKind::Grommet),
        ] {
            let parsed: ClipKind = serde_json::from_str(raw).unwrap();
            assert_eq!(parsed, expected);
            assert_eq!(serde_json::to_string(&parsed).unwrap(), raw);
        }

        // 2. PrintedSaddle (11 mm), ZipTieBridge (12 mm), FirTree (14 mm) allow tighter spacing than PClamp (26 mm)
        let pair = |kind: ClipKind, dx: f64, od: f64| {
            vec![
                ClipPlacementRef {
                    tag: "A".into(),
                    origin: Vec3::new(0.0, 0.0, 0.0),
                    normal: Some(Vec3::Z),
                    frame_body: Some("DECK".into()),
                    clip_kind: kind,
                    bundle_od_mm: od,
                },
                ClipPlacementRef {
                    tag: "B".into(),
                    origin: Vec3::new(dx, 0.0, 0.0),
                    normal: Some(Vec3::Z),
                    frame_body: Some("DECK".into()),
                    clip_kind: kind,
                    bundle_od_mm: od,
                },
            ]
        };
        assert_eq!(check_clip_crowding(&pair(ClipKind::PClamp, 15.0, 8.0), 26.0).len(), 1);
        assert!(check_clip_crowding(&pair(ClipKind::PrintedSaddle, 15.0, 8.0), 26.0).is_empty());
        assert_eq!(check_clip_crowding(&pair(ClipKind::PrintedSaddle, 9.0, 8.0), 26.0).len(), 1);
        assert!(check_clip_crowding(&pair(ClipKind::FirTree, 15.0, 6.0), 26.0).is_empty());
        assert_eq!(check_clip_crowding(&pair(ClipKind::FirTree, 12.0, 6.0), 26.0).len(), 1);
        assert!(check_clip_crowding(&pair(ClipKind::ZipTieBridge, 13.0, 6.0), 26.0).is_empty());
        assert_eq!(check_clip_crowding(&pair(ClipKind::ZipTieBridge, 10.0, 6.0), 26.0).len(), 1);
        assert!(check_clip_crowding(&pair(ClipKind::Grommet, 20.0, 10.0), 26.0).is_empty());
        assert_eq!(check_clip_crowding(&pair(ClipKind::Grommet, 15.0, 10.0), 26.0).len(), 1);

        // 3. Suitability advisory for FirTree on <= 10 AWG heavy power vs PClamp
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "P1".into(),
            ResolvedNode {
                id: "P1".into(),
                position: Vec3::ZERO,
                kind: ResolvedNodeKind::Port {
                    refdes: "P1".into(),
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
            "P2".into(),
            ResolvedNode {
                id: "P2".into(),
                position: Vec3::new(100.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "P2".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let seg = evaluate_segment(
            &SegmentInput {
                id: "SEG_PWR".into(),
                from_node: "P1".into(),
                to_node: "P2".into(),
                waypoints: vec![],
                clips: vec![crate::spline_graph::SegmentClipPass {
                    tag: "CL_FT".into(),
                    position: Vec3::new(50.0, 0.0, 0.0),
                    axis: Some(Vec3::X),
                    pass_length_mm: 8.0,
                    max_bundle_od_mm: 12.0,
                    is_strain_relief: true,
                    zone: None,
                }],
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
        .unwrap();
        let rw = RoutedWire {
            connection: crate::netlist::NetConnection {
                cable_id: "W_BATT".into(),
                wire_index: 1,
                from_refdes: "P1".into(),
                from_pin: 1,
                to_refdes: "P2".into(),
                to_pin: 1,
            },
            gauge: crate::wire_table::WireGauge::Awg(8),
            insulation: crate::wire_table::InsulationType::Silicone,
            od_override_mm: None,
            color: "RD".into(),
            shielded: false,
            segment_ids: vec!["SEG_PWR".into()],
        };
        let mut kinds = BTreeMap::new();
        kinds.insert("CL_FT".into(), ClipKind::FirTree);
        let adv = check_restraint_suitability(std::slice::from_ref(&seg), std::slice::from_ref(&rw), &kinds);
        assert_eq!(adv.len(), 1);
        assert_eq!(adv[0].reason, "heavy_power_light_restraint");
        kinds.insert("CL_FT".into(), ClipKind::PClamp);
        assert!(check_restraint_suitability(std::slice::from_ref(&seg), std::slice::from_ref(&rw), &kinds).is_empty());

        // 4. ZipTieBridge plate-thickness DFM (> 2.05 mm) and FirTree 5.5 mm edge-margin helper
        assert!(check_zip_tie_bridge_thickness("CL_ZT", "THIN_AL", "SEG_SIG", 2.0).is_none());
        let thick_adv = check_zip_tie_bridge_thickness("CL_ZT", "SCS_C2", "SEG_SIG", 3.43).unwrap();
        assert_eq!(thick_adv.reason, "zip_tie_bridge_thick_plate");
        assert_eq!(thick_adv.clip_kind, ClipKind::ZipTieBridge);
        assert!(thick_adv.message.contains("fir_tree"));
        assert!((fir_tree_effective_edge_margin_mm(3.5) - 5.5).abs() < 1e-9);
        assert!((fir_tree_effective_edge_margin_mm(7.0) - 7.0).abs() < 1e-9);
        assert!((fir_tree_effective_edge_margin_mm(0.0) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn hairpin_junction_p0_fails_180_and_passes_smooth_sweep() {
        use crate::netlist::{LogicalCable, NetConnection};
        use crate::wire_table::{InsulationType, WireGauge};

        let make_netlist = || {
            let mut nl = HarnessNetlist::default();
            nl.connectors.insert("J_A".into(), LogicalConnector { refdes: "J_A".into(), meta: ConnectorMeta::default() });
            nl.connectors.insert("J_B".into(), LogicalConnector { refdes: "J_B".into(), meta: ConnectorMeta::default() });
            nl.cables.insert(
                "W_CAN".into(),
                LogicalCable {
                    id: "W_CAN".into(),
                    gauge: WireGauge::Awg(26),
                    insulation: InsulationType::Ptfe,
                    declared_length_m: None,
                    wirecount: 1,
                    wires: vec![crate::netlist::LogicalWire {
                        index: 1,
                        gauge: WireGauge::Awg(26),
                        insulation: InsulationType::Ptfe,
                        color: "GN".into(),
                        od_override_mm: None,
                        shielded: false,
                    }],
                    shield: false,
                    cable_type: String::new(),
                    mpn: String::new(),
                    notes: String::new(),
                },
            );
            nl.connections.push(NetConnection {
                cable_id: "W_CAN".into(),
                wire_index: 1,
                from_refdes: "J_A".into(),
                from_pin: 1,
                to_refdes: "J_B".into(),
                to_pin: 1,
            });
            nl
        };

        let mk_seg = |id: &str, f: &str, t: &str, nodes: &BTreeMap<String, ResolvedNode>| {
            evaluate_segment(
                &SegmentInput {
                    id: id.into(),
                    from_node: f.into(),
                    to_node: t.into(),
                    waypoints: vec![],
                    clips: vec![],
                    wires: vec![crate::bundle_od::BundleWire {
                        gauge: WireGauge::Awg(26),
                        insulation: InsulationType::Ptfe,
                        od_override_mm: None,
                        shielded: false,
                    }],
                    fallback_od_mm: None,
                    min_bend_factor: 3.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                    is_dynamic: false,
                    slack_fraction: 0.0,
                    extra_length_mm: 0.0,
                    covering: None,
                },
                nodes,
            )
            .unwrap()
        };

        // Case A: Synthetic 180° hairpin at Branch node BRK_N (reproduces W_ORIN_CAN back-fold)
        let mut nodes_hp = BTreeMap::new();
        nodes_hp.insert(
            "J_A".into(),
            ResolvedNode {
                id: "J_A".into(),
                position: Vec3::new(0.0, 60.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_A".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes_hp.insert(
            "BRK_N".into(),
            ResolvedNode { id: "BRK_N".into(), position: Vec3::new(0.0, 0.0, 0.0), kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::new(0.0, -1.0, 0.0)) } },
        );
        nodes_hp.insert(
            "J_B".into(),
            ResolvedNode {
                id: "J_B".into(),
                position: Vec3::new(0.0, 80.0, 10.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_B".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let seg_a = mk_seg("SEG_IN", "J_A", "BRK_N", &nodes_hp);
        let seg_b = mk_seg("SEG_OUT", "BRK_N", "J_B", &nodes_hp);
        let nl = make_netlist();
        let rep_hp = run_drc(&[seg_a, seg_b], &nodes_hp, &nl, DrcOptions::default(), None);
        assert!(!rep_hp.ok, "180° hairpin MUST fail P0 DRC");
        assert_eq!(rep_hp.hairpin_junction_violations.len(), 1, "expected 1 hairpin violation: {rep_hp:?}");
        assert_eq!(rep_hp.hairpin_junction_violations[0].node_id, "BRK_N");
        assert!(rep_hp.hairpin_junction_violations[0].turn_angle_deg > 170.0, "got {}", rep_hp.hairpin_junction_violations[0].turn_angle_deg);

        // Case B: Smooth 8° sweep through BRK_N -> MUST pass hairpin & breakout checks
        let mut nodes_ok = BTreeMap::new();
        nodes_ok.insert(
            "J_A".into(),
            ResolvedNode {
                id: "J_A".into(),
                position: Vec3::new(-60.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_A".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes_ok.insert(
            "BRK_N".into(),
            ResolvedNode { id: "BRK_N".into(), position: Vec3::new(0.0, 0.0, 0.0), kind: ResolvedNodeKind::Branch { tangent: Some(Vec3::X) } },
        );
        let dy = 60.0 * 8.0_f64.to_radians().tan();
        nodes_ok.insert(
            "J_B".into(),
            ResolvedNode {
                id: "J_B".into(),
                position: Vec3::new(60.0, dy, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_B".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let seg_c = mk_seg("SEG_IN", "J_A", "BRK_N", &nodes_ok);
        let seg_d = mk_seg("SEG_OUT", "BRK_N", "J_B", &nodes_ok);
        let rep_ok = run_drc(&[seg_c, seg_d], &nodes_ok, &nl, DrcOptions::default(), None);
        assert!(rep_ok.hairpin_junction_violations.is_empty(), "smooth 8° sweep must pass hairpins: {rep_ok:?}");
        assert!(rep_ok.unrestrained_breakout_violations.is_empty(), "smooth 8° sweep must pass breakout retention: {rep_ok:?}");
        assert!(rep_ok.ok, "smooth 8° sweep must pass DRC: {rep_ok:?}");
    }

    #[test]
    fn breakout_retention_port_strain_and_vibration_physics() {
        use crate::netlist::{LogicalCable, NetConnection};
        use crate::wire_table::{InsulationType, WireGauge};

        // 1. Unrestrained 90° Branch breakout > 45 mm from clip and > 35 mm from port -> P0 fail; adding clip at 30 mm -> pass.
        let mut nl = HarnessNetlist::default();
        let mut hdr_meta = ConnectorMeta::default();
        hdr_meta.connector_type = "DuPont 2.54mm 2P Header".into();
        nl.connectors.insert("J_A".into(), LogicalConnector { refdes: "J_A".into(), meta: hdr_meta.clone() });
        nl.connectors.insert("J_B".into(), LogicalConnector { refdes: "J_B".into(), meta: hdr_meta });
        nl.cables.insert(
            "W_SIG".into(),
            LogicalCable {
                id: "W_SIG".into(),
                gauge: WireGauge::Awg(26),
                insulation: InsulationType::Ptfe,
                declared_length_m: None,
                wirecount: 1,
                wires: vec![crate::netlist::LogicalWire {
                    index: 1,
                    gauge: WireGauge::Awg(26),
                    insulation: InsulationType::Ptfe,
                    color: "WH".into(),
                    od_override_mm: None,
                    shielded: false,
                }],
                shield: false,
                cable_type: String::new(),
                mpn: String::new(),
                notes: String::new(),
            },
        );
        nl.connections.push(NetConnection {
            cable_id: "W_SIG".into(),
            wire_index: 1,
            from_refdes: "J_A".into(),
            from_pin: 1,
            to_refdes: "J_B".into(),
            to_pin: 1,
        });

        let mut nodes = BTreeMap::new();
        nodes.insert(
            "J_A".into(),
            ResolvedNode {
                id: "J_A".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_A".into(),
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
            "BRK_90".into(),
            ResolvedNode { id: "BRK_90".into(), position: Vec3::new(90.0, 0.0, 0.0), kind: ResolvedNodeKind::Branch { tangent: None } },
        );
        nodes.insert(
            "J_B".into(),
            ResolvedNode {
                id: "J_B".into(),
                position: Vec3::new(90.0, 90.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "J_B".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let mk_seg = |id: &str, f: &str, t: &str, clips: Vec<crate::spline_graph::SegmentClipPass>| {
            evaluate_segment(
                &SegmentInput {
                    id: id.into(),
                    from_node: f.into(),
                    to_node: t.into(),
                    waypoints: vec![],
                    clips,
                    wires: vec![crate::bundle_od::BundleWire {
                        gauge: WireGauge::Awg(26),
                        insulation: InsulationType::Ptfe,
                        od_override_mm: None,
                        shielded: false,
                    }],
                    fallback_od_mm: None,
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

        let s1 = mk_seg("S1", "J_A", "BRK_90", vec![]);
        let s2 = mk_seg("S2", "BRK_90", "J_B", vec![]);
        let rep_unclipped = run_drc(&[s1, s2], &nodes, &nl, DrcOptions::default(), None);
        assert!(!rep_unclipped.ok, "90° unclipped breakout MUST fail P0");
        assert_eq!(rep_unclipped.unrestrained_breakout_violations.len(), 1, "got {rep_unclipped:?}");
        assert!(rep_unclipped.unrestrained_breakout_violations[0].turn_angle_deg > 75.0);
        // Also 180 mm unclipped wire must trigger port_strain_advisories on both DuPont ports!
        assert_eq!(rep_unclipped.port_strain_advisories.len(), 2, "expected port strain advisories on J_A & J_B: {rep_unclipped:?}");
        assert!(rep_unclipped.port_strain_advisories.iter().all(|a| a.message.contains("unlatched")));

        // Add clip 30 mm before BRK_90 (60 mm from J_A) and clip 30 mm after BRK_90 (60 mm from J_B) -> passes both!
        let s1_cl = mk_seg(
            "S1",
            "J_A",
            "BRK_90",
            vec![crate::spline_graph::SegmentClipPass {
                tag: "CL1".into(),
                position: Vec3::new(60.0, 0.0, 0.0),
                axis: Some(Vec3::X),
                pass_length_mm: 6.0,
                max_bundle_od_mm: 10.0,
                is_strain_relief: false,
                zone: None,
            }],
        );
        let s2_cl = mk_seg(
            "S2",
            "BRK_90",
            "J_B",
            vec![crate::spline_graph::SegmentClipPass {
                tag: "CL2".into(),
                position: Vec3::new(90.0, 30.0, 0.0),
                axis: Some(Vec3::Y),
                pass_length_mm: 6.0,
                max_bundle_od_mm: 10.0,
                is_strain_relief: false,
                zone: None,
            }],
        );
        let rep_clipped = run_drc(&[s1_cl, s2_cl], &nodes, &nl, DrcOptions::default(), None);
        assert!(rep_clipped.unrestrained_breakout_violations.is_empty(), "clipped breakout must pass: {rep_clipped:?}");
        assert!(rep_clipped.port_strain_advisories.is_empty(), "ports clipped at 60 mm must have 0 strain advisories: {rep_clipped:?}");

        // 2. Euler-Bernoulli 3 G bump-sag & f_n calibration check:
        //    (a) Stiff 80 mm 8 AWG Silicone span -> delta_3g < 0.5 mm, f_n > 80 Hz, 0 advisories.
        //    (b) Floppy 180 mm 26 AWG PTFE span -> delta_3g > 6.0 mm, f_n < 15.0 Hz, advisory emitted.
        let mut pnodes = BTreeMap::new();
        pnodes.insert(
            "P0".into(),
            ResolvedNode {
                id: "P0".into(),
                position: Vec3::ZERO,
                kind: ResolvedNodeKind::Port {
                    refdes: "P0".into(),
                    exit_dir: Vec3::X,
                    stub_length_mm: 5.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        pnodes.insert(
            "P_80".into(),
            ResolvedNode {
                id: "P_80".into(),
                position: Vec3::new(80.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "P_80".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 5.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        pnodes.insert(
            "P_180".into(),
            ResolvedNode {
                id: "P_180".into(),
                position: Vec3::new(180.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "P_180".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 5.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let seg_stiff = evaluate_segment(
            &SegmentInput {
                id: "SEG_8AWG_80".into(),
                from_node: "P0".into(),
                to_node: "P_80".into(),
                waypoints: vec![],
                clips: vec![],
                wires: vec![crate::bundle_od::BundleWire {
                    gauge: WireGauge::Awg(8),
                    insulation: InsulationType::Silicone,
                    od_override_mm: None,
                    shielded: false,
                }],
                fallback_od_mm: None,
                min_bend_factor: 3.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
                is_dynamic: false,
                slack_fraction: 0.0,
                extra_length_mm: 0.0,
                covering: None,
            },
            &pnodes,
        )
        .unwrap();
        let rw_stiff = RoutedWire {
            connection: NetConnection {
                cable_id: "W8".into(),
                wire_index: 1,
                from_refdes: "P0".into(),
                from_pin: 1,
                to_refdes: "P_80".into(),
                to_pin: 1,
            },
            gauge: WireGauge::Awg(8),
            insulation: InsulationType::Silicone,
            od_override_mm: None,
            color: "RD".into(),
            shielded: false,
            segment_ids: vec!["SEG_8AWG_80".into()],
        };
        let mut map_stiff = BTreeMap::new();
        map_stiff.insert("SEG_8AWG_80".into(), vec![rw_stiff]);
        let (adv_stiff, sag_stiff, fn_stiff) = check_vibration_sag_3g(std::slice::from_ref(&seg_stiff), &map_stiff);
        assert!(adv_stiff.is_empty(), "stiff 80 mm 8 AWG span must have 0 vibration advisories: {adv_stiff:?}");
        assert!(sag_stiff > 0.0 && sag_stiff < 0.5, "expected ~0.08 mm 3 G sag for 80 mm 8 AWG, got {sag_stiff}");
        assert!(fn_stiff.is_some_and(|f| f > 80.0), "expected f_n > 80 Hz for 80 mm 8 AWG, got {fn_stiff:?}");

        let seg_floppy = evaluate_segment(
            &SegmentInput {
                id: "SEG_26AWG_180".into(),
                from_node: "P0".into(),
                to_node: "P_180".into(),
                waypoints: vec![],
                clips: vec![],
                wires: vec![crate::bundle_od::BundleWire {
                    gauge: WireGauge::Awg(26),
                    insulation: InsulationType::Ptfe,
                    od_override_mm: None,
                    shielded: false,
                }],
                fallback_od_mm: None,
                min_bend_factor: 3.0,
                min_bend_radius_floor_mm: None,
                packing_factor_override: None,
                is_dynamic: false,
                slack_fraction: 0.0,
                extra_length_mm: 0.0,
                covering: None,
            },
            &pnodes,
        )
        .unwrap();
        let rw_floppy = RoutedWire {
            connection: NetConnection {
                cable_id: "W26".into(),
                wire_index: 1,
                from_refdes: "P0".into(),
                from_pin: 1,
                to_refdes: "P_180".into(),
                to_pin: 1,
            },
            gauge: WireGauge::Awg(26),
            insulation: InsulationType::Ptfe,
            od_override_mm: None,
            color: "YE".into(),
            shielded: false,
            segment_ids: vec!["SEG_26AWG_180".into()],
        };
        let mut map_floppy = BTreeMap::new();
        map_floppy.insert("SEG_26AWG_180".into(), vec![rw_floppy]);
        let (adv_floppy, sag_floppy, fn_floppy) = check_vibration_sag_3g(std::slice::from_ref(&seg_floppy), &map_floppy);
        assert_eq!(adv_floppy.len(), 1, "floppy 180 mm 26 AWG span MUST trigger vibration advisory");
        assert!(sag_floppy > 6.0, "expected > 6 mm 3 G sag, got {sag_floppy}");
        assert!(fn_floppy.is_some_and(|f| f < 15.0), "expected f_n < 15 Hz, got {fn_floppy:?}");
    }

    #[test]
    fn covered_sheath_od_governs_clip_fill_and_standoff_floor() {
        use crate::bundle_od::{BundleWire, CoveringKind, CoveringSpec};
        use crate::wire_table::{InsulationType, WireGauge};

        // 3x 26 AWG PTFE (like W_ORIN_CAN): bare core_od ~2.37 mm.
        // Without covering: fits comfortably inside a 4.5 mm clip.
        // With 0.5 mm PVC sleeve: swept sheath outer OD = 2*(core_r + 0.95 + 0.65) ≈ 5.57 mm -> MUST fail 4.5 mm clip fill!
        let mut nodes = BTreeMap::new();
        nodes.insert(
            "P1".into(),
            ResolvedNode {
                id: "P1".into(),
                position: Vec3::ZERO,
                kind: ResolvedNodeKind::Port {
                    refdes: "P1".into(),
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
            "P2".into(),
            ResolvedNode {
                id: "P2".into(),
                position: Vec3::new(100.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "P2".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 8.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        let mk_seg = |cov: Option<CoveringSpec>| {
            evaluate_segment(
                &SegmentInput {
                    id: "SEG_CAN".into(),
                    from_node: "P1".into(),
                    to_node: "P2".into(),
                    waypoints: vec![],
                    clips: vec![crate::spline_graph::SegmentClipPass {
                        tag: "CL_TINY".into(),
                        position: Vec3::new(50.0, 0.0, 0.0),
                        axis: Some(Vec3::X),
                        pass_length_mm: 8.0,
                        max_bundle_od_mm: 4.5,
                        is_strain_relief: false,
                        zone: None,
                    }],
                    wires: vec![
                        BundleWire { gauge: WireGauge::Awg(26), insulation: InsulationType::Ptfe, od_override_mm: None, shielded: false };
                        3
                    ],
                    fallback_od_mm: None,
                    min_bend_factor: 3.0,
                    min_bend_radius_floor_mm: None,
                    packing_factor_override: None,
                    is_dynamic: false,
                    slack_fraction: 0.0,
                    extra_length_mm: 0.0,
                    covering: cov,
                },
                &nodes,
            )
            .unwrap()
        };

        let bare = mk_seg(None);
        let bare_od = effective_covered_od_mm(&bare);
        assert!(bare_od < 3.0, "3x26 AWG bare OD should be < 3 mm, got {bare_od}");
        let rep_bare = run_drc(std::slice::from_ref(&bare), &nodes, &HarnessNetlist::default(), DrcOptions::default(), None);
        assert!(rep_bare.clip_fill_violations.is_empty(), "bare 3x26 AWG must fit 4.5 mm clip: {rep_bare:?}");

        let covered = mk_seg(Some(CoveringSpec {
            kind: CoveringKind::PvcSleeve,
            wall_mm: Some(0.5),
            color: Some("#18181b".into()),
            mpn: None,
        }));
        let cov_od = effective_covered_od_mm(&covered);
        assert!(cov_od > 5.0, "PVC-sleeved 3x26 AWG effective covered OD must exceed 5.0 mm (got {cov_od:.2} mm)");
        let rep_cov = run_drc(std::slice::from_ref(&covered), &nodes, &HarnessNetlist::default(), DrcOptions::default(), None);
        assert_eq!(rep_cov.clip_fill_violations.len(), 1, "PVC-sleeved 3x26 AWG MUST fail 4.5 mm clip fill: {rep_cov:?}");
        assert!((rep_cov.clip_fill_violations[0].actual_od_mm - cov_od).abs() < 1e-6);

        // Standoff floor: PrintedSaddle needs covered_od/2 + 1.0 mm; PClamp/FirTree/ZipTieBridge need covered_od/2; Grommet needs 0.
        assert!((min_clip_standoff_mm(ClipKind::PrintedSaddle, cov_od) - (cov_od * 0.5 + 1.0)).abs() < 1e-9);
        assert!((min_clip_standoff_mm(ClipKind::PClamp, cov_od) - (cov_od * 0.5)).abs() < 1e-9);
        assert_eq!(min_clip_standoff_mm(ClipKind::Grommet, cov_od), 0.0);

        // Footprint half-width & sheath inflation threshold checks:
        assert!((clip_footprint_lateral_half_width_mm(ClipKind::PrintedSaddle, 9.6) - 8.0).abs() < 1e-9);
        assert_eq!(clip_footprint_lateral_half_width_mm(ClipKind::Grommet, 12.0), 0.0);
        let max_sheath_r = max_allowed_sheath_radius_mm(&covered);
        assert!((max_sheath_r - (effective_covered_radius_mm(&covered) * 1.45 + 1.5)).abs() < 1e-9);
    }

    #[test]
    fn bare_wire_overlap_catches_shared_port_and_intra_segment_x_cross() {
        use crate::bend_check::BendCertification;
        use crate::spline_graph::CenterlinePiece;

        let mut nodes = BTreeMap::new();
        nodes.insert(
            "WAGO".into(),
            ResolvedNode {
                id: "WAGO".into(),
                position: Vec3::new(0.0, 0.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "WAGO".into(),
                    exit_dir: Vec3::new(0.0, -1.0, 0.0),
                    stub_length_mm: 4.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "SB50".into(),
            ResolvedNode {
                id: "SB50".into(),
                position: Vec3::new(0.0, -60.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "SB50".into(),
                    exit_dir: Vec3::Y,
                    stub_length_mm: 4.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );
        nodes.insert(
            "PDB".into(),
            ResolvedNode {
                id: "PDB".into(),
                position: Vec3::new(30.0, -30.0, 0.0),
                kind: ResolvedNodeKind::Port {
                    refdes: "PDB".into(),
                    exit_dir: Vec3::new(-1.0, 0.0, 0.0),
                    stub_length_mm: 4.0,
                    internal_length_mm: 5.0,
                    connector_id: None,
                    pad_normal: None,
                    row_dir: None,
                },
            },
        );

        let mk_wire = |id: &str, from: &str, to: &str, seg: &str, a: [f64; 3], b: [f64; 3], lay: WireLayMode| {
            let len = Vec3::new(a[0], a[1], a[2]).distance(Vec3::new(b[0], b[1], b[2]));
            EvaluatedWire {
                wire_id: id.into(),
                cable_id: id.split(':').next().unwrap_or(id).into(),
                wire_index: 1,
                color: "RD".into(),
                from_refdes: from.into(),
                from_pin: 1,
                to_refdes: to.into(),
                to_pin: 1,
                od_mm: 3.4,
                min_bend_factor: 3.0,
                required_bend_radius_mm: 10.2,
                pieces: vec![CenterlinePiece::Line { a, b }],
                piece_segment_ids: vec![vec![seg.into()]],
                arc_length_mm: len,
                bend_cert: BendCertification {
                    min_radius_mm: f64::INFINITY,
                    attained_radius_mm: f64::INFINITY,
                    worst_t: 0.0,
                    worst_point: Vec3::ZERO,
                    has_cusp: false,
                },
                lay_mode: lay,
                segment_ids: vec![seg.into()],
            }
        };

        // 1. Intra-segment pin-swap X-crossing (RD & BK cross at Y=-30 in SEG_WHIP_SB50): MUST fail P0!
        let w_rd_x = mk_wire("W_SB50:1", "WAGO", "SB50", "SEG_WHIP_SB50", [-5.0, 0.0, 0.0], [5.0, -60.0, 0.0], WireLayMode::Parallel);
        let w_bk_x = mk_wire("W_SB50:2", "WAGO", "SB50", "SEG_WHIP_SB50", [5.0, 0.0, 0.0], [-5.0, -60.0, 0.0], WireLayMode::Parallel);
        let v_intra = check_bare_wire_overlaps(&[w_rd_x.clone(), w_bk_x.clone()], &[], &nodes);
        assert_eq!(v_intra.len(), 1, "intra-segment X-cross must fail P0: {v_intra:?}");
        assert_eq!(v_intra[0].kind, "intra_segment_crossover");

        // Twisted pair exemption: same geometry with WireLayMode::Twisted passes cleanly!
        let mut w_tw1 = w_rd_x;
        let mut w_tw2 = w_bk_x;
        w_tw1.lay_mode = WireLayMode::Twisted;
        w_tw2.lay_mode = WireLayMode::Twisted;
        assert!(check_bare_wire_overlaps(&[w_tw1, w_tw2], &[], &nodes).is_empty());

        // 2. Parallel non-crossing RD & BK wires in SEG_WHIP_SB50: MUST pass!
        let w_rd_ok = mk_wire("W_SB50:1", "WAGO", "SB50", "SEG_WHIP_SB50", [-5.0, 0.0, 0.0], [-5.0, -60.0, 0.0], WireLayMode::Parallel);
        let w_bk_ok = mk_wire("W_SB50:2", "WAGO", "SB50", "SEG_WHIP_SB50", [5.0, 0.0, 0.0], [5.0, -60.0, 0.0], WireLayMode::Parallel);
        assert!(check_bare_wire_overlaps(&[w_rd_ok.clone(), w_bk_ok.clone()], &[], &nodes).is_empty());

        // 3. Shared-port distinct-segment crossover (SEG_RISER_WAGO_2 cuts across SEG_WHIP_SB50 at Y=-25): MUST fail P0!
        let w_riser_x = mk_wire("W_POS:1", "WAGO", "PDB", "SEG_RISER_WAGO_2", [10.0, 0.0, 0.0], [-10.0, -50.0, 0.0], WireLayMode::Parallel);
        let v_port = check_bare_wire_overlaps(&[w_rd_ok, w_bk_ok, w_riser_x], &[], &nodes);
        assert!(!v_port.is_empty(), "shared-port corridor crossover must fail P0");
        assert!(v_port.iter().all(|v| v.kind == "shared_port_crossover"));
    }
}
