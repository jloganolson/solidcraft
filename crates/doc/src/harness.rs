//! Document-layer parametric wiring & cable harness specifications and evaluated state.
//!
//! Timeline features (`FeatureKind::HarnessPort`, `FeatureKind::HarnessClip`,
//! `FeatureKind::HarnessRoute`) store persistent geometric anchors (`GeoRef`), parametric
//! expressions (`Expr`), and optional occurrence paths so moving a part or changing a bracket
//! parameter automatically moves attached ports, clips, and 3D routed bundles on rebuild.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
pub use solidcraft_feature_harness::bundle_od::{CoveringKind, CoveringSpec};
pub use solidcraft_feature_harness::drc::ClipKind;
pub use solidcraft_feature_harness::netlist::{
    ConnectorMate, ConnectorMeta, ContactPlating, HarnessMetadata, HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection,
    RoutedWire,
};
pub use solidcraft_feature_harness::spline_graph::{EvaluatedSegment, ResolvedNode, ResolvedNodeKind};
pub use solidcraft_feature_harness::wire_packing::{EvaluatedWire, PackedCrossSection, SheathDisplayMode, WireLayMode, WireRenderMode};
use solidcraft_kernel::api::record::Vec3;

use crate::construct::GeoRef;
use crate::expr::Kind;
pub use crate::harness_clip_geom::ClipMountContext;
use crate::params::ExprRole;
use crate::points::Dir;
use crate::walk::{ExprItem, ExprItemMut, GeoItem, GeoItemMut, RefItem, RefItemMut, Walk};
use crate::{Expr, FeatureId, Position};

fn default_stub_length() -> Expr {
    Expr::new("12 mm")
}

fn default_internal_length() -> Expr {
    Expr::new("10 mm")
}

fn default_zero_expr() -> Expr {
    Expr::new("0 mm")
}

fn default_max_bundle_od() -> Expr {
    Expr::new("20 mm")
}

fn default_slack_percent() -> Expr {
    Expr::new("5")
}

fn default_min_bend_factor() -> Expr {
    Expr::new("6")
}

/// Connector C-Point feature specification (`FeatureKind::HarnessPort`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HarnessPortSpec {
    /// Logical connector refdes matching WireViz `connectors.<key>`, e.g. `"J_BAY_BMI_BASE"`.
    pub refdes: String,
    /// Persistent geometric anchor (face, edge, snap, point, datum, etc.).
    pub anchor: GeoRef,
    /// Optional explicit body name owning the port (used for face-pick disambiguation & clearance ignore).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    /// Optional occurrence path if the port rides on a placed component instance.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence_path: Vec<u64>,
    /// Optional explicit wire exit direction (unit normal outward from rear of connector).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit_dir: Option<Dir>,
    /// Flip resolved face/axis exit direction.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip_exit: bool,
    /// Straight strain-relief stub length before spline curvature begins (mm).
    #[serde(default = "default_stub_length")]
    pub stub_length: Expr,
    /// Internal strip + connector housing engagement allowance added to BOM cut length (mm).
    #[serde(default = "default_internal_length")]
    pub internal_length: Expr,
    /// Optional plug-in / finger-access mating clearance forward of mating face (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mating_clearance: Option<Expr>,
    /// Optional built-in connector library ID (e.g. `"ring_lug_m5"`, `"molex_microfit_3_0_rcpt"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub connector_id: Option<String>,
    /// Optional mounting/mating pad unit normal (for `FixedAxial`/`TangentToPad` DRC & lug orientation).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_normal: Option<Dir>,
    /// Optional pin-row unit direction orthogonal to `exit_dir` (for rotated `FixedAxial` headers).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub row_dir: Option<Dir>,
    /// Electrical and catalog metadata synced with WireViz.
    #[serde(default)]
    pub meta: ConnectorMeta,
}

impl Walk for HarnessPortSpec {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        f(("Stub length", &self.stub_length, Kind::Length, ExprRole::Input));
        f(("Internal length", &self.internal_length, Kind::Length, ExprRole::Input));
        if let Some(mc) = &self.mating_clearance {
            f(("Mating clearance", mc, Kind::Length, ExprRole::Input));
        }
        if let Some(d) = &self.exit_dir {
            d.walk_exprs(f);
        }
        if let Some(pn) = &self.pad_normal {
            pn.walk_exprs(f);
        }
        if let Some(rd) = &self.row_dir {
            rd.walk_exprs(f);
        }
        self.anchor.walk_exprs(f);
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        f(("Stub length", &mut self.stub_length, Kind::Length, ExprRole::Input));
        f(("Internal length", &mut self.internal_length, Kind::Length, ExprRole::Input));
        if let Some(mc) = &mut self.mating_clearance {
            f(("Mating clearance", mc, Kind::Length, ExprRole::Input));
        }
        if let Some(d) = &mut self.exit_dir {
            d.walk_exprs_mut(f);
        }
        if let Some(pn) = &mut self.pad_normal {
            pn.walk_exprs_mut(f);
        }
        if let Some(rd) = &mut self.row_dir {
            rd.walk_exprs_mut(f);
        }
        self.anchor.walk_exprs_mut(f);
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        self.anchor.walk_refs(f);
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        self.anchor.walk_refs_mut(f);
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        self.anchor.walk_geometry(f);
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        self.anchor.walk_geometry_mut(f);
    }
}

/// Route Guide R-Point feature specification (`FeatureKind::HarnessClip`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HarnessClipSpec {
    /// Human/BOM clip tag, e.g. `"CLIP_SPINE_LOWER"`.
    pub tag: String,
    /// Persistent geometric anchor (bore center, face, point, datum, etc.).
    pub anchor: GeoRef,
    /// Optional explicit body name owning the clip (ignored within pass length for clearance).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    /// Optional occurrence path if the clip rides on a placed component instance.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence_path: Vec<u64>,
    /// Optional pass-through axis direction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<Dir>,
    /// Straight pass-through length along `axis` (mm).
    #[serde(default = "default_zero_expr")]
    pub pass_length: Expr,
    /// Maximum allowed bundle OD inside this clip/grommet (mm).
    #[serde(default = "default_max_bundle_od")]
    pub max_bundle_od: Expr,
    /// Normal offset from anchor surface to bundle centerline (mm).
    #[serde(default = "default_zero_expr")]
    pub normal_offset: Expr,
    /// True if clip mechanically clamps the bundle for strain relief (checked on dynamic segments).
    #[serde(default)]
    pub is_strain_relief: bool,
    /// Optional routing zone label (e.g. `"Z_KNEE_FOLD_DYNAMIC"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zone: Option<String>,
    /// Physical restraint hardware category (defaults to `PClamp` for backwards compatibility).
    #[serde(default)]
    pub clip_kind: ClipKind,
    /// Optional explicit standoff height from mounting surface to clamp ear / base (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub standoff_mm: Option<f64>,
    /// Optional P-clamp center to hole distance in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub catalog_c_mm: Option<f64>,
    /// Optional driver radius in mm, subject to the washer minimum.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driver_radius_mm: Option<f64>,
}

impl Walk for HarnessClipSpec {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        f(("Pass length", &self.pass_length, Kind::Length, ExprRole::Input));
        f(("Max bundle OD", &self.max_bundle_od, Kind::Length, ExprRole::Input));
        f(("Normal offset", &self.normal_offset, Kind::Length, ExprRole::Input));
        if let Some(a) = &self.axis {
            a.walk_exprs(f);
        }
        self.anchor.walk_exprs(f);
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        f(("Pass length", &mut self.pass_length, Kind::Length, ExprRole::Input));
        f(("Max bundle OD", &mut self.max_bundle_od, Kind::Length, ExprRole::Input));
        f(("Normal offset", &mut self.normal_offset, Kind::Length, ExprRole::Input));
        if let Some(a) = &mut self.axis {
            a.walk_exprs_mut(f);
        }
        self.anchor.walk_exprs_mut(f);
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        self.anchor.walk_refs(f);
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        self.anchor.walk_refs_mut(f);
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        self.anchor.walk_geometry(f);
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        self.anchor.walk_geometry_mut(f);
    }
}

/// Parametric 3D point used by branch and waypoint nodes inside a `HarnessRoute`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RoutePoint {
    /// Fixed or parametric position in component/world coordinates.
    Position { pos: Position },
    /// Resolved from a persistent `GeoRef` plus optional world offset.
    Geo {
        anchor: GeoRef,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        offset: Option<Position>,
    },
}

impl Walk for RoutePoint {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        match self {
            Self::Position { pos } => pos.walk_exprs(f),
            Self::Geo { anchor, offset } => {
                anchor.walk_exprs(f);
                if let Some(off) = offset {
                    off.walk_exprs(f);
                }
            }
        }
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        match self {
            Self::Position { pos } => pos.walk_exprs_mut(f),
            Self::Geo { anchor, offset } => {
                anchor.walk_exprs_mut(f);
                if let Some(off) = offset {
                    off.walk_exprs_mut(f);
                }
            }
        }
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        if let Self::Geo { anchor, .. } = self {
            anchor.walk_refs(f);
        }
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        if let Self::Geo { anchor, .. } = self {
            anchor.walk_refs_mut(f);
        }
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        match self {
            Self::Position { pos } => pos.walk_geometry(f),
            Self::Geo { anchor, offset } => {
                anchor.walk_geometry(f);
                if let Some(off) = offset {
                    off.walk_geometry(f);
                }
            }
        }
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        match self {
            Self::Position { pos } => pos.walk_geometry_mut(f),
            Self::Geo { anchor, offset } => {
                anchor.walk_geometry_mut(f);
                if let Some(off) = offset {
                    off.walk_geometry_mut(f);
                }
            }
        }
    }
}

/// Kind of node inside a `HarnessRoute` graph.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RouteNodeKind {
    /// References a `HarnessPort` by refdes and/or feature ID.
    Port {
        refdes: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        feature: Option<FeatureId>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        occurrence_path: Vec<u64>,
    },
    /// References a `HarnessClip` by tag and/or feature ID.
    Clip {
        tag: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        feature: Option<FeatureId>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        occurrence_path: Vec<u64>,
    },
    /// Y/T breakout branch node.
    Branch {
        position: RoutePoint,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tangent: Option<Dir>,
    },
    /// Free 3D waypoint.
    Waypoint { position: RoutePoint },
}

/// Node specification in a `HarnessRoute`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RouteNodeSpec {
    /// Unique node identifier within the route.
    pub id: String,
    /// Node semantics.
    #[serde(flatten)]
    pub kind: RouteNodeKind,
}

impl Walk for RouteNodeSpec {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        match &self.kind {
            RouteNodeKind::Branch { position, tangent } => {
                position.walk_exprs(f);
                if let Some(t) = tangent {
                    t.walk_exprs(f);
                }
            }
            RouteNodeKind::Waypoint { position } => position.walk_exprs(f),
            RouteNodeKind::Port { .. } | RouteNodeKind::Clip { .. } => {}
        }
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        match &mut self.kind {
            RouteNodeKind::Branch { position, tangent } => {
                position.walk_exprs_mut(f);
                if let Some(t) = tangent {
                    t.walk_exprs_mut(f);
                }
            }
            RouteNodeKind::Waypoint { position } => position.walk_exprs_mut(f),
            RouteNodeKind::Port { .. } | RouteNodeKind::Clip { .. } => {}
        }
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        match &self.kind {
            RouteNodeKind::Port { feature: Some(fid), .. } | RouteNodeKind::Clip { feature: Some(fid), .. } => fid.walk_refs(f),
            RouteNodeKind::Branch { position, .. } | RouteNodeKind::Waypoint { position } => position.walk_refs(f),
            RouteNodeKind::Port { feature: None, .. } | RouteNodeKind::Clip { feature: None, .. } => {}
        }
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        match &mut self.kind {
            RouteNodeKind::Port { feature: Some(fid), .. } | RouteNodeKind::Clip { feature: Some(fid), .. } => fid.walk_refs_mut(f),
            RouteNodeKind::Branch { position, .. } | RouteNodeKind::Waypoint { position } => position.walk_refs_mut(f),
            RouteNodeKind::Port { feature: None, .. } | RouteNodeKind::Clip { feature: None, .. } => {}
        }
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        match &self.kind {
            RouteNodeKind::Branch { position, .. } | RouteNodeKind::Waypoint { position } => position.walk_geometry(f),
            RouteNodeKind::Port { .. } | RouteNodeKind::Clip { .. } => {}
        }
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        match &mut self.kind {
            RouteNodeKind::Branch { position, .. } | RouteNodeKind::Waypoint { position } => position.walk_geometry_mut(f),
            RouteNodeKind::Port { .. } | RouteNodeKind::Clip { .. } => {}
        }
    }
}

/// Segment specification in a `HarnessRoute`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RouteSegmentSpec {
    /// Segment ID (e.g. `"seg_fold_trunk"`).
    pub id: String,
    /// Start node ID.
    pub from: String,
    /// End node ID.
    pub to: String,
    /// Ordered interior clip tags passed through along this segment.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clips: Vec<String>,
    /// Ordered interior free 3D waypoints.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub waypoints: Vec<RoutePoint>,
    /// Optional protective covering.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub covering: Option<CoveringSpec>,
    /// Slack percentage (e.g. `"5"` -> 5%).
    #[serde(default = "default_slack_percent")]
    pub slack_percent: Expr,
    /// Extra service-loop allowance (mm).
    #[serde(default = "default_zero_expr")]
    pub extra_length: Expr,
    /// Minimum bend radius multiplier (`R_min >= min_bend_factor * OD`).
    #[serde(default = "default_min_bend_factor")]
    pub min_bend_factor: Expr,
    /// Optional absolute minimum bend radius floor (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_bend_radius_floor: Option<Expr>,
    /// Optional explicit fallback bundle OD (mm) when no wires are assigned from netlist.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fallback_od: Option<Expr>,
    /// True if segment crosses a dynamic / moving joint.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub is_dynamic: bool,
    /// Optional conductor lay / twist mode (`auto`, `parallel`, `twisted`, `braided`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lay_mode: Option<WireLayMode>,
}

impl Walk for RouteSegmentSpec {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        f(("Slack %", &self.slack_percent, Kind::Unitless, ExprRole::Input));
        f(("Extra length", &self.extra_length, Kind::Length, ExprRole::Input));
        f(("Min bend factor", &self.min_bend_factor, Kind::Unitless, ExprRole::Input));
        if let Some(floor) = &self.min_bend_radius_floor {
            f(("Min bend radius", floor, Kind::Length, ExprRole::Input));
        }
        if let Some(od) = &self.fallback_od {
            f(("Bundle OD", od, Kind::Length, ExprRole::Input));
        }
        for wp in &self.waypoints {
            wp.walk_exprs(f);
        }
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        f(("Slack %", &mut self.slack_percent, Kind::Unitless, ExprRole::Input));
        f(("Extra length", &mut self.extra_length, Kind::Length, ExprRole::Input));
        f(("Min bend factor", &mut self.min_bend_factor, Kind::Unitless, ExprRole::Input));
        if let Some(floor) = &mut self.min_bend_radius_floor {
            f(("Min bend radius", floor, Kind::Length, ExprRole::Input));
        }
        if let Some(od) = &mut self.fallback_od {
            f(("Bundle OD", od, Kind::Length, ExprRole::Input));
        }
        for wp in &mut self.waypoints {
            wp.walk_exprs_mut(f);
        }
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        for wp in &self.waypoints {
            wp.walk_refs(f);
        }
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        for wp in &mut self.waypoints {
            wp.walk_refs_mut(f);
        }
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        for wp in &self.waypoints {
            wp.walk_geometry(f);
        }
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        for wp in &mut self.waypoints {
            wp.walk_geometry_mut(f);
        }
    }
}

/// Complete 3D Harness Route feature specification (`FeatureKind::HarnessRoute`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HarnessRouteSpec {
    /// Harness name, e.g. `"H_SPINE_UMBILICAL"`.
    pub name: String,
    /// Graph nodes (ports, clips, branches, waypoints).
    pub nodes: Vec<RouteNodeSpec>,
    /// Bundle segments connecting nodes.
    pub segments: Vec<RouteSegmentSpec>,
    /// Optional subset of WireViz cable IDs assigned to this harness route.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub netlist_filter: Option<Vec<String>>,
    /// Optional override for large-bundle packing factor (`n >= 4`, default `1.25`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub packing_factor: Option<Expr>,
    /// Wire rendering mode (`individual` sweeps every physical wire + separate sheathing; `bundle` sweeps 1 tube per segment).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wire_mode: Option<WireRenderMode>,
    /// Outer sheathing display mode (`solid`, `translucent`, `peeled`, `hidden`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sheath_mode: Option<SheathDisplayMode>,
    /// Sheathing end-retraction distance (mm) when `sheath_mode == peeled` (defaults to `50 mm` when unset or `0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sheath_peel_mm: Option<Expr>,
}

impl Walk for HarnessRouteSpec {
    fn walk_exprs<'a>(&'a self, f: &mut dyn FnMut(ExprItem<'a>)) {
        for n in &self.nodes {
            n.walk_exprs(f);
        }
        for s in &self.segments {
            s.walk_exprs(f);
        }
        if let Some(pf) = &self.packing_factor {
            f(("Packing factor", pf, Kind::Unitless, ExprRole::Input));
        }
        if let Some(peel) = &self.sheath_peel_mm {
            f(("Sheath peel", peel, Kind::Length, ExprRole::Input));
        }
    }

    fn walk_exprs_mut<'a>(&'a mut self, f: &mut dyn FnMut(ExprItemMut<'a>)) {
        for n in &mut self.nodes {
            n.walk_exprs_mut(f);
        }
        for s in &mut self.segments {
            s.walk_exprs_mut(f);
        }
        if let Some(pf) = &mut self.packing_factor {
            f(("Packing factor", pf, Kind::Unitless, ExprRole::Input));
        }
        if let Some(peel) = &mut self.sheath_peel_mm {
            f(("Sheath peel", peel, Kind::Length, ExprRole::Input));
        }
    }

    fn walk_refs<'a>(&'a self, f: &mut dyn FnMut(RefItem<'a>)) {
        for n in &self.nodes {
            n.walk_refs(f);
        }
        for s in &self.segments {
            s.walk_refs(f);
        }
    }

    fn walk_refs_mut<'a>(&'a mut self, f: &mut dyn FnMut(RefItemMut<'a>)) {
        for n in &mut self.nodes {
            n.walk_refs_mut(f);
        }
        for s in &mut self.segments {
            s.walk_refs_mut(f);
        }
    }

    fn walk_geometry<'a>(&'a self, f: &mut dyn FnMut(GeoItem<'a>)) {
        for n in &self.nodes {
            n.walk_geometry(f);
        }
        for s in &self.segments {
            s.walk_geometry(f);
        }
    }

    fn walk_geometry_mut<'a>(&'a mut self, f: &mut dyn FnMut(GeoItemMut<'a>)) {
        for n in &mut self.nodes {
            n.walk_geometry_mut(f);
        }
        for s in &mut self.segments {
            s.walk_geometry_mut(f);
        }
    }
}

/// Evaluated world-frame connector port stored on [`crate::ModelState`].
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedHarnessPort {
    /// Owning feature ID.
    pub feature_id: u64,
    /// Owning component ID.
    pub component: u64,
    /// Connector refdes.
    pub refdes: String,
    /// Optional occurrence path.
    pub occurrence_path: Vec<u64>,
    /// World origin (mm).
    pub world_origin: Vec3,
    /// Unit wire exit direction in world frame.
    pub world_exit_dir: Vec3,
    /// Straight stub length (mm).
    pub stub_length_mm: f64,
    /// Internal engagement allowance (mm).
    pub internal_length_mm: f64,
    /// Optional plug-in / finger-access withdrawal clearance along exit axis (mm).
    pub mating_clearance_mm: Option<f64>,
    /// Optional built-in connector library ID.
    pub connector_id: Option<String>,
    /// Optional world-frame mounting/mating pad unit normal.
    pub world_pad_normal: Option<Vec3>,
    /// Optional world-frame pin-row unit direction orthogonal to `world_exit_dir`.
    pub world_row_dir: Option<Vec3>,
    /// Optional owning body name (ignored during clearance checks near port).
    pub owner_body: Option<String>,
    /// Connector metadata.
    pub meta: ConnectorMeta,
}

/// Evaluated world-frame routing clip stored on [`crate::ModelState`].
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedHarnessClip {
    /// Owning feature ID.
    pub feature_id: u64,
    /// Owning component ID.
    pub component: u64,
    /// Clip tag.
    pub tag: String,
    /// Optional occurrence path.
    pub occurrence_path: Vec<u64>,
    /// World center position (mm).
    pub world_origin: Vec3,
    /// Optional pass-through unit axis in world frame.
    pub world_axis: Option<Vec3>,
    /// Straight pass-through length (mm).
    pub pass_length_mm: f64,
    /// Max allowed bundle OD (mm).
    pub max_bundle_od_mm: f64,
    /// Strain-relief clamp flag.
    pub is_strain_relief: bool,
    /// Optional zone label.
    pub zone: Option<String>,
    /// Optional owning body name.
    pub owner_body: Option<String>,
    /// Physical restraint hardware category.
    pub clip_kind: ClipKind,
    /// Evaluated normal offset from anchor surface to bundle centerline (mm).
    pub normal_offset_mm: f64,
    /// Optional explicit standoff height from mounting surface to clamp ear / base (mm).
    pub standoff_mm: Option<f64>,
    /// Optional P-clamp center to hole distance in mm.
    pub catalog_c_mm: Option<f64>,
    /// Optional driver radius in mm, subject to the washer minimum.
    pub driver_radius_mm: Option<f64>,
    /// Optional resolved anchor face outward unit normal in world frame.
    pub world_surface_normal: Option<Vec3>,
    /// Optional resolved anchor face contact point in world frame (mm).
    pub world_surface_point: Option<Vec3>,
}

/// Machine-readable reason why a covered segment's outer sheath solid failed to emit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "reason", rename_all = "snake_case")]
pub enum SheathFailureReason {
    EmptyPacking,
    TooShort { arc_length_mm: f64, min_mm: f64 },
    HasCusp,
    BendRadiusTooTight { min_radius_mm: f64, required_mm: f64 },
    TrimmedEmpty { arc_length_mm: f64, trim_start_mm: f64, trim_end_mm: f64 },
    SweepFailed { r_inner_mm: f64, r_outer_mm: f64 },
    CuffFailed,
}

impl SheathFailureReason {
    /// Stable snake_case diagnostic code matching the serde tag.
    pub fn code(&self) -> &'static str {
        match self {
            Self::EmptyPacking => "empty_packing",
            Self::TooShort { .. } => "too_short",
            Self::HasCusp => "has_cusp",
            Self::BendRadiusTooTight { .. } => "bend_radius_too_tight",
            Self::TrimmedEmpty { .. } => "trimmed_empty",
            Self::SweepFailed { .. } => "sweep_failed",
            Self::CuffFailed => "cuff_failed",
        }
    }

    /// Human-readable diagnostic detail including exact numeric thresholds.
    pub fn detail(&self) -> String {
        match self {
            Self::EmptyPacking => "no packed wires in segment cross-section".into(),
            Self::TooShort { arc_length_mm, min_mm } => {
                format!("segment arc length {arc_length_mm:.2} mm < minimum {min_mm:.2} mm")
            }
            Self::HasCusp => "segment centerline has a geometric cusp".into(),
            Self::BendRadiusTooTight { min_radius_mm, required_mm } => {
                format!("segment bend radius {min_radius_mm:.2} mm <= required {required_mm:.2} mm")
            }
            Self::TrimmedEmpty { arc_length_mm, trim_start_mm, trim_end_mm } => {
                format!(
                    "sheath trimmed empty (arc_length={arc_length_mm:.2} mm, trim_start={trim_start_mm:.2} mm, trim_end={trim_end_mm:.2} mm)"
                )
            }
            Self::SweepFailed { r_inner_mm, r_outer_mm } => {
                format!("annular sheath sweep failed (r_inner={r_inner_mm:.2} mm, r_outer={r_outer_mm:.2} mm)")
            }
            Self::CuffFailed => "peeled sheath termination cuff sweep failed".into(),
        }
    }
}

/// Interior station of a successfully swept covering. The radius is a probe hint only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SheathProbe {
    /// Center of the emitted path at half its arc length.
    pub center: Vec3,
    /// Unit direction of the path at the probe.
    pub tangent: Vec3,
    /// Planned outer radius, in millimeters.
    pub radius_mm: f64,
}

/// Evaluated 3D harness route stored on [`crate::ModelState`].
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedHarnessRoute {
    /// Owning feature ID.
    pub feature_id: u64,
    /// Harness name.
    pub name: String,
    /// Resolved world-frame graph nodes.
    pub nodes: BTreeMap<String, ResolvedNode>,
    /// Evaluated exact spline segments.
    pub segments: Vec<EvaluatedSegment>,
    /// Routed logical wires assigned to this harness.
    pub routed_wires: Vec<RoutedWire>,
    /// Evaluated individual physical wire paths (populated in `WireRenderMode::Individual` when netlist has wires).
    pub wires: Vec<EvaluatedWire>,
    /// Effective wire render mode used during evaluation.
    pub wire_mode: WireRenderMode,
    /// Effective outer sheathing display mode.
    pub sheath_mode: SheathDisplayMode,
    /// All named B-Rep bodies created for this harness (wires/segments + sheaths + clips/boots/collars).
    pub bodies: Vec<String>,
    /// Swept wire/bundle solid bodies (checked by `harness.check` clearance DRC).
    pub segment_bodies: Vec<String>,
    /// Swept outer sheathing sleeve bodies (`<harness>:sheath_<seg_id>`).
    pub sheath_bodies: Vec<String>,
    /// Interior station by segment, after retreat and joint laps.
    pub sheath_probes: BTreeMap<String, SheathProbe>,
    /// Covered segment IDs whose outer sheath solid failed to emit in individual-wire mode.
    pub failed_sheath_segments: BTreeSet<String>,
    /// Explicit failure reason for every segment in `failed_sheath_segments` (1:1 key sync).
    pub sheath_failures: BTreeMap<String, SheathFailureReason>,
    /// Individual wires that failed to emit a validated B-Rep solid (`wire_id -> diagnostic reason`).
    pub failed_wires: BTreeMap<String, String>,
    /// Visual harness hardware bodies (P-clamp rings, grommet collars, connector & breakout boots).
    pub hardware_bodies: Vec<String>,
    /// Per-route mounting decisions, rebuilt with clip bodies and never persisted as design input.
    pub clip_mounts: BTreeMap<String, ClipMountContext>,
    /// Localized port termination contact zones `(world_center, radius_mm)` where shallow
    /// face seating against an owning PCB/bulkhead is expected (never exempts solid overlaps).
    pub contact_zones: Vec<(Vec3, f64)>,
    /// Clip-scoped restraint contact zones `(clip_tag, world_center, radius_mm)` used strictly
    /// against each clip's validated host body during positive-clearance near-miss checks.
    pub clip_contact_zones: Vec<(String, Vec3, f64)>,
    /// Owning chassis bodies of referenced ports/clips (retained for provenance metadata).
    pub anchor_bodies: Vec<String>,
}
