//! SolidCraft wiring and cable harness feature maths.
//!
//! Pure feature math on plain values (`cad-values`, `solidcraft-math`, `solidcraft-geom`) with
//! exact Bézier curvature certification (`bend_check`), automatic bundle outer-diameter sizing
//! (`bundle_od`), 3D tangent-clamped harness trees (`spline_graph`), electrical/mechanical DRC
//! (`drc`), 1:1 2D nailboard flattening and `paper::Scene` emission (`nailboard`,
//! `nailboard_scene`), and step-by-step builder instructions (`build_guide`).

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]

pub mod auto_route;
pub mod bend_check;
pub mod build_guide;
pub mod bundle_od;
pub mod connector_library;
pub mod drc;
pub mod nailboard;
pub mod nailboard_scene;
pub mod netlist;
pub mod spline_graph;
pub mod wire_packing;
pub mod wire_table;

/// Why a harness operation refuses its input.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{operation}: {reason}")]
pub struct HarnessError {
    /// The operation that refused.
    pub operation: &'static str,
    /// Human-readable cause and fitting bound where applicable.
    pub reason: String,
}

impl HarnessError {
    /// Construct a typed refusal.
    pub fn new(operation: &'static str, reason: impl Into<String>) -> Self {
        Self { operation, reason: reason.into() }
    }
}

/// A harness helper's result.
pub type Result<T> = std::result::Result<T, HarnessError>;
