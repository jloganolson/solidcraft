//! Exact small-N circular bundle outer-diameter (OD) packing and covering calculations.
//!
//! Uses exact circumscribed circle packing factors for small counts:
//! - `n = 1`: `k(1) = 1.0`
//! - `n = 2`: `k(2) = sqrt(2)` (gives exact `2*d` bounding circle for two equal wires)
//! - `n = 3`: `k(3) = (1 + 2/sqrt(3)) / sqrt(3) ≈ 1.2440169` (exact `2.1547*d` circumscribed OD)
//! - `n >= 4`: `k(n) = 1.25` (default practical braided/taped circular bundle factor)

use serde::{Deserialize, Serialize};

use crate::wire_table::{InsulationType, WireGauge, copper_mass_g_per_m, jacket_od_mm, wire_mass_g_per_m};

/// Protective bundle covering applied around a harness segment.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CoveringKind {
    /// Expandable braided PET sleeving (Techflex-style).
    #[default]
    PetBraid,
    /// Split or closed corrugated conduit loom.
    CorrugatedLoom,
    /// Polyolefin or dual-wall adhesive heat-shrink tubing.
    Heatshrink,
    /// Spiral-wrapped Kapton / fabric harness tape.
    Tape,
    /// Extruded PVC / silicone sleeve.
    PvcSleeve,
    /// Custom covering specification.
    Custom,
}

impl CoveringKind {
    /// Default radial wall thickness (mm) if caller omits `wall_mm`.
    pub const fn default_wall_mm(self) -> f64 {
        match self {
            Self::PetBraid => 0.6,
            Self::CorrugatedLoom => 1.5,
            Self::Heatshrink => 0.5,
            Self::Tape => 0.25,
            Self::PvcSleeve => 0.8,
            Self::Custom => 0.5,
        }
    }

    /// Typical linear density per mm of nominal OD (g/m per mm OD).
    pub const fn mass_g_per_m_per_mm_od(self) -> f64 {
        match self {
            Self::PetBraid => 1.4,
            Self::CorrugatedLoom => 2.8,
            Self::Heatshrink => 1.6,
            Self::Tape => 0.7,
            Self::PvcSleeve => 2.2,
            Self::Custom => 1.5,
        }
    }

    /// Recommended minimum bend multiplier floor imposed by the covering itself.
    pub const fn min_bend_factor(self) -> f64 {
        match self {
            // Techflex expandable PET braid & fleece harness tape flex freely down to 2.5× OD.
            Self::PetBraid => 2.5,
            Self::CorrugatedLoom => 5.0,
            Self::Heatshrink => 6.0,
            Self::Tape => 2.5,
            Self::PvcSleeve => 5.0,
            Self::Custom => 4.0,
        }
    }

    /// Human-friendly display label.
    pub const fn label(self) -> &'static str {
        match self {
            Self::PetBraid => "Expandable PET Braid",
            Self::CorrugatedLoom => "Corrugated Loom",
            Self::Heatshrink => "Heat-Shrink Tubing",
            Self::Tape => "Harness Tape",
            Self::PvcSleeve => "PVC Sleeve",
            Self::Custom => "Custom Covering",
        }
    }
}

/// Segment covering specification.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CoveringSpec {
    /// Covering family.
    pub kind: CoveringKind,
    /// Radial wall thickness in millimetres (adds `2 * wall_mm` to bundle OD).
    #[serde(default)]
    pub wall_mm: Option<f64>,
    /// Optional color code or description (e.g. `"BK"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<String>,
    /// Optional manufacturer part number / catalog description.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mpn: Option<String>,
}

impl CoveringSpec {
    /// Effective radial wall thickness in mm (clamped non-negative).
    pub fn effective_wall_mm(&self) -> f64 {
        self.wall_mm.filter(|w| w.is_finite() && *w >= 0.0).unwrap_or_else(|| self.kind.default_wall_mm())
    }
}

/// One physical conductor contributing to a bundle segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BundleWire {
    /// Conductor gauge.
    pub gauge: WireGauge,
    /// Insulation class.
    pub insulation: InsulationType,
    /// Optional explicit outer diameter override (mm).
    pub od_override_mm: Option<f64>,
    /// Whether this conductor carries an individual braided/foil shield.
    pub shielded: bool,
}

impl BundleWire {
    /// Effective outer diameter (mm) including individual shield if present.
    pub fn effective_od_mm(self) -> f64 {
        let base = self.od_override_mm.filter(|d| d.is_finite() && *d > 0.0).unwrap_or_else(|| jacket_od_mm(self.gauge, self.insulation));
        if self.shielded { base + 0.45 } else { base }
    }
}

/// Exact small-N circular packing factor `k_pack(n)`.
pub fn packing_factor(wire_count: usize, large_bundle_factor: Option<f64>) -> f64 {
    match wire_count {
        0 | 1 => 1.0,
        2 => std::f64::consts::SQRT_2,
        3 => (1.0 + 2.0 / 3.0_f64.sqrt()) / 3.0_f64.sqrt(),
        _ => large_bundle_factor.filter(|k| k.is_finite() && *k >= 1.0 && *k <= 2.0).unwrap_or(1.25),
    }
}

/// Result of computing a segment's bundle sizing and linear mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BundleSizing {
    /// Number of conductors in the segment.
    pub wire_count: usize,
    /// Uncovered wire-core bounding diameter (mm).
    pub core_od_mm: f64,
    /// Final outer diameter including covering wall thickness (mm).
    pub bundle_od_mm: f64,
    /// Packing factor applied.
    pub packing_factor: f64,
    /// Copper mass per metre (g/m).
    pub copper_mass_g_per_m: f64,
    /// Total mass per metre including insulation and covering (g/m).
    pub total_mass_g_per_m: f64,
}

/// Compute exact bundle OD and linear mass for a set of wires and optional covering.
///
/// If `wires` is empty, `fallback_od_mm` (defaulting to `4.0 mm` if unset) is used as the core OD.
pub fn compute_bundle_sizing(
    wires: &[BundleWire],
    covering: Option<&CoveringSpec>,
    large_bundle_factor: Option<f64>,
    fallback_od_mm: Option<f64>,
) -> BundleSizing {
    let wall = covering.map_or(0.0, CoveringSpec::effective_wall_mm);
    if wires.is_empty() {
        let core = fallback_od_mm.filter(|d| d.is_finite() && *d > 0.1).unwrap_or(4.0);
        let od = core + 2.0 * wall;
        let cover_mass = covering.map_or(0.0, |c| c.kind.mass_g_per_m_per_mm_od() * od);
        return BundleSizing {
            wire_count: 0,
            core_od_mm: core,
            bundle_od_mm: od,
            packing_factor: 1.0,
            copper_mass_g_per_m: 0.0,
            total_mass_g_per_m: cover_mass,
        };
    }

    let k = packing_factor(wires.len(), large_bundle_factor);
    let sum_d_sq: f64 = wires
        .iter()
        .map(|w| {
            let d = w.effective_od_mm();
            d * d
        })
        .sum();
    let max_d: f64 = wires.iter().map(|w| w.effective_od_mm()).fold(0.0_f64, f64::max);
    // Exact bounding diameter for n=2 is d1 + d2; using k(2)*sqrt(d1^2+d2^2) is >= d1+d2 for equal wires
    // and we ensure core_od is always at least max_d (and d1+d2 for n=2).
    let core_od_mm = if wires.len() == 2 {
        let d0 = wires[0].effective_od_mm();
        let d1 = wires[1].effective_od_mm();
        (k * sum_d_sq.sqrt()).max(d0 + d1)
    } else {
        (k * sum_d_sq.sqrt()).max(max_d)
    };

    let bundle_od_mm = core_od_mm + 2.0 * wall;
    let copper_mass_g_per_m: f64 = wires.iter().map(|w| copper_mass_g_per_m(w.gauge)).sum();
    let wire_mass: f64 = wires
        .iter()
        .map(|w| {
            let base = wire_mass_g_per_m(w.gauge, w.insulation, w.od_override_mm);
            if w.shielded { base + 4.5 } else { base }
        })
        .sum();
    let cover_mass = covering.map_or(0.0, |c| c.kind.mass_g_per_m_per_mm_od() * bundle_od_mm);

    BundleSizing {
        wire_count: wires.len(),
        core_od_mm,
        bundle_od_mm,
        packing_factor: k,
        copper_mass_g_per_m,
        total_mass_g_per_m: wire_mass + cover_mass,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(d: f64) -> BundleWire {
        BundleWire { gauge: WireGauge::Awg(22), insulation: InsulationType::Silicone, od_override_mm: Some(d), shielded: false }
    }

    #[test]
    fn exact_small_n_packing_factors() {
        let s1 = compute_bundle_sizing(&[w(2.0)], None, None, None);
        assert!((s1.core_od_mm - 2.0).abs() < 1e-9);

        let s2 = compute_bundle_sizing(&[w(2.0), w(2.0)], None, None, None);
        assert!((s2.core_od_mm - 4.0).abs() < 1e-9);

        let s3 = compute_bundle_sizing(&[w(2.0), w(2.0), w(2.0)], None, None, None);
        // Exact circumscribed diameter of 3 touching circles of diameter 2 is 2 * (1 + 2/sqrt(3)) ≈ 4.309401
        let expected_3 = 2.0 * (1.0 + 2.0 / 3.0_f64.sqrt());
        assert!((s3.core_od_mm - expected_3).abs() < 1e-6);

        let s4 = compute_bundle_sizing(&[w(2.0), w(2.0), w(2.0), w(2.0)], None, None, None);
        assert!((s4.core_od_mm - 1.25 * (16.0_f64).sqrt()).abs() < 1e-9);
    }

    #[test]
    fn covering_adds_double_wall_thickness() {
        let cov = CoveringSpec { kind: CoveringKind::PetBraid, wall_mm: Some(0.8), color: Some("BK".into()), mpn: None };
        let s = compute_bundle_sizing(&[w(2.0), w(2.0)], Some(&cov), None, None);
        assert!((s.bundle_od_mm - (4.0 + 1.6)).abs() < 1e-9);
    }
}
