//! Built-in standard robotics & aerospace Connector & Crimp Contact Catalog (Layer 2a).
//!
//! Single source of truth for connector mating rules, wire-exit kinematics (`FixedAxial` vs
//! `TangentToPad`), default strain-relief stub & service clearances, and crimp-contact AWG/OD
//! windows so `harness.port.create` auto-populates safe defaults and `harness.check` catches
//! illegal wire gauges, oversized insulation ODs, and non-tangent ring-lug exits automatically.
//!
//! All tables use static slices (`&[...]`), keeping compatibility with `xtask lists`.

use std::sync::{OnceLock, RwLock};

use serde::{Deserialize, Serialize};

use crate::netlist::{ConnectorMeta, ContactPlating};
use crate::{HarnessError, Result};

/// Wire-exit kinematic constraint relative to the connector's mounting/mating pad normal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortExitMode {
    /// Wire exits colinearly along `pad_normal` (shrouded headers, plugs, KF301, SB50, XT60/90, spades).
    FixedAxial,
    /// Wire exits perpendicular/tangent to `pad_normal` (flat bolted ring lugs on M4/M5/M8/3/8" studs).
    TangentToPad,
}

/// Connector gender / physical style.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConnectorGender {
    /// Female receptacle housing.
    Receptacle,
    /// Male plug housing.
    Plug,
    /// Board-mounted shrouded pin header.
    Header,
    /// Genderless hermaphroditic housing (e.g. Anderson SB50).
    Genderless,
    /// Bolted ring-tongue terminal.
    RingLug,
    /// Screw-clamp PCB terminal block.
    TerminalBlock,
    /// Bootlace ferrule pin.
    Ferrule,
    /// Fixed factory flying-lead strain-relief grommet.
    FixedLead,
}

/// One approved crimp contact / terminal SKU and its legal conductor AWG & jacket OD window.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct CrimpContactSpec {
    /// Manufacturer part number (or standard DIN/ring-lug class code).
    pub mpn: &'static str,
    /// Thickest legal AWG (numerically smallest AWG, e.g. `20` for 20–24 AWG).
    pub awg_min: u8,
    /// Thinnest legal AWG (numerically largest AWG, e.g. `24` for 20–24 AWG).
    pub awg_max: u8,
    /// Maximum legal wire insulation outer diameter (mm) accepted by insulation grip / cavity.
    pub max_od_mm: f64,
    /// Contact surface plating.
    pub plating: ContactPlating,
}

/// Built-in connector family specification.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ConnectorLibraryEntry {
    /// Canonical stable library ID (e.g. `"molex_microfit_3_0_rcpt"`, `"ring_lug_m5"`).
    pub id: &'static str,
    /// Human-readable connector family name.
    pub family: &'static str,
    /// Gender / physical termination style.
    pub gender: ConnectorGender,
    /// Legal mating library IDs.
    pub mating_ids: &'static [&'static str],
    /// Default contact surface plating.
    pub default_plating: ContactPlating,
    /// Wire-exit kinematic rule relative to `pad_normal`.
    pub exit_mode: PortExitMode,
    /// Default minimum straight strain-relief stub length before bending (mm).
    pub min_stub_mm: f64,
    /// Default axial plug-in / withdrawal clearance (mm; `0.0` for bolted lugs).
    pub mating_clearance_mm: f64,
    /// Default overhead wrench / screwdriver access clearance along `pad_normal` (mm; `0.0` if none).
    pub wrench_clearance_mm: f64,
    /// Approved crimp contacts / termination ranges.
    pub crimp_contacts: &'static [CrimpContactSpec],
}

impl ConnectorLibraryEntry {
    /// Overall legal AWG span `(thickest_awg_min, thinnest_awg_max)` across all approved contacts.
    pub fn awg_range(&self) -> Option<(u8, u8)> {
        let mut lo = u8::MAX;
        let mut hi = 0_u8;
        for c in self.crimp_contacts {
            lo = lo.min(c.awg_min);
            hi = hi.max(c.awg_max);
        }
        (lo <= hi).then_some((lo, hi))
    }

    /// True if at least one approved crimp contact accepts conductor gauge `awg`.
    pub fn accepts_awg(&self, awg: u8) -> bool {
        self.crimp_contacts.iter().any(|c| awg >= c.awg_min && awg <= c.awg_max)
    }

    /// Maximum legal wire jacket OD (mm) among approved crimp contacts accepting `awg`.
    pub fn max_od_for_awg(&self, awg: u8) -> Option<f64> {
        let mut best: Option<f64> = None;
        for c in self.crimp_contacts {
            if awg >= c.awg_min && awg <= c.awg_max {
                best = Some(best.map_or(c.max_od_mm, |b| b.max(c.max_od_mm)));
            }
        }
        best
    }

    /// Default terminal MPN (first listed crimp contact).
    pub fn default_terminal_mpn(&self) -> Option<&'static str> {
        self.crimp_contacts.first().map(|c| c.mpn)
    }
}

/// Standard built-in robotics/V2 connector & crimp contact library.
pub const CONNECTOR_LIBRARY: &[ConnectorLibraryEntry] = &[
    ConnectorLibraryEntry {
        id: "molex_microfit_3_0_rcpt",
        family: "Molex Micro-Fit 3.0 Receptacle",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["molex_microfit_3_0_plug", "molex_microfit_3_0_hdr"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 18.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "43030-0001", awg_min: 20, awg_max: 24, max_od_mm: 1.85, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43030-0004", awg_min: 26, awg_max: 30, max_od_mm: 1.27, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43030-0007", awg_min: 18, awg_max: 18, max_od_mm: 1.85, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "molex_microfit_3_0_plug",
        family: "Molex Micro-Fit 3.0 Plug",
        gender: ConnectorGender::Plug,
        mating_ids: &["molex_microfit_3_0_rcpt"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 18.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "43031-0001", awg_min: 20, awg_max: 24, max_od_mm: 1.85, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43031-0004", awg_min: 26, awg_max: 30, max_od_mm: 1.27, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43031-0007", awg_min: 18, awg_max: 18, max_od_mm: 1.85, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "molex_microfit_3_0_hdr",
        family: "Molex Micro-Fit 3.0 PCB Header",
        gender: ConnectorGender::Header,
        mating_ids: &["molex_microfit_3_0_rcpt"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 18.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "43030-0001", awg_min: 20, awg_max: 24, max_od_mm: 1.85, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43030-0004", awg_min: 26, awg_max: 30, max_od_mm: 1.27, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "43030-0007", awg_min: 18, awg_max: 18, max_od_mm: 1.85, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "molex_minifit_bmi_rcpt",
        family: "Molex Mini-Fit BMI Receptacle",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["molex_minifit_bmi_plug"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 12.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "39-00-0038", awg_min: 18, awg_max: 24, max_od_mm: 3.10, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "39-00-0077", awg_min: 16, awg_max: 16, max_od_mm: 3.10, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "39-00-0046", awg_min: 22, awg_max: 28, max_od_mm: 1.80, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "molex_minifit_bmi_plug",
        family: "Molex Mini-Fit BMI Plug",
        gender: ConnectorGender::Plug,
        mating_ids: &["molex_minifit_bmi_rcpt"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 12.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "39-00-0040", awg_min: 18, awg_max: 24, max_od_mm: 3.10, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "39-00-0079", awg_min: 16, awg_max: 16, max_od_mm: 3.10, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "39-00-0047", awg_min: 22, awg_max: 28, max_od_mm: 1.80, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "jst_gh",
        family: "JST GH 1.25mm",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["jst_gh"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 6.0,
        mating_clearance_mm: 12.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "SSHL-002T-P0.2", awg_min: 26, awg_max: 30, max_od_mm: 1.05, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "jst_ph",
        family: "JST PH 2.0mm",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["jst_ph"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 6.0,
        mating_clearance_mm: 14.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "SPH-002T-P0.5S", awg_min: 24, awg_max: 30, max_od_mm: 1.50, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "jst_eh",
        family: "JST EH 2.5mm",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["jst_eh"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 7.0,
        mating_clearance_mm: 15.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "SEH-001T-P0.6", awg_min: 22, awg_max: 30, max_od_mm: 1.90, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "kf301_5mm",
        family: "KF301 5.0mm Screw Terminal Block",
        gender: ConnectorGender::TerminalBlock,
        mating_ids: &["din46228_ferrule"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 14.0,
        wrench_clearance_mm: 20.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "DIN46228-14-24", awg_min: 14, awg_max: 24, max_od_mm: 3.60, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "ring_lug_m4",
        family: "M4 Bolted Ring Lug",
        gender: ConnectorGender::RingLug,
        mating_ids: &["ring_lug_m4"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::TangentToPad,
        min_stub_mm: 10.0,
        mating_clearance_mm: 0.0,
        wrench_clearance_mm: 22.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "0191930200", awg_min: 8, awg_max: 8, max_od_mm: 6.80, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "RING-M4-10-12", awg_min: 10, awg_max: 12, max_od_mm: 5.80, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "RING-M4-14-16", awg_min: 14, awg_max: 16, max_od_mm: 4.30, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "RING-M4-18-22", awg_min: 18, awg_max: 22, max_od_mm: 3.30, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "ring_lug_m5",
        family: "M5 Bolted Ring Lug",
        gender: ConnectorGender::RingLug,
        mating_ids: &["ring_lug_m5"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::TangentToPad,
        min_stub_mm: 12.0,
        mating_clearance_mm: 0.0,
        wrench_clearance_mm: 24.0,
        crimp_contacts: &[
            CrimpContactSpec { mpn: "RING-M5-8-12", awg_min: 8, awg_max: 12, max_od_mm: 7.00, plating: ContactPlating::Tin },
            CrimpContactSpec { mpn: "RING-M5-14-16", awg_min: 14, awg_max: 16, max_od_mm: 4.40, plating: ContactPlating::Tin },
        ],
    },
    ConnectorLibraryEntry {
        id: "ring_lug_m8",
        family: "M8 Heavy-Duty Ring Lug",
        gender: ConnectorGender::RingLug,
        mating_ids: &["ring_lug_m8"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::TangentToPad,
        min_stub_mm: 14.0,
        mating_clearance_mm: 0.0,
        wrench_clearance_mm: 30.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "RING-M8-4-10", awg_min: 4, awg_max: 10, max_od_mm: 9.80, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "ring_lug_3_8",
        family: "3/8\" Heavy-Duty Ring Lug",
        gender: ConnectorGender::RingLug,
        mating_ids: &["ring_lug_3_8"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::TangentToPad,
        min_stub_mm: 14.0,
        mating_clearance_mm: 0.0,
        wrench_clearance_mm: 32.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "RING-38-4-10", awg_min: 4, awg_max: 10, max_od_mm: 9.80, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "amass_xt60",
        family: "Amass XT60 High-Current Connector",
        gender: ConnectorGender::Plug,
        mating_ids: &["amass_xt60"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 12.0,
        mating_clearance_mm: 22.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "XT60-SOLDER", awg_min: 10, awg_max: 16, max_od_mm: 6.00, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "amass_xt90",
        family: "Amass XT90 High-Current Connector",
        gender: ConnectorGender::Plug,
        mating_ids: &["amass_xt90"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 14.0,
        mating_clearance_mm: 26.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "XT90-SOLDER", awg_min: 8, awg_max: 12, max_od_mm: 7.40, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "anderson_sb50",
        family: "Anderson Powerpole SB50",
        gender: ConnectorGender::Genderless,
        mating_ids: &["anderson_sb50"],
        default_plating: ContactPlating::Silver,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 16.0,
        mating_clearance_mm: 35.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "5900-BK", awg_min: 6, awg_max: 12, max_od_mm: 8.60, plating: ContactPlating::Silver }],
    },
    ConnectorLibraryEntry {
        id: "spade_187",
        family: "0.187\" Quick-Disconnect Spade",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["spade_187"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 10.0,
        mating_clearance_mm: 18.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "SPADE-187-14-22", awg_min: 14, awg_max: 22, max_od_mm: 3.90, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "barrel_5525",
        family: "5.5x2.5mm DC Barrel Plug",
        gender: ConnectorGender::Plug,
        mating_ids: &["barrel_5525"],
        default_plating: ContactPlating::Nickel,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 10.0,
        mating_clearance_mm: 20.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "BARREL-5525-16-22", awg_min: 16, awg_max: 22, max_od_mm: 4.20, plating: ContactPlating::Nickel }],
    },
    ConnectorLibraryEntry {
        id: "din46228_ferrule",
        family: "DIN 46228 Insulated Ferrule",
        gender: ConnectorGender::Ferrule,
        mating_ids: &["kf301_5mm"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 12.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "DIN46228-10-24", awg_min: 10, awg_max: 24, max_od_mm: 5.00, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "flying_lead_grommet",
        family: "Flying-Lead Strain-Relief Grommet",
        gender: ConnectorGender::FixedLead,
        mating_ids: &[],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 10.0,
        mating_clearance_mm: 0.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "FLYING-LEAD-12-28", awg_min: 12, awg_max: 28, max_od_mm: 9.00, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "bullet_4mm",
        family: "4.0mm Gold Bullet Phase Connector",
        gender: ConnectorGender::Plug,
        mating_ids: &["bullet_4mm"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 12.0,
        mating_clearance_mm: 20.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "BULLET-4MM-10-16", awg_min: 10, awg_max: 16, max_od_mm: 5.80, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "pin_header_254",
        family: "2.54mm Pitch Pin Header / Dupont",
        gender: ConnectorGender::Header,
        mating_ids: &["pin_header_254"],
        default_plating: ContactPlating::Tin,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 8.0,
        mating_clearance_mm: 14.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "DUPONT-22-28", awg_min: 22, awg_max: 28, max_od_mm: 1.75, plating: ContactPlating::Tin }],
    },
    ConnectorLibraryEntry {
        id: "usb_c",
        family: "USB Type-C Data/Power Receptacle",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["usb_c"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 14.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "USB-C-CABLE", awg_min: 20, awg_max: 32, max_od_mm: 5.50, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "usb_a",
        family: "USB Type-A Host Receptacle",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["usb_a"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 16.0,
        mating_clearance_mm: 28.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "USB-A-CABLE", awg_min: 20, awg_max: 30, max_od_mm: 5.80, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "rj45",
        family: "RJ45 8P8C Ethernet Jack",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["rj45"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 18.0,
        mating_clearance_mm: 30.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "CAT6A-8P8C", awg_min: 22, awg_max: 28, max_od_mm: 6.50, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "hdmi",
        family: "HDMI Type-A Video Connector",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["hdmi"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 18.0,
        mating_clearance_mm: 30.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "HDMI-CABLE", awg_min: 24, awg_max: 32, max_od_mm: 7.50, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "displayport",
        family: "DisplayPort Video Connector",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["displayport"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 18.0,
        mating_clearance_mm: 30.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "DP-CABLE", awg_min: 24, awg_max: 32, max_od_mm: 7.50, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "sma",
        family: "SMA 50-Ohm RF Coax Connector",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["sma"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 14.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 16.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "SMA-RG174-LMR100", awg_min: 22, awg_max: 30, max_od_mm: 5.00, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "rp_sma",
        family: "RP-SMA 50-Ohm Wi-Fi RF Connector",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["rp_sma"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 14.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 16.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "RPSMA-LMR100", awg_min: 22, awg_max: 30, max_od_mm: 5.00, plating: ContactPlating::Gold }],
    },
    ConnectorLibraryEntry {
        id: "fakra_z",
        family: "FAKRA-Z Automotive GMSL Coax",
        gender: ConnectorGender::Receptacle,
        mating_ids: &["fakra_z"],
        default_plating: ContactPlating::Gold,
        exit_mode: PortExitMode::FixedAxial,
        min_stub_mm: 14.0,
        mating_clearance_mm: 24.0,
        wrench_clearance_mm: 0.0,
        crimp_contacts: &[CrimpContactSpec { mpn: "FAKRA-Z-COAX", awg_min: 22, awg_max: 30, max_od_mm: 4.50, plating: ContactPlating::Gold }],
    },
];

/// Owned crimp contact specification (used for both built-in and runtime user-loaded connectors).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OwnedCrimpContactSpec {
    /// Manufacturer part number (or standard DIN/ring-lug class code).
    pub mpn: String,
    /// Thickest legal AWG (numerically smallest AWG, e.g. `20` for 20–24 AWG).
    pub awg_min: u8,
    /// Thinnest legal AWG (numerically largest AWG, e.g. `24` for 20–24 AWG).
    pub awg_max: u8,
    /// Maximum legal wire insulation outer diameter (mm) accepted by insulation grip / cavity.
    pub max_od_mm: f64,
    /// Contact surface plating.
    #[serde(default = "default_tin_plating")]
    pub plating: ContactPlating,
}

fn default_tin_plating() -> ContactPlating {
    ContactPlating::Tin
}

fn default_fixed_axial() -> PortExitMode {
    PortExitMode::FixedAxial
}

fn default_min_stub() -> f64 {
    8.0
}

fn default_mating_clearance() -> f64 {
    15.0
}

/// User-supplied custom connector family entry loaded at runtime from JSON (`harness.library.load`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CustomConnectorSpec {
    /// Canonical stable library ID (e.g. `"deutsch_dt06_4s"`, `"amphenol_at06_2s"`).
    pub id: String,
    /// Human-readable connector family name.
    pub family: String,
    /// Gender / physical termination style.
    pub gender: ConnectorGender,
    /// Legal mating library IDs.
    #[serde(default)]
    pub mating_ids: Vec<String>,
    /// Default contact surface plating.
    #[serde(default = "default_tin_plating")]
    pub default_plating: ContactPlating,
    /// Wire-exit kinematic rule relative to `pad_normal`.
    #[serde(default = "default_fixed_axial")]
    pub exit_mode: PortExitMode,
    /// Default minimum straight strain-relief stub length before bending (mm).
    #[serde(default = "default_min_stub")]
    pub min_stub_mm: f64,
    /// Default axial plug-in / withdrawal clearance (mm; `0.0` for bolted lugs).
    #[serde(default = "default_mating_clearance")]
    pub mating_clearance_mm: f64,
    /// Default overhead wrench / screwdriver access clearance along `pad_normal` (mm; `0.0` if none).
    #[serde(default)]
    pub wrench_clearance_mm: f64,
    /// Approved crimp contacts / termination ranges.
    #[serde(default)]
    pub crimp_contacts: Vec<OwnedCrimpContactSpec>,
}

/// Resolved connector library entry (unified view over built-in static and runtime custom entries).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ResolvedConnectorEntry {
    pub id: String,
    pub family: String,
    pub gender: ConnectorGender,
    pub mating_ids: Vec<String>,
    pub default_plating: ContactPlating,
    pub exit_mode: PortExitMode,
    pub min_stub_mm: f64,
    pub mating_clearance_mm: f64,
    pub wrench_clearance_mm: f64,
    pub crimp_contacts: Vec<OwnedCrimpContactSpec>,
    /// `"builtin"` or `"custom"`.
    pub source: String,
}

impl ResolvedConnectorEntry {
    /// Convert a built-in static library entry into an owned resolved entry.
    pub fn from_static(e: &ConnectorLibraryEntry) -> Self {
        Self {
            id: e.id.to_string(),
            family: e.family.to_string(),
            gender: e.gender,
            mating_ids: e.mating_ids.iter().map(|s| (*s).to_string()).collect(),
            default_plating: e.default_plating,
            exit_mode: e.exit_mode,
            min_stub_mm: e.min_stub_mm,
            mating_clearance_mm: e.mating_clearance_mm,
            wrench_clearance_mm: e.wrench_clearance_mm,
            crimp_contacts: e
                .crimp_contacts
                .iter()
                .map(|c| OwnedCrimpContactSpec {
                    mpn: c.mpn.to_string(),
                    awg_min: c.awg_min,
                    awg_max: c.awg_max,
                    max_od_mm: c.max_od_mm,
                    plating: c.plating,
                })
                .collect(),
            source: "builtin".into(),
        }
    }

    /// Overall legal AWG span `(thickest_awg_min, thinnest_awg_max)` across all approved contacts.
    pub fn awg_range(&self) -> Option<(u8, u8)> {
        let mut lo = u8::MAX;
        let mut hi = 0_u8;
        for c in &self.crimp_contacts {
            lo = lo.min(c.awg_min);
            hi = hi.max(c.awg_max);
        }
        (lo <= hi).then_some((lo, hi))
    }

    /// True if at least one approved crimp contact accepts conductor gauge `awg`.
    pub fn accepts_awg(&self, awg: u8) -> bool {
        self.crimp_contacts.iter().any(|c| awg >= c.awg_min && awg <= c.awg_max)
    }

    /// Maximum legal wire jacket OD (mm) among approved crimp contacts accepting `awg`.
    pub fn max_od_for_awg(&self, awg: u8) -> Option<f64> {
        let mut best: Option<f64> = None;
        for c in &self.crimp_contacts {
            if awg >= c.awg_min && awg <= c.awg_max {
                best = Some(best.map_or(c.max_od_mm, |b| b.max(c.max_od_mm)));
            }
        }
        best
    }

    /// Default terminal MPN (first listed crimp contact).
    pub fn default_terminal_mpn(&self) -> Option<&str> {
        self.crimp_contacts.first().map(|c| c.mpn.as_str())
    }
}

fn custom_registry() -> &'static RwLock<Vec<ResolvedConnectorEntry>> {
    static REGISTRY: OnceLock<RwLock<Vec<ResolvedConnectorEntry>>> = OnceLock::new();
    REGISTRY.get_or_init(|| RwLock::new(Vec::new()))
}

/// Register project-local custom connector entries into the runtime catalog.
///
/// Validates every entry, replaces any existing custom entry with matching case-insensitive `id`,
/// and returns `(loaded_count, total_custom_count, loaded_ids)`.
pub fn register_custom_connectors(entries: Vec<CustomConnectorSpec>, replace: bool) -> Result<(usize, usize, Vec<String>)> {
    let mut validated: Vec<ResolvedConnectorEntry> = Vec::with_capacity(entries.len());
    let mut ids: Vec<String> = Vec::with_capacity(entries.len());
    for spec in entries {
        let id = spec.id.trim().to_string();
        let family = spec.family.trim().to_string();
        if id.is_empty() {
            return Err(HarnessError::new("harness.library.load", "custom connector `id` must be non-empty"));
        }
        if family.is_empty() {
            return Err(HarnessError::new("harness.library.load", format!("custom connector `{id}` requires a non-empty `family`")));
        }
        if !spec.min_stub_mm.is_finite() || spec.min_stub_mm < 0.0 || spec.min_stub_mm > 200.0 {
            return Err(HarnessError::new("harness.library.load", format!("custom connector `{id}` has invalid `min_stub_mm`")));
        }
        if !spec.mating_clearance_mm.is_finite() || spec.mating_clearance_mm < 0.0 || spec.mating_clearance_mm > 500.0 {
            return Err(HarnessError::new("harness.library.load", format!("custom connector `{id}` has invalid `mating_clearance_mm`")));
        }
        if !spec.wrench_clearance_mm.is_finite() || spec.wrench_clearance_mm < 0.0 || spec.wrench_clearance_mm > 500.0 {
            return Err(HarnessError::new("harness.library.load", format!("custom connector `{id}` has invalid `wrench_clearance_mm`")));
        }
        for c in &spec.crimp_contacts {
            if c.mpn.trim().is_empty() {
                return Err(HarnessError::new("harness.library.load", format!("custom connector `{id}` has a crimp contact with empty `mpn`")));
            }
            if c.awg_min > c.awg_max {
                return Err(HarnessError::new(
                    "harness.library.load",
                    format!("custom connector `{id}` contact `{}` has awg_min ({}) > awg_max ({})", c.mpn, c.awg_min, c.awg_max),
                ));
            }
            if !c.max_od_mm.is_finite() || c.max_od_mm <= 0.0 {
                return Err(HarnessError::new(
                    "harness.library.load",
                    format!("custom connector `{id}` contact `{}` has invalid `max_od_mm`", c.mpn),
                ));
            }
        }
        ids.push(id.clone());
        validated.push(ResolvedConnectorEntry {
            id,
            family,
            gender: spec.gender,
            mating_ids: spec.mating_ids,
            default_plating: spec.default_plating,
            exit_mode: spec.exit_mode,
            min_stub_mm: spec.min_stub_mm,
            mating_clearance_mm: spec.mating_clearance_mm,
            wrench_clearance_mm: spec.wrench_clearance_mm,
            crimp_contacts: spec.crimp_contacts,
            source: "custom".into(),
        });
    }

    let loaded = validated.len();
    let mut guard = custom_registry().write().unwrap_or_else(|e| e.into_inner());
    if replace {
        guard.clear();
    }
    for entry in validated {
        if let Some(existing) = guard.iter_mut().find(|e| e.id.eq_ignore_ascii_case(&entry.id)) {
            *existing = entry;
        } else {
            guard.push(entry);
        }
    }
    let total_custom = guard.len();
    Ok((loaded, total_custom, ids))
}

/// Remove all runtime-loaded custom connector entries (primarily for tests/reset).
pub fn clear_custom_connectors() {
    let mut guard = custom_registry().write().unwrap_or_else(|e| e.into_inner());
    guard.clear();
}

/// Return all available connector entries (custom runtime overrides + built-in catalog).
pub fn all_connectors() -> Vec<ResolvedConnectorEntry> {
    let custom = custom_registry().read().unwrap_or_else(|e| e.into_inner()).clone();
    let mut out: Vec<ResolvedConnectorEntry> = Vec::with_capacity(CONNECTOR_LIBRARY.len() + custom.len());
    for b in CONNECTOR_LIBRARY {
        if !custom.iter().any(|c| c.id.eq_ignore_ascii_case(b.id)) {
            out.push(ResolvedConnectorEntry::from_static(b));
        }
    }
    out.extend(custom);
    out
}

/// Look up a built-in connector library entry by exact ID (case-insensitive).
pub fn lookup_connector(id: &str) -> Option<&'static ConnectorLibraryEntry> {
    let key = id.trim();
    if key.is_empty() {
        return None;
    }
    CONNECTOR_LIBRARY.iter().find(|e| e.id.eq_ignore_ascii_case(key))
}

/// Look up a connector entry by exact ID (case-insensitive), checking runtime custom connectors first
/// and falling back to the built-in static catalog.
pub fn resolve_connector(id: &str) -> Option<ResolvedConnectorEntry> {
    let key = id.trim();
    if key.is_empty() {
        return None;
    }
    {
        let guard = custom_registry().read().unwrap_or_else(|e| e.into_inner());
        if let Some(found) = guard.iter().find(|e| e.id.eq_ignore_ascii_case(key)) {
            return Some(found.clone());
        }
    }
    lookup_connector(key).map(ResolvedConnectorEntry::from_static)
}

/// Best-effort inference across custom runtime connectors and the built-in catalog from free-form [`ConnectorMeta`].
pub fn resolve_connector_from_meta(meta: &ConnectorMeta) -> Option<ResolvedConnectorEntry> {
    let low = format!("{} {} {}", meta.connector_type, meta.mpn, meta.subtype.as_deref().unwrap_or("")).to_ascii_lowercase();
    {
        let guard = custom_registry().read().unwrap_or_else(|e| e.into_inner());
        if let Some(found) = guard.iter().find(|e| {
            let eid = e.id.to_ascii_lowercase();
            let efam = e.family.to_ascii_lowercase();
            (!eid.is_empty() && low.contains(&eid)) || (!efam.is_empty() && low.contains(&efam))
        }) {
            return Some(found.clone());
        }
    }
    infer_connector_from_meta(meta).map(ResolvedConnectorEntry::from_static)
}

/// Best-effort inference of a built-in connector library entry from free-form [`ConnectorMeta`]
/// when no explicit `connector_id` was supplied on a port.
pub fn infer_connector_from_meta(meta: &ConnectorMeta) -> Option<&'static ConnectorLibraryEntry> {
    let low = format!("{} {} {}", meta.connector_type, meta.mpn, meta.subtype.as_deref().unwrap_or("")).to_ascii_lowercase();
    if low.contains("micro-fit") || low.contains("microfit") || low.contains("43025") || low.contains("43020") || low.contains("43045") {
        if low.contains("hdr") || low.contains("header") || low.contains("43045") {
            return lookup_connector("molex_microfit_3_0_hdr");
        }
        if low.contains("plug") || low.contains("male") || low.contains("43020") {
            return lookup_connector("molex_microfit_3_0_plug");
        }
        return lookup_connector("molex_microfit_3_0_rcpt");
    }
    if low.contains("mini-fit bmi") || low.contains("minifit bmi") || low.contains("42474") || low.contains("42475") || low.contains("15-06-008") {
        if low.contains("plug") || low.contains("male") || low.contains("42475") || low.contains("15-06-0085") {
            return lookup_connector("molex_minifit_bmi_plug");
        }
        return lookup_connector("molex_minifit_bmi_rcpt");
    }
    if low.contains("jst-gh") || low.contains("jst gh") || low.contains("ghr-") {
        return lookup_connector("jst_gh");
    }
    if low.contains("jst-ph") || low.contains("jst ph") || low.contains("phr-") {
        return lookup_connector("jst_ph");
    }
    if low.contains("jst-eh") || low.contains("jst eh") || low.contains("ehr-") {
        return lookup_connector("jst_eh");
    }
    if low.contains("kf301") {
        return lookup_connector("kf301_5mm");
    }
    if low.contains("xt90") {
        return lookup_connector("amass_xt90");
    }
    if low.contains("xt60") {
        return lookup_connector("amass_xt60");
    }
    if low.contains("sb50") || low.contains("anderson") {
        return lookup_connector("anderson_sb50");
    }
    if low.contains("spade") || low.contains("187") {
        return lookup_connector("spade_187");
    }
    if low.contains("5525") || low.contains("5.5") && low.contains("barrel") {
        return lookup_connector("barrel_5525");
    }
    if low.contains("ferrule") || low.contains("46228") {
        return lookup_connector("din46228_ferrule");
    }
    if low.contains("ring") || low.contains("lug") || low.contains("stud") {
        if low.contains("3/8") || low.contains("3_8") {
            return lookup_connector("ring_lug_3_8");
        }
        if low.contains("m8") || low.contains("5/16") {
            return lookup_connector("ring_lug_m8");
        }
        if low.contains("m5") {
            return lookup_connector("ring_lug_m5");
        }
        if low.contains("m4") {
            return lookup_connector("ring_lug_m4");
        }
    }
    None
}

/// Known standalone crimp-terminal AWG & optional insulation OD ranges (sorted by MPN).
/// Sources: Molex Micro-Fit 3.0 / Mini-Fit Jr. / VersaKrimp datasheets.
const KNOWN_TERMINAL_SPECS: &[(&str, u8, u8, Option<(f64, f64)>)] = &[
    ("0191930080", 14, 16, None),
    ("0191930082", 14, 16, None),
    ("0191930106", 10, 12, None),
    ("0191930109", 10, 12, None),
    ("0191930200", 8, 8, None),
    ("0191930202", 8, 8, None),
    ("39-00-0038", 18, 24, Some((1.30, 3.10))),
    ("39-00-0039", 18, 24, Some((1.30, 3.10))),
    ("39-00-0040", 18, 24, Some((1.30, 3.10))),
    ("39-00-0041", 18, 24, Some((1.30, 3.10))),
    ("39-00-0046", 22, 28, Some((0.90, 1.80))),
    ("39-00-0047", 22, 28, Some((0.90, 1.80))),
    ("39-00-0048", 22, 28, Some((0.90, 1.80))),
    ("39-00-0049", 22, 28, Some((0.90, 1.80))),
    ("39-00-0077", 16, 16, Some((1.80, 3.10))),
    ("39-00-0078", 16, 16, Some((1.80, 3.10))),
    ("39-00-0079", 16, 16, Some((1.80, 3.10))),
    ("39-00-0080", 16, 16, Some((1.80, 3.10))),
    ("43030-0001", 20, 24, Some((1.42, 1.85))),
    ("43030-0004", 26, 30, Some((0.0, 1.27))),
    ("43030-0007", 18, 18, Some((0.0, 1.85))),
    ("43030-0038", 18, 18, Some((0.0, 1.85))),
    ("43031-0001", 20, 24, Some((1.42, 1.85))),
    ("43031-0004", 26, 30, Some((0.0, 1.27))),
    ("43031-0007", 18, 18, Some((0.0, 1.85))),
    ("43031-0038", 18, 18, Some((0.0, 1.85))),
];

/// Look up `(awg_min, awg_max, optional_od_range_mm)` for a crimp-terminal MPN.
///
/// Checks [`KNOWN_TERMINAL_SPECS`] first, then falls back to [`CONNECTOR_LIBRARY`] and
/// custom registered connectors.
pub fn lookup_terminal_awg_od(mpn: &str) -> Option<(u8, u8, Option<(f64, f64)>)> {
    let needle = mpn.trim();
    if needle.is_empty() {
        return None;
    }
    if let Some(&(_, awg_min, awg_max, od)) = KNOWN_TERMINAL_SPECS.iter().find(|&&(k, _, _, _)| k.eq_ignore_ascii_case(needle)) {
        return Some((awg_min, awg_max, od));
    }
    for entry in CONNECTOR_LIBRARY {
        for c in entry.crimp_contacts {
            if c.mpn.eq_ignore_ascii_case(needle) {
                return Some((c.awg_min, c.awg_max, Some((0.0, c.max_od_mm))));
            }
        }
    }
    if let Ok(guard) = custom_registry().read() {
        for entry in guard.iter() {
            for c in &entry.crimp_contacts {
                if c.mpn.eq_ignore_ascii_case(needle) {
                    return Some((c.awg_min, c.awg_max, Some((0.0, c.max_od_mm))));
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn library_contains_all_twenty_robotics_families() {
        let required = [
            "molex_microfit_3_0_rcpt",
            "molex_microfit_3_0_plug",
            "molex_microfit_3_0_hdr",
            "molex_minifit_bmi_rcpt",
            "molex_minifit_bmi_plug",
            "jst_gh",
            "jst_ph",
            "jst_eh",
            "kf301_5mm",
            "ring_lug_m4",
            "ring_lug_m5",
            "ring_lug_m8",
            "ring_lug_3_8",
            "amass_xt60",
            "amass_xt90",
            "anderson_sb50",
            "spade_187",
            "barrel_5525",
            "din46228_ferrule",
            "flying_lead_grommet",
        ];
        for id in required {
            let entry = lookup_connector(id).unwrap_or_else(|| panic!("missing connector `{id}`"));
            assert!(!entry.crimp_contacts.is_empty(), "`{id}` missing crimp contacts");
        }
        let microfit = lookup_connector("molex_microfit_3_0_rcpt").unwrap();
        assert!(!microfit.accepts_awg(16), "16 AWG must be rejected by Micro-Fit 3.0");
        assert!(microfit.accepts_awg(22), "22 AWG must be accepted by Micro-Fit 3.0");
        let ring = lookup_connector("ring_lug_m5").unwrap();
        assert_eq!(ring.exit_mode, PortExitMode::TangentToPad);
    }
}
