//! Built-in standard robotics & aerospace Connector & Crimp Contact Catalog (Layer 2a).
//!
//! Single source of truth for connector mating rules, wire-exit kinematics (`FixedAxial` vs
//! `TangentToPad`), default strain-relief stub & service clearances, and crimp-contact AWG/OD
//! windows so `harness.port.create` auto-populates safe defaults and `harness.check` catches
//! illegal wire gauges, oversized insulation ODs, and non-tangent ring-lug exits automatically.
//!
//! All tables use static slices (`&[...]`), keeping compatibility with `xtask lists`.

use serde::{Deserialize, Serialize};

use crate::netlist::{ConnectorMeta, ContactPlating};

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

/// Look up a built-in connector library entry by exact ID (case-insensitive).
pub fn lookup_connector(id: &str) -> Option<&'static ConnectorLibraryEntry> {
    let key = id.trim();
    if key.is_empty() {
        return None;
    }
    CONNECTOR_LIBRARY.iter().find(|e| e.id.eq_ignore_ascii_case(key))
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
        if low.contains("3/8") || low.contains("6005") {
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
