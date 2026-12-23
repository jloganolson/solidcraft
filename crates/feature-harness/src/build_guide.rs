//! Step-by-step "Naive Builder's Guide" generator: turns a SolidCraft 3D harness, WireViz netlist,
//! BOM, and 1:1 nailboard into plain-English assembly & robot-installation instructions (Markdown
//! and standalone printable HTML) so someone with zero prior harness history can buy supplies,
//! build, bench-test, and install the harness onto the robot safely.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use crate::drc::{ClipKind, ClipMountingHole};
use crate::nailboard::FlattenedNailboard;
use crate::netlist::{HarnessBom, HarnessMetadata, HarnessNetlist};
use crate::spline_graph::EvaluatedSegment;
use crate::wire_table::format_color_name;

/// Optional robot-installation context (clips, dynamic joints, nailboard image path, verified frame holes).
#[derive(Clone, Debug, Default)]
pub struct BuildGuideContext {
    /// Relative or display path to the companion 1:1 nailboard file (e.g. `"harness_nailboard.pdf"`).
    pub nailboard_file: Option<String>,
    /// Optional dynamic joint sweep descriptions (e.g. `"Pantograph_Fold (0° to 90°)"`).
    pub moving_joints: Vec<String>,
    /// Extra robot-specific installation notes.
    pub extra_notes: Vec<String>,
    /// Verified frame mounting holes / cutouts (1:1 link to sheet metal DXF / frame CAD).
    pub mounting_holes: Vec<ClipMountingHole>,
    /// Optional map of clip tag -> [`ClipKind`] (defaults to [`ClipKind::PClamp`] when absent).
    pub clip_kinds: BTreeMap<String, ClipKind>,
}

/// Termination hardware family inferred from connector type/MPN.
#[derive(Clone, Copy, PartialEq, Eq)]
enum TerminationStyle {
    Crimp,
    SolderCup,
    ScrewFerrule,
    RingLug,
    ButtSplice,
    WagoLever,
    Bullet,
    QuickDisconnect,
    FactoryPotted,
}

fn infer_termination_style(connector_type: &str, mpn: &str, terminal_mpn: &str) -> TerminationStyle {
    let low = format!("{connector_type} {mpn} {terminal_mpn}").to_ascii_lowercase();
    if low.contains("wago") || low.contains("lever") {
        TerminationStyle::WagoLever
    } else if low.contains("butt") || low.contains("splice") || low.contains("19164-") || low.contains("inline fuse") || low.contains("0fhm") {
        TerminationStyle::ButtSplice
    } else if low.contains("ring lug") || low.contains("redcube") || low.contains("crimp lug") || low.contains("bf1 holder") || low.contains("019193") || low.contains("33462") || low.contains("33463") {
        TerminationStyle::RingLug
    } else if low.contains("bullet") {
        TerminationStyle::Bullet
    } else if low.contains("quick") || low.contains("spade") || low.contains("faston") || low.contains("520151") || low.contains("520183") || low.contains("omron") || low.contains("v-15g") {
        TerminationStyle::QuickDisconnect
    } else if low.contains("potted") || low.contains("flying lead") || low.contains("factory") || low.contains("hub motor") || low.contains("integral-axle") || low.contains("hollow-axle") {
        TerminationStyle::FactoryPotted
    } else if low.contains("xb4") || low.contains("screw") || low.contains("ferrule") || low.contains("terminal block") || low.contains("kf301") {
        TerminationStyle::ScrewFerrule
    } else if low.contains("xt60") || low.contains("xt30") || low.contains("xt90") || low.contains("barrel") || low.contains("solder") {
        TerminationStyle::SolderCup
    } else {
        TerminationStyle::Crimp
    }
}

/// Infer required hand tools from the actual connectors, gauges, and coverings in this harness.
fn infer_required_tools(bom: &HarnessBom) -> Vec<&'static str> {
    let mut tools = vec![
        "Wire cutters (flush diagonal cutters) and metric ruler/tape measure",
        "Wire stripper covering all gauges in this harness",
        "Digital multimeter (continuity / beep mode + ohms) — REQUIRED before plugging into the robot",
        "Label maker or heat-shrink wire markers + fine Sharpie",
        "Wide-format 1:1 print (or 100% poster-tiled print) + painter's tape + cardboard/plywood board for the nailboard",
    ];

    let mut has_heavy_lug = false;
    let mut has_micro_crimp = false;
    let mut has_solder = false;
    let mut has_screw = false;
    let mut has_heat_cover = !bom.coverings.is_empty();

    for w in &bom.wires {
        if w.gauge.starts_with("8 ") || w.gauge.starts_with("10 ") || w.gauge.starts_with("6 ") {
            has_heavy_lug = true;
        }
    }
    for c in &bom.connectors {
        match infer_termination_style(&c.connector_type, &c.mpn, &c.terminal_mpn) {
            TerminationStyle::SolderCup | TerminationStyle::Bullet => has_solder = true,
            TerminationStyle::ScrewFerrule => has_screw = true,
            TerminationStyle::RingLug => has_heavy_lug = true,
            TerminationStyle::ButtSplice => has_heat_cover = true,
            TerminationStyle::Crimp | TerminationStyle::QuickDisconnect => has_micro_crimp = true,
            TerminationStyle::WagoLever | TerminationStyle::FactoryPotted => {}
        }
        let low = format!("{} {}", c.connector_type, c.mpn).to_ascii_lowercase();
        if low.contains("ring lug") || low.contains("crimp lug") || low.contains("stud") || low.contains("sb50") {
            has_heavy_lug = true;
        }
        if low.contains("heatshrink") {
            has_heat_cover = true;
        }
    }

    if has_micro_crimp {
        tools.push("Open-barrel precision crimper (e.g., Engineer PA-09 / PA-24 or Molex hand crimper) for Molex/JST pins");
        tools.push("Pin extraction tool / fine tweezers (in case a pin goes into the wrong cavity)");
    }
    if has_solder {
        tools.push("Temperature-controlled soldering iron (≥60 W, chisel tip), rosin-core Sn/Cu solder & helping-hands vise (for XT60/barrel solder cups)");
    }
    if has_screw {
        tools.push("Bootlace ferrule crimper + #1 Phillips/Pozidriv torque screwdriver (0.8–1.2 N·m) for screw-clamp terminal blocks");
    }
    if has_heavy_lug {
        tools.push("Heavy-duty hex/indent lug crimper (8–10 AWG) for ring lugs / Anderson SB50 contacts");
    }
    if has_heat_cover {
        tools.push("Heat gun (or hot-air station) for heat-shrink boots & hot-knife/lighter to seal PET braid ends");
    }
    tools
}

/// Generate a complete, plain-English Markdown step-by-step build & robot installation guide.
pub fn generate_build_guide_markdown(
    harness_name: &str,
    meta: &HarnessMetadata,
    netlist: &HarnessNetlist,
    bom: &HarnessBom,
    segments: &[EvaluatedSegment],
    flat: Option<&FlattenedNailboard>,
    ctx: &BuildGuideContext,
) -> String {
    let mut md = String::new();
    let title = if !meta.title.is_empty() { meta.title.as_str() } else { harness_name };
    let _ = writeln!(md, "# Step-by-Step Wire Harness Build & Install Guide: {title}\n");
    if !meta.pn.is_empty() || !meta.revision.is_empty() {
        let _ = writeln!(
            md,
            "- **Harness:** `{harness_name}`  |  **Part Number:** `{}`  |  **Rev:** `{}`",
            if meta.pn.is_empty() { harness_name } else { meta.pn.as_str() },
            if meta.revision.is_empty() { "A" } else { meta.revision.as_str() }
        );
    }
    let _ = writeln!(
        md,
        "- **Totals:** {} cut wires · {} connectors · {} segments · Estimated mass **{:.1} g** (copper {:.1} g)",
        bom.wires.len(),
        bom.connectors.len(),
        segments.len(),
        bom.total_harness_mass_g,
        bom.total_copper_mass_g
    );
    let _ = writeln!(md, "- **Workmanship Standard:** IPC/WHMA-A-620 Class 2\n");

    // -------------------------------------------------------------------------
    // Section 0: Supplies & Tools Checklist
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## 0. Before You Start — Supplies & Tools Checklist\n");
    let _ = writeln!(md, "### Tools Needed");
    for tool in infer_required_tools(bom) {
        let _ = writeln!(md, "- [ ] {tool}");
    }
    let _ = writeln!(md);

    let _ = writeln!(md, "### Wire Stock to Buy / Pull from Bench (includes 10% cutting margin)");
    if bom.wire_spools.is_empty() {
        let _ = writeln!(md, "- *(No logical wires assigned yet — import a WireViz netlist first.)*\n");
    } else {
        let _ = writeln!(md, "| Done | Gauge | Color | Recommended Wire Spec | # Cuts | Total Cut (mm) | Buy At Least (m) |");
        let _ = writeln!(md, "|---|---|---|---|---:|---:|---:|");
        for sp in &bom.wire_spools {
            let _ = writeln!(
                md,
                "| [ ] | {} | {} | {} | {} | {:.0} | **{:.1} m** |",
                sp.gauge, sp.color_name, sp.ul_style, sp.wire_count, sp.total_cut_length_mm, sp.purchase_length_m
            );
        }
        let _ = writeln!(md);
    }

    let _ = writeln!(md, "### Connectors & Crimp Terminals");
    if bom.connectors.is_empty() {
        let _ = writeln!(md, "- *(No connectors recorded.)*\n");
    } else {
        let _ = writeln!(md, "| Done | RefDes | Description | MPN | Terminal MPN | Populated Pins | Plating |");
        let _ = writeln!(md, "|---|---|---|---|---|---:|---|");
        for c in &bom.connectors {
            let _ = writeln!(
                md,
                "| [ ] | `{}` | {} | `{}` | {} | {}/{} | {} |",
                c.refdes,
                if c.connector_type.is_empty() { "-" } else { c.connector_type.as_str() },
                if c.mpn.is_empty() { "TBD" } else { c.mpn.as_str() },
                if c.terminal_mpn.is_empty() { "Per housing spec" } else { c.terminal_mpn.as_str() },
                c.populated_pins,
                c.pincount,
                if c.plating.is_empty() { "-" } else { c.plating.as_str() }
            );
        }
        let _ = writeln!(md);
    }

    if !bom.coverings.is_empty() {
        let _ = writeln!(md, "### Protective Sleeving & Heat-Shrink Boots");
        let _ = writeln!(md, "| Done | Segment | Covering | MPN | Color | Nominal ID (mm) | Cut Length (mm) |");
        let _ = writeln!(md, "|---|---|---|---|---|---:|---:|");
        for cov in &bom.coverings {
            let _ = writeln!(
                md,
                "| [ ] | `{}` | {} | {} | {} | Ø{:.0} mm | {:.0} mm |",
                cov.segment_id,
                cov.covering_kind,
                if cov.mpn.is_empty() { "-" } else { cov.mpn.as_str() },
                cov.color,
                cov.nominal_id_mm,
                cov.cut_length_mm
            );
        }
        let _ = writeln!(md);
    }

    // List all P-clamps / mounting guides referenced by segments so Step 0 is a complete shop shopping list.
    let mut clamp_rows: Vec<(String, String, f64, bool)> = Vec::new();
    let mut seen_clamps_bom = BTreeSet::new();
    for seg in segments {
        for cs in &seg.clip_stations {
            if seen_clamps_bom.insert(cs.tag.clone()) {
                clamp_rows.push((cs.tag.clone(), seg.id.clone(), seg.sizing.bundle_od_mm, cs.is_strain_relief));
            }
        }
    }
    if !clamp_rows.is_empty() {
        let mut kind_counts: BTreeMap<ClipKind, usize> = BTreeMap::new();
        for (tag, _, _, _) in &clamp_rows {
            let kind = ctx
                .clip_kinds
                .get(tag)
                .copied()
                .or_else(|| ctx.mounting_holes.iter().find(|h| &h.clip_tag == tag).map(|h| h.clip_kind))
                .unwrap_or(ClipKind::PClamp);
            *kind_counts.entry(kind).or_insert(0) += 1;
        }
        let bolted_count = kind_counts.get(&ClipKind::PClamp).copied().unwrap_or(0);
        let _ = writeln!(md, "### Wire Restraints & Strain-Relief Mounting Hardware");
        let _ = writeln!(
            md,
            "*Total restraints: **{}** ({} bolted M4 P-clamps, {} tool-free / integrated / grommet).*\n",
            clamp_rows.len(),
            bolted_count,
            clamp_rows.len().saturating_sub(bolted_count)
        );
        let _ = writeln!(md, "| Done | Clip Tag | Restraint Kind | Segment | Bundle OD | Recommended Hardware | Strain Relief |");
        let _ = writeln!(md, "|---|---|---|---|---:|---|---|");
        for (tag, seg_id, od, sr) in clamp_rows {
            let kind = ctx
                .clip_kinds
                .get(&tag)
                .copied()
                .or_else(|| ctx.mounting_holes.iter().find(|h| h.clip_tag == tag).map(|h| h.clip_kind))
                .unwrap_or(ClipKind::PClamp);
            let clamp_id = (od + 0.5).ceil().max(6.0);
            let grom_bore = (od + 3.0).ceil().max(8.0);
            let hw = match kind {
                ClipKind::PClamp => format!("Ø{clamp_id:.0} mm EPDM-cushioned 304 SS P-clamp (e.g. McMaster 3225T) + M4 bolt"),
                ClipKind::PrintedSaddle => "Integral ASA/PETG-CF printed U-saddle + Nylon 6/6 zip-tie (0 bolts)".into(),
                ClipKind::FirTree => "Ø6.5 mm push-mount fir-tree cable tie (e.g. HellermannTyton T50RFT6, 0 bolts)".into(),
                ClipKind::ZipTieBridge => "Dual 4.5×2.0 mm sheet-metal laser slots + Nylon 6/6 zip-tie (0 bolts)".into(),
                ClipKind::Grommet => format!("Snap-in EPDM/Heyco grommet for Ø{grom_bore:.0} mm panel bore (0 bolts)"),
            };
            let _ = writeln!(
                md,
                "| [ ] | `{tag}` | {} | `{seg_id}` | Ø{od:.1} mm | {hw} | {} |",
                kind.display_label(),
                if sr { "Yes (lock snugly)" } else { "Guide" }
            );
        }
        let _ = writeln!(md);
    }

    // -------------------------------------------------------------------------
    // Step 1: Print & Verify 1:1 Nailboard
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 1 — Print & Set Up the 1:1 Nailboard Template\n");
    if let Some(ref file) = ctx.nailboard_file {
        let _ = writeln!(md, "1. Print **`{file}`** at **100% / Actual Size** (turn OFF \"Fit to Page\" in your PDF viewer!).");
    } else {
        let _ = writeln!(md, "1. Export and print the 1:1 nailboard PDF at **100% / Actual Size** (turn OFF \"Fit to Page\").");
    }
    if let Some(f) = flat {
        let span_w = (f.bbox_max[0] - f.bbox_min[0]).abs();
        let span_h = (f.bbox_max[1] - f.bbox_min[1]).abs();
        if span_w > 270.0 || span_h > 200.0 {
            let _ = writeln!(
                md,
                "   - *Sheet note:* Harness footprint is **{span_w:.0} × {span_h:.0} mm** (larger than US Letter/A4). Print 1:1 on a 36″/A0 wide-format plotter **or** use PDF Reader **Poster Mode (100% tile)** and tape pages together aligning the border lines."
            );
        }
    }
    let _ = writeln!(
        md,
        "2. **Verify Scale:** Measure the printed `CALIBRATION BAR` with a ruler — it MUST read **100.0 mm** (±1 mm). If not, reprint at 100% scale."
    );
    let _ = writeln!(
        md,
        "3. Tape the sheet flat onto a piece of cardboard or plywood, and push thumbtacks/nails at each `BREAKOUT` circle and connector corner so branches stay aligned while you route.\n"
    );

    // -------------------------------------------------------------------------
    // Step 2: Cut, Strip & Label Every Wire
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 2 — Cut, Strip & Label Every Wire\n");
    let _ = writeln!(
        md,
        "Cut every wire cleanly to the exact `Cut Length (mm)` below (already includes 3D path length, flex slack, and connector strip allowance), then slip a printed label near **both ends**:\n"
    );
    if bom.wires.is_empty() {
        let _ = writeln!(md, "- *(No wires in BOM.)*\n");
    } else {
        let _ = writeln!(md, "| Done | Wire ID | Gauge | Color | Cut Length (mm) | Strip A / B (mm) | End A | End B | Label Text |");
        let _ = writeln!(md, "|---|---|---|---|---:|---:|---|---|---|");
        for w in &bom.wires {
            let _ = writeln!(
                md,
                "| [ ] | `{}` | {} | {} | **{:.0} mm** | {:.1} / {:.1} | `{}:{}` ({}) | `{}:{}` ({}) | `{}` |",
                w.wire_id,
                w.gauge,
                format_color_name(&w.color),
                w.cut_length_mm,
                w.strip_a_mm,
                w.strip_b_mm,
                w.from_refdes,
                w.from_pin,
                w.from_pin_label,
                w.to_refdes,
                w.to_pin,
                w.to_pin_label,
                w.label_text
            );
        }
        let _ = writeln!(md);
    }

    // -------------------------------------------------------------------------
    // Step 3: Critical Pre-Crimp Order-of-Operations Warning
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 3 — STOP! Slide Sleeving & Heat-Shrink On BEFORE Crimping End #2\n");
    let _ = writeln!(
        md,
        "> **Golden Rule of Harness Building:** Once you crimp housings onto *both* ends of a bundle, you can no longer slide closed PET braid or heat-shrink tubing over the connectors!"
    );
    let _ = writeln!(md, "> 1. Crimp and populate **one** connector end first (e.g., the trunk connector).");
    let _ = writeln!(
        md,
        "> 2. Lay the wires along the 1:1 nailboard, bundle them into their segments, and slide all **PET braided sleeving** and **breakout heat-shrink boots** on now."
    );
    let _ = writeln!(md, "> 3. Only *after* all sleeving and boots are on the wires, crimp and insert the second connector ends!\n");

    // -------------------------------------------------------------------------
    // Step 4: Connector-by-Connector Pin Insertion Map
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 4 — Crimp & Populate Each Connector (Pin by Pin)\n");
    let _ = writeln!(
        md,
        "For every crimp terminal: strip cleanly without nicking copper strands, crimp conductor wings onto bare copper and insulation wings onto the jacket, insert into the rear of the housing until you hear/feel a sharp **click**, then give a **gentle tug test** to verify it cannot back out.\n"
    );

    let mut pins_by_connector: BTreeMap<String, Vec<(u32, String, String, String, String)>> = BTreeMap::new();
    for w in &bom.wires {
        pins_by_connector.entry(w.from_refdes.clone()).or_default().push((
            w.from_pin,
            w.from_pin_label.clone(),
            w.wire_id.clone(),
            w.gauge.clone(),
            format_color_name(&w.color),
        ));
        pins_by_connector.entry(w.to_refdes.clone()).or_default().push((
            w.to_pin,
            w.to_pin_label.clone(),
            w.wire_id.clone(),
            w.gauge.clone(),
            format_color_name(&w.color),
        ));
    }
    for (refdes, mut rows) in pins_by_connector {
        rows.sort_by_key(|r| r.0);
        let meta_c = netlist.connectors.get(&refdes);
        let mpn_info = meta_c.map(|c| format!(" — {} (`{}`)", c.meta.connector_type, c.meta.mpn)).unwrap_or_default();
        let term_mpn = meta_c.and_then(|c| c.meta.terminal_mpn.as_deref()).unwrap_or("");
        let style = meta_c
            .map(|c| infer_termination_style(&c.meta.connector_type, &c.meta.mpn, term_mpn))
            .unwrap_or(TerminationStyle::Crimp);
        let _ = writeln!(md, "### Connector `{refdes}`{mpn_info}");
        match style {
            TerminationStyle::Crimp => {
                let _ = writeln!(md, "- **Orientation check:** Locate the molded **Pin 1 triangle/dot** on the housing rear before inserting pins.");
                if !term_mpn.is_empty() {
                    let _ = writeln!(md, "- **Crimp terminal:** `{term_mpn}` — insert until latch clicks, then tug-test.");
                }
                if let Some(c) = meta_c
                    && let Some(p) = c.meta.plating
                {
                    let _ = writeln!(md, "- **Plating check:** Use **{}** crimp contacts only (never mix Tin and Gold).", p.label());
                }
            }
            TerminationStyle::SolderCup => {
                let _ = writeln!(
                    md,
                    "- **Termination (Solder Cup):** Pre-slide heat-shrink tubing onto each lead BEFORE soldering! Verify **+ / −** (or **Center-Positive** on DC barrels) polarity markings, tin cup & wire, solder cleanly with zero stray strands, and shrink insulation over each joint."
                );
            }
            TerminationStyle::ScrewFerrule => {
                let _ = writeln!(
                    md,
                    "- **Termination (Screw Clamp + Ferrule):** Crimp insulated bootlace ferrules (`{}`) onto stripped ends, insert fully into the screw-clamp cavities, and torque to **0.8–1.2 N·m** (#1 Phillips/Pozidriv).",
                    if term_mpn.is_empty() { "per wire gauge" } else { term_mpn }
                );
            }
            TerminationStyle::RingLug => {
                let _ = writeln!(
                    md,
                    "- **Termination (Ring Lug):** Strip bare copper cleanly, crimp closed-barrel ring lug (`{}`) with proper hex/indent die, tug-test, and seal barrel neck with adhesive-lined heat-shrink (install protective boot on battery lugs).",
                    if term_mpn.is_empty() { "per stud & wire AWG" } else { term_mpn }
                );
            }
            TerminationStyle::ButtSplice => {
                let _ = writeln!(
                    md,
                    "- **Termination (Inline Heat-Shrink Butt Splice):** Strip both the harness wire and fuse-holder lead, insert fully into adhesive-lined Perma-Seal splice (`{}`), crimp cleanly with insulated-terminal die, tug-test, and shrink with a heat gun until sealant flows at both ends.",
                    if term_mpn.is_empty() { "per wire AWG" } else { term_mpn }
                );
            }
            TerminationStyle::WagoLever => {
                let _ = writeln!(
                    md,
                    "- **Termination (WAGO Lever-Nut):** Strip **11 mm** bare copper (NO ferrule needed), lift orange lever to 90°, insert conductor fully to the stop, snap lever down flush, and verify conductor visibility through the test window."
                );
            }
            TerminationStyle::Bullet => {
                let _ = writeln!(
                    md,
                    "- **Termination (4 mm Gold Bullet):** Pre-slide heat-shrink tubing onto each phase wire, solder into 4 mm gold bullet cup cleanly, and shrink insulation flush up to the mating lip (verify Gold↔Gold parity)."
                );
            }
            TerminationStyle::QuickDisconnect => {
                let _ = writeln!(
                    md,
                    "- **Termination (Quick-Disconnect Receptacle):** Crimp insulated `#187` receptacle (`{}`) onto stripped conductor, tug-test, and slide fully onto switch blade tab until detent locks.",
                    if term_mpn.is_empty() { "per tab & AWG" } else { term_mpn }
                );
            }
            TerminationStyle::FactoryPotted => {
                let _ = writeln!(
                    md,
                    "- **Termination (Factory Potted Lead / Motor Exit):** Pre-terminated at the device housing; verify wire colors match pinout table before routing and strain-relieving the exit."
                );
            }
        }
        let _ = writeln!(md, "| Done | Pin # | Signal | Wire ID | Gauge | Color |");
        let _ = writeln!(md, "|---|---:|---|---|---|---|");
        for (pin, sig, wid, g, col) in rows {
            let _ = writeln!(md, "| [ ] | **{}** | `{}` | `{}` | {} | {} |", pin, sig, wid, g, col);
        }
        let _ = writeln!(md);
    }

    // -------------------------------------------------------------------------
    // Step 5: Bundle, Braid & Finish Breakouts on the Nailboard
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 5 — Route, Braid & Seal Breakouts on the Nailboard\n");
    let cov_by_seg: BTreeMap<&str, &crate::netlist::BomCoveringRow> =
        bom.coverings.iter().map(|c| (c.segment_id.as_str(), c)).collect();
    for seg in segments {
        let cov_str = if let Some(bc) = cov_by_seg.get(seg.id.as_str()) {
            format!("Cover with **{}** (Nominal ID **Ø{:.0} mm**, cut length **{:.0} mm** — matches Step 0 BOM)", bc.covering_kind, bc.nominal_id_mm, bc.cut_length_mm)
        } else {
            "Bundle neatly with harness tape / zip-ties every 40–50 mm".to_string()
        };
        let dyn_warn = if seg.is_dynamic {
            format!(
                " ⚠️ **DYNAMIC FLEX ZONE**: keep smooth bends `R >= {:.0} mm`, do NOT apply rigid adhesive heat-shrink inside the flexing middle!",
                seg.required_bend_radius_mm
            )
        } else {
            String::new()
        };
        let _ = writeln!(
            md,
            "- [ ] **`{}`** (`{}` → `{}`): Target 3D arc **{:.1} mm**, core OD Ø{:.1} mm / covered OD **Ø{:.1} mm**. {cov_str}.{dyn_warn}",
            seg.id, seg.from_node, seg.to_node, seg.arc_length_mm, seg.sizing.core_od_mm, seg.sizing.bundle_od_mm
        );
    }
    if let Some(f) = flat
        && f.cycles_cut > 0
    {
        let _ = writeln!(md, "- [ ] Close the {} loop-closure splice(s) marked on the nailboard.", f.cycles_cut);
    }
    let _ = writeln!(md);

    // -------------------------------------------------------------------------
    // Step 6: Bench Continuity & Smoke-Free Short Check
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 6 — Bench Multimeter Check (BEFORE Touching the Robot!)\n");
    let _ = writeln!(md, "Set your multimeter to **Continuity (beep)** mode:\n");
    let _ = writeln!(md, "1. **Pin-to-Pin Continuity:** Probe every row in Step 2 — each pair MUST beep (`< 1.0 Ω`):");
    for w in &bom.wires {
        let _ = writeln!(
            md,
            "   - [ ] `{}:{}` ({}) ↔ `{}:{}` ({}) — MUST BEEP (`< 1 Ω`)",
            w.from_refdes, w.from_pin, w.from_pin_label, w.to_refdes, w.to_pin, w.to_pin_label
        );
    }
    let _ = writeln!(
        md,
        "2. **CRITICAL Short-Circuit Check (Smoke Prevention):** Probe between every power pin (`12V`, `12V8`, `19V`, `24V`, `5V`, `VBAT`, `CHG+`) and every `GND` / `BATT-` pin — the meter MUST read **`OL` (Open Line / NO BEEP)**!"
    );
    let _ = writeln!(md, "   - [ ] Confirmed `OL` (no shorts) between ALL power rails and ALL ground pins!");
    let _ = writeln!(
        md,
        "3. **Adjacent-Pin Isolation Check:** On every multi-pin connector, probe adjacent cavities (especially `CAN_H ↔ CAN_L`, `DXL ↔ 12V/GND`, and `ESTOP` leads to `GND`) — confirm **`OL`** (no whisker/solder bridges)."
    );
    if bom.connectors.iter().any(|c| c.refdes.to_ascii_uppercase().contains("ESTOP") || c.mpn.to_ascii_uppercase().contains("XB4")) {
        let _ = writeln!(
            md,
            "4. **E-Stop NC Functional Test:** Probe across the E-Stop loop pins — MUST read **`< 1 Ω` (closed)** when released and **`OL` (open)** when the mushroom button is pressed!"
        );
    }
    let _ = writeln!(md);

    // -------------------------------------------------------------------------
    // Step 7: Install & Route onto the Robot
    // -------------------------------------------------------------------------
    let _ = writeln!(md, "## Step 7 — Install & Clamp onto the Robot\n");
    let _ = writeln!(md, "1. **Power OFF first:** Confirm main battery disconnect switch is **OFF** and charger is unplugged.");
    let mut step_num = 2_usize;
    let mut seen_clips = BTreeSet::new();
    for c in &bom.connectors {
        let style = infer_termination_style(&c.connector_type, &c.mpn, &c.terminal_mpn);
        let desc = if c.connector_type.is_empty() { "connector" } else { c.connector_type.as_str() };
        match style {
            TerminationStyle::ScrewFerrule => {
                let _ = writeln!(md, "{step_num}. Land ferruled leads onto **`{}`** ({desc}) screw terminals, torque to **0.8–1.2 N·m**, and tug-test each wire.", c.refdes);
            }
            TerminationStyle::SolderCup => {
                let _ = writeln!(md, "{step_num}. Mate **`{}`** ({desc}) firmly until seated; double-check **+ / −** polarity and strain-relieve exit lead.", c.refdes);
            }
            TerminationStyle::RingLug => {
                let _ = writeln!(md, "{step_num}. Seat ring lug **`{}`** ({desc}) flat on its stud (with washer/locknut), torque snugly, and snap protective boot closed where fitted.", c.refdes);
            }
            TerminationStyle::ButtSplice => {
                let _ = writeln!(md, "{step_num}. Verify sealed inline fuse splice **`{}`** ({desc}), insert correct blade fuse rating, and snap waterproof cap closed.", c.refdes);
            }
            TerminationStyle::WagoLever => {
                let _ = writeln!(md, "{step_num}. Verify all levers on **`{}`** ({desc}) are snapped flat and clip the WAGO block onto its rail.", c.refdes);
            }
            TerminationStyle::Bullet => {
                let _ = writeln!(md, "{step_num}. Mate 4 mm gold bullet connectors **`{}`** ({desc}) color-to-color (YE/BU/GN) firmly and confirm heat-shrink covers all exposed metal.", c.refdes);
            }
            TerminationStyle::QuickDisconnect => {
                let _ = writeln!(md, "{step_num}. Slide insulated quick-disconnect receptacles onto **`{}`** ({desc}) COM/NC blade tabs until fully seated.", c.refdes);
            }
            TerminationStyle::FactoryPotted => {
                let _ = writeln!(md, "{step_num}. Route factory potted leads exiting **`{}`** ({desc}) cleanly into the nearest strain-relief clamp with zero tension.", c.refdes);
            }
            TerminationStyle::Crimp => {
                let _ = writeln!(md, "{step_num}. Mate connector **`{}`** ({desc}) until latch clicks home; verify at least **8–12 mm** straight wire exit before any bend.", c.refdes);
            }
        }
        step_num += 1;
    }
    for seg in segments {
        for cs in &seg.clip_stations {
            if seen_clips.insert(cs.tag.clone()) {
                let sr = if cs.is_strain_relief {
                    " (**STRAIN-RELIEF CLAMP** — tighten snugly so cable cannot slide!)"
                } else {
                    " (route cleanly through guide without pinching insulation)"
                };
                let frame_hint = ctx
                    .mounting_holes
                    .iter()
                    .find(|h| h.clip_tag == cs.tag)
                    .map(|h| match h.clip_kind {
                        ClipKind::PClamp => format!(
                            " bolted flush onto **`{}`** at `[{:.2}, {:.2}, {:.2}] mm` (Ø{:.1} mm M4 hole)",
                            h.frame_body, h.hole_xyz_mm[0], h.hole_xyz_mm[1], h.hole_xyz_mm[2], h.hole_diameter_mm
                        ),
                        ClipKind::FirTree => format!(
                            " push-mounted into **`{}`** at `[{:.2}, {:.2}, {:.2}] mm` (Ø{:.1} mm fir-tree hole, 0 bolts)",
                            h.frame_body, h.hole_xyz_mm[0], h.hole_xyz_mm[1], h.hole_xyz_mm[2], h.hole_diameter_mm
                        ),
                        ClipKind::ZipTieBridge => format!(
                            " zip-tied through **`{}`** dual slots at `[{:.2}, {:.2}, {:.2}] mm` (2× 4.5×2.0 mm slots, 0 bolts)",
                            h.frame_body, h.hole_xyz_mm[0], h.hole_xyz_mm[1], h.hole_xyz_mm[2]
                        ),
                        ClipKind::Grommet => format!(
                            " seated in EPDM grommet on **`{}`** at `[{:.2}, {:.2}, {:.2}] mm` (Ø{:.1} mm panel bore, 0 bolts)",
                            h.frame_body, h.hole_xyz_mm[0], h.hole_xyz_mm[1], h.hole_xyz_mm[2], h.hole_diameter_mm
                        ),
                        ClipKind::PrintedSaddle => format!(
                            " seated in integral printed saddle on **`{}`** (0 bolts)",
                            h.frame_body
                        ),
                    })
                    .unwrap_or_else(|| {
                        if matches!(ctx.clip_kinds.get(&cs.tag), Some(ClipKind::PrintedSaddle)) {
                            " seated in integral 3D-printed saddle + zip-tie (0 bolts)".into()
                        } else {
                            String::new()
                        }
                    });
                let _ = writeln!(
                    md,
                    "{step_num}. Secure bundle **`{}`** at clip **`{}`** (station **{:.0} mm** from `{}`){frame_hint}{sr}.",
                    seg.id, cs.tag, cs.arc_length_mm, seg.from_node
                );
                step_num += 1;
            }
        }
    }
    if !ctx.mounting_holes.is_empty() {
        let _ = writeln!(md, "\n### Frame P-Clamp Mounting Holes & Cutouts (1:1 Sheet-Metal / Chassis Link)\n");
        let _ = writeln!(md, "| Clip Tag | Restraint Kind | Frame / Sheet-Metal Body | Feature Center (X, Y, Z mm) | Surface Normal | Hole / Cutout |");
        let _ = writeln!(md, "| --- | --- | --- | --- | --- | ---: |");
        for h in &ctx.mounting_holes {
            let feat_spec = match (h.clip_kind, h.slot_size_mm) {
                (ClipKind::ZipTieBridge, Some([l, w])) => format!("2× {l:.1}×{w:.1} mm slots"),
                (ClipKind::ZipTieBridge, None) => "2× 4.5×2.0 mm slots".into(),
                _ => format!("Ø{:.1} mm", h.hole_diameter_mm),
            };
            let _ = writeln!(
                md,
                "| `{}` | {} | `{}` | `[{:.2}, {:.2}, {:.2}]` | `[{:.2}, {:.2}, {:.2}]` | {} |",
                h.clip_tag,
                h.clip_kind.display_label(),
                h.frame_body,
                h.hole_xyz_mm[0],
                h.hole_xyz_mm[1],
                h.hole_xyz_mm[2],
                h.surface_normal[0],
                h.surface_normal[1],
                h.surface_normal[2],
                feat_spec
            );
        }
        let _ = writeln!(md);
    }
    if !ctx.moving_joints.is_empty() {
        for j in &ctx.moving_joints {
            let _ = writeln!(
                md,
                "{step_num}. **Full-Stroke Mechanical Dry Run:** Slowly move joint **`{j}`** through its entire travel by hand — verify the harness forms a gentle arc, never pulls taut, never kinks, and clears all metal edges/gears."
            );
            step_num += 1;
        }
    } else if segments.iter().any(|s| s.is_dynamic) {
        let _ = writeln!(
            md,
            "{step_num}. **Full-Stroke Mechanical Dry Run:** Slowly cycle every moving joint crossed by `[DYNAMIC]` segments through its full stroke by hand — verify smooth curves, zero pinching, and zero tension on connectors."
        );
        step_num += 1;
    }
    let _ = writeln!(
        md,
        "{step_num}. **Final Tug & Visual Inspection:** Verify every connector latch is locked, no stray wire strands are visible, and close service panels before turning main power ON."
    );
    for note in &ctx.extra_notes {
        let _ = writeln!(md, "\n> **Note:** {note}");
    }

    md
}

/// Generate a clean standalone printable HTML version of the build guide (checkboxes work in browser!).
pub fn generate_build_guide_html(
    harness_name: &str,
    meta: &HarnessMetadata,
    netlist: &HarnessNetlist,
    bom: &HarnessBom,
    segments: &[EvaluatedSegment],
    flat: Option<&FlattenedNailboard>,
    ctx: &BuildGuideContext,
) -> String {
    let md = generate_build_guide_markdown(harness_name, meta, netlist, bom, segments, flat, ctx);
    let title = if !meta.title.is_empty() { meta.title.as_str() } else { harness_name };
    let mut body = String::new();
    let mut in_table = false;
    let mut in_list = false;

    let close_blocks = |body: &mut String, in_table: &mut bool, in_list: &mut bool| {
        if *in_table {
            body.push_str("</tbody></table>\n");
            *in_table = false;
        }
        if *in_list {
            body.push_str("</ul>\n");
            *in_list = false;
        }
    };

    for line in md.lines() {
        let t = line.trim();
        if t.is_empty() {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            continue;
        }
        if let Some(h) = t.strip_prefix("# ") {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            let _ = writeln!(body, "<h1>{}</h1>", inline_md_to_html(h));
        } else if let Some(h) = t.strip_prefix("## ") {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            let _ = writeln!(body, "<h2>{}</h2>", inline_md_to_html(h));
        } else if let Some(h) = t.strip_prefix("### ") {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            let _ = writeln!(body, "<h3>{}</h3>", inline_md_to_html(h));
        } else if let Some(q) = t.strip_prefix("> ") {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            let _ = writeln!(body, "<div class=\"callout\">{}</div>", inline_md_to_html(q));
        } else if t.starts_with('|') && t.ends_with('|') {
            if in_list {
                body.push_str("</ul>\n");
                in_list = false;
            }
            let cells: Vec<&str> = t.trim_matches('|').split('|').map(str::trim).collect();
            if cells.iter().all(|c| !c.is_empty() && c.chars().all(|ch| ch == '-' || ch == ':')) {
                continue;
            }
            if !in_table {
                body.push_str("<table><thead><tr>");
                for c in cells {
                    let _ = write!(body, "<th>{}</th>", inline_md_to_html(c));
                }
                body.push_str("</tr></thead><tbody>\n");
                in_table = true;
            } else {
                body.push_str("<tr>");
                for c in cells {
                    if c == "[ ]" {
                        body.push_str("<td><input type=\"checkbox\"></td>");
                    } else {
                        let _ = write!(body, "<td>{}</td>", inline_md_to_html(c));
                    }
                }
                body.push_str("</tr>\n");
            }
        } else if let Some(item) = t.strip_prefix("- [ ] ") {
            if in_table {
                body.push_str("</tbody></table>\n");
                in_table = false;
            }
            if !in_list {
                body.push_str("<ul class=\"checklist\">\n");
                in_list = true;
            }
            let _ = writeln!(body, "<li><label><input type=\"checkbox\"> {}</label></li>", inline_md_to_html(item));
        } else if let Some(item) = t.strip_prefix("- ") {
            if in_table {
                body.push_str("</tbody></table>\n");
                in_table = false;
            }
            if !in_list {
                body.push_str("<ul>\n");
                in_list = true;
            }
            let _ = writeln!(body, "<li>{}</li>", inline_md_to_html(item));
        } else {
            close_blocks(&mut body, &mut in_table, &mut in_list);
            let _ = writeln!(body, "<p>{}</p>", inline_md_to_html(t));
        }
    }
    close_blocks(&mut body, &mut in_table, &mut in_list);

    format!(
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{title}</title>
<style>
  body {{ font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; max-width: 980px; margin: 28px auto; padding: 0 20px; color: #111827; line-height: 1.5; }}
  h1 {{ font-size: 1.65rem; border-bottom: 2px solid #1d4ed8; padding-bottom: 8px; }}
  h2 {{ font-size: 1.25rem; margin-top: 28px; color: #1e3a8a; border-bottom: 1px solid #e5e7eb; padding-bottom: 4px; }}
  h3 {{ font-size: 1.05rem; margin-top: 18px; color: #374151; }}
  table {{ border-collapse: collapse; width: 100%; margin: 12px 0; font-size: 0.9rem; }}
  th, td {{ border: 1px solid #d1d5db; padding: 6px 8px; text-align: left; }}
  th {{ background: #f3f4f6; font-weight: 600; }}
  tr:nth-child(even) {{ background: #f9fafb; }}
  code {{ background: #f3f4f6; padding: 1px 5px; border-radius: 4px; font-size: 0.88em; }}
  .callout {{ background: #fffbeb; border-left: 4px solid #d97706; padding: 10px 14px; margin: 10px 0; border-radius: 4px; }}
  ul.checklist {{ list-style: none; padding-left: 6px; }}
  ul.checklist li {{ margin: 6px 0; }}
  @media print {{ body {{ max-width: none; margin: 0; }} .callout {{ break-inside: avoid; }} table {{ break-inside: auto; }} tr {{ break-inside: avoid; }} }}
</style>
</head>
<body>
{body}
</body>
</html>
"#,
        title = html_escape(title),
        body = body
    )
}

fn html_escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn inline_md_to_html(s: &str) -> String {
    let escaped = html_escape(s);
    // Convert `code`, **bold**, and *italic* spans safely.
    let mut out = String::with_capacity(escaped.len() + 16);
    let mut chars = escaped.chars().peekable();
    let mut in_code = false;
    let mut in_bold = false;
    let mut in_italic = false;
    while let Some(c) = chars.next() {
        if c == '`' {
            out.push_str(if in_code { "</code>" } else { "<code>" });
            in_code = !in_code;
        } else if !in_code && c == '*' && chars.peek() == Some(&'*') {
            chars.next();
            out.push_str(if in_bold { "</strong>" } else { "<strong>" });
            in_bold = !in_bold;
        } else if !in_code && c == '*' {
            out.push_str(if in_italic { "</em>" } else { "<em>" });
            in_italic = !in_italic;
        } else {
            out.push(c);
        }
    }
    if in_code {
        out.push_str("</code>");
    }
    if in_bold {
        out.push_str("</strong>");
    }
    if in_italic {
        out.push_str("</em>");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generates_markdown_and_html_build_guides() {
        let bom = HarnessBom { harness_name: "H_TEST".into(), ..Default::default() };
        let md = generate_build_guide_markdown(
            "H_TEST",
            &HarnessMetadata { title: "Test Harness".into(), pn: "P-1".into(), revision: "A".into(), ..Default::default() },
            &HarnessNetlist::default(),
            &bom,
            &[],
            None,
            &BuildGuideContext::default(),
        );
        assert!(md.contains("IPC/WHMA-A-620 Class 2"));
        assert!(md.contains("BEFORE Crimping End #2"));
        assert!(md.contains("Bench Multimeter Check"));
        let html = generate_build_guide_html(
            "H_TEST",
            &HarnessMetadata::default(),
            &HarnessNetlist::default(),
            &bom,
            &[],
            None,
            &BuildGuideContext::default(),
        );
        assert!(html.contains("<!DOCTYPE html>"));
        assert!(html.contains("type=\"checkbox\""));
    }

    #[test]
    fn build_guide_groups_and_labels_all_five_clip_kinds() {
        use crate::bend_check::BendCertification;
        use crate::bundle_od::BundleSizing;
        use crate::spline_graph::ClipStation;

        let seg = EvaluatedSegment {
            id: "SEG_MIX".into(),
            from_node: "P1".into(),
            to_node: "P2".into(),
            pieces: vec![],
            arc_length_mm: 200.0,
            start_tangent: cad_values::Vec3::X,
            end_tangent: cad_values::Vec3::X,
            sizing: BundleSizing {
                wire_count: 2,
                core_od_mm: 7.0,
                bundle_od_mm: 7.0,
                packing_factor: 1.0,
                copper_mass_g_per_m: 10.0,
                total_mass_g_per_m: 15.0,
            },
            covering: None,
            slack_fraction: 0.0,
            extra_length_mm: 0.0,
            is_dynamic: false,
            required_bend_radius_mm: 28.0,
            bend_cert: BendCertification {
                min_radius_mm: 60.0,
                attained_radius_mm: 60.0,
                worst_t: 0.5,
                worst_point: cad_values::Vec3::ZERO,
                has_cusp: false,
            },
            clip_stations: vec![
                ClipStation { tag: "CL_PC".into(), arc_length_mm: 20.0, max_bundle_od_mm: 12.0, is_strain_relief: true, zone: None },
                ClipStation { tag: "CL_PS".into(), arc_length_mm: 60.0, max_bundle_od_mm: 12.0, is_strain_relief: true, zone: None },
                ClipStation { tag: "CL_FT".into(), arc_length_mm: 100.0, max_bundle_od_mm: 10.0, is_strain_relief: false, zone: None },
                ClipStation { tag: "CL_ZT".into(), arc_length_mm: 140.0, max_bundle_od_mm: 10.0, is_strain_relief: false, zone: None },
                ClipStation { tag: "CL_GR".into(), arc_length_mm: 180.0, max_bundle_od_mm: 14.0, is_strain_relief: false, zone: None },
            ],
        };
        let mut clip_kinds = BTreeMap::new();
        clip_kinds.insert("CL_PC".into(), ClipKind::PClamp);
        clip_kinds.insert("CL_PS".into(), ClipKind::PrintedSaddle);
        clip_kinds.insert("CL_FT".into(), ClipKind::FirTree);
        clip_kinds.insert("CL_ZT".into(), ClipKind::ZipTieBridge);
        clip_kinds.insert("CL_GR".into(), ClipKind::Grommet);

        let mounting_holes = vec![
            ClipMountingHole {
                clip_tag: "CL_PC".into(),
                frame_body: "SCS_C2".into(),
                surface_point_mm: [10.0, 0.0, 0.0],
                hole_xyz_mm: [10.0, 8.0, 0.0],
                surface_normal: [0.0, 0.0, 1.0],
                clip_offset_mm: 10.0,
                hole_diameter_mm: 4.5,
                edge_margin_ok: true,
                clip_kind: ClipKind::PClamp,
                slot_size_mm: None,
            },
            ClipMountingHole {
                clip_tag: "CL_FT".into(),
                frame_body: "SCS_C2".into(),
                surface_point_mm: [100.0, 0.0, 0.0],
                hole_xyz_mm: [100.0, 0.0, 0.0],
                surface_normal: [0.0, 0.0, 1.0],
                clip_offset_mm: 8.0,
                hole_diameter_mm: 6.5,
                edge_margin_ok: true,
                clip_kind: ClipKind::FirTree,
                slot_size_mm: None,
            },
            ClipMountingHole {
                clip_tag: "CL_ZT".into(),
                frame_body: "SCS_C2".into(),
                surface_point_mm: [140.0, 0.0, 0.0],
                hole_xyz_mm: [140.0, 0.0, 0.0],
                surface_normal: [0.0, 0.0, 1.0],
                clip_offset_mm: 7.0,
                hole_diameter_mm: 0.0,
                edge_margin_ok: true,
                clip_kind: ClipKind::ZipTieBridge,
                slot_size_mm: Some([4.5, 2.0]),
            },
            ClipMountingHole {
                clip_tag: "CL_GR".into(),
                frame_body: "SCS_C1".into(),
                surface_point_mm: [180.0, 0.0, 0.0],
                hole_xyz_mm: [180.0, 0.0, 0.0],
                surface_normal: [0.0, 0.0, 1.0],
                clip_offset_mm: 10.0,
                hole_diameter_mm: 10.0,
                edge_margin_ok: true,
                clip_kind: ClipKind::Grommet,
                slot_size_mm: None,
            },
        ];

        let ctx = BuildGuideContext { mounting_holes, clip_kinds, ..Default::default() };
        let bom = HarnessBom { harness_name: "H_KINDS".into(), ..Default::default() };
        let md = generate_build_guide_markdown("H_KINDS", &HarnessMetadata::default(), &HarnessNetlist::default(), &bom, &[seg], None, &ctx);
        assert!(md.contains("1 bolted M4 P-clamps, 4 tool-free / integrated / grommet"));
        assert!(md.contains("P-Clamp (M4 Bolted)"));
        assert!(md.contains("Integral Printed Saddle + Zip-Tie"));
        assert!(md.contains("Ø6.5 mm Fir-Tree Tie"));
        assert!(md.contains("Dual-Slot Zip-Tie Bridge"));
        assert!(md.contains("EPDM Snap-In Grommet"));
        assert!(md.contains("Frame P-Clamp Mounting Holes"));
        assert!(md.contains("2× 4.5×2.0 mm slots"));
    }
}
