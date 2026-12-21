//! Emit a validated `solidcraft_geom::paper::Scene` from a [`FlattenedNailboard`] + [`HarnessBom`].
//!
//! Draws:
//! - Sheet & drawing border
//! - 100 mm calibration scale bar (to verify 1:1 print scale with a ruler)
//! - Double-line bundle corridors around dashed centerlines
//! - Covering brackets & clip station ticks (with strain-relief double ticks)
//! - Connector symbols with Pin-1 markers and refdes/MPN callouts
//! - Exact segment millimetre callouts offset cleanly from bundle walls
//! - From-To wire cut-list table (when `include_wire_table` is true)
//! - Connector pinout / BOM table (when `include_pinout_tables` is true)
//! - Shop manufacturing notes box (IPC/WHMA-A-620 Class 2, tolerance, continuity test)
//! - Engineering title block (part number, revision, scale, sheet size)

use cad_values::{Seg2, Vec2};
use solidcraft_geom::paper::text::{Font, TextRun};
use solidcraft_geom::paper::{Dashes, Group, Item, MAX_SIDE_MM, ObjectKind, Scene};

use crate::nailboard::{FlatNodeKind, FlatPiece, FlattenedNailboard};
use crate::netlist::{HarnessBom, HarnessMetadata};
use crate::{HarnessError, Result};

/// Sheet size preset for nailboard export.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SheetPreset {
    /// Automatically size sheet to fit the 1:1 nailboard plus tables and margins.
    #[default]
    Auto,
    /// ISO A3 landscape (`420 x 297 mm`).
    A3,
    /// ISO A2 landscape (`594 x 420 mm`).
    A2,
    /// ISO A1 landscape (`841 x 594 mm`).
    A1,
    /// ISO A0 landscape (`1189 x 841 mm`).
    A0,
}

impl SheetPreset {
    /// Parse `"auto"`, `"A3"`, `"A2"`, `"A1"`, `"A0"` (case-insensitive).
    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "auto" => Some(Self::Auto),
            "a3" => Some(Self::A3),
            "a2" => Some(Self::A2),
            "a1" => Some(Self::A1),
            "a0" => Some(Self::A0),
            _ => None,
        }
    }

    /// Fixed dimensions `(width_mm, height_mm)` for non-Auto presets.
    pub const fn dimensions_mm(self) -> Option<(f64, f64)> {
        match self {
            Self::Auto => None,
            Self::A3 => Some((420.0, 297.0)),
            Self::A2 => Some((594.0, 420.0)),
            Self::A1 => Some((841.0, 594.0)),
            Self::A0 => Some((1189.0, 841.0)),
        }
    }
}

/// Options for rendering a nailboard [`Scene`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NailboardSceneOptions {
    /// Drawing scale (default `1.0` for 1:1 factory nailboard).
    pub scale: f64,
    /// Target sheet preset.
    pub sheet_size: SheetPreset,
    /// Include the From-To wire cut-list table.
    pub include_wire_table: bool,
    /// Include the connector BOM / pinout table.
    pub include_pinout_tables: bool,
    /// Include IPC/WHMA-A-620 Class 2 manufacturing notes box.
    pub include_shop_notes: bool,
}

impl Default for NailboardSceneOptions {
    fn default() -> Self {
        Self { scale: 1.0, sheet_size: SheetPreset::Auto, include_wire_table: true, include_pinout_tables: true, include_shop_notes: true }
    }
}

/// Callback that shapes a single line of text at `(x, y)` (sheet mm) with cap height `height_mm`
/// and rotation `angle_rad` into `paper::Scene` [`TextRun`]s and [`Font`]s.
pub type TextShaper<'a> = &'a mut dyn FnMut(&str, Vec2, f64, f64) -> Option<(Vec<TextRun>, Vec<Font>)>;

/// Helper: build a closed rectangle stroke path.
fn rect_path(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Seg2> {
    let p0 = Vec2::new(x0, y0);
    let p1 = Vec2::new(x1, y0);
    let p2 = Vec2::new(x1, y1);
    let p3 = Vec2::new(x0, y1);
    vec![Seg2::Line { a: p0, b: p1 }, Seg2::Line { a: p1, b: p2 }, Seg2::Line { a: p2, b: p3 }, Seg2::Line { a: p3, b: p0 }]
}

fn line_item(a: Vec2, b: Vec2, width_mm: f64, pattern: Option<Dashes>) -> Option<Item> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    if (dx * dx + dy * dy).sqrt() < 1e-4 {
        return None;
    }
    Some(Item::Stroke { path: vec![Seg2::Line { a, b }], closed: false, width_mm, pattern })
}

fn circle_item(center: Vec2, radius: f64, width_mm: f64) -> Option<Item> {
    if !(radius > 0.05) {
        return None;
    }
    Some(Item::Stroke {
        path: vec![
            Seg2::Arc { center, radius, start: 0.0, sweep: std::f64::consts::PI },
            Seg2::Arc { center, radius, start: std::f64::consts::PI, sweep: std::f64::consts::PI },
        ],
        closed: true,
        width_mm,
        pattern: None,
    })
}

/// Simple 2D label bounding box for deterministic text de-overlapping on dense nailboards.
#[derive(Clone, Copy)]
struct LabelBox {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
}

impl LabelBox {
    fn from_text(x: f64, y: f64, width: f64, height: f64) -> Self {
        Self { x0: x - 2.5, y0: y - 1.8, x1: x + width + 2.5, y1: y + height + 1.8 }
    }

    fn overlaps(self, o: Self) -> bool {
        self.x0 < o.x1 && self.x1 > o.x0 && self.y0 < o.y1 && self.y1 > o.y0
    }
}

/// Find a non-overlapping `(x, y)` for a text label by searching vertically and horizontally
/// inside `[x_min, x_max] × [y_min, y_max]` while avoiding both prior labels AND bundle geometry.
#[allow(clippy::too_many_arguments)]
fn place_label_no_overlap(
    placed: &mut Vec<LabelBox>,
    x: f64,
    y: f64,
    width: f64,
    height: f64,
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
) -> (f64, f64) {
    let sy = (height + 3.0).max(5.2);
    let sx = (width * 0.45).clamp(18.0, 52.0);
    let hi_x = (x_max - width).max(x_min);
    // Spiral search outward up to ±10 vertical rows and ±4 horizontal shifts so dense multi-branch
    // zones never stack labels on top of each other or on top of bundle geometry.
    for ring in 0..=10_i32 {
        let mut cands: Vec<(f64, f64)> = Vec::new();
        if ring == 0 {
            cands.push((0.0, 0.0));
        } else {
            let r = f64::from(ring);
            cands.push((0.0, r * sy));
            cands.push((0.0, -r * sy));
            if ring <= 4 {
                cands.push((r * sx, 0.0));
                cands.push((-r * sx, 0.0));
            }
            for hx in 1..=ring.min(4) {
                let fx = f64::from(hx) * sx;
                let fy = f64::from(ring - hx + 1) * sy;
                cands.push((fx, fy));
                cands.push((-fx, fy));
                cands.push((fx, -fy));
                cands.push((-fx, -fy));
            }
        }
        for (dx, dy) in cands {
            let cx = (x + dx).clamp(x_min, hi_x);
            let cy = (y + dy).clamp(y_min, y_max);
            let cand = LabelBox::from_text(cx, cy, width, height);
            if !placed.iter().any(|b| b.overlaps(cand)) {
                placed.push(cand);
                return (cx, cy);
            }
        }
    }
    let cx = x.clamp(x_min, hi_x);
    let cy = y.clamp(y_min, y_max);
    placed.push(LabelBox::from_text(cx, cy, width, height));
    (cx, cy)
}

/// Build a validated `solidcraft_geom::paper::Scene` for a 1:1 (or scaled) factory nailboard.
pub fn build_nailboard_scene(
    flat: &FlattenedNailboard,
    bom: &HarnessBom,
    meta: &HarnessMetadata,
    opts: NailboardSceneOptions,
    shaper: TextShaper<'_>,
) -> Result<Scene> {
    let scale = if opts.scale.is_finite() && opts.scale > 0.05 && opts.scale <= 10.0 { opts.scale } else { 1.0 };

    let nb_w = ((flat.bbox_max[0] - flat.bbox_min[0]).max(60.0)) * scale;
    let nb_h = ((flat.bbox_max[1] - flat.bbox_min[1]).max(40.0)) * scale;

    // Reserve explicit non-overlapping zones:
    // - Left/Right/Top/Bottom margins: 15 mm
    // - Bottom band: Title block (right, 175 x 46 mm) + Shop Notes (left, 195 x 46 mm) + 100 mm scale bar above notes
    // - Table band (above bottom band): From-To wire table (left) & Connector BOM table (right)
    // - Main Nailboard drawing zone: top half/two-thirds of the sheet!
    let margin = 15.0_f64;
    let bottom_band_h = 54.0_f64;
    let max_rows = bom.wires.len().max(bom.connectors.len());
    let row_h = if max_rows > 30 { 4.6_f64 } else { 5.6_f64 };
    let wire_rows = if opts.include_wire_table { bom.wires.len() } else { 0 };
    let conn_rows = if opts.include_pinout_tables { bom.connectors.len() } else { 0 };
    let wire_table_h = if opts.include_wire_table { (wire_rows as f64 + 2.0) * row_h + 6.0 } else { 0.0 };
    let conn_table_h = if opts.include_pinout_tables { (conn_rows as f64 + 2.0) * row_h + 6.0 } else { 0.0 };
    let tables_band_h = wire_table_h.max(conn_table_h);
    let table_gap = if tables_band_h > 0.0 { 12.0 } else { 0.0 };
    let scale_bar_h = 16.0_f64;

    let min_sheet_w = (nb_w + 2.0 * margin + 40.0).max(420.0);
    let min_sheet_h = (nb_h + 2.0 * margin + bottom_band_h + tables_band_h + table_gap + scale_bar_h + 26.0).max(297.0);

    let (sheet_w, sheet_h) = match opts.sheet_size.dimensions_mm() {
        Some((w, h)) => (w.max(min_sheet_w.min(MAX_SIDE_MM)), h.max(min_sheet_h.min(MAX_SIDE_MM))),
        None => (min_sheet_w.min(MAX_SIDE_MM), min_sheet_h.min(MAX_SIDE_MM)),
    };

    let mut groups: Vec<Group> = Vec::new();
    let mut fonts: Vec<Font> = Vec::new();
    let mut next_obj = 1_u64;
    let mut alloc_obj = || {
        let id = next_obj;
        next_obj += 1;
        id
    };

    let mut add_text = |items: &mut Vec<Item>, text: &str, at: Vec2, height_mm: f64, angle_rad: f64| {
        let trimmed = text.trim();
        if trimmed.is_empty() {
            return;
        }
        if let Some((runs, run_fonts)) = shaper(trimmed, at, height_mm, angle_rad) {
            for r in runs {
                items.push(Item::Text(r));
            }
            for f in run_fonts {
                if let Some(existing) = fonts.iter_mut().find(|existing| existing.id == f.id) {
                    existing.glyphs.extend(f.glyphs);
                } else {
                    fonts.push(f);
                }
            }
        }
    };

    // 1. Sheet & Drawing Border.
    {
        let items = vec![
            Item::Stroke { path: rect_path(0.0, 0.0, sheet_w, sheet_h), closed: true, width_mm: 0.25, pattern: None },
            Item::Stroke { path: rect_path(margin, margin, sheet_w - margin, sheet_h - margin), closed: true, width_mm: 0.55, pattern: None },
        ];
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::DrawingBorder, items });
    }

    // Compute nailboard origin inside the upper drawing zone (centered horizontally & vertically).
    let draw_y0 = margin + bottom_band_h + tables_band_h + table_gap + scale_bar_h + 6.0;
    let draw_y1 = sheet_h - margin - 12.0;
    let draw_x0 = margin + 12.0;
    let draw_x1 = sheet_w - margin - 12.0;

    // Auto-fit if fixed sheet is smaller than 1:1 bbox, otherwise keep exact requested `scale`.
    let eff_scale = scale
        .min((draw_x1 - draw_x0).max(20.0) / (flat.bbox_max[0] - flat.bbox_min[0]).max(20.0))
        .min((draw_y1 - draw_y0).max(20.0) / (flat.bbox_max[1] - flat.bbox_min[1]).max(20.0));
    let actual_w = (flat.bbox_max[0] - flat.bbox_min[0]) * eff_scale;
    let actual_h = (flat.bbox_max[1] - flat.bbox_min[1]) * eff_scale;
    let origin_x = draw_x0 + ((draw_x1 - draw_x0) - actual_w) * 0.5 - flat.bbox_min[0] * eff_scale;
    let origin_y = draw_y0 + ((draw_y1 - draw_y0) - actual_h) * 0.5 - flat.bbox_min[1] * eff_scale;
    let to_sheet = |p: [f64; 2]| Vec2::new(origin_x + p[0] * eff_scale, origin_y + p[1] * eff_scale);

    // Header banner inside drawing zone.
    {
        let mut items = Vec::new();
        let header = format!(
            "HARNESS NAILBOARD: {}   |   SCALE {:.2}:1   |   {} SEGMENTS   |   {} WIRES{}",
            flat.harness_name,
            eff_scale,
            flat.segments.len(),
            bom.wires.len(),
            if flat.folded { "   |   SHOWN FOLDED" } else { "" }
        );
        add_text(&mut items, &header, Vec2::new(margin + 5.0, sheet_h - margin - 7.5), 4.0, 0.0);
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::ViewLabel, items });
    }

    // Track placed label & geometry obstacle boxes inside the drawing zone so dense multi-branch callouts
    // never collide with cable bundles, connector boxes, or each other.
    let mut placed_labels: Vec<LabelBox> = Vec::new();
    let lbl_x_min = margin + 4.0;
    let lbl_x_max = sheet_w - margin - 4.0;
    let lbl_y_min = draw_y0 - 4.0;
    let lbl_y_max = draw_y1 - 4.0;

    // Pre-register every bundle corridor segment as obstacle boxes so text labels stay clear of wires!
    for seg in &flat.segments {
        let half_w = (seg.bundle_od_mm * 0.5 * eff_scale).clamp(1.2, 18.0) + 2.2;
        for piece in &seg.pieces {
            if let FlatPiece::Line { a, b } = piece {
                let pa = to_sheet(*a);
                let pb = to_sheet(*b);
                let len = (pb.x - pa.x).hypot(pb.y - pa.y);
                let steps = (len / 18.0).ceil().clamp(1.0, 40.0) as usize;
                for k in 0..=steps {
                    let t = (k as f64) / (steps as f64);
                    let px = pa.x + (pb.x - pa.x) * t;
                    let py = pa.y + (pb.y - pa.y) * t;
                    placed_labels.push(LabelBox { x0: px - half_w, y0: py - half_w, x1: px + half_w, y1: py + half_w });
                }
            }
        }
    }

    // Pre-register every cable segment corridor as tight bounding boxes along its centerline so text dodges lines!
    for seg in &flat.segments {
        let half_w = (seg.bundle_od_mm * 0.5 * eff_scale).clamp(1.2, 18.0) + 2.6;
        for piece in &seg.pieces {
            if let FlatPiece::Line { a, b } = piece {
                let pa = to_sheet(*a);
                let pb = to_sheet(*b);
                let len = ((pb.x - pa.x).powi(2) + (pb.y - pa.y).powi(2)).sqrt();
                let steps = ((len / 14.0).ceil() as usize).clamp(2, 40);
                for i in 0..steps {
                    let t0 = (i as f64) / (steps as f64);
                    let t1 = ((i + 1) as f64) / (steps as f64);
                    let p0 = Vec2::new(pa.x + (pb.x - pa.x) * t0, pa.y + (pb.y - pa.y) * t0);
                    let p1 = Vec2::new(pa.x + (pb.x - pa.x) * t1, pa.y + (pb.y - pa.y) * t1);
                    placed_labels.push(LabelBox {
                        x0: p0.x.min(p1.x) - half_w,
                        y0: p0.y.min(p1.y) - half_w,
                        x1: p0.x.max(p1.x) + half_w,
                        y1: p0.y.max(p1.y) + half_w,
                    });
                }
            }
        }
    }

    // 2. Connector Symbols, Breakout Nodes, and Loop Closure Markers (placed first so callouts dodge them).
    {
        let mut node_items = Vec::new();
        for node in &flat.nodes {
            let pt = to_sheet(node.pos);
            match &node.kind {
                FlatNodeKind::Connector { refdes, mpn } => {
                    let bw = 14.0_f64;
                    let bh = 10.0_f64;
                    node_items.push(Item::Stroke {
                        path: rect_path(pt.x - bw * 0.5, pt.y - bh * 0.5, pt.x + bw * 0.5, pt.y + bh * 0.5),
                        closed: true,
                        width_mm: 0.55,
                        pattern: None,
                    });
                    placed_labels.push(LabelBox {
                        x0: pt.x - bw * 0.5 - 2.0,
                        y0: pt.y - bh * 0.5 - 2.0,
                        x1: pt.x + bw * 0.5 + 2.0,
                        y1: pt.y + bh * 0.5 + 2.0,
                    });
                    // Pin-1 triangle/circle indicator in top-left corner of connector box.
                    if let Some(pin1) = circle_item(Vec2::new(pt.x - bw * 0.5 + 2.2, pt.y + bh * 0.5 - 2.2), 1.0, 0.35) {
                        node_items.push(pin1);
                    }
                    let ref_lbl = format!("{refdes} (P1)");
                    let est_ref = (ref_lbl.len() as f64) * 2.8 * 0.74;
                    let label_x = (pt.x - bw * 0.5).clamp(lbl_x_min, (lbl_x_max - est_ref).max(lbl_x_min));
                    let below = node.dir[1] < -0.35;
                    if !mpn.is_empty() {
                        let est_mpn = (mpn.len() as f64) * 2.0 * 0.74;
                        let mpn_x = (pt.x - bw * 0.5).clamp(lbl_x_min, (lbl_x_max - est_mpn).max(lbl_x_min));
                        let (ref_y_pref, mpn_y_pref) =
                            if below { (pt.y - bh * 0.5 - 5.2, pt.y - bh * 0.5 - 9.0) } else { (pt.y + bh * 0.5 + 6.5, pt.y + bh * 0.5 + 2.6) };
                        let (rx, ry) =
                            place_label_no_overlap(&mut placed_labels, label_x, ref_y_pref, est_ref, 2.8, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                        let (mx, my) =
                            place_label_no_overlap(&mut placed_labels, mpn_x, mpn_y_pref, est_mpn, 2.0, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                        add_text(&mut node_items, &ref_lbl, Vec2::new(rx, ry), 2.8, 0.0);
                        add_text(&mut node_items, mpn, Vec2::new(mx, my), 2.0, 0.0);
                    } else {
                        let ref_y_pref = if below { pt.y - bh * 0.5 - 5.2 } else { pt.y + bh * 0.5 + 3.0 };
                        let (rx, ry) =
                            place_label_no_overlap(&mut placed_labels, label_x, ref_y_pref, est_ref, 2.8, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                        add_text(&mut node_items, &ref_lbl, Vec2::new(rx, ry), 2.8, 0.0);
                    }
                }
                FlatNodeKind::Breakout => {
                    if let Some(c) = circle_item(pt, 3.2, 0.45) {
                        node_items.push(c);
                    }
                    // On dense multi-branch harnesses (> 16 segments), keep the crisp Ø6.4 mm breakout
                    // circle clean without cluttering adjacent connector/segment callouts with `BREAKOUT` text.
                    if flat.segments.len() <= 16 {
                        let b_lbl = format!("BREAKOUT {}", node.id);
                        let est_b = (b_lbl.len() as f64) * 2.1 * 0.58;
                        let bx = (pt.x + 8.0).clamp(lbl_x_min, (lbl_x_max - est_b).max(lbl_x_min));
                        let (lx, ly) =
                            place_label_no_overlap(&mut placed_labels, bx, pt.y + 10.0, est_b, 2.1, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                        add_text(&mut node_items, &b_lbl, Vec2::new(lx, ly), 2.1, 0.0);
                    }
                }
                FlatNodeKind::LoopClosure { marker } => {
                    if let Some(c) = circle_item(pt, 2.5, 0.35) {
                        node_items.push(c);
                    }
                    let est_m = (marker.len() as f64) * 2.3 * 0.58;
                    let (lx, ly) =
                        place_label_no_overlap(&mut placed_labels, pt.x + 4.0, pt.y - 1.0, est_m, 2.3, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                    add_text(&mut node_items, marker, Vec2::new(lx, ly), 2.3, 0.0);
                }
                FlatNodeKind::Guide { label } => {
                    if let Some(c) = circle_item(pt, 2.0, 0.3) {
                        node_items.push(c);
                    }
                    let est_g = (label.len() as f64) * 2.1 * 0.58;
                    let (lx, ly) =
                        place_label_no_overlap(&mut placed_labels, pt.x + 3.5, pt.y + 2.0, est_g, 2.1, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                    add_text(&mut node_items, label, Vec2::new(lx, ly), 2.1, 0.0);
                }
            }
        }
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::Note, items: node_items });
    }

    // 3. Harness Centerlines, Bundle Corridors, Coverings, and Clip Ticks.
    {
        let mut view_items = Vec::new();
        let mut centre_items = Vec::new();
        let mut dim_items = Vec::new();
        let centerline_dash = Dashes { lengths_mm: vec![6.0, 2.5, 1.5, 2.5], phase_mm: 0.0 };
        let covering_dash = Dashes { lengths_mm: vec![3.0, 2.0], phase_mm: 0.0 };

        for seg in &flat.segments {
            let half_w = (seg.bundle_od_mm * 0.5 * eff_scale).clamp(1.2, 18.0);
            for piece in &seg.pieces {
                match piece {
                    FlatPiece::Line { a, b } => {
                        let pa = to_sheet(*a);
                        let pb = to_sheet(*b);
                        let dx = pb.x - pa.x;
                        let dy = pb.y - pa.y;
                        let len = (dx * dx + dy * dy).sqrt();
                        if len < 0.2 {
                            continue;
                        }
                        let nx = -dy / len;
                        let ny = dx / len;
                        let off = Vec2::new(nx * half_w, ny * half_w);

                        // Dashed centerline.
                        if let Some(it) = line_item(pa, pb, 0.18, Some(centerline_dash.clone())) {
                            centre_items.push(it);
                        }
                        // Double-line bundle outer walls.
                        if let Some(it) = line_item(pa + off, pb + off, 0.45, None) {
                            view_items.push(it);
                        }
                        if let Some(it) = line_item(pa - off, pb - off, 0.45, None) {
                            view_items.push(it);
                        }
                        // Covering envelope indicator (dashed outer sheath if covered).
                        if seg.covering.is_some() {
                            let cov_off = Vec2::new(nx * (half_w + 1.4), ny * (half_w + 1.4));
                            if let Some(it) = line_item(pa + cov_off, pb + cov_off, 0.22, Some(covering_dash.clone())) {
                                view_items.push(it);
                            }
                            if let Some(it) = line_item(pa - cov_off, pb - cov_off, 0.22, Some(covering_dash.clone())) {
                                view_items.push(it);
                            }
                        }
                    }
                    FlatPiece::Arc { center, radius, start_angle, sweep_angle } => {
                        let c = to_sheet(*center);
                        let r = (radius * eff_scale).max(2.0);
                        centre_items.push(Item::Stroke {
                            path: vec![Seg2::Arc { center: c, radius: r, start: *start_angle, sweep: *sweep_angle }],
                            closed: false,
                            width_mm: 0.18,
                            pattern: Some(centerline_dash.clone()),
                        });
                        let r_out = r + half_w;
                        let r_in = (r - half_w).max(0.5);
                        view_items.push(Item::Stroke {
                            path: vec![Seg2::Arc { center: c, radius: r_out, start: *start_angle, sweep: *sweep_angle }],
                            closed: false,
                            width_mm: 0.45,
                            pattern: None,
                        });
                        view_items.push(Item::Stroke {
                            path: vec![Seg2::Arc { center: c, radius: r_in, start: *start_angle, sweep: *sweep_angle }],
                            closed: false,
                            width_mm: 0.45,
                            pattern: None,
                        });
                    }
                }
            }

            // Clip station ticks along the segment.
            for tick in &seg.clip_ticks {
                let pt = to_sheet(tick.pos);
                let tx = tick.tangent[0];
                let ty = tick.tangent[1];
                let nx = -ty;
                let ny = tx;
                let tick_h = half_w + 4.0;
                let a = Vec2::new(pt.x - nx * tick_h, pt.y - ny * tick_h);
                let b = Vec2::new(pt.x + nx * tick_h, pt.y + ny * tick_h);
                if let Some(it) = line_item(a, b, 0.4, None) {
                    dim_items.push(it);
                }
                if tick.is_strain_relief {
                    let shift = Vec2::new(tx * 1.8, ty * 1.8);
                    if let Some(it) = line_item(a + shift, b + shift, 0.4, None) {
                        dim_items.push(it);
                    }
                }
                let lbl = format!("{} ({:.0} mm){}", tick.tag, tick.station_mm, if tick.is_strain_relief { " [SR]" } else { "" });
                let est_w = (lbl.len() as f64) * 2.2 * 0.74;
                // Place clip labels cleanly clear of both horizontal, diagonal AND vertical bundle walls!
                let (raw_x, lbl_y) = if ty.abs() > 0.6 {
                    if tx < -0.2 { (pt.x - est_w - tick_h - 6.0, pt.y - 1.0) } else { (pt.x + tick_h + 6.0, pt.y - 1.0) }
                } else {
                    (pt.x - est_w * 0.5, pt.y - (tick_h + 7.5))
                };
                let clamped_x = raw_x.clamp(lbl_x_min, (lbl_x_max - est_w).max(lbl_x_min));
                let (lx, ly) =
                    place_label_no_overlap(&mut placed_labels, clamped_x, lbl_y, est_w, 2.2, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
                add_text(&mut dim_items, &lbl, Vec2::new(lx, ly), 2.2, 0.0);
            }

            // Segment millimetre callout offset cleanly away from bundle walls & clamped inside the border.
            let mp = to_sheet(seg.label_pos);
            let tx = seg.label_dir[0];
            let ty = seg.label_dir[1];
            let ny = tx;
            let dyn_tag = if seg.is_dynamic { " [DYN]" } else { "" };
            let cov_tag = seg.covering.as_ref().map_or("", |c| match c.kind {
                crate::bundle_od::CoveringKind::PetBraid => " PET",
                crate::bundle_od::CoveringKind::CorrugatedLoom => " LOOM",
                crate::bundle_od::CoveringKind::Heatshrink => " HS",
                crate::bundle_od::CoveringKind::Tape => " TAPE",
                crate::bundle_od::CoveringKind::PvcSleeve => " PVC",
                crate::bundle_od::CoveringKind::Custom => " COV",
            });
            let callout = format!("{}: L={:.1} mm  OD={:.1} mm{}{}", seg.id, seg.arc_length_mm, seg.bundle_od_mm, cov_tag, dyn_tag);
            let font_h = 2.4_f64;
            let est_w = (callout.len() as f64) * font_h * 0.74;
            let (raw_x, text_y) = if ty.abs() > 0.25 {
                // Diagonal / vertical branch: place cleanly to the right (or left if pointing left) of the bundle wall.
                if tx < -0.25 { (mp.x - est_w - half_w - 10.0, mp.y - 1.0) } else { (mp.x + half_w + 10.0, mp.y - 1.0) }
            } else if seg.clip_ticks.is_empty() && seg.arc_length_mm * eff_scale < 120.0 {
                // Short clip-free horizontal leg: place cleanly BELOW the bundle so it clears end connector labels above.
                (mp.x - est_w * 0.5, mp.y - ny.abs() * (half_w + 8.5) - 5.0)
            } else {
                // Horizontal trunk: center cleanly ABOVE the bundle walls + covering sheath.
                (mp.x - est_w * 0.5, mp.y + ny.abs() * (half_w + 7.5) + 2.0)
            };
            let clamped_x = raw_x.clamp(lbl_x_min, (lbl_x_max - est_w).max(lbl_x_min));
            let (lx, ly) =
                place_label_no_overlap(&mut placed_labels, clamped_x, text_y, est_w, font_h, lbl_x_min, lbl_x_max, lbl_y_min, lbl_y_max);
            let lbl_anchor = Vec2::new(lx + est_w * 0.5, ly + font_h * 0.5);
            if (lbl_anchor.x - mp.x).hypot(lbl_anchor.y - mp.y) > 14.0
                && let Some(it) = line_item(mp, Vec2::new(lx.clamp(mp.x - 10.0, mp.x + 10.0), ly), 0.12, None)
            {
                dim_items.push(it);
            }
            add_text(&mut dim_items, &callout, Vec2::new(lx, ly), font_h, 0.0);
        }

        groups.push(Group { object: alloc_obj(), kind: ObjectKind::CentreLine, items: centre_items });
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::View, items: view_items });
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::Dimension, items: dim_items });
    }

    // 4. 100 mm Calibration Scale Bar (verify 1:1 print scale with a ruler!).
    {
        let mut items = Vec::new();
        let bar_x = margin + 8.0;
        let bar_y = margin + bottom_band_h + tables_band_h + table_gap + 4.0;
        let bar_len = (100.0 * eff_scale).min(sheet_w - 2.0 * margin - 40.0);
        if let Some(it) = line_item(Vec2::new(bar_x, bar_y), Vec2::new(bar_x + bar_len, bar_y), 0.5, None) {
            items.push(it);
        }
        for i in 0..=10 {
            let tx = bar_x + bar_len * (f64::from(i) / 10.0);
            let th = if i == 0 || i == 5 || i == 10 { 4.0 } else { 2.0 };
            if let Some(it) = line_item(Vec2::new(tx, bar_y), Vec2::new(tx, bar_y + th), 0.35, None) {
                items.push(it);
            }
        }
        let bar_lbl = format!("CALIBRATION BAR: {:.1} mm ON PAPER = 100.0 mm TRUE (VERIFY WITH RULER BEFORE BUILDING)", bar_len);
        add_text(&mut items, &bar_lbl, Vec2::new(bar_x, bar_y + 5.5), 2.5, 0.0);
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::Dimension, items });
    }

    // 5. From-To Wire Cut-List Table & Connector BOM Table (side-by-side above bottom band).
    let table_y0 = margin + bottom_band_h + 4.0;
    let inner_w = sheet_w - 2.0 * margin - 8.0;
    let wire_w = if opts.include_pinout_tables { inner_w * 0.62 } else { inner_w };
    let conn_x0 = margin + 4.0 + wire_w + 6.0;
    let conn_w = (sheet_w - margin - 4.0 - conn_x0).max(80.0);

    if opts.include_wire_table {
        let mut items = Vec::new();
        let x0 = margin + 4.0;
        let top_y = table_y0 + wire_table_h;
        items.push(Item::Stroke { path: rect_path(x0, table_y0, x0 + wire_w, top_y), closed: true, width_mm: 0.4, pattern: None });
        add_text(&mut items, "FROM-TO WIRE CUT LIST (EXACT 3D ARC + SLACK)", Vec2::new(x0 + 2.0, top_y - 4.2), 2.6, 0.0);
        let hdr_y = top_y - row_h;
        if let Some(it) = line_item(Vec2::new(x0, hdr_y), Vec2::new(x0 + wire_w, hdr_y), 0.3, None) {
            items.push(it);
        }
        let cols = [0.0_f64, 0.16, 0.37, 0.58, 0.70, 0.78, 0.87];
        let headers = ["WIRE", "FROM (REF:PIN)", "TO (REF:PIN)", "GAUGE", "COL", "CUT mm", "STRIP A/B"];
        for (i, h) in headers.iter().enumerate() {
            let cx = x0 + wire_w * cols[i];
            if i > 0
                && let Some(it) = line_item(Vec2::new(cx, table_y0), Vec2::new(cx, hdr_y), 0.2, None)
            {
                items.push(it);
            }
            add_text(&mut items, h, Vec2::new(cx + 1.5, hdr_y - 4.0), 2.1, 0.0);
        }
        let data_top = hdr_y - row_h;
        if let Some(it) = line_item(Vec2::new(x0, data_top), Vec2::new(x0 + wire_w, data_top), 0.3, None) {
            items.push(it);
        }
        for (r_idx, w) in bom.wires.iter().enumerate() {
            let ry = data_top - (r_idx as f64) * row_h;
            let next_y = ry - row_h;
            if let Some(it) = line_item(Vec2::new(x0, next_y), Vec2::new(x0 + wire_w, next_y), 0.15, None) {
                items.push(it);
            }
            let strip_str = if (w.strip_a_mm - w.strip_b_mm).abs() < 0.05 {
                format!("{:.1}", w.strip_a_mm)
            } else {
                format!("{:.1}/{:.1}", w.strip_a_mm, w.strip_b_mm)
            };
            let cells = [
                w.wire_id.clone(),
                format!("{}:{}", w.from_refdes, w.from_pin),
                format!("{}:{}", w.to_refdes, w.to_pin),
                w.gauge.clone(),
                w.color.clone(),
                format!("{:.0}", w.cut_length_mm),
                strip_str,
            ];
            for (ci, text) in cells.iter().enumerate() {
                let cx = x0 + wire_w * cols[ci];
                add_text(&mut items, text, Vec2::new(cx + 1.5, next_y + 1.5), 2.0, 0.0);
            }
        }
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::PartsList, items });
    }

    if opts.include_pinout_tables {
        let mut items = Vec::new();
        let top_y = table_y0 + conn_table_h;
        items.push(Item::Stroke { path: rect_path(conn_x0, table_y0, conn_x0 + conn_w, top_y), closed: true, width_mm: 0.4, pattern: None });
        add_text(&mut items, "CONNECTOR BOM & TERMINATIONS", Vec2::new(conn_x0 + 2.0, top_y - 4.2), 2.6, 0.0);
        let hdr_y = top_y - row_h;
        if let Some(it) = line_item(Vec2::new(conn_x0, hdr_y), Vec2::new(conn_x0 + conn_w, hdr_y), 0.3, None) {
            items.push(it);
        }
        let cols = [0.0_f64, 0.24, 0.50, 0.76, 0.87];
        let headers = ["REFDES", "HOUSING MPN", "TERM MPN", "PINS", "PLATE"];
        for (i, h) in headers.iter().enumerate() {
            let cx = conn_x0 + conn_w * cols[i];
            if i > 0
                && let Some(it) = line_item(Vec2::new(cx, table_y0), Vec2::new(cx, hdr_y), 0.2, None)
            {
                items.push(it);
            }
            add_text(&mut items, h, Vec2::new(cx + 1.5, hdr_y - 4.0), 2.1, 0.0);
        }
        let data_top = hdr_y - row_h;
        if let Some(it) = line_item(Vec2::new(conn_x0, data_top), Vec2::new(conn_x0 + conn_w, data_top), 0.3, None) {
            items.push(it);
        }
        for (r_idx, c) in bom.connectors.iter().enumerate() {
            let ry = data_top - (r_idx as f64) * row_h;
            let next_y = ry - row_h;
            if let Some(it) = line_item(Vec2::new(conn_x0, next_y), Vec2::new(conn_x0 + conn_w, next_y), 0.15, None) {
                items.push(it);
            }
            let desc = if !c.mpn.is_empty() { c.mpn.clone() } else { c.connector_type.clone() };
            let term = if !c.terminal_mpn.is_empty() { c.terminal_mpn.clone() } else { "-".to_string() };
            let cells = [c.refdes.clone(), desc, term, format!("{}/{}", c.populated_pins, c.pincount), c.plating.clone()];
            for (ci, text) in cells.iter().enumerate() {
                let cx = conn_x0 + conn_w * cols[ci];
                add_text(&mut items, text, Vec2::new(cx + 1.5, next_y + 1.5), 1.9, 0.0);
            }
        }
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::PartsList, items });
    }

    // 6. Shop Manufacturing Notes Box (bottom-left) + Engineering Title Block (bottom-right).
    let tb_w = 175.0_f64.min((sheet_w - 2.0 * margin) * 0.48);
    let tb_h = 46.0_f64;
    let tb_x0 = sheet_w - margin - tb_w;
    let tb_y0 = margin;

    if opts.include_shop_notes {
        let mut items = Vec::new();
        let nx0 = margin;
        let nw = (tb_x0 - margin - 6.0).max(120.0);
        items.push(Item::Stroke { path: rect_path(nx0, tb_y0, nx0 + nw, tb_y0 + tb_h), closed: true, width_mm: 0.35, pattern: None });
        add_text(&mut items, "MANUFACTURING & WORKMANSHIP NOTES (IPC/WHMA-A-620 CLASS 2)", Vec2::new(nx0 + 3.0, tb_y0 + tb_h - 5.2), 2.5, 0.0);
        let notes = [
            "1. WORKMANSHIP: Manufacture & inspect per IPC/WHMA-A-620 Class 2. RoHS/REACH compliant.",
            "2. TOLERANCES: Overall & branch lengths +/- 5.0 mm (+10/-0 mm on dynamic fold spans).",
            "3. TESTING: 100% continuity (<1 ohm), pin-out, and adjacent-pin / power-to-GND isolation (OL).",
            "4. PLATING: Match contact plating across all mated pairs (NO Tin-to-Gold mixing).",
            "5. LABELS: Print heat-shrink markers at both ends of every wire/bundle per From-To table.",
            "6. SLEEVING: Install PET braid & heat-shrink boots BEFORE crimping second connector end.",
        ];
        for (i, line) in notes.iter().enumerate() {
            add_text(&mut items, line, Vec2::new(nx0 + 3.0, tb_y0 + tb_h - 11.5 - (i as f64) * 5.3), 2.1, 0.0);
        }
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::Note, items });
    }

    {
        let mut items = Vec::new();
        items.push(Item::Stroke { path: rect_path(tb_x0, tb_y0, tb_x0 + tb_w, tb_y0 + tb_h), closed: true, width_mm: 0.5, pattern: None });
        if let Some(it) = line_item(Vec2::new(tb_x0, tb_y0 + 28.0), Vec2::new(tb_x0 + tb_w, tb_y0 + 28.0), 0.3, None) {
            items.push(it);
        }
        if let Some(it) = line_item(Vec2::new(tb_x0, tb_y0 + 14.0), Vec2::new(tb_x0 + tb_w, tb_y0 + 14.0), 0.3, None) {
            items.push(it);
        }
        let title = if !meta.title.is_empty() { meta.title.as_str() } else { flat.harness_name.as_str() };
        let pn = if !meta.pn.is_empty() { meta.pn.as_str() } else { flat.harness_name.as_str() };
        let rev = if !meta.revision.is_empty() { meta.revision.as_str() } else { "A" };
        add_text(&mut items, title, Vec2::new(tb_x0 + 3.0, tb_y0 + 36.0), 3.4, 0.0);
        add_text(&mut items, &format!("PART NO: {pn}   |   REV: {rev}"), Vec2::new(tb_x0 + 3.0, tb_y0 + 19.5), 2.6, 0.0);
        add_text(
            &mut items,
            &format!(
                "SCALE {:.2}:1   |   SHEET {:.0}x{:.0} mm   |   MASS {:.1} g (Cu {:.1} g)",
                eff_scale, sheet_w, sheet_h, bom.total_harness_mass_g, bom.total_copper_mass_g
            ),
            Vec2::new(tb_x0 + 3.0, tb_y0 + 5.5),
            2.3,
            0.0,
        );
        groups.push(Group { object: alloc_obj(), kind: ObjectKind::TitleBlock, items });
    }

    let scene = Scene { size_mm: Vec2::new(sheet_w, sheet_h), groups, fonts, clips: Vec::new() };
    scene.validate().map_err(|e| HarnessError::new("harness.nailboard", format!("invalid paper scene: {e}")))?;
    Ok(scene)
}
