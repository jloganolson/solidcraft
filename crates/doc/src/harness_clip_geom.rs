//! Parametric procedural OCCT B-Rep geometry builders for all 5 [`ClipKind`] harness restraints.
//!
//! Every clip solid is generated directly from live parametric inputs (`clip_kind`, actual routed
//! bundle radius, `pass_length_mm`, `normal_offset_mm`, `standoff_mm`, resolved anchor surface
//! point/normal, and verified mounting-hole offset) so every restraint sits **flush** on its
//! mounting surface (or connects continuously via an integral standoff/pedestal when elevated)
//! with zero disconnected floating rings and zero degenerate B-Rep solids.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcraft_feature_harness::drc::ClipKind;
use solidcraft_feature_harness::spline_graph::{project_point_onto_plane, unit_dir, unit_dir_or};
use solidcraft_geom::{PlaneGeom, Vec3Geom};
use solidcraft_kernel::api::record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel::{self as kernel, Body, BoolOp, FaceSurface};

/// Complete parametric inputs for generating 3D B-Rep clip hardware at one clip station.
#[derive(Clone, Debug)]
pub(crate) struct ClipGeomInput {
    /// Physical restraint category.
    pub clip_kind: ClipKind,
    /// World center of the wire bundle passing through the clip (mm).
    pub bundle_center: Vec3,
    /// Unit direction along the wire bundle pass-through axis.
    pub axis: Vec3,
    /// Optional contact point on the mounting chassis/wall face (mm).
    pub surface_point: Option<Vec3>,
    /// Optional unit outward normal of the mounting face (pointing toward `bundle_center`).
    pub surface_normal: Option<Vec3>,
    /// Optional unit lateral direction in the mounting plane toward the verified bolt ear side.
    pub bolt_side_dir: Option<Vec3>,
    /// Optional lateral distance from `surface_point` to the verified M4 bolt hole center (mm).
    pub bolt_offset_mm: Option<f64>,
    pub driver_radius_mm: Option<f64>,
    /// Actual outer radius of the wire bundle + sheathing passing through the clip (mm).
    pub bundle_radius_mm: f64,
    /// Nominal pass-through length along `axis` (mm).
    pub pass_length_mm: f64,
    /// Optional explicit standoff height override (mm).
    pub standoff_mm: Option<f64>,
    /// Estimated mounting panel thickness along `-surface_normal` (mm).
    pub panel_thickness_mm: f64,
}

/// Resolved chassis mounting context probed from non-harness frame bodies.
/// Exact mounting choice shared by the modeled restraint and its drill report.
#[derive(Clone, Debug, PartialEq)]
pub struct ClipMountContext {
    /// None for a display-only fallback without a resolved solid.
    pub frame_body: Option<String>,
    pub axis: Vec3,
    pub base_half_w_mm: f64,
    pub base_half_len_mm: f64,
    pub groove_od_mm: f64,
    /// Minimum C for the swept bundle, modeled band, cushion lips and driver.
    pub min_bolt_offset_mm: f64,
    pub surface_point: Vec3,
    pub surface_normal: Vec3,
    pub bolt_side_dir: Option<Vec3>,
    pub bolt_offset_mm: Option<f64>,
    pub panel_thickness_mm: f64,
}

/// Return `true` if `q` sits over solid material of `body` along `±normal`.
fn point_backed_by_body(body: &Body, q: Vec3, normal: Vec3) -> bool {
    for depth in [0.35_f64, 0.9, 1.8] {
        if body.contains(q - normal * depth) || body.contains(q + normal * depth) {
            return true;
        }
    }
    false
}

/// Choose an orthonormal tangent pair `(u, v)` in the plane perpendicular to unit `normal`.
fn plane_basis(normal: Vec3, hint: Option<Vec3>) -> (Vec3, Vec3) {
    let u = hint
        .and_then(|h| (h - normal * h.dot(normal)).normalized())
        .or_else(|| {
            let ref_v = if normal.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
            normal.cross(ref_v).normalized()
        })
        .unwrap_or(Vec3::X);
    let v = normal.cross(u).normalized().unwrap_or(Vec3::Y);
    (u, v)
}

/// Estimate panel thickness of `body` inward from `surface_point` along `-normal` (mm).
fn probe_panel_thickness(body: &Body, surface_point: Vec3, normal: Vec3, default_mm: f64) -> f64 {
    let mut last_inside = 0.0_f64;
    let mut saw_inside = false;
    for step in 1..=24 {
        let d = f64::from(step) * 0.5;
        if body.contains(surface_point - normal * d) {
            saw_inside = true;
            last_inside = d;
        } else if saw_inside {
            return (last_inside + 0.25).clamp(1.0, 12.0);
        }
    }
    if saw_inside {
        // Thick solid block (> 12 mm)
        12.0
    } else {
        default_mm
    }
}

/// Probe frame bodies to resolve the exact chassis mounting face, verified P-clamp bolt side/offset
/// (matching `check_clip_anchoring_and_holes` so the 3D `Ø4.5 mm` hole aligns 1:1 with `mounting_holes`),
/// and local panel thickness.
#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_clip_mount_context(
    frame_refs: &[(String, Body)],
    owner_body: Option<&str>,
    clip_pos: Vec3,
    clip_axis: Vec3,
    bundle_radius_mm: f64,
    nominal_radius_mm: f64,
    catalog_c_mm: Option<f64>,
    driver_radius_mm: Option<f64>,
    clip_kind: ClipKind,
    anchor_surface_point: Option<Vec3>,
    anchor_surface_normal: Option<Vec3>,
    pass_length_mm: f64,
) -> Option<ClipMountContext> {
    let axis_u = unit_dir(clip_axis).unwrap_or(Vec3::X);
    let (base_half_w_mm, base_half_len_mm) =
        if clip_kind == ClipKind::PrintedSaddle { saddle_base(bundle_radius_mm, pass_length_mm) } else { (0.0, 0.0) };
    let groove_od_mm = if clip_kind == ClipKind::Grommet { grommet_diameters(bundle_radius_mm).1 } else { 0.0 };
    let reach = (bundle_radius_mm + 16.0).max(18.0);
    let primary_offset = catalog_c_mm.unwrap_or_else(|| nominal_clamp_offset(nominal_radius_mm, driver_radius_mm));
    let min_bolt_offset_mm = clamp_envelope(bundle_radius_mm, driver_radius_mm);

    // Collect candidate faces from chassis bodies within reach (preferring owner_body when anchored).
    let mut candidates: Vec<(usize, f64, Vec3, Vec3)> = Vec::new();
    for (idx, (name, fb)) in frame_refs.iter().enumerate() {
        let is_owner = owner_body.is_some_and(|ob| ob == name);
        // An explicitly mounted clip may never migrate to an adjacent component.
        if owner_body.is_some() && !is_owner {
            continue;
        }
        if is_owner
            && let (Some(sp_raw), Some(sn)) = (anchor_surface_point, anchor_surface_normal)
            && let Some(mut n) = unit_dir(sn)
        {
            // Snap explicit JSON surface points onto the exact B-Rep plane of `owner_body` when
            // within 2.5 mm so minor coordinate rounding never embeds a standoff/saddle into metal.
            let mut sp = sp_raw;
            if let Some((_, fi)) = fb.face_and_dist_at(sp_raw, 2.5)
                && let Some(FaceSurface::Plane { point, normal, .. }) = kernel::face_surface(fb, fi)
            {
                let fn_u = unit_dir_or(Vec3::from(normal), n);
                if fn_u.dot(n).abs() > 0.97 {
                    sp = project_point_onto_plane(sp_raw, point, fn_u);
                    n = if fn_u.dot(n) >= 0.0 { fn_u } else { fn_u * -1.0 };
                }
            }
            if (clip_pos - sp).dot(n) < -1e-4 {
                n = n * -1.0;
            }
            let d = (clip_pos - sp).dot(n).abs();
            if d <= reach * 1.5 {
                // Prioritize the exact parametric anchor face first.
                candidates.push((idx, -1.0, sp, n));
                continue;
            }
        }
        if let Some((d, fi)) = fb.face_and_dist_at(clip_pos, reach) {
            let (sp, n) = match kernel::face_surface(fb, fi) {
                Some(FaceSurface::Plane { point, normal, .. }) => {
                    let mut n = unit_dir_or(Vec3::from(normal), Vec3::Z);
                    let sp = project_point_onto_plane(clip_pos, point, n);
                    if (clip_pos - sp).dot(n) < -1e-4 {
                        n = n * -1.0;
                    }
                    (sp, n)
                }
                Some(FaceSurface::Cylinder { origin, axis, radius, .. }) => {
                    let a = unit_dir_or(Vec3::from(axis), Vec3::Z);
                    let on_axis = origin + a * (clip_pos - origin).dot(a);
                    let n = unit_dir_or(clip_pos - on_axis, Vec3::X);
                    (on_axis + n * radius, n)
                }
                _ => {
                    let n = anchor_surface_normal.and_then(unit_dir).unwrap_or(Vec3::Z);
                    (clip_pos - n * d, n)
                }
            };
            candidates.push((idx, d, sp, n));
        }
    }
    candidates.sort_by(|a, b| a.1.total_cmp(&b.1));

    // For grommets, prefer a face whose normal is aligned with the cable axis, and orient `n_panel`
    // strictly OUTWARD from the solid panel so `sp - n_panel * (panel_t / 2)` lands dead-center in the wall!
    if clip_kind == ClipKind::Grommet {
        if let Some(&(idx, _, sp, n)) = candidates.iter().find(|c| c.3.dot(axis_u).abs() > 0.70).or_else(|| candidates.first()) {
            let fb = &frame_refs[idx].1;
            let in_neg = fb.contains(sp - n * 0.4) || fb.contains(sp - n * 1.0);
            let in_pos = fb.contains(sp + n * 0.4) || fb.contains(sp + n * 1.0);
            let n_panel = if in_pos && !in_neg { n * -1.0 } else { n };
            let thick = probe_panel_thickness(fb, sp, n_panel, 2.5);
            return Some(ClipMountContext {
                axis: axis_u,
                base_half_w_mm,
                base_half_len_mm,
                groove_od_mm,
                min_bolt_offset_mm,
                frame_body: frame_refs.get(idx).map(|(name, _)| name.clone()),
                surface_point: sp,
                surface_normal: n_panel,
                bolt_side_dir: None,
                bolt_offset_mm: None,
                panel_thickness_mm: thick,
            });
        }
    }

    // For surface-mounted clips, prefer a face mostly perpendicular to the cable axis (`|n · axis| < 0.88`).
    let mut best_fallback: Option<ClipMountContext> = None;
    for (idx, _d, sp, n) in candidates {
        let fb = &frame_refs[idx].1;
        let thick = probe_panel_thickness(fb, sp, n, 2.0);
        if n.dot(axis_u).abs() >= 0.90 {
            continue;
        }
        let lateral_hint = n.cross(axis_u).normalized();
        let (u, _) = plane_basis(n, lateral_hint);

        if clip_kind == ClipKind::PClamp {
            // The ear can flip laterally. Neither the catalog distance nor the
            // nominal one can be shortened or rotated under the cable to fit.
            let mut chosen_ok = None;
            let mut chosen_any = None;
            for side in [u, u * -1.0] {
                let q = sp + side * primary_offset;
                if !point_backed_by_body(fb, q, n) {
                    continue;
                }
                let (mu, mv) = plane_basis(n, Some(side));
                if [mu, mu * -1.0, mv, mv * -1.0].iter().all(|&d| point_backed_by_body(fb, q + d * 3.5, n)) {
                    chosen_ok = Some((side, primary_offset));
                    break;
                }
                chosen_any.get_or_insert((side, primary_offset));
            }
            if let Some((side, off)) = chosen_ok {
                return Some(ClipMountContext {
                    axis: axis_u,
                    base_half_w_mm,
                    base_half_len_mm,
                    groove_od_mm,
                    min_bolt_offset_mm,
                    frame_body: frame_refs.get(idx).map(|(name, _)| name.clone()),
                    surface_point: sp,
                    surface_normal: n,
                    bolt_side_dir: Some(side),
                    bolt_offset_mm: Some(off),
                    panel_thickness_mm: thick,
                });
            }
            if best_fallback.is_none() {
                let (side, off) = chosen_any.unwrap_or((u, primary_offset));
                best_fallback = Some(ClipMountContext {
                    axis: axis_u,
                    base_half_w_mm,
                    base_half_len_mm,
                    groove_od_mm,
                    min_bolt_offset_mm,
                    frame_body: frame_refs.get(idx).map(|(name, _)| name.clone()),
                    surface_point: sp,
                    surface_normal: n,
                    bolt_side_dir: Some(side),
                    bolt_offset_mm: Some(off),
                    panel_thickness_mm: thick,
                });
            }
        } else {
            return Some(ClipMountContext {
                axis: axis_u,
                base_half_w_mm,
                base_half_len_mm,
                groove_od_mm,
                min_bolt_offset_mm,
                frame_body: frame_refs.get(idx).map(|(name, _)| name.clone()),
                surface_point: sp,
                surface_normal: n,
                bolt_side_dir: Some(u),
                bolt_offset_mm: None,
                panel_thickness_mm: thick,
            });
        }
    }

    if best_fallback.is_some() {
        return best_fallback;
    }

    // Final fallback if anchor_surface_point/normal came from a Face GeoRef on a body not in `frame_refs`.
    if let (Some(sp), Some(sn)) = (anchor_surface_point, anchor_surface_normal)
        && let Some(mut n) = unit_dir(sn)
    {
        if (clip_pos - sp).dot(n) < -1e-4 {
            n = n * -1.0;
        }
        let lateral_hint = n.cross(axis_u).normalized();
        let (u, _) = plane_basis(n, lateral_hint);
        return Some(ClipMountContext {
            axis: axis_u,
            base_half_w_mm,
            base_half_len_mm,
            groove_od_mm,
            min_bolt_offset_mm,
            frame_body: None,
            surface_point: sp,
            surface_normal: n,
            bolt_side_dir: Some(u),
            bolt_offset_mm: Some(primary_offset),
            panel_thickness_mm: 2.0,
        });
    }

    None
}

// ---------------------------------------------------------------------------
// 2D Region & Kernel Primitive Helpers
// ---------------------------------------------------------------------------

fn circle_loop_ccw(center: Vec2, radius: f64) -> Loop2 {
    let r = radius.max(0.2);
    Loop2 {
        segs: vec![
            Seg2::Arc { center, radius: r, start: 0.0, sweep: PI },
            Seg2::Arc { center, radius: r, start: PI, sweep: PI },
        ],
    }
}

fn circle_loop_cw(center: Vec2, radius: f64) -> Loop2 {
    let r = radius.max(0.2);
    Loop2 {
        segs: vec![
            Seg2::Arc { center, radius: r, start: 0.0, sweep: -PI },
            Seg2::Arc { center, radius: r, start: -PI, sweep: -PI },
        ],
    }
}

fn circle_region_at(center: Vec2, radius: f64) -> Region2 {
    Region2 { outer: circle_loop_ccw(center, radius), holes: Vec::new() }
}

fn annulus_region_at(center: Vec2, r_outer: f64, r_inner: f64) -> Region2 {
    let ro = r_outer.max(0.6);
    let ri = r_inner.clamp(0.25, (ro - 0.25).max(0.25));
    Region2 { outer: circle_loop_ccw(center, ro), holes: vec![circle_loop_cw(center, ri)] }
}

fn rect_region_bounds(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    let (xa, xb) = if x0 <= x1 { (x0, x1) } else { (x1, x0) };
    let (ya, yb) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
    let xb = xb.max(xa + 0.2);
    let yb = yb.max(ya + 0.2);
    Region2 {
        outer: Loop2::polygon(&[Vec2::new(xa, ya), Vec2::new(xb, ya), Vec2::new(xb, yb), Vec2::new(xa, yb)]),
        holes: Vec::new(),
    }
}

/// Rounded mounting ear foot in `(x = +u, y = w)` plane spanning `[x0 .. bolt_x]` plus a
/// semicircular end of radius `half_w` centered at `(bolt_x, 0)`, with a circular hole of radius
/// `hole_r` punched at `(bolt_x, 0)`.
fn rounded_ear_with_hole(x0: f64, bolt_x: f64, half_w: f64, hole_r: f64) -> Region2 {
    let hw = half_w.max(hole_r + 0.8);
    let bx = bolt_x.max(x0 + 0.5);
    let p_bl = Vec2::new(x0, -hw);
    let p_br = Vec2::new(bx, -hw);
    let p_tr = Vec2::new(bx, hw);
    let p_tl = Vec2::new(x0, hw);
    let outer = Loop2 {
        segs: vec![
            Seg2::Line { a: p_bl, b: p_br },
            Seg2::Arc { center: Vec2::new(bx, 0.0), radius: hw, start: -FRAC_PI_2, sweep: PI },
            Seg2::Line { a: p_tr, b: p_tl },
            Seg2::Line { a: p_tl, b: p_bl },
        ],
    };
    Region2 { outer, holes: vec![circle_loop_cw(Vec2::new(bx, 0.0), hole_r)] }
}

/// Union multiple solids cleanly, gracefully falling back to sequential `BoolOp::Union` or first body.
fn union_solids(mut solids: Vec<Body>) -> Option<Body> {
    match solids.len() {
        0 => None,
        1 => solids.pop(),
        _ => {
            let refs: Vec<&Body> = solids.iter().collect();
            if let Ok(u) = kernel::union_all(&refs) {
                return Some(u);
            }
            let mut iter = solids.into_iter();
            let mut acc = iter.next()?;
            for b in iter {
                if let Ok(Some(merged)) = kernel::boolean(&acc, &b, BoolOp::Union) {
                    acc = merged;
                }
            }
            Some(acc)
        }
    }
}

/// Subtract `tool` from `base`, keeping `base` unchanged if the cut returns empty/error.
fn cut_solid(base: Body, tool: &Body) -> Body {
    match kernel::boolean(&base, tool, BoolOp::Cut) {
        Ok(Some(res)) => res,
        _ => base,
    }
}

/// Build an orthonormal right-handed surface-mounted frame `(sp_on_plane, u_side, v_normal, w_axis, h_center)`.
///
/// In `sec_plane = Plane { origin: sp_on_plane, x: u_side, y: v_normal }`:
/// - `y = 0.0` is the exact mounting surface plane,
/// - `(0.0, h_center)` is the wire bundle centerline,
/// - `+x` (`u_side`) points toward the mounting ear / locking head side,
/// - extrusion axis `z = u_side × v_normal` aligns with `±axis`.
fn surface_clip_frame(input: &ClipGeomInput, fallback_clearance_mm: f64) -> Option<(Vec3, Vec3, Vec3, Vec3, f64)> {
    let axis_u = unit_dir(input.axis)?;
    // Keep the bolt exactly normal to its seat, including on slightly tilted runs.
    if input.clip_kind == ClipKind::PClamp
        && let (Some(sp), Some(n), Some(side)) = (input.surface_point, input.surface_normal, input.bolt_side_dir)
    {
        let h = (input.bundle_center - sp).dot(n);
        return Some((sp, side, n, side.cross(n).normalized()?, h));
    }
    let v_raw = input
        .surface_normal
        .and_then(unit_dir)
        .and_then(|n| (n - axis_u * n.dot(axis_u)).normalized())
        .or_else(|| (Vec3::Z - axis_u * axis_u.z).normalized())
        .or_else(|| (Vec3::Y - axis_u * axis_u.y).normalized())
        .or_else(|| (Vec3::X - axis_u * axis_u.x).normalized())?;

    let u_raw = input
        .bolt_side_dir
        .and_then(unit_dir)
        .and_then(|s| {
            let proj = s - v_raw * s.dot(v_raw) - axis_u * s.dot(axis_u);
            proj.normalized()
        })
        .or_else(|| v_raw.cross(axis_u).normalized())?;

    // Right-handed `(u_raw, v_raw, w_eff)` so `Plane { origin, x: u_raw, y: v_raw }` extrudes along `+w_eff`.
    let w_eff = u_raw.cross(v_raw).normalized()?;

    let h_center = match input.surface_point {
        Some(sp) => {
            let h = (input.bundle_center - sp).dot(v_raw);
            if h.is_finite() && h >= -0.5 {
                h
            } else {
                input.bundle_radius_mm + fallback_clearance_mm
            }
        }
        None => input.bundle_radius_mm + fallback_clearance_mm,
    };

    let sp_on_plane = input.bundle_center - v_raw * h_center;
    if !sp_on_plane.is_finite() || !h_center.is_finite() {
        return None;
    }
    Some((sp_on_plane, u_raw, v_raw, w_eff, h_center))
}

// ---------------------------------------------------------------------------
// Public Entry Point
// ---------------------------------------------------------------------------

/// Build procedural OCCT B-Rep solid(s) for a harness clip station.
///
/// Returns `(suffix, Body)` pairs (e.g. `("", main_body)`, `("_cushion", rubber_liner)`),
/// each already colored with realistic material RGB values and ready to insert into `ModelState`.
pub(crate) fn build_clip_geometry(input: &ClipGeomInput) -> Vec<(String, Body)> {
    if !input.bundle_center.is_finite() || !input.axis.is_finite() || !input.bundle_radius_mm.is_finite() {
        return Vec::new();
    }
    match input.clip_kind {
        ClipKind::PClamp => build_p_clamp(input),
        ClipKind::PrintedSaddle => build_printed_saddle(input),
        ClipKind::FirTree => build_fir_tree(input),
        ClipKind::ZipTieBridge => build_zip_tie_bridge(input),
        ClipKind::Grommet => build_grommet(input),
    }
}

// ---------------------------------------------------------------------------
// 1. PClamp — Cushioned Adel / McMaster 3225T Loop Clamp + Integral Standoff
// ---------------------------------------------------------------------------

const WRAP_GAP: f64 = 0.26;
const MAX_CUSHION: f64 = 1.45;
const BAND: f64 = 1.4;
const LIP: f64 = 0.16;
const WASHER_RADIUS: f64 = 4.5;
const NECK_MARGIN: f64 = 1.5;

fn driver_radius(driver: Option<f64>) -> f64 {
    driver.unwrap_or(WASHER_RADIUS).max(WASHER_RADIUS)
}

// Upper bound even when the wall thins on a tight mounting plane.
fn clamp_envelope(radius: f64, driver: Option<f64>) -> f64 {
    radius.max(0.75) + WRAP_GAP + MAX_CUSHION + BAND + LIP + driver_radius(driver)
}

fn nominal_clamp_offset(radius: f64, driver: Option<f64>) -> f64 {
    clamp_envelope(radius, driver) + NECK_MARGIN
}

fn build_p_clamp(input: &ClipGeomInput) -> Vec<(String, Body)> {
    let r_b = input.bundle_radius_mm.clamp(0.75, 22.0);
    let wrap_clr = WRAP_GAP;
    let t_cush_nom = (0.12 * r_b + 0.85).clamp(0.9, MAX_CUSHION);
    let t_band_nom = BAND;

    let Some((sp_on_plane, u, v, w_eff, h_c_raw)) = surface_clip_frame(input, wrap_clr + t_cush_nom + t_band_nom) else {
        return Vec::new();
    };
    let h_c = h_c_raw.max(r_b + wrap_clr + 0.6);

    // Adapt radial wall slightly when `normal_offset` is very tight so the band + rubber lip never poke below `y = 0`,
    // while strictly preserving `cush_inner >= r_b + wrap_clr` outside any cable sheath.
    let lip_pad = LIP;
    let avail_below = (h_c - (r_b + wrap_clr) - lip_pad).max(0.9);
    let t_cush = if avail_below < t_cush_nom + t_band_nom {
        (avail_below * 0.46).clamp(0.45, t_cush_nom)
    } else {
        t_cush_nom
    };
    let t_band = if avail_below < t_cush + t_band_nom {
        (avail_below - t_cush).clamp(0.80, t_band_nom)
    } else {
        t_band_nom
    };

    let cush_inner = r_b + wrap_clr;
    let r_in = cush_inner + t_cush;
    let r_out = r_in + t_band;
    let r_mid = 0.5 * (r_in + r_out);
    let band_w = if input.pass_length_mm > 1.0 { input.pass_length_mm.clamp(9.5, 14.0) } else { 11.5 };
    let half_w = band_w * 0.5;
    let ear_t = 2.4_f64;
    let hole_r = 2.25_f64; // Exact Ø4.5 mm M4 clearance through-hole

    // Exact lateral M4 bolt-hole offset matching `check_clip_anchoring_and_holes`.
    let bolt_off = input
        .bolt_offset_mm
        .filter(|x| x.is_finite() && *x >= 5.0)
        .unwrap_or_else(|| nominal_clamp_offset(r_b, input.driver_radius_mm));

    // Determine whether the clamp ear sits flush at `y = 0.02` or rides atop an integral standoff boss.
    let seat_y = 0.02_f64;
    let elevated = h_c > r_out + 1.8;
    let ear_y0 = if elevated {
        input
            .standoff_mm
            .filter(|s| s.is_finite() && *s >= 0.0)
            .unwrap_or(h_c - r_out)
            .clamp(seat_y, (h_c - r_in).max(seat_y))
    } else {
        seat_y
    };
    let ear_y1 = ear_y0 + ear_t;

    let sec_plane = Plane { origin: sp_on_plane, x: u, y: v };
    // Mounting plane whose extrusion `+z` points along `+v` (`u × (-w_eff) = +v` since `u × v = w_eff`).
    let mount_plane = Plane { origin: sp_on_plane, x: u, y: w_eff * -1.0 };

    let mut steel_solids: Vec<Body> = Vec::new();

    // 1a. Circular stainless steel strap band around `(0, h_c)`.
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[annulus_region_at(Vec2::new(0.0, h_c), r_out, r_in)], -half_w, half_w)
        && let Some(ring) = b.pop()
    {
        steel_solids.push(ring);
    }

    // 1b. Smooth tangent P-clamp neck bridging the circular band to the flat double-folded ear.
    let x_neck_end = (bolt_off - driver_radius(input.driver_radius_mm) - 0.15).max(1.2);
    let y_bot_ring = (h_c - r_mid).clamp(ear_y0 + 0.1, h_c - 0.2);
    let sh_theta = -0.18_f64;
    let mut sh_x = r_out * sh_theta.cos();
    let mut sh_y = h_c + r_out * sh_theta.sin();
    if sh_x > x_neck_end - 0.15 {
        sh_x = (x_neck_end - 0.15).max(0.4);
        let dy = (r_out * r_out - sh_x * sh_x).max(0.0).sqrt();
        sh_y = (h_c - dy).max(ear_y1 + 0.35);
    }
    let neck_pts = if sh_y > ear_y1 + 0.25 && x_neck_end > 0.6 {
        vec![
            Vec2::new(0.0, ear_y0),
            Vec2::new(x_neck_end, ear_y0),
            Vec2::new(x_neck_end, ear_y1),
            Vec2::new(sh_x, sh_y),
            Vec2::new((r_mid * 0.65).min(sh_x), h_c),
            Vec2::new(0.0, y_bot_ring),
        ]
    } else {
        vec![
            Vec2::new(0.0, ear_y0),
            Vec2::new(x_neck_end.max(1.2), ear_y0),
            Vec2::new(x_neck_end.max(1.2), ear_y1),
            Vec2::new(0.0, ear_y1.max(y_bot_ring + 0.4)),
        ]
    };
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[Region2 { outer: Loop2::polygon(&neck_pts), holes: Vec::new() }], -half_w, half_w)
        && let Some(neck) = b.pop()
    {
        steel_solids.push(neck);
    }

    // 1c. Rounded flat mounting ear flange sitting flush on `ear_y0 .. ear_y1` with exact `Ø4.5 mm` hole.
    let ear_half_w = half_w.clamp(4.4, 6.2);
    let ear_x0 = (r_in * 0.25).min(bolt_off - 3.5).max(0.0);
    if let Ok(mut b) = kernel::extrude(&mount_plane, &[rounded_ear_with_hole(ear_x0, bolt_off, ear_half_w, hole_r)], ear_y0, ear_y1)
        && let Some(ear) = b.pop()
    {
        steel_solids.push(ear);
    }

    let mut parts: Vec<(String, Body)> = Vec::new();
    let steel_rgb = Some([0.74_f32, 0.77, 0.81]); // Brushed 304 stainless steel
    if let Some(mut steel_body) = union_solids(steel_solids) {
        // Re-cut the circular cushion bore & `Ø4.5 mm` M4 through-hole so both bores are 100% crisp.
        if let Ok(mut b) = kernel::extrude(&sec_plane, &[circle_region_at(Vec2::new(0.0, h_c), r_in)], -(half_w + 1.5), half_w + 1.5)
            && let Some(bore) = b.pop()
        {
            steel_body = cut_solid(steel_body, &bore);
        }
        if let Ok(mut b) =
            kernel::extrude(&mount_plane, &[circle_region_at(Vec2::new(bolt_off, 0.0), hole_r)], ear_y0 - 1.5, ear_y1 + 0.15)
            && let Some(bolt_cut) = b.pop()
        {
            steel_body = cut_solid(steel_body, &bolt_cut);
        }
        parts.push((String::new(), steel_body.with_color(steel_rgb)));
    }

    // 1d. Integral machined aluminum standoff boss connecting an elevated P-clamp ear flush down to `y = 0.02`.
    if ear_y0 > 0.45 {
        let mut boss_solids = Vec::new();
        let boss_r = 4.6_f64;
        let flange_r = 5.4_f64;
        let flange_h = (ear_y0 * 0.35).clamp(1.0, 2.0).min(ear_y0);
        if let Ok(mut b) = kernel::extrude(&mount_plane, &[annulus_region_at(Vec2::new(bolt_off, 0.0), boss_r, hole_r)], seat_y, ear_y0 + 0.05)
            && let Some(col) = b.pop()
        {
            boss_solids.push(col);
        }
        if ear_y0 >= 2.2
            && let Ok(mut b) =
                kernel::extrude(&mount_plane, &[annulus_region_at(Vec2::new(bolt_off, 0.0), flange_r, hole_r)], seat_y, flange_h)
            && let Some(fl) = b.pop()
        {
            boss_solids.push(fl);
        }
        if let Some(boss) = union_solids(boss_solids) {
            parts.push(("_standoff".into(), boss.with_color(Some([0.56, 0.60, 0.66]))));
        }
    }

    // 1e. Matte charcoal EPDM rubber cushion sleeve protruding `0.65 mm` past each side of the steel band
    //     with authentic rolled outer retention lips wrapping the edges of the steel strap.
    let mut cush_solids = Vec::new();
    let cush_half_w = half_w + 0.65;
    let lip_outer = r_out + lip_pad;
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[annulus_region_at(Vec2::new(0.0, h_c), r_in + 0.02, cush_inner)], -cush_half_w, cush_half_w)
        && let Some(liner) = b.pop()
    {
        cush_solids.push(liner);
    }
    for (z0, z1) in [(-cush_half_w - 0.55, -half_w - 0.02), (half_w + 0.02, cush_half_w + 0.55)] {
        if let Ok(mut b) = kernel::extrude(&sec_plane, &[annulus_region_at(Vec2::new(0.0, h_c), lip_outer, cush_inner)], z0, z1)
            && let Some(lip) = b.pop()
        {
            cush_solids.push(lip);
        }
    }
    if let Some(cushion) = union_solids(cush_solids) {
        parts.push(("_cushion".into(), cushion.with_color(Some([0.13, 0.14, 0.16]))));
    }

    parts
}

// ---------------------------------------------------------------------------
// 2. PrintedSaddle — Integral ASA/PETG-CF U-Cradle + Zip-Tie Bridge Tunnels
// ---------------------------------------------------------------------------

pub(crate) fn saddle_half_width(length: f64) -> f64 {
    if length > 1.0 { length.clamp(9.5, 16.0) * 0.5 } else { 5.6 }
}

fn saddle_base(radius: f64, length: f64) -> (f64, f64) {
    let r = radius.clamp(0.75, 22.0);
    let shoulder = (3.8 + 0.10 * r).clamp(3.8, 5.4);
    (r + 0.25 + shoulder + 1.0, saddle_half_width(length))
}

fn build_printed_saddle(input: &ClipGeomInput) -> Vec<(String, Body)> {
    let r_b = input.bundle_radius_mm.clamp(0.75, 22.0);
    let cradle_r = r_b + 0.25;
    let Some((sp_on_plane, u, v, w_eff, h_c_raw)) = surface_clip_frame(input, 3.2) else {
        return Vec::new();
    };
    let h_c = h_c_raw.max(cradle_r + 1.2);
    let (base_half, half_w) = saddle_base(r_b, input.pass_length_mm);
    let x_out = base_half - 1.0;
    let y_top = (h_c + r_b * 0.20).max(3.6);
    let floor_h = h_c - cradle_r;

    let sec_plane = Plane { origin: sp_on_plane, x: u, y: v };
    let mount_plane = Plane { origin: sp_on_plane, x: u, y: w_eff * -1.0 };

    // 2a. Chamfered trapezoidal ASA/PETG-CF U-cradle block seated flush at `y = 0.02`.
    let base_flare = 1.0_f64;
    let top_chamfer = 0.7_f64;
    let block_pts = [
        Vec2::new(-(x_out + base_flare), 0.02),
        Vec2::new(x_out + base_flare, 0.02),
        Vec2::new(x_out, 1.1),
        Vec2::new(x_out, (y_top - top_chamfer).max(2.0)),
        Vec2::new(x_out - top_chamfer, y_top),
        Vec2::new(-(x_out - top_chamfer), y_top),
        Vec2::new(-x_out, (y_top - top_chamfer).max(2.0)),
        Vec2::new(-x_out, 1.1),
    ];
    let mut parts: Vec<(String, Body)> = Vec::new();
    let Some(mut saddle) = kernel::extrude(&sec_plane, &[Region2 { outer: Loop2::polygon(&block_pts), holes: Vec::new() }], -half_w, half_w)
        .ok()
        .and_then(|mut b| b.pop())
    else {
        return Vec::new();
    };

    // Cut the semicircular drop-in U-cradle channel matching `cradle_r`.
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[circle_region_at(Vec2::new(0.0, h_c), cradle_r)], -(half_w + 1.5), half_w + 1.5)
        && let Some(bore) = b.pop()
    {
        saddle = cut_solid(saddle, &bore);
    }
    if let Ok(mut b) =
        kernel::extrude(&sec_plane, &[rect_region_bounds(-cradle_r, h_c, cradle_r, y_top + 2.0)], -(half_w + 1.5), half_w + 1.5)
        && let Some(throat) = b.pop()
    {
        saddle = cut_solid(saddle, &throat);
    }

    // Cut crisp `4.5 × 2.0 mm` pass-through zip-tie bridge tunnel(s).
    let slot_half_w = 2.3_f64; // 4.6 mm axial width for 4.5 mm cable tie
    let tunnel_y0 = 0.35_f64;
    let tunnel_y1 = 2.30_f64; // ~2.0 mm vertical clearance
    let has_under_tunnel = floor_h >= 2.55;
    if has_under_tunnel {
        // Transverse bridge tunnel running straight under the U-cradle floor (`-x` to `+x`).
        if let Ok(mut b) = kernel::extrude(
            &sec_plane,
            &[rect_region_bounds(-(x_out + base_flare + 2.0), tunnel_y0, x_out + base_flare + 2.0, tunnel_y1)],
            -slot_half_w,
            slot_half_w,
        ) && let Some(tun) = b.pop()
        {
            saddle = cut_solid(saddle, &tun);
        }
    } else {
        // Low-profile saddle: punch twin lateral `4.5 × 2.0 mm` bridge tunnels through left & right shoulders.
        let win_in = cradle_r + 0.7;
        let win_out = x_out + base_flare + 2.0;
        let win_y1 = (y_top - 1.5).clamp(tunnel_y0 + 1.5, tunnel_y1);
        for sign in [-1.0_f64, 1.0] {
            let (xa, xb) = if sign > 0.0 { (win_in, win_out) } else { (-win_out, -win_in) };
            if let Ok(mut b) = kernel::extrude(&sec_plane, &[rect_region_bounds(xa, tunnel_y0, xb, win_y1)], -slot_half_w, slot_half_w)
                && let Some(tun) = b.pop()
            {
                saddle = cut_solid(saddle, &tun);
            }
        }
    }

    // Subtle matte carbon PETG-CF / ASA color (distinct from steel and black nylon strap).
    parts.push((String::new(), saddle.with_color(Some([0.28, 0.30, 0.34]))));

    // 2b. Snug satin-black nylon zip-tie strap threading through the bridge tunnel(s) & wrapping the bundle/sheath.
    //     `r_strap_in = r_b + 0.18` guarantees clean wrap clearance strictly OUTSIDE any swept cable sheath!
    let strap_t = 1.4_f64;
    let strap_half_w = 2.15_f64; // 4.3 mm wide strap inside 4.6 mm tunnel
    let r_strap_in = r_b + 0.18;
    let r_strap_out = r_strap_in + strap_t;
    let mut strap_solids = Vec::new();

    if has_under_tunnel {
        // Complete closed nylon loop cinching over the bundle (`45°..135°` top arc), sweeping cleanly
        // down across the printed shoulders, and threading back through the under-cradle tunnel.
        let x_leg_in = (x_out + 0.08).max(r_strap_in + 0.4);
        let x_leg_out = x_leg_in + strap_t;
        let y_tun_bot = tunnel_y0 + 0.25;
        let y_tun_top = y_tun_bot + strap_t;
        let ang = std::f64::consts::FRAC_PI_4; // 45° — keeps inner arc strictly above `y_top`
        let c45 = ang.cos();
        let s45 = ang.sin();
        let y_sh_in = y_top.min(h_c + r_strap_in * s45 - 0.35).max(y_tun_top + 0.6);
        let y_sh_out = y_sh_in + strap_t;
        let outer = Loop2 {
            segs: vec![
                Seg2::Line { a: Vec2::new(-x_leg_out, y_tun_bot), b: Vec2::new(x_leg_out, y_tun_bot) },
                Seg2::Line { a: Vec2::new(x_leg_out, y_tun_bot), b: Vec2::new(x_leg_out, y_sh_out) },
                Seg2::Line {
                    a: Vec2::new(x_leg_out, y_sh_out),
                    b: Vec2::new(r_strap_out * c45, h_c + r_strap_out * s45),
                },
                Seg2::Arc { center: Vec2::new(0.0, h_c), radius: r_strap_out, start: ang, sweep: FRAC_PI_2 },
                Seg2::Line {
                    a: Vec2::new(-r_strap_out * c45, h_c + r_strap_out * s45),
                    b: Vec2::new(-x_leg_out, y_sh_out),
                },
                Seg2::Line { a: Vec2::new(-x_leg_out, y_sh_out), b: Vec2::new(-x_leg_out, y_tun_bot) },
            ],
        };
        let inner = Loop2 {
            segs: vec![
                Seg2::Arc { center: Vec2::new(0.0, h_c), radius: r_strap_in, start: PI - ang, sweep: -FRAC_PI_2 },
                Seg2::Line {
                    a: Vec2::new(r_strap_in * c45, h_c + r_strap_in * s45),
                    b: Vec2::new(x_leg_in, y_sh_in),
                },
                Seg2::Line { a: Vec2::new(x_leg_in, y_sh_in), b: Vec2::new(x_leg_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(x_leg_in, y_tun_top), b: Vec2::new(-x_leg_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(-x_leg_in, y_tun_top), b: Vec2::new(-x_leg_in, y_sh_in) },
                Seg2::Line {
                    a: Vec2::new(-x_leg_in, y_sh_in),
                    b: Vec2::new(-r_strap_in * c45, h_c + r_strap_in * s45),
                },
            ],
        };
        if let Ok(mut b) = kernel::extrude(&sec_plane, &[Region2 { outer, holes: vec![inner] }], -strap_half_w, strap_half_w)
            && let Some(loop_body) = b.pop()
        {
            strap_solids.push(loop_body);
        }
    } else {
        // Low-profile: continuous top strap arch (`45°..135°`) sweeping cleanly over the sheath and
        // down through both lateral shoulder bridge tunnels (never poking below `y = 0`).
        let x_leg_in = (x_out + 0.08).max(r_strap_in + 0.4);
        let x_leg_out = x_leg_in + strap_t;
        let y_tun_bot = tunnel_y0 + 0.25;
        let y_tun_top = (y_tun_bot + strap_t).min(y_top - 0.8);
        let ang = std::f64::consts::FRAC_PI_4;
        let c45 = ang.cos();
        let s45 = ang.sin();
        let y_sh_in = y_top.min(h_c + r_strap_in * s45 - 0.35).max(y_tun_top + 0.5);
        let y_sh_out = y_sh_in + strap_t;
        let x_tun_in = cradle_r + 0.75;
        // Continuous U-arch loop over the bundle + shoulders + twin lateral tunnel hooks
        let arch_pts = Loop2 {
            segs: vec![
                Seg2::Line { a: Vec2::new(-x_leg_out, y_tun_bot), b: Vec2::new(-x_tun_in, y_tun_bot) },
                Seg2::Line { a: Vec2::new(-x_tun_in, y_tun_bot), b: Vec2::new(-x_tun_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(-x_tun_in, y_tun_top), b: Vec2::new(-x_leg_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(-x_leg_in, y_tun_top), b: Vec2::new(-x_leg_in, y_sh_in) },
                Seg2::Line {
                    a: Vec2::new(-x_leg_in, y_sh_in),
                    b: Vec2::new(-r_strap_in * c45, h_c + r_strap_in * s45),
                },
                Seg2::Arc { center: Vec2::new(0.0, h_c), radius: r_strap_in, start: PI - ang, sweep: -FRAC_PI_2 },
                Seg2::Line {
                    a: Vec2::new(r_strap_in * c45, h_c + r_strap_in * s45),
                    b: Vec2::new(x_leg_in, y_sh_in),
                },
                Seg2::Line { a: Vec2::new(x_leg_in, y_sh_in), b: Vec2::new(x_leg_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(x_leg_in, y_tun_top), b: Vec2::new(x_tun_in, y_tun_top) },
                Seg2::Line { a: Vec2::new(x_tun_in, y_tun_top), b: Vec2::new(x_tun_in, y_tun_bot) },
                Seg2::Line { a: Vec2::new(x_tun_in, y_tun_bot), b: Vec2::new(x_leg_out, y_tun_bot) },
                Seg2::Line { a: Vec2::new(x_leg_out, y_tun_bot), b: Vec2::new(x_leg_out, y_sh_out) },
                Seg2::Line {
                    a: Vec2::new(x_leg_out, y_sh_out),
                    b: Vec2::new(r_strap_out * c45, h_c + r_strap_out * s45),
                },
                Seg2::Arc { center: Vec2::new(0.0, h_c), radius: r_strap_out, start: ang, sweep: FRAC_PI_2 },
                Seg2::Line {
                    a: Vec2::new(-r_strap_out * c45, h_c + r_strap_out * s45),
                    b: Vec2::new(-x_leg_out, y_sh_out),
                },
                Seg2::Line { a: Vec2::new(-x_leg_out, y_sh_out), b: Vec2::new(-x_leg_out, y_tun_bot) },
            ],
        };
        if let Ok(mut b) = kernel::extrude(&sec_plane, &[Region2 { outer: arch_pts, holes: Vec::new() }], -strap_half_w, strap_half_w)
            && let Some(arch_body) = b.pop()
        {
            strap_solids.push(arch_body);
        }
    }

    // Compact ratchet locking head tucked neatly on the `+u` shoulder overlapping the strap loop.
    let head_x0 = (x_out + 0.08).max(r_strap_in + 0.4) - 0.8;
    let head_y0 = (y_top - 0.8).max(tunnel_y1 + 0.3);
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[rect_region_bounds(head_x0, head_y0, head_x0 + 4.2, head_y0 + 3.4)], -2.6, 2.6)
        && let Some(head) = b.pop()
    {
        strap_solids.push(head);
    }
    // Neat clipped zip-tie tail exiting `+u` from the ratchet head.
    if let Ok(mut b) =
        kernel::extrude(&mount_plane, &[rect_region_bounds(head_x0 + 3.8, -strap_half_w, head_x0 + 6.4, strap_half_w)], head_y0 + 1.0, head_y0 + 2.3)
        && let Some(tail) = b.pop()
    {
        strap_solids.push(tail);
    }

    if let Some(strap) = union_solids(strap_solids) {
        parts.push(("_strap".into(), strap.with_color(Some([0.10, 0.11, 0.13]))));
    }

    parts
}

// ---------------------------------------------------------------------------
// 3. FirTree — Push-Mount Ø6.5 mm Fir-Tree Cable Tie (e.g. HellermannTyton T50RFT6)
// ---------------------------------------------------------------------------

fn build_fir_tree(input: &ClipGeomInput) -> Vec<(String, Body)> {
    let r_b = input.bundle_radius_mm.clamp(0.75, 22.0);
    let Some((sp_on_plane, u, v, w_eff, h_c_raw)) = surface_clip_frame(input, 4.8) else {
        return Vec::new();
    };
    let h_c = h_c_raw.max(r_b + 1.8);

    let sec_plane = Plane { origin: sp_on_plane, x: u, y: v };
    let mount_plane = Plane { origin: sp_on_plane, x: u, y: w_eff * -1.0 };

    let mut anchor_solids: Vec<Body> = Vec::new();

    // 3a. Single-revolve domed tensioning umbrella (`Ø14.8 mm`, flush at `y = 0.0`) +
    //     4-tier ribbed/stepped `Ø6.5 mm` tapered fir-tree stem extending `-8.2 mm` into panel!
    //     Revolved CCW in `(x = r >= 0, y = height along +v)`.
    let ft_pts = [
        Vec2::new(0.0, -8.2),
        Vec2::new(1.15, -8.2),
        Vec2::new(1.80, -7.5),
        // Barb 4 (bottom lead-in)
        Vec2::new(2.85, -6.9),
        Vec2::new(2.85, -6.5),
        Vec2::new(2.00, -5.8),
        // Barb 3
        Vec2::new(3.15, -5.2),
        Vec2::new(3.15, -4.8),
        Vec2::new(2.10, -4.1),
        // Barb 2
        Vec2::new(3.35, -3.5),
        Vec2::new(3.35, -3.1),
        Vec2::new(2.15, -2.4),
        // Barb 1 (top retention fin just under panel)
        Vec2::new(3.55, -1.8),
        Vec2::new(3.55, -1.4),
        Vec2::new(2.25, -0.7),
        // Panel entry neck
        Vec2::new(3.05, -0.2),
        Vec2::new(4.30, 0.0),
        // Domed umbrella tensioning flange resting 100% FLUSH on `y = 0.0` (`Ø14.8 mm`)
        Vec2::new(7.40, 0.0),
        Vec2::new(7.40, 0.70),
        Vec2::new(5.80, 1.70),
        Vec2::new(3.80, 2.35),
        Vec2::new(0.0, 2.35),
    ];
    let ft_region = Region2 { outer: Loop2::polygon(&ft_pts), holes: Vec::new() };
    if let Ok(mut b) = kernel::revolve(&sec_plane, &[ft_region], Vec2::ZERO, Vec2::Y, TAU)
        && let Some(stem_and_umb) = b.pop()
    {
        anchor_solids.push(stem_and_umb);
    }

    // 3b. Compact tie-lock head + continuous pedestal neck connecting umbrella (`y = 2.0`) up to bundle (`h_c - r_b`).
    let y_head_top = (h_c - r_b + 0.5).max(2.8);
    let y_head_bot = (y_head_top - 2.8).max(1.6);
    if y_head_bot > 2.2
        && let Ok(mut b) = kernel::extrude(&mount_plane, &[rect_region_bounds(-2.8, -2.4, 2.8, 2.4)], 1.9, y_head_bot + 0.25)
        && let Some(neck) = b.pop()
    {
        anchor_solids.push(neck);
    }
    if let Ok(mut b) = kernel::extrude(&mount_plane, &[rect_region_bounds(-3.8, -2.8, 3.8, 2.8)], y_head_bot, y_head_top)
        && let Some(lock_head) = b.pop()
    {
        anchor_solids.push(lock_head);
    }

    let mut parts: Vec<(String, Body)> = Vec::new();
    let r_in = r_b + 0.18;
    if let Some(mut anchor_body) = union_solids(anchor_solids) {
        // Carve clean saddle cradle into top of locking head so it hugs outside any cable sheath.
        if let Ok(mut b) = kernel::extrude(&sec_plane, &[circle_region_at(Vec2::new(0.0, h_c), r_in)], -4.0, 4.0)
            && let Some(bore) = b.pop()
        {
            anchor_body = cut_solid(anchor_body, &bore);
        }
        parts.push((String::new(), anchor_body.with_color(Some([0.17, 0.19, 0.22]))));
    }

    // 3c. Snug nylon strap band (`1.4 mm` thick × `4.6 mm` wide) wrapping outside the bundle/sheath + neat clipped tail stub.
    let strap_t = 1.4_f64;
    let strap_half_w = 2.3_f64;
    let r_out = r_in + strap_t;
    let mut strap_solids = Vec::new();
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[annulus_region_at(Vec2::new(0.0, h_c), r_out, r_in)], -strap_half_w, strap_half_w)
        && let Some(band) = b.pop()
    {
        strap_solids.push(band);
    }
    // Clipped tail stub exiting `+u` from the tie-lock head.
    let tail_y = 0.5 * (y_head_bot + y_head_top);
    if let Ok(mut b) =
        kernel::extrude(&mount_plane, &[rect_region_bounds(3.4, -strap_half_w, 6.8, strap_half_w)], tail_y - 0.65, tail_y + 0.65)
        && let Some(tail) = b.pop()
    {
        strap_solids.push(tail);
    }
    if let Some(strap) = union_solids(strap_solids) {
        parts.push(("_strap".into(), strap.with_color(Some([0.10, 0.11, 0.13]))));
    }

    parts
}

// ---------------------------------------------------------------------------
// 4. ZipTieBridge — Sheet-Metal Dual-Slot Cable Tie (`4.5 × 2.0 mm` Slots)
// ---------------------------------------------------------------------------

fn build_zip_tie_bridge(input: &ClipGeomInput) -> Vec<(String, Body)> {
    let r_b = input.bundle_radius_mm.clamp(0.75, 22.0);
    let Some((sp_on_plane, u, v, w_eff, h_c_raw)) = surface_clip_frame(input, 0.6) else {
        return Vec::new();
    };
    let strap_t = 1.4_f64;
    let strap_half_w = 2.25_f64; // 4.5 mm wide nylon strap
    let r_in = r_b + 0.18;
    let r_out = r_in + strap_t;
    let h_eff = h_c_raw.max(r_in + 0.25);

    // Dive cleanly through sheet-metal panel thickness (return across back face if `panel_t <= 6.5 mm`).
    let panel_t = input.panel_thickness_mm.clamp(1.2, 6.5);
    let y_back = if input.panel_thickness_mm <= 6.5 { -panel_t } else { -3.0 };

    let sec_plane = Plane { origin: sp_on_plane, x: u, y: v };
    let mount_plane = Plane { origin: sp_on_plane, x: u, y: w_eff * -1.0 };

    // 4a. Continuous closed D-loop strap wrapping snugly over the bundle, diving cleanly through
    //     the two `4.5 × 2.0 mm` panel slots at `x = ±(r_in + strap_t/2)`, and closing behind the panel.
    let outer = Loop2 {
        segs: vec![
            Seg2::Line { a: Vec2::new(-r_out, y_back - strap_t), b: Vec2::new(r_out, y_back - strap_t) },
            Seg2::Line { a: Vec2::new(r_out, y_back - strap_t), b: Vec2::new(r_out, h_eff) },
            Seg2::Arc { center: Vec2::new(0.0, h_eff), radius: r_out, start: 0.0, sweep: PI },
            Seg2::Line { a: Vec2::new(-r_out, h_eff), b: Vec2::new(-r_out, y_back - strap_t) },
        ],
    };
    let inner = Loop2 {
        segs: vec![
            Seg2::Arc { center: Vec2::new(0.0, h_eff), radius: r_in, start: PI, sweep: -PI },
            Seg2::Line { a: Vec2::new(r_in, h_eff), b: Vec2::new(r_in, y_back) },
            Seg2::Line { a: Vec2::new(r_in, y_back), b: Vec2::new(-r_in, y_back) },
            Seg2::Line { a: Vec2::new(-r_in, y_back), b: Vec2::new(-r_in, h_eff) },
        ],
    };

    let mut strap_solids = Vec::new();
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[Region2 { outer, holes: vec![inner] }], -strap_half_w, strap_half_w)
        && let Some(loop_body) = b.pop()
    {
        strap_solids.push(loop_body);
    }

    // 4b. Compact rectangular ratchet locking head + clipped tail on the `+u` shoulder above `y = 0`.
    let head_y0 = (h_eff * 0.45).max(0.5);
    let head_x0 = r_in + 0.4;
    if let Ok(mut b) = kernel::extrude(&sec_plane, &[rect_region_bounds(head_x0, head_y0, head_x0 + 4.4, head_y0 + 3.8)], -2.7, 2.7)
        && let Some(head) = b.pop()
    {
        strap_solids.push(head);
    }
    if let Ok(mut b) = kernel::extrude(
        &mount_plane,
        &[rect_region_bounds(head_x0 + 4.0, -strap_half_w, head_x0 + 6.6, strap_half_w)],
        head_y0 + 1.2,
        head_y0 + 2.5,
    ) && let Some(tail) = b.pop()
    {
        strap_solids.push(tail);
    }

    let mut parts: Vec<(String, Body)> = Vec::new();
    if let Some(strap) = union_solids(strap_solids) {
        parts.push((String::new(), strap.with_color(Some([0.11, 0.12, 0.14]))));
    }

    // 4c. Crisp flush twin `4.5 × 2.0 mm` slot-anchor bezels on `y = 0.0` framing where the tie enters the panel.
    let mut bezel_solids = Vec::new();
    let slot_cx = r_in + strap_t * 0.5;
    for sign in [-1.0_f64, 1.0] {
        let cx = sign * slot_cx;
        if let Ok(mut b) =
            kernel::extrude(&mount_plane, &[rect_region_bounds(cx - 1.1, -2.45, cx + 1.1, 2.45)], 0.0, 0.40)
            && let Some(pad) = b.pop()
        {
            bezel_solids.push(pad);
        }
    }
    if let Some(bezels) = union_solids(bezel_solids) {
        parts.push(("_slots".into(), bezels.with_color(Some([0.32, 0.35, 0.39]))));
    }

    parts
}

// ---------------------------------------------------------------------------
// 5. Grommet — Heyco / EPDM Snap-In Bulkhead Passthrough Bushing
// ---------------------------------------------------------------------------

fn grommet_diameters(radius: f64) -> (f64, f64) {
    let bundle = 2.0 * radius.clamp(0.75, 22.0);
    let id = (bundle + 1.5).ceil().max(bundle + 1.0);
    (id, (bundle + 3.0).ceil().max(id + 2.4))
}

fn build_grommet(input: &ClipGeomInput) -> Vec<(String, Body)> {
    let Some(axis_u) = unit_dir(input.axis) else {
        return Vec::new();
    };
    let (id_mm, groove_od_mm) = grommet_diameters(input.bundle_radius_mm);
    let r_in = id_mm * 0.5;
    let r_groove = groove_od_mm * 0.5;
    let r_flange = r_groove + 3.0;

    // Center the circumferential snap-in groove on the panel mid-plane along `axis_u`.
    // `surface_normal` points OUTWARD from the solid panel face at `surface_point`, so stepping
    // `-surface_normal * (panel_t * 0.5)` places `mid_pt` dead-center inside the bulkhead wall!
    let panel_t = input.panel_thickness_mm.clamp(1.2, 6.0);
    let mid_pt = match (input.surface_point, input.surface_normal) {
        (Some(sp), Some(sn)) if sn.dot(axis_u).abs() > 0.70 => {
            let n_out = unit_dir(sn).unwrap_or(axis_u);
            let s_surf = (sp - input.bundle_center).dot(axis_u);
            let inward_along_axis = -n_out.dot(axis_u).signum();
            input.bundle_center + axis_u * (s_surf + inward_along_axis * (panel_t * 0.5))
        }
        _ => input.bundle_center,
    };

    let groove_half = (panel_t * 0.5).clamp(0.6, 3.0);
    let lip_t = (2.4 + 0.06 * r_in).clamp(2.4, 3.4);
    let z_tot = groove_half + lip_t;
    let r_lip_arc = (lip_t * 0.42).clamp(0.75, 1.2);
    let bell = 0.65_f64.min((r_groove - r_in) * 0.45).max(0.30);

    let rad_u = axis_u.any_perp();
    let Some(rev_plane) = Plane::new(mid_pt, rad_u, axis_u) else {
        return Vec::new();
    };

    // Strictly CCW profile in `(x = r >= r_in, y = z along axis)` with analytic toroidal rounded lips.
    let outer = Loop2 {
        segs: vec![
            // Rear face (`-z_tot`)
            Seg2::Line { a: Vec2::new(r_in + bell, -z_tot), b: Vec2::new(r_flange - r_lip_arc, -z_tot) },
            // Rear outer rounded retention rim
            Seg2::Arc {
                center: Vec2::new(r_flange - r_lip_arc, -z_tot + r_lip_arc),
                radius: r_lip_arc,
                start: -FRAC_PI_2,
                sweep: FRAC_PI_2,
            },
            // Rear flange outer wall up to panel back face
            Seg2::Line { a: Vec2::new(r_flange, -z_tot + r_lip_arc), b: Vec2::new(r_flange, -groove_half) },
            // Rear retention seating face (flush against panel back face)
            Seg2::Line { a: Vec2::new(r_flange, -groove_half), b: Vec2::new(r_groove, -groove_half) },
            // Circumferential snap-in panel groove waist
            Seg2::Line { a: Vec2::new(r_groove, -groove_half), b: Vec2::new(r_groove, groove_half) },
            // Front retention seating face (flush against panel front face)
            Seg2::Line { a: Vec2::new(r_groove, groove_half), b: Vec2::new(r_flange, groove_half) },
            // Front flange outer wall
            Seg2::Line { a: Vec2::new(r_flange, groove_half), b: Vec2::new(r_flange, z_tot - r_lip_arc) },
            // Front outer rounded retention rim
            Seg2::Arc {
                center: Vec2::new(r_flange - r_lip_arc, z_tot - r_lip_arc),
                radius: r_lip_arc,
                start: 0.0,
                sweep: FRAC_PI_2,
            },
            // Front face (`+z_tot`)
            Seg2::Line { a: Vec2::new(r_flange - r_lip_arc, z_tot), b: Vec2::new(r_in + bell, z_tot) },
            // Front inner strain-relief bellmouth
            Seg2::Line { a: Vec2::new(r_in + bell, z_tot), b: Vec2::new(r_in, z_tot - bell) },
            // Inner cable passthrough bore
            Seg2::Line { a: Vec2::new(r_in, z_tot - bell), b: Vec2::new(r_in, -(z_tot - bell)) },
            // Rear inner strain-relief bellmouth
            Seg2::Line { a: Vec2::new(r_in, -(z_tot - bell)), b: Vec2::new(r_in + bell, -z_tot) },
        ],
    };

    let region = Region2 { outer, holes: Vec::new() };
    let grommet_body = kernel::revolve(&rev_plane, &[region], Vec2::ZERO, Vec2::Y, TAU)
        .ok()
        .and_then(|mut b| b.pop())
        .or_else(|| {
            // Safe flanged annular fallback if revolve is ever declined.
            let p = Plane::from_normal(mid_pt, axis_u)?;
            kernel::extrude(&p, &[annulus_region_at(Vec2::ZERO, r_flange, r_in)], -z_tot, z_tot).ok().and_then(|mut b| b.pop())
        });

    match grommet_body {
        Some(body) => vec![(String::new(), body.with_color(Some([0.13, 0.14, 0.16])))],
        None => Vec::new(),
    }
}

// ---------------------------------------------------------------------------
// Unit Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_input(kind: ClipKind, bundle_r: f64, normal_offset: f64) -> ClipGeomInput {
        let is_grommet = kind == ClipKind::Grommet;
        ClipGeomInput {
            clip_kind: kind,
            bundle_center: if is_grommet { Vec3::new(0.0, 0.0, 1.25) } else { Vec3::new(0.0, 0.0, normal_offset) },
            axis: if is_grommet { Vec3::Z } else { Vec3::X },
            surface_point: Some(if is_grommet { Vec3::new(0.0, 0.0, 2.5) } else { Vec3::ZERO }),
            surface_normal: Some(Vec3::Z),
            bolt_side_dir: Some(Vec3::Y),
            bolt_offset_mm: Some(nominal_clamp_offset(bundle_r, None)),
            driver_radius_mm: None,
            bundle_radius_mm: bundle_r,
            pass_length_mm: 12.0,
            standoff_mm: None,
            panel_thickness_mm: 2.5,
        }
    }

    #[test]
    fn nominal_clamp_keeps_driver_column_free_above_ear() {
        for (r, driver) in [(2.0, 4.5), (14.0, 6.0)] {
            let mut input = sample_input(ClipKind::PClamp, r, r + 3.5);
            let offset = nominal_clamp_offset(r, Some(driver));
            input.bolt_offset_mm = Some(offset);
            input.driver_radius_mm = Some(driver);
            let parts = build_clip_geometry(&input);
            assert_eq!(parts.len(), 2);
            assert!(offset > r + driver + 3.0);
            assert!(parts[0].1.contains(Vec3::new(0.0, offset + 3.0, 1.2)));
            for (_, solid) in parts {
                assert!(!solid.contains(Vec3::new(0.0, offset, 1.2)));
                for z in 0..40 {
                    for spoke in 0..16 {
                        let a = f64::from(spoke) * std::f64::consts::PI / 8.0;
                        let point = Vec3::new(driver * a.sin(), offset + driver * a.cos(), 2.5 + f64::from(z));
                        assert!(!solid.contains(point), "driver clash at {point:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn all_five_clip_kinds_build_valid_manifold_solids_across_gauges() {
        let kinds = [
            ClipKind::PClamp,
            ClipKind::PrintedSaddle,
            ClipKind::FirTree,
            ClipKind::ZipTieBridge,
            ClipKind::Grommet,
        ];
        // Test 3×26 AWG (~1.6 mm r), 3×14 AWG (~3.8 mm r), and heavy 8 AWG / trunk (~5.5 mm r).
        for kind in kinds {
            for &r in &[1.6_f64, 3.8, 5.5] {
                let offset = match kind {
                    ClipKind::PClamp => r + 2.5,
                    ClipKind::PrintedSaddle => r + 3.5,
                    ClipKind::FirTree => r + 4.8,
                    ClipKind::ZipTieBridge => r + 0.5,
                    ClipKind::Grommet => 0.0,
                };
                let parts = build_clip_geometry(&sample_input(kind, r, offset));
                assert!(!parts.is_empty(), "{kind:?} at r={r} produced no bodies");
                for (suffix, body) in &parts {
                    let vol = body.volume_at(1e-6).unwrap_or(0.0);
                    let bb = body.exact_bounds().ok();
                    assert!(vol.is_finite() && vol > 1.0, "{kind:?}{suffix} r={r} invalid volume={vol}");
                    assert!(bb.is_some_and(|b| b.min.is_finite() && b.max.is_finite() && !b.is_empty()), "{kind:?}{suffix} r={r} invalid bounds");
                }
            }
        }
    }

    #[test]
    fn p_clamp_flush_and_elevated_both_seat_flush_on_surface_z0() {
        // Flush P-clamp
        let flush = build_clip_geometry(&sample_input(ClipKind::PClamp, 3.5, 6.0));
        assert!(flush.iter().any(|(s, _)| s.is_empty()), "missing steel P-clamp body");
        assert!(flush.iter().any(|(s, _)| s == "_cushion"), "missing EPDM cushion body");
        let steel_bb = flush.iter().find(|(s, _)| s.is_empty()).and_then(|(_, b)| b.exact_bounds().ok());
        assert!(steel_bb.is_some_and(|bb| bb.min.z.abs() < 0.05), "flush P-clamp must sit flush on Z=0: {steel_bb:?}");

        // Elevated P-clamp (`normal_offset = 14 mm` on `r = 3.5 mm`) must emit integral standoff touching Z=0!
        let elev = build_clip_geometry(&sample_input(ClipKind::PClamp, 3.5, 14.0));
        let standoff = elev.iter().find(|(s, _)| s == "_standoff").and_then(|(_, b)| b.exact_bounds().ok());
        assert!(standoff.is_some_and(|bb| bb.min.z.abs() < 0.05 && bb.max.z > 6.0), "elevated P-clamp must connect flush to Z=0 via standoff: {standoff:?}");
    }

    #[test]
    fn fir_tree_stem_penetrates_panel_and_umbrella_seats_at_z0() {
        let parts = build_clip_geometry(&sample_input(ClipKind::FirTree, 2.0, 7.0));
        let main_bb = parts.iter().find(|(s, _)| s.is_empty()).and_then(|(_, b)| b.exact_bounds().ok());
        assert!(
            main_bb.is_some_and(|bb| bb.min.z <= -8.0 && bb.max.z >= 4.0 && (bb.max.x - bb.min.x) >= 14.0),
            "FirTree should have Ø14.8 mm umbrella and -8.2 mm barbed stem: {main_bb:?}"
        );
    }

    #[test]
    fn grommet_spans_both_sides_of_panel_and_scales_with_bundle_od() {
        let small = build_clip_geometry(&sample_input(ClipKind::Grommet, 1.6, 0.0));
        let large = build_clip_geometry(&sample_input(ClipKind::Grommet, 5.5, 0.0));
        let bb_s = small[0].1.exact_bounds().ok();
        let bb_l = large[0].1.exact_bounds().ok();
        assert!(bb_s.is_some_and(|b| b.min.z < -1.0 && b.max.z > 3.5), "small grommet should overlap both panel faces: {bb_s:?}");
        assert!(
            bb_s.zip(bb_l).is_some_and(|(s, l)| (l.max.x - l.min.x) > (s.max.x - s.min.x) + 6.0),
            "grommet OD must scale parametrically with bundle OD: small={bb_s:?}, large={bb_l:?}"
        );
    }

    #[test]
    fn clip_geometry_succeeds_even_without_surface_normal() {
        for kind in [ClipKind::PClamp, ClipKind::PrintedSaddle, ClipKind::FirTree, ClipKind::ZipTieBridge, ClipKind::Grommet] {
            let mut inp = sample_input(kind, 3.0, 6.0);
            inp.surface_point = None;
            inp.surface_normal = None;
            inp.bolt_side_dir = None;
            inp.bolt_offset_mm = None;
            let parts = build_clip_geometry(&inp);
            assert!(!parts.is_empty(), "{kind:?} fallback without surface_normal failed");
        }
    }

    #[test]
    fn all_clip_kinds_wrap_strictly_outside_swept_sheath_outer_radius() {
        // Simulate a 3×26 AWG bundle (`bare_r ~ 1.43 mm`) wrapped in a thick PVC/PET sheath
        // whose actual swept outer radius is `r_sheath = 4.6 mm`. Every clip kind's strap, cradle,
        // cushion, and bore must sit strictly OUTSIDE `r_sheath` (zero burial/clipping).
        let r_sheath = 4.6_f64;
        let cases = [
            (ClipKind::PClamp, 8.0_f64, "p_clamp"),
            (ClipKind::PrintedSaddle, 11.0_f64, "printed_saddle_tunnel"),
            (ClipKind::PrintedSaddle, 6.4_f64, "printed_saddle_low_profile"),
            (ClipKind::FirTree, 9.5_f64, "fir_tree"),
            (ClipKind::ZipTieBridge, 5.2_f64, "zip_tie_bridge"),
            (ClipKind::Grommet, 0.0_f64, "grommet"),
        ];

        for (kind, offset, label) in cases {
            let inp = sample_input(kind, r_sheath, offset);
            let parts = build_clip_geometry(&inp);
            assert!(!parts.is_empty(), "{label}: no clip bodies generated");

            let center = inp.bundle_center;
            // 1. Sample 16 angular points right on the sheath outer surface (`r = r_sheath`):
            //    ZERO clip body (strap, saddle, cushion, steel, grommet) may penetrate inside the sheath!
            for k in 0..16 {
                let theta = (f64::from(k) / 16.0) * TAU;
                let probe = if kind == ClipKind::Grommet {
                    Vec3::new(center.x + r_sheath * theta.cos(), center.y + r_sheath * theta.sin(), center.z)
                } else {
                    Vec3::new(center.x, center.y + r_sheath * theta.cos(), center.z + r_sheath * theta.sin())
                };
                for (suffix, body) in &parts {
                    assert!(
                        !body.contains(probe),
                        "{label}{suffix} penetrated swept sheath outer surface r={r_sheath} mm at theta={:.0}° ({probe:?})",
                        theta.to_degrees()
                    );
                }
            }

            // 2. Verify the outer wrap (strap / band / grommet body) sits visibly OUTSIDE `r_sheath`!
            let top_probe = if kind == ClipKind::Grommet {
                // Grommet wall spans `r_in = ceil(2*4.6 + 1.5)/2 = 5.5` .. `r_groove = 6.5`
                Vec3::new(center.x + r_sheath + 1.4, center.y, center.z)
            } else {
                // Crown directly above sheath (`+Z` at `r_sheath + 0.85 mm`) hits strap/cushion/band
                Vec3::new(center.x, center.y, center.z + r_sheath + 0.85)
            };
            assert!(
                parts.iter().any(|(_, body)| body.contains(top_probe)),
                "{label}: expected clip strap/band/wall to wrap outside sheath at {top_probe:?}"
            );
        }
    }
}
