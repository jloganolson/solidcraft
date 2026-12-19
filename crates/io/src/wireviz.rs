//! Pure-Rust, zero-external-dependency WireViz YAML v0.4.1 reader and surgical
//! comment-preserving length patcher.
//!
//! Supports:
//! - `metadata` (`title`, `pn`, `revision`, `authors`, `notes`)
//! - `connectors.<REFDES>` (`type`, `subtype`, `pincount`, `mpn`, `manufacturer`, `pinlabels`,
//!   `color`, `plating`, `terminal_mpn`, `notes`)
//! - `cables.<CABLE_ID>` (`gauge`, `length`, `wirecount`, `colors`, `shield`, `type`, `mpn`, `notes`)
//! - `connections`: 3-tuple wired links (`[A: [1, 2], W: [1, 2], B: [3, 4]]`), pin ranges (`1-8`),
//!   single-pin links (`[A: 1, W: 1, B: 1]`), and direct connector mates (`[A: [1-8], ===, B: [1-8]]`)
//! - Surgical line-range patching of `cables.<KEY>.length` preserving all comments, blank lines,
//!   ordering, and formatting verbatim.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use solidcraft_feature_harness::netlist::{
    ConnectorMate, ConnectorMeta, ContactPlating, HarnessNetlist, LogicalCable, LogicalConnector, LogicalWire, NetConnection,
};
use solidcraft_feature_harness::wire_table::{InsulationType, WireGauge};

use crate::{IoError, Result};

/// Maximum WireViz YAML file size accepted (8 MiB).
pub const MAX_WIREVIZ_BYTES: usize = 8 * 1024 * 1024;

/// Strip an unquoted YAML `# ...` comment from a single line.
fn strip_inline_comment(line: &str) -> &str {
    let mut in_single = false;
    let mut in_double = false;
    let bytes = line.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        match b {
            b'\'' if !in_double => in_single = !in_single,
            b'"' if !in_single => in_double = !in_double,
            b'#' if !in_single && !in_double && (i == 0 || bytes[i - 1].is_ascii_whitespace()) => {
                return &line[..i];
            }
            _ => {}
        }
    }
    line
}

/// Remove surrounding single or double YAML quotes if present.
fn unquote(s: &str) -> String {
    let t = s.trim();
    if t.len() >= 2 && ((t.starts_with('\'') && t.ends_with('\'')) || (t.starts_with('"') && t.ends_with('"'))) {
        t[1..t.len() - 1].to_string()
    } else {
        t.to_string()
    }
}

/// Split a top-level flow list `[a, b, c]` into its items respecting nested `[...]` and quotes.
fn split_flow_items(inner: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut depth = 0_i32;
    let mut in_single = false;
    let mut in_double = false;
    for ch in inner.chars() {
        match ch {
            '\'' if !in_double => {
                in_single = !in_single;
                cur.push(ch);
            }
            '"' if !in_single => {
                in_double = !in_double;
                cur.push(ch);
            }
            '[' | '{' if !in_single && !in_double => {
                depth += 1;
                cur.push(ch);
            }
            ']' | '}' if !in_single && !in_double => {
                depth -= 1;
                cur.push(ch);
            }
            ',' if depth == 0 && !in_single && !in_double => {
                let item = cur.trim();
                if !item.is_empty() {
                    out.push(item.to_string());
                }
                cur.clear();
            }
            _ => cur.push(ch),
        }
    }
    let item = cur.trim();
    if !item.is_empty() {
        out.push(item.to_string());
    }
    out
}

/// Parse a flow sequence like `[RD, BK, YE]` into unquoted strings.
fn parse_flow_list(raw: &str) -> Vec<String> {
    let t = raw.trim();
    let inner = t.strip_prefix('[').and_then(|s| s.strip_suffix(']')).unwrap_or(t);
    split_flow_items(inner).into_iter().map(|s| unquote(&s)).collect()
}

/// Parse a WireViz length expression (`"0.62 m"`, `"620 mm"`, `"24 in"`, `"1.5"`) into metres.
pub fn parse_length_m(raw: &str) -> Option<f64> {
    let s = unquote(raw);
    let low = s.trim().to_ascii_lowercase();
    if low.is_empty() {
        return None;
    }
    if let Some(n) = low.strip_suffix("mm").map(str::trim) {
        let v = n.parse::<f64>().ok()?;
        return (v.is_finite() && v >= 0.0).then_some(v / 1000.0);
    }
    if let Some(n) = low.strip_suffix("cm").map(str::trim) {
        let v = n.parse::<f64>().ok()?;
        return (v.is_finite() && v >= 0.0).then_some(v / 100.0);
    }
    if let Some(n) = low.strip_suffix("in").map(str::trim) {
        let v = n.parse::<f64>().ok()?;
        return (v.is_finite() && v >= 0.0).then_some(v * 0.0254);
    }
    if let Some(n) = low.strip_suffix("ft").map(str::trim) {
        let v = n.parse::<f64>().ok()?;
        return (v.is_finite() && v >= 0.0).then_some(v * 0.3048);
    }
    if let Some(n) = low.strip_suffix('m').map(str::trim) {
        let v = n.parse::<f64>().ok()?;
        return (v.is_finite() && v >= 0.0).then_some(v);
    }
    let v = low.parse::<f64>().ok()?;
    (v.is_finite() && v >= 0.0).then_some(v)
}

/// Split `key: value` at the first unquoted colon followed by whitespace or end-of-line.
fn split_kv(line: &str) -> Option<(&str, &str)> {
    let mut in_single = false;
    let mut in_double = false;
    let bytes = line.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        match b {
            b'\'' if !in_double => in_single = !in_single,
            b'"' if !in_single => in_double = !in_double,
            b':' if !in_single && !in_double && bytes.get(i + 1).is_none_or(|c| c.is_ascii_whitespace()) => {
                return Some((line[..i].trim(), line[i + 1..].trim()));
            }
            _ => {}
        }
    }
    None
}

/// Expand a WireViz pin/wire selector (`1`, `[1, 2]`, `[1-8]`, `[3-5, 8]`, or pin label) to 1-based u32s.
fn expand_pins(raw: &str, pinlabels: Option<&[String]>) -> Vec<u32> {
    let t = raw.trim();
    let tokens: Vec<String> = if t.starts_with('[') && t.ends_with(']') { parse_flow_list(t) } else { vec![unquote(t)] };
    let mut out = Vec::new();
    for tok in tokens {
        let tok = tok.trim();
        if let Some((a_s, b_s)) = tok.split_once('-')
            && let (Ok(a), Ok(b)) = (a_s.trim().parse::<u32>(), b_s.trim().parse::<u32>())
            && a >= 1
            && b >= 1
            && a.abs_diff(b) <= 512
        {
            if a <= b {
                for p in a..=b {
                    out.push(p);
                }
            } else {
                for p in (b..=a).rev() {
                    out.push(p);
                }
            }
            continue;
        }
        if let Ok(p) = tok.parse::<u32>()
            && p >= 1
        {
            out.push(p);
            continue;
        }
        // Fallback: match against connector's `pinlabels` (1-based).
        if let Some(labels) = pinlabels
            && let Some(idx) = labels.iter().position(|l| l == tok)
        {
            out.push((idx + 1) as u32);
        }
    }
    out
}

/// Count leading spaces (tabs count as 2 spaces).
fn indent_of(line: &str) -> usize {
    let mut n = 0;
    for ch in line.chars() {
        match ch {
            ' ' => n += 1,
            '\t' => n += 2,
            _ => break,
        }
    }
    n
}

/// Parse a WireViz YAML v0.4.1 document into a [`HarnessNetlist`].
pub fn parse_wireviz_yaml(input: &str) -> Result<HarnessNetlist> {
    if input.len() > MAX_WIREVIZ_BYTES {
        return Err(IoError::Invalid(format!("WireViz YAML exceeds {} MiB limit", MAX_WIREVIZ_BYTES >> 20)));
    }

    let mut netlist = HarnessNetlist::default();
    let lines: Vec<&str> = input.lines().collect();
    let mut i = 0_usize;

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Section {
        None,
        Metadata,
        Options,
        Connectors,
        Cables,
        Connections,
    }

    let mut section = Section::None;
    let mut cur_connector: Option<String> = None;
    let mut cur_cable: Option<String> = None;
    let mut cur_list_key: Option<(usize, String)> = None;
    let mut in_authors = false;

    while i < lines.len() {
        let raw_line = lines[i];
        let clean = strip_inline_comment(raw_line).trim_end();
        i += 1;

        if clean.trim().is_empty() {
            continue;
        }
        let ind = indent_of(clean);
        let trimmed = clean.trim();

        // Top-level section header (indent 0).
        if ind == 0 {
            cur_connector = None;
            cur_cable = None;
            cur_list_key = None;
            in_authors = false;
            if let Some((key, _)) = split_kv(trimmed) {
                section = match key {
                    "metadata" => Section::Metadata,
                    "options" => Section::Options,
                    "connectors" => Section::Connectors,
                    "cables" => Section::Cables,
                    "connections" => Section::Connections,
                    _ => Section::None,
                };
            }
            continue;
        }

        // Helper: collect a YAML block scalar (`|` or `>`) starting after line `i`.
        let collect_block_scalar = |lines: &[&str], idx: &mut usize, parent_ind: usize| -> String {
            let mut buf = Vec::new();
            let mut block_ind: Option<usize> = None;
            while *idx < lines.len() {
                let l = lines[*idx];
                if l.trim().is_empty() {
                    buf.push(String::new());
                    *idx += 1;
                    continue;
                }
                let li = indent_of(l);
                if li <= parent_ind {
                    break;
                }
                let bi = *block_ind.get_or_insert(li);
                let cut = bi.min(l.len());
                buf.push(l[cut..].trim_end().to_string());
                *idx += 1;
            }
            buf.join("\n").trim().to_string()
        };

        match section {
            Section::Options | Section::None => {}
            Section::Metadata => {
                if let Some((k, v)) = split_kv(trimmed) {
                    if ind <= 2 {
                        in_authors = k == "authors";
                    }
                    let val = if v == "|" || v == ">" || v == "|-" || v == ">-" { collect_block_scalar(&lines, &mut i, ind) } else { unquote(v) };
                    match k {
                        "title" if ind <= 2 => netlist.metadata.title = val,
                        "pn" if ind <= 2 => netlist.metadata.pn = val,
                        "revision" if ind <= 2 => netlist.metadata.revision = val,
                        "notes" if ind <= 2 => netlist.metadata.notes = val,
                        "name" if in_authors && netlist.metadata.author.is_empty() => netlist.metadata.author = val,
                        "date" if in_authors && netlist.metadata.date.is_empty() => netlist.metadata.date = val,
                        _ => {}
                    }
                }
            }
            Section::Connectors => {
                if ind == 2 {
                    cur_list_key = None;
                    if let Some((refdes, _)) = split_kv(trimmed) {
                        let key = unquote(refdes);
                        netlist
                            .connectors
                            .entry(key.clone())
                            .or_insert_with(|| LogicalConnector { refdes: key.clone(), meta: ConnectorMeta::default() });
                        cur_connector = Some(key);
                    }
                    continue;
                }
                let Some(ref refdes) = cur_connector else { continue };
                let Some(conn) = netlist.connectors.get_mut(refdes) else { continue };

                // Block sequence items (e.g. `pinlabels:\n  - VBAT_IN+`).
                if let Some(item) = trimmed.strip_prefix("- ") {
                    if let Some((list_ind, ref lk)) = cur_list_key
                        && ind >= list_ind
                        && lk == "pinlabels"
                    {
                        conn.meta.pinlabels.push(unquote(item));
                    }
                    continue;
                }

                cur_list_key = None;
                if let Some((k, v)) = split_kv(trimmed) {
                    let val = if v == "|" || v == ">" || v == "|-" || v == ">-" { collect_block_scalar(&lines, &mut i, ind) } else { unquote(v) };
                    match k {
                        "type" => conn.meta.connector_type = val,
                        "subtype" => conn.meta.subtype = if val.is_empty() { None } else { Some(val) },
                        "pincount" => {
                            if let Ok(n) = val.parse::<u32>() {
                                conn.meta.pincount = n;
                            }
                        }
                        "mpn" => conn.meta.mpn = val,
                        "manufacturer" => conn.meta.manufacturer = val,
                        "terminal_mpn" => conn.meta.terminal_mpn = if val.is_empty() { None } else { Some(val) },
                        "color" => conn.meta.color = if val.is_empty() { None } else { Some(val) },
                        "plating" => conn.meta.plating = ContactPlating::parse(&val),
                        "notes" => conn.meta.notes = val,
                        "pinlabels" => {
                            if v.is_empty() {
                                cur_list_key = Some((ind, "pinlabels".to_string()));
                            } else {
                                conn.meta.pinlabels = parse_flow_list(v);
                            }
                        }
                        _ => {}
                    }
                }
            }
            Section::Cables => {
                if ind == 2 {
                    cur_list_key = None;
                    if let Some((cid, _)) = split_kv(trimmed) {
                        let key = unquote(cid);
                        netlist.cables.entry(key.clone()).or_insert_with(|| LogicalCable {
                            id: key.clone(),
                            gauge: WireGauge::default(),
                            insulation: InsulationType::default(),
                            declared_length_m: None,
                            wirecount: 1,
                            wires: Vec::new(),
                            shield: false,
                            cable_type: String::new(),
                            mpn: String::new(),
                            notes: String::new(),
                        });
                        cur_cable = Some(key);
                    }
                    continue;
                }
                let Some(ref cid) = cur_cable else { continue };
                let Some(cable) = netlist.cables.get_mut(cid) else { continue };

                if let Some(item) = trimmed.strip_prefix("- ") {
                    if let Some((list_ind, ref lk)) = cur_list_key
                        && ind >= list_ind
                        && lk == "colors"
                    {
                        let idx = (cable.wires.len() + 1) as u32;
                        cable.wires.push(LogicalWire {
                            index: idx,
                            color: unquote(item),
                            gauge: cable.gauge,
                            insulation: cable.insulation,
                            od_override_mm: None,
                            shielded: cable.shield,
                        });
                    }
                    continue;
                }

                cur_list_key = None;
                if let Some((k, v)) = split_kv(trimmed) {
                    let val = if v == "|" || v == ">" || v == "|-" || v == ">-" { collect_block_scalar(&lines, &mut i, ind) } else { unquote(v) };
                    match k {
                        "gauge" => {
                            if let Some(g) = WireGauge::parse(&val) {
                                cable.gauge = g;
                            }
                        }
                        "length" => {
                            cable.declared_length_m = parse_length_m(&val);
                        }
                        "wirecount" => {
                            if let Ok(n) = val.parse::<u32>() {
                                cable.wirecount = n.max(1);
                            }
                        }
                        "shield" => {
                            let low = val.to_ascii_lowercase();
                            cable.shield =
                                matches!(low.as_str(), "true" | "yes" | "1") || (!low.is_empty() && low != "false" && low != "no" && low != "0");
                        }
                        "type" => {
                            cable.insulation = InsulationType::infer_from_description(&val);
                            cable.cable_type = val;
                        }
                        "mpn" => cable.mpn = val,
                        "notes" => cable.notes = val,
                        "colors" => {
                            if v.is_empty() {
                                cur_list_key = Some((ind, "colors".to_string()));
                            } else {
                                let cols = parse_flow_list(v);
                                cable.wires = cols
                                    .into_iter()
                                    .enumerate()
                                    .map(|(idx, color)| LogicalWire {
                                        index: (idx + 1) as u32,
                                        color,
                                        gauge: cable.gauge,
                                        insulation: cable.insulation,
                                        od_override_mm: None,
                                        shielded: cable.shield,
                                    })
                                    .collect();
                            }
                        }
                        _ => {}
                    }
                }
            }
            Section::Connections => {
                if let Some(rest) = trimmed.strip_prefix("- ") {
                    let rest = rest.trim();
                    if rest.starts_with('[') && rest.ends_with(']') {
                        let inner = &rest[1..rest.len() - 1];
                        let parts = split_flow_items(inner);
                        if parts.len() == 3 {
                            let p0 = parts[0].trim();
                            let p1 = parts[1].trim();
                            let p2 = parts[2].trim();
                            // Direct mate: [A: [1-8], ===, B: [1-8]] or `--`
                            if p1 == "===" || p1 == "--" || p1 == "<=>" {
                                if let (Some((a_ref, a_pins_raw)), Some((b_ref, b_pins_raw))) = (split_kv(p0), split_kv(p2)) {
                                    let a_ref = unquote(a_ref);
                                    let b_ref = unquote(b_ref);
                                    let a_labels = netlist.connectors.get(&a_ref).map(|c| c.meta.pinlabels.as_slice());
                                    let b_labels = netlist.connectors.get(&b_ref).map(|c| c.meta.pinlabels.as_slice());
                                    let a_pins = expand_pins(a_pins_raw, a_labels);
                                    let b_pins = expand_pins(b_pins_raw, b_labels);
                                    netlist.mates.push(ConnectorMate { a_refdes: a_ref, a_pins, b_refdes: b_ref, b_pins });
                                }
                            } else if let (Some((a_ref, a_pins_raw)), Some((c_id, w_idxs_raw)), Some((b_ref, b_pins_raw))) =
                                (split_kv(p0), split_kv(p1), split_kv(p2))
                            {
                                let a_ref = unquote(a_ref);
                                let c_id = unquote(c_id);
                                let b_ref = unquote(b_ref);
                                let a_labels = netlist.connectors.get(&a_ref).map(|c| c.meta.pinlabels.as_slice());
                                let b_labels = netlist.connectors.get(&b_ref).map(|c| c.meta.pinlabels.as_slice());
                                let a_pins = expand_pins(a_pins_raw, a_labels);
                                let w_idxs = expand_pins(w_idxs_raw, None);
                                let b_pins = expand_pins(b_pins_raw, b_labels);
                                let count = a_pins.len().min(w_idxs.len()).min(b_pins.len());
                                for k in 0..count {
                                    netlist.connections.push(NetConnection {
                                        from_refdes: a_ref.clone(),
                                        from_pin: a_pins[k],
                                        cable_id: c_id.clone(),
                                        wire_index: w_idxs[k],
                                        to_refdes: b_ref.clone(),
                                        to_pin: b_pins[k],
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // Finalize cable wires: ensure `wires.len() == wirecount`, propagating final gauge/insulation/shield.
    for cable in netlist.cables.values_mut() {
        let count = cable.wirecount.max(cable.wires.len() as u32).max(1);
        cable.wirecount = count;
        for w in &mut cable.wires {
            w.gauge = cable.gauge;
            w.insulation = cable.insulation;
            w.shielded = cable.shield;
        }
        while (cable.wires.len() as u32) < count {
            let idx = (cable.wires.len() + 1) as u32;
            cable.wires.push(LogicalWire {
                index: idx,
                color: "BK".to_string(),
                gauge: cable.gauge,
                insulation: cable.insulation,
                od_override_mm: None,
                shielded: cable.shield,
            });
        }
    }

    // Ensure connector pincount is at least pinlabels.len().
    for conn in netlist.connectors.values_mut() {
        if (conn.meta.pincount as usize) < conn.meta.pinlabels.len() {
            conn.meta.pincount = conn.meta.pinlabels.len() as u32;
        }
    }

    Ok(netlist)
}

/// Diff entry produced by [`sync_wireviz_lengths`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WirevizSyncDiff {
    /// Cable key inside `cables:`.
    pub cable: String,
    /// Previous `length:` value in metres (if declared).
    pub old_length_m: Option<f64>,
    /// Measured 3D spline arc length in metres.
    pub measured_3d_m: f64,
    /// New rounded cut length (with slack + internal allowances) in metres.
    pub cut_length_m: f64,
    /// Delta (`(cut_length_m - old_length_m) * 1000.0`) in mm (0 if newly added).
    pub delta_mm: f64,
}

/// Surgically patch `cables.<KEY>.length` in a WireViz YAML string while preserving every
/// comment, blank line, quote style, and unrelated section verbatim.
pub fn sync_wireviz_lengths(
    yaml_text: &str,
    cut_lengths_m: &BTreeMap<String, f64>,
    measured_3d_m: &BTreeMap<String, f64>,
) -> (String, Vec<WirevizSyncDiff>) {
    let line_ending = if yaml_text.contains("\r\n") { "\r\n" } else { "\n" };
    let trailing_newline = yaml_text.ends_with('\n');
    let mut out_lines: Vec<String> = Vec::new();
    let mut diffs: Vec<WirevizSyncDiff> = Vec::new();

    let mut in_cables = false;
    let mut current_cable: Option<String> = None;
    let mut cable_had_length = false;

    let flush_missing_length =
        |out_lines: &mut Vec<String>, diffs: &mut Vec<WirevizSyncDiff>, current_cable: &Option<String>, cable_had_length: bool| {
            if let Some(cid) = current_cable
                && !cable_had_length
                && let Some(&cut_m) = cut_lengths_m.get(cid)
            {
                let meas_m = measured_3d_m.get(cid).copied().unwrap_or(cut_m);
                out_lines.push(format!("    length: {cut_m:.3} m"));
                diffs.push(WirevizSyncDiff { cable: cid.clone(), old_length_m: None, measured_3d_m: meas_m, cut_length_m: cut_m, delta_mm: 0.0 });
            }
        };

    for line in yaml_text.lines() {
        let clean = strip_inline_comment(line).trim_end();
        let ind = indent_of(clean);
        let trimmed = clean.trim();

        if !trimmed.is_empty() && ind == 0 {
            if in_cables {
                flush_missing_length(&mut out_lines, &mut diffs, &current_cable, cable_had_length);
                current_cable = None;
                cable_had_length = false;
            }
            in_cables = split_kv(trimmed).is_some_and(|(k, _)| k == "cables");
            out_lines.push(line.to_string());
            continue;
        }

        if in_cables && !trimmed.is_empty() && ind == 2 {
            flush_missing_length(&mut out_lines, &mut diffs, &current_cable, cable_had_length);
            current_cable = split_kv(trimmed).map(|(k, _)| unquote(k));
            cable_had_length = false;
            out_lines.push(line.to_string());
            continue;
        }

        if in_cables
            && ind >= 4
            && let Some(ref cid) = current_cable
            && let Some((k, v)) = split_kv(trimmed)
            && k == "length"
            && let Some(&cut_m) = cut_lengths_m.get(cid)
        {
            cable_had_length = true;
            let old_m = parse_length_m(v);
            let meas_m = measured_3d_m.get(cid).copied().unwrap_or(cut_m);
            let delta_mm = old_m.map_or(0.0, |o| (cut_m - o) * 1000.0);
            diffs.push(WirevizSyncDiff { cable: cid.clone(), old_length_m: old_m, measured_3d_m: meas_m, cut_length_m: cut_m, delta_mm });
            // Preserve exact leading whitespace and any trailing inline comment!
            let prefix_ws = &line[..line.len() - line.trim_start().len()];
            let inline_comment = if clean.len() < line.len() { &line[clean.len()..] } else { "" };
            out_lines.push(format!("{prefix_ws}length: {cut_m:.3} m{inline_comment}"));
            continue;
        }

        out_lines.push(line.to_string());
    }

    if in_cables {
        flush_missing_length(&mut out_lines, &mut diffs, &current_cable, cable_had_length);
    }

    let mut joined = out_lines.join(line_ending);
    if trailing_newline {
        joined.push_str(line_ending);
    }
    (joined, diffs)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_YAML: &str = r#"# Header comment preserved!
metadata:
  title: Sample V2 Umbilical
  pn: XG-V2-HARN-005
  revision: G
  authors:
    Created:
      name: Test ME
      date: 2026-12-19
  notes: |
    Line one of notes.
    Line two of notes.

connectors:
  J_BASE_PDB:
    type: Custom Base Power PDB
    pincount: 4
    mpn: XG-BASE-PDB-V2
    plating: tin
    pinlabels:
      - TRUNK_12V+
      - TRUNK_GND
      - CANH
      - CANL
  J_BAY_BMI_BASE:
    type: Molex Mini-Fit BMI 8P
    subtype: female
    pincount: 8
    mpn: 15-06-0080
    manufacturer: Molex
    pinlabels: [12V_MOD, GND_PWR, 5V_MOD, GND_SIG, DXL_DATA, IO_1_IR, IO_2_PWM, MOD_DETECT]
  J_BAY_BMI_MOD:
    type: Molex Mini-Fit BMI 8P
    subtype: male
    pincount: 8
    mpn: 15-06-0085
    manufacturer: Molex
  J_SPINE:
    type: Spine PCB
    pincount: 4
    mpn: XG-SPINE-V2-DCDC
    pinlabels: [VBAT+, GND, CANH, CANL]

cables:
  # Dynamic umbilical comment
  W_UMB_PWR:
    gauge: 12 AWG
    length: 0.62 m # hand estimate
    wirecount: 2
    colors: [RD, BK]
    type: Ultra-Flex 680-Strand Silicone (DYNAMIC)
  W_UMB_SIG:
    gauge: 22 AWG
    length: 0.64 m
    wirecount: 2
    colors: [GN, WH]
    shield: true
    type: Shielded Flex Twisted-Pair (DYNAMIC)

connections:
  - [J_BASE_PDB: [1, 2], W_UMB_PWR: [1, 2], J_SPINE: [1, 2]]
  - [J_BASE_PDB: [3, 4], W_UMB_SIG: [1, 2], J_SPINE: [3, 4]]
  - [J_BAY_BMI_BASE: [1-8], ===, J_BAY_BMI_MOD: [1-8]]
"#;

    #[test]
    fn parses_wireviz_and_preserves_comments_on_sync() {
        let net = parse_wireviz_yaml(SAMPLE_YAML).unwrap();
        assert_eq!(net.metadata.pn, "XG-V2-HARN-005");
        assert_eq!(net.metadata.revision, "G");
        assert_eq!(net.connectors.len(), 4);
        assert_eq!(net.cables.len(), 2);
        assert_eq!(net.connections.len(), 4);
        assert_eq!(net.mates.len(), 1);
        assert_eq!(net.mates[0].a_pins, vec![1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(net.connectors["J_BASE_PDB"].meta.plating, Some(ContactPlating::Tin));

        let mut cut = BTreeMap::new();
        cut.insert("W_UMB_PWR".to_string(), 0.710);
        let mut meas = BTreeMap::new();
        meas.insert("W_UMB_PWR".to_string(), 0.655);

        let (patched, diffs) = sync_wireviz_lengths(SAMPLE_YAML, &cut, &meas);
        assert_eq!(diffs.len(), 1);
        assert!((diffs[0].delta_mm - 90.0).abs() < 1e-6);
        assert!(patched.contains("# Header comment preserved!"));
        assert!(patched.contains("# Dynamic umbilical comment"));
        assert!(patched.contains("    length: 0.710 m # hand estimate"));
        assert!(patched.contains("    length: 0.64 m")); // untouched cable preserved verbatim
    }
}
