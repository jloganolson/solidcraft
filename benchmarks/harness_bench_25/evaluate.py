#!/usr/bin/env python3
"""HarnessBench-25: Deterministic Automated 3D Wire-Harness Benchmark Grader.

Runs `solidcraft-cli` directly with exact B-Rep clearance ALWAYS enabled
(`harness.check(check_clearance=true, clearance_mm=0.0)`), plus `harness.bom`,
`harness.nailboard.export`, optional `harness.guide.export`, optional
`harness.wireviz.sync`, and optional multi-pose dynamic ΔL verification.

Examples:
    # Evaluate all 25 reference solutions
    python3 benchmarks/harness_bench_25/evaluate.py --all --target reference

    # Negative test: evaluate all 25 starters (expect 0/25 PASS)
    python3 benchmarks/harness_bench_25/evaluate.py --all --target starter --allow-failures

    # Quick smoke test (1 case per tier: 01, 06, 11, 16, 21)
    python3 benchmarks/harness_bench_25/evaluate.py --smoke --target reference

    # Grade an agent/solver output directory containing <case_id>/solution.sc or <case_id>.sc
    python3 benchmarks/harness_bench_25/evaluate.py --all --target /path/to/agent_outputs --out results.json --markdown report.md
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path
from typing import Any

BENCH_DIR = Path(__file__).resolve().parent
REPO_ROOT = BENCH_DIR.parent.parent
CASES_DIR = BENCH_DIR / "cases"
SMOKE_INDICES = {1, 6, 11, 16, 21}

# All 21 array-typed DRC violation buckets emitted by `harness.check` (covering all 24 engine checks;
# `standoff_too_small`, `clip_footprint_overhang`, and `clip_axis_tilted` are emitted inside `clip_anchor_violations`).
DRC_VIOLATION_KEYS = [
    "bend_violations",
    "clearance_hits",
    "port_exit_violations",
    "clip_anchor_violations",
    "clip_fill_violations",
    "clip_crowding_violations",
    "unsupported_span_violations",
    "floating_wire_violations",
    "keepout_violations",
    "edge_protection_violations",
    "emi_violations",
    "completeness_violations",
    "plating_mismatches",
    "mate_violations",
    "dynamic_strain_violations",
    "over_stretch_violations",
    "wire_crossing_violations",
    "hairpin_junction_violations",
    "unrestrained_breakout_violations",
    "sheath_inflation_violations",
    "wire_overlap_violations",
]

CLIP_KINDS = (
    "p_clamp",
    "printed_saddle",
    "fir_tree",
    "zip_tie_bridge",
    "grommet",
)


def normalize_clip_kind(raw: Any) -> str:
    if isinstance(raw, str):
        val = raw.strip().lower()
        if val in CLIP_KINDS:
            return val
    return "p_clamp"


def detect_restraint_misclassifications(clips_detail: list[dict[str, Any]]) -> list[str]:
    """Flag explicit grommets or 3D-printed wall restraints misclassified as bolted M4 P-clamps."""
    issues: list[str] = []
    for c in clips_detail:
        kind = normalize_clip_kind(c.get("clip_kind"))
        tag = str(c.get("tag") or "")
        body = str(c.get("body") or "")
        if kind == "p_clamp":
            if "grom" in tag.lower():
                issues.append(f"grommet_classified_as_p_clamp:{tag}")
            body_l = body.lower()
            if body_l.startswith("p1s_") or "printed" in body_l or "3dp" in body_l:
                issues.append(f"printed_wall_classified_as_p_clamp:{tag}@{body}")
    return issues


def resolve_cli(cli_arg: str | None) -> str:
    if cli_arg:
        p = Path(cli_arg).expanduser()
        if p.is_file():
            return str(p)
        found = shutil.which(cli_arg)
        if found:
            return found
        raise FileNotFoundError(f"solidcraft-cli not found at: {cli_arg}")
    default_local = Path.home() / ".local" / "bin" / "solidcraft-cli"
    if default_local.is_file():
        return str(default_local)
    found = shutil.which("solidcraft-cli")
    if found:
        return found
    raise FileNotFoundError("Could not find `solidcraft-cli` in ~/.local/bin or PATH")


def discover_cases(cases_arg: str | None, smoke: bool) -> list[Path]:
    if not CASES_DIR.is_dir():
        raise FileNotFoundError(f"Cases directory missing: {CASES_DIR}")
    all_dirs = sorted(
        p for p in CASES_DIR.iterdir() if p.is_dir() and (p / "spec.json").is_file()
    )
    if smoke:
        selected = []
        for d in all_dirs:
            spec = json.loads((d / "spec.json").read_text())
            if int(spec.get("index", -1)) in SMOKE_INDICES:
                selected.append(d)
        return selected
    if cases_arg:
        wanted = {tok.strip() for tok in cases_arg.split(",") if tok.strip()}
        selected = []
        for d in all_dirs:
            spec = json.loads((d / "spec.json").read_text())
            idx = int(spec.get("index", -1))
            if (
                d.name in wanted
                or str(idx) in wanted
                or f"{idx:02d}" in wanted
                or spec.get("id") in wanted
            ):
                selected.append(d)
        return selected
    return all_dirs


def resolve_candidate_sc(case_dir: Path, target: str) -> Path:
    if target == "reference":
        return case_dir / "reference_solution.sc"
    if target == "starter":
        return case_dir / "problem.sc"
    tpath = Path(target).expanduser().resolve()
    if tpath.is_file() and tpath.suffix == ".sc":
        return tpath
    for cand in [
        tpath / case_dir.name / "solution.sc",
        tpath / case_dir.name / "reference_solution.sc",
        tpath / f"{case_dir.name}.sc",
    ]:
        if cand.is_file():
            return cand
    return tpath / case_dir.name / "solution.sc"


def inspect_sc_metadata(sc_path: Path) -> dict[str, Any]:
    """Read `document.json` inside a `.sc` archive to inspect routes, lay modes, clips, and ports."""
    meta: dict[str, Any] = {
        "route_count": 0,
        "port_count": 0,
        "clip_count": 0,
        "bolted_p_clamps": 0,
        "clip_kind_counts": {k: 0 for k in CLIP_KINDS},
        "clips_detail": [],
        "segment_count": 0,
        "twisted_segment_count": 0,
        "dynamic_segment_count": 0,
        "min_bend_factors": [],
        "route_names": [],
        "expected_sheaths": {},
    }
    try:
        if zipfile.is_zipfile(sc_path):
            with zipfile.ZipFile(sc_path, "r") as zf:
                if "document.json" not in zf.namelist():
                    return meta
                doc = json.loads(zf.read("document.json"))
        else:
            doc = json.loads(sc_path.read_text(encoding="utf-8"))
    except Exception:
        return meta

    all_features = list(doc.get("features", []))
    for comp in doc.get("components", []) or []:
        if isinstance(comp, dict):
            all_features.extend(comp.get("features", []) or [])

    for feat in all_features:
        if not isinstance(feat, dict) or feat.get("suppressed"):
            continue
        ftype = str(feat.get("type", "")).lower()
        kind = feat.get("kind")
        if ftype == "harness_port" or (isinstance(kind, dict) and "HarnessPort" in kind):
            meta["port_count"] += 1
        elif ftype == "harness_clip" or (isinstance(kind, dict) and "HarnessClip" in kind):
            meta["clip_count"] += 1
            cspec = feat.get("spec") if ftype == "harness_clip" else kind["HarnessClip"].get("spec", {})
            cspec = cspec or {}
            ck = normalize_clip_kind(cspec.get("clip_kind"))
            meta["clip_kind_counts"][ck] += 1
            if ck == "p_clamp":
                meta["bolted_p_clamps"] += 1
            meta["clips_detail"].append(
                {
                    "tag": cspec.get("tag") or feat.get("name") or "",
                    "body": cspec.get("body") or "",
                    "clip_kind": ck,
                    "is_strain_relief": bool(cspec.get("is_strain_relief", False)),
                }
            )
        elif ftype == "harness_route" or (isinstance(kind, dict) and "HarnessRoute" in kind):
            meta["route_count"] += 1
            spec = feat.get("spec") if ftype == "harness_route" else kind["HarnessRoute"].get("spec", {})
            spec = spec or {}
            if spec.get("name"):
                meta["route_names"].append(spec["name"])
                # Individual-wire mode is the default for a connected harness.
                covered = sum(seg.get("covering") is not None for seg in spec.get("segments") or [])
                meta["expected_sheaths"][spec["name"]] = 0 if spec.get("wire_mode") == "bundle" else covered
            for seg in spec.get("segments", []) or []:
                meta["segment_count"] += 1
                if str(seg.get("lay_mode", "")).lower() == "twisted":
                    meta["twisted_segment_count"] += 1
                if seg.get("is_dynamic"):
                    meta["dynamic_segment_count"] += 1
                bf = seg.get("min_bend_factor")
                if bf is not None:
                    try:
                        meta["min_bend_factors"].append(float(str(bf).strip().split()[0]))
                    except (ValueError, IndexError):
                        pass
    return meta


def build_check_params(spec: dict[str, Any], harness_name: str | None) -> dict[str, Any]:
    cp = dict(spec.get("check_params") or {})
    # HARD BENCHMARK RULE: Never skip exact B-Rep solid + foreign-sheath clearance.
    cp["check_clearance"] = True
    cp["clearance_mm"] = float(cp.get("clearance_mm", 0.0))
    if harness_name:
        cp["harness"] = harness_name
    if spec.get("keepout_zones"):
        cp["keepout_zones"] = spec["keepout_zones"]
    if spec.get("keep_inside_bounds"):
        cp["keep_inside_bounds"] = spec["keep_inside_bounds"]
    if spec.get("sweep_joints"):
        cp["sweep_joints"] = spec["sweep_joints"]
    return cp


def complete(check, clearance_mm=0.0, routes=None, expected_sheaths=None):
    """Require each expected pass exactly once for every nominal and driven route."""
    coverage = check.get("clearance_coverage") or {}
    poses = check.get("poses_checked")
    if (coverage.get("enabled") is not True or coverage.get("complete") is not True
            or coverage.get("omitted_bodies") != [] or type(poses) is not int or poses < 1):
        return False
    groups = {}
    for p in coverage.get("passes") or []:
        if (p.get("complete") is not True or p.get("unchecked") != [] or p.get("sheaths_skipped") != []
                or any(type(p.get(k)) is not int or p[k] < 0 for k in ("sheaths_checked", "raw_overlaps", "exempted_overlaps"))
                or p["exempted_overlaps"] > p["raw_overlaps"]
                or any(p.get(k) != 0 for k in ("truncated", "budget_exceeded", "skipped_pairs", "pairs_not_checked"))):
            return False
        if not p.get("route") or "pose" not in p or p.get("pass") not in ("chassis", "internal", "near"):
            return False
        if expected_sheaths is not None:
            count = expected_sheaths.get(p["route"])
            if count is None or p["sheaths_checked"] != (count if p["pass"] == "internal" else 0):
                return False
        group = groups.setdefault(p["route"], {}).setdefault(p["pose"], [])
        group.append(p.get("pass"))
    required = ["chassis", "internal"] + (["near"] if clearance_mm > 1e-6 else [])
    if not groups or (routes is not None and set(groups) != set(routes)):
        return False
    expected = set(next(iter(groups.values())))
    return (None in expected and len(expected) == poses and all(
        set(by_pose) == expected and all(sorted(names) == required for names in by_pose.values())
        for by_pose in groups.values()))


def evaluate_case(case_dir: Path, target: str, cli_path: str) -> dict[str, Any]:
    t0 = time.perf_counter()
    spec = json.loads((case_dir / "spec.json").read_text())
    case_id = spec["id"]
    grading = spec.get("grading", {})
    sc_path = resolve_candidate_sc(case_dir, target)

    result: dict[str, Any] = {
        "id": case_id,
        "index": spec["index"],
        "tier": spec["tier"],
        "tier_name": spec["tier_name"],
        "title": spec["title"],
        "task_type": spec.get("task_type", "create"),
        "target_file": str(sc_path),
        "passed": False,
        "p0_failures": [],
        "drc_counts": {},
        "drc_total_violations": 0,
        "poses_checked": 0,
        "metrics": {},
        "eval_latency_s": 0.0,
    }

    if not sc_path.is_file():
        result["p0_failures"].append(f"missing_file:{sc_path}")
        result["eval_latency_s"] = round(time.perf_counter() - t0, 3)
        return result

    sc_meta = inspect_sc_metadata(sc_path)
    harness_name = (
        sc_meta["route_names"][0]
        if len(sc_meta["route_names"]) == 1
        else None
    )

    with tempfile.TemporaryDirectory(prefix=f"hb25_{case_id}_") as tmp:
        tmp_dir = Path(tmp)
        nailboard_svg = tmp_dir / f"{case_id}_nailboard.svg"
        guide_html = tmp_dir / f"{case_id}_guide.html"
        wireviz_copy: Path | None = None

        commands: list[dict[str, Any]] = []
        step_tags: list[str] = []

        # Optional custom connector catalog load
        if spec.get("custom_catalog"):
            cat_path = (BENCH_DIR / spec["custom_catalog"]).resolve()
            commands.append({"command": "harness.library.load", "params": {"path": str(cat_path)}})
            step_tags.append("library_load")

        # 1. Exact 18-check DRC with check_clearance=true, clearance_mm=0.0
        check_params = build_check_params(spec, harness_name)
        commands.append({"command": "harness.check", "params": check_params})
        step_tags.append("check")

        # 2. BOM extraction
        bom_params: dict[str, Any] = {}
        if harness_name:
            bom_params["harness"] = harness_name
        commands.append({"command": "harness.bom", "params": bom_params})
        step_tags.append("bom")

        # 3. 1:1 Nailboard export
        if grading.get("require_nailboard", True):
            nb_params: dict[str, Any] = {"path": str(nailboard_svg)}
            if harness_name:
                nb_params["harness"] = harness_name
            commands.append({"command": "harness.nailboard.export", "params": nb_params})
            step_tags.append("nailboard")

        # 4. Optional build guide export (Case 25 and any case requiring full mfg package)
        if grading.get("require_build_guide", False):
            gd_params: dict[str, Any] = {
                "path": str(guide_html),
                "nailboard_file": nailboard_svg.name,
            }
            if harness_name:
                gd_params["harness"] = harness_name
            commands.append({"command": "harness.guide.export", "params": gd_params})
            step_tags.append("guide")

        # 5. Optional WireViz round-trip length sync (Case 24)
        if grading.get("require_wireviz_sync", False) and spec.get("wireviz_file"):
            src_wv = (BENCH_DIR / spec["wireviz_file"]).resolve()
            wireviz_copy = tmp_dir / src_wv.name
            shutil.copy2(src_wv, wireviz_copy)
            wv_params: dict[str, Any] = {
                "path": str(wireviz_copy),
                "write_lengths": True,
                "dry_run": False,
            }
            if harness_name:
                wv_params["harness"] = harness_name
            commands.append({"command": "harness.wireviz.sync", "params": wv_params})
            step_tags.append("wireviz_sync")

        # 6. Optional explicit multi-pose ΔL measurement (e.g. Case 16 hinged panel 0/90/180 deg)
        delta_poses = grading.get("dynamic_delta_l_poses") or []
        for idx_p, pose in enumerate(delta_poses):
            commands.append(
                {
                    "command": "joint.drive",
                    "params": {"joint": pose["joint"], "value": pose["value"], "quiet": True},
                }
            )
            step_tags.append(f"drive_{idx_p}")
            commands.append({"command": "harness.bom", "params": bom_params})
            step_tags.append(f"pose_bom_{idx_p}")

        proc = subprocess.run(
            [cli_path, "run", "-", "--in", str(sc_path), "--results"],
            input=json.dumps({"commands": commands}),
            text=True,
            capture_output=True,
            timeout=180,
        )

        raw_out = proc.stdout.strip()
        parsed: Any = None
        if raw_out:
            try:
                parsed = json.loads(raw_out)
            except json.JSONDecodeError:
                parsed = None

        if proc.returncode != 0:
            err_msg = ""
            if isinstance(parsed, dict) and "error" in parsed:
                e = parsed["error"]
                err_msg = f"step={e.get('step')} cmd={e.get('command')} err={e.get('error')}"
            else:
                err_msg = (proc.stderr.strip() or raw_out)[:300]
            if "no evaluated harness routes" in err_msg.lower():
                result["p0_failures"].append("no_harness_route")
            else:
                result["p0_failures"].append(f"cli_error:{err_msg}")
            result["eval_latency_s"] = round(time.perf_counter() - t0, 3)
            return result

        if not isinstance(parsed, list) or len(parsed) != len(step_tags):
            result["p0_failures"].append("unexpected_cli_results_shape")
            result["eval_latency_s"] = round(time.perf_counter() - t0, 3)
            return result

        by_tag = dict(zip(step_tags, parsed))
        chk = by_tag["check"]
        bom = by_tag["bom"]

        # Record all 17 DRC violation bucket counts
        drc_counts: dict[str, int] = {}
        total_v = 0
        for key in DRC_VIOLATION_KEYS:
            items = chk.get(key, [])
            cnt = len(items) if isinstance(items, list) else 0
            drc_counts[key] = cnt
            total_v += cnt
            if cnt > 0:
                first_msg = ""
                if isinstance(items[0], dict):
                    first_msg = items[0].get("message") or items[0].get("kind") or ""
                result["p0_failures"].append(
                    f"{key}:{cnt}" + (f" ({first_msg[:90]})" if first_msg else "")
                )

        result["drc_counts"] = drc_counts
        result["drc_total_violations"] = total_v
        result["poses_checked"] = int(chk.get("poses_checked", 1))

        if not complete(chk, check_params["clearance_mm"], sc_meta["route_names"], sc_meta["expected_sheaths"]):
            result["p0_failures"].append("clearance_coverage_incomplete")
        raw_all_pairs = chk.get("all_pairs_brep_collisions")
        all_pairs_brep = (
            int(raw_all_pairs)
            if raw_all_pairs is not None
            else int(drc_counts.get("clearance_hits", 0))
        )
        brep_collision_counts = chk.get("brep_collision_counts")
        if not isinstance(brep_collision_counts, dict):
            brep_collision_counts = {}
        if all_pairs_brep > 0 and drc_counts.get("clearance_hits", 0) == 0:
            result["p0_failures"].append(f"all_pairs_brep_collisions:{all_pairs_brep}")

        if not chk.get("ok", False) and total_v == 0 and all_pairs_brep == 0:
            result["p0_failures"].append("drc_ok_false")

        # Spec-enforced structural & netlist P0 checks
        wires = bom.get("wires", [])
        total_wire_len = sum(float(w.get("measured_3d_mm", 0.0)) for w in wires)
        req_wires = int(grading.get("required_wire_count", 1))
        if len(wires) < req_wires:
            result["p0_failures"].append(
                f"insufficient_routed_wires:{len(wires)}<{req_wires}"
            )

        req_ports = int(grading.get("required_port_count", 2))
        if sc_meta["port_count"] < req_ports:
            result["p0_failures"].append(
                f"insufficient_ports:{sc_meta['port_count']}<{req_ports}"
            )

        min_clips = int(grading.get("min_clip_count", 0))
        if sc_meta["clip_count"] < min_clips:
            result["p0_failures"].append(
                f"insufficient_clips:{sc_meta['clip_count']}<{min_clips}"
            )

        req_twisted = int(grading.get("required_twisted_segments", 0))
        if req_twisted > 0 and sc_meta["twisted_segment_count"] < req_twisted:
            result["p0_failures"].append(
                f"missing_twisted_lay_mode:{sc_meta['twisted_segment_count']}<{req_twisted}"
            )

        # Allowed clip surfaces check (when specified in spec)
        allowed_surfaces = set(spec.get("allowed_clip_surfaces") or [])
        if allowed_surfaces:
            for hole in chk.get("mounting_holes", []):
                fb = hole.get("frame_body")
                if fb and fb not in allowed_surfaces:
                    result["p0_failures"].append(
                        f"disallowed_clip_surface:{hole.get('clip_tag')}@{fb}"
                    )

        # Nailboard deliverable check
        nb_bytes = 0
        nb_collisions = 0
        if "nailboard" in by_tag:
            nb = by_tag["nailboard"]
            nb_bytes = int(nb.get("bytes", 0))
            nb_collisions = int(nb.get("collisions_resolved", 0))
            if nb_bytes <= 0 or not nailboard_svg.is_file() or nailboard_svg.stat().st_size == 0:
                result["p0_failures"].append("nailboard_export_empty")

        # Build guide deliverable check
        guide_bytes = 0
        if "guide" in by_tag:
            gd = by_tag["guide"]
            guide_bytes = int(gd.get("bytes", 0))
            if guide_bytes <= 0 or not guide_html.is_file() or guide_html.stat().st_size == 0:
                result["p0_failures"].append("build_guide_export_empty")

        # WireViz sync deliverable check
        wireviz_synced = False
        if "wireviz_sync" in by_tag:
            wv = by_tag["wireviz_sync"]
            wireviz_synced = bool(wv.get("written", False))
            if not wireviz_synced or not (wireviz_copy and wireviz_copy.is_file()):
                result["p0_failures"].append("wireviz_sync_failed")

        # Dynamic multi-pose ΔL verification
        max_delta_l_pct: float | None = None
        if delta_poses:
            nom_by_wire = {
                w.get("wire_id", f"w{i}"): float(w.get("measured_3d_mm", 0.0))
                for i, w in enumerate(wires)
            }
            worst_pct = 0.0
            for idx_p in range(len(delta_poses)):
                pbom = by_tag[f"pose_bom_{idx_p}"]
                for i, w in enumerate(pbom.get("wires", [])):
                    wid = w.get("wire_id", f"w{i}")
                    l_nom = nom_by_wire.get(wid, 0.0)
                    l_pose = float(w.get("measured_3d_mm", 0.0))
                    if l_nom > 1e-6:
                        pct = abs(l_pose - l_nom) / l_nom * 100.0
                        if pct > worst_pct:
                            worst_pct = pct
            max_delta_l_pct = round(worst_pct, 3)
            limit_pct = grading.get("max_dynamic_delta_l_pct")
            if limit_pct is not None and max_delta_l_pct > float(limit_pct):
                result["p0_failures"].append(
                    f"dynamic_delta_l_exceeded:{max_delta_l_pct:.2f}%>{float(limit_pct):.2f}%"
                )

        # Continuous secondary quality metrics
        ref_metrics = spec.get("reference_metrics") or {}
        ref_len = float(ref_metrics.get("total_wire_length_mm") or 0.0)
        ref_clips = int(ref_metrics.get("clip_count") or 0)
        len_eff = round(ref_len / total_wire_len, 4) if (ref_len > 0 and total_wire_len > 0) else 1.0
        clip_econ = (
            round(ref_clips / sc_meta["clip_count"], 4)
            if (ref_clips > 0 and sc_meta["clip_count"] > 0)
            else 1.0
        )
        min_bf = min(sc_meta["min_bend_factors"]) if sc_meta["min_bend_factors"] else 4.0

        # Restraint taxonomy metrics (100% backwards-compatible with older CLI versions)
        raw_chk_counts = chk.get("clip_kind_counts")
        if isinstance(raw_chk_counts, dict):
            clip_kind_breakdown = {k: int(raw_chk_counts.get(k, 0)) for k in CLIP_KINDS}
        else:
            clip_kind_breakdown = dict(sc_meta["clip_kind_counts"])
        if chk.get("bolted_p_clamps") is not None:
            bolted_p_clamps = int(chk["bolted_p_clamps"])
        else:
            bolted_p_clamps = clip_kind_breakdown["p_clamp"]
        restraint_advisories = chk.get("restraint_advisories")
        if not isinstance(restraint_advisories, list):
            restraint_advisories = []
        port_strain_advisories = chk.get("port_strain_advisories")
        if not isinstance(port_strain_advisories, list):
            port_strain_advisories = []
        vibration_sag_advisories = chk.get("vibration_sag_advisories")
        if not isinstance(vibration_sag_advisories, list):
            vibration_sag_advisories = []
        raw_sag = chk.get("max_bump_sag_3g_mm")
        max_bump_sag_3g_mm = round(float(raw_sag), 3) if raw_sag is not None else None
        raw_fn = chk.get("min_natural_freq_hz")
        min_natural_freq_hz = round(float(raw_fn), 2) if raw_fn is not None else None
        restraint_misclassifications = detect_restraint_misclassifications(sc_meta["clips_detail"])

        result["metrics"] = {
            "routed_wires": len(wires),
            "port_count": sc_meta["port_count"],
            "clip_count": sc_meta["clip_count"],
            "total_restraints": sc_meta["clip_count"],
            "bolted_p_clamps": bolted_p_clamps,
            "clip_kind_breakdown": clip_kind_breakdown,
            "restraint_advisories_count": len(restraint_advisories),
            "restraint_misclassifications": restraint_misclassifications,
            "port_strain_advisories_count": len(port_strain_advisories),
            "vibration_sag_advisories_count": len(vibration_sag_advisories),
            "max_bump_sag_3g_mm": max_bump_sag_3g_mm,
            "min_natural_freq_hz": min_natural_freq_hz,
            "all_pairs_brep_collisions": all_pairs_brep,
            "brep_collision_counts": brep_collision_counts,
            "segment_count": sc_meta["segment_count"],
            "mounting_holes": len(chk.get("mounting_holes", [])),
            "total_wire_length_mm": round(total_wire_len, 2),
            "length_efficiency_vs_ref": len_eff,
            "min_bend_factor": round(min_bf, 2),
            "clip_economy_vs_ref": clip_econ,
            "total_copper_mass_g": round(float(bom.get("total_copper_mass_g", 0.0)), 2),
            "total_harness_mass_g": round(float(bom.get("total_harness_mass_g", 0.0)), 2),
            "nailboard_bytes": nb_bytes,
            "nailboard_collisions_resolved": nb_collisions,
            "build_guide_bytes": guide_bytes,
            "wireviz_synced": wireviz_synced,
            "dynamic_max_delta_l_pct": max_delta_l_pct,
        }
        result["passed"] = len(result["p0_failures"]) == 0
        result["eval_latency_s"] = round(time.perf_counter() - t0, 3)
        return result


def render_markdown(report: dict[str, Any]) -> str:
    s = report["summary"]
    ck = s.get("clip_kind_totals") or {}
    ck_str = ", ".join(f"{k}={ck.get(k, 0)}" for k in CLIP_KINDS)
    lines = [
        f"# HarnessBench-25 Evaluation Report (`target={report['target']}`)",
        "",
        f"- **Pass Rate:** `{s['passed']}/{s['total']}` ({s['pass_rate_pct']:.1f}%)",
        f"- **Total P0 DRC Violations:** `{s['total_drc_violations']}` (All-Pairs B-Rep Collisions: `{s.get('total_all_pairs_brep_collisions', 0)}`)",
        f"- **Restraints:** `{s.get('total_restraints', 0)}` total — `{s.get('total_bolted_p_clamps', 0)}` bolted P-clamps (`{ck_str}`), `{s.get('total_restraint_misclassifications', 0)}` misclassifications",
        f"- **Mean Length Efficiency vs. Ref:** `{s['mean_length_efficiency']:.3f}`",
        f"- **Mean Solve/Eval Latency:** `{s['mean_latency_s']:.2f} s` (wall `{s['wall_time_s']:.2f} s`)",
        "",
        "## Per-Tier Summary",
        "",
        "| Tier | Name | Passed | Pass Rate | P0 DRC Violations |",
        "|---:|---|---:|---:|---:|",
    ]
    for tier_num in sorted(s["by_tier"].keys()):
        t = s["by_tier"][tier_num]
        lines.append(
            f"| T{tier_num} | {t['tier_name']} | {t['passed']}/{t['total']} | {t['pass_rate_pct']:.0f}% | {t['drc_violations']} |"
        )
    lines.extend(
        [
            "",
            "## Case-by-Case Results",
            "",
            "| # | Case ID | Tier | Status | Wires | Restraints | P-Clamps | Length (mm) | Len Eff | Poses | DRC Viol | Latency (s) | Notes |",
            "|---:|---|---:|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---|",
        ]
    )
    for r in report["cases"]:
        m = r.get("metrics", {})
        status = "PASS" if r["passed"] else "FAIL"
        misclass = m.get("restraint_misclassifications") or []
        if r["p0_failures"]:
            notes = "; ".join(r["p0_failures"][:2])
        else:
            parts: list[str] = []
            if m.get("dynamic_max_delta_l_pct") is not None:
                parts.append(f"ΔL={m['dynamic_max_delta_l_pct']:.2f}%")
            else:
                parts.append("0 P0")
            if misclass:
                parts.append(f"warn:{len(misclass)} misclassified")
            notes = "; ".join(parts)
        lines.append(
            f"| {r['index']:02d} | `{r['id']}` | T{r['tier']} | **{status}** | "
            f"{m.get('routed_wires', 0)} | {m.get('clip_count', 0)} | {m.get('bolted_p_clamps', 0)} | "
            f"{m.get('total_wire_length_mm', 0.0):.1f} | {m.get('length_efficiency_vs_ref', 0.0):.3f} | "
            f"{r.get('poses_checked', 0)} | {r.get('drc_total_violations', 0)} | "
            f"{r.get('eval_latency_s', 0.0):.2f} | {notes} |"
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="HarnessBench-25 Deterministic 3D Wire-Harness Grader")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--all", action="store_true", help="Evaluate all 25 cases (default)")
    mode.add_argument("--smoke", action="store_true", help="Quick smoke test (1 case per tier: 01, 06, 11, 16, 21)")
    mode.add_argument("--cases", type=str, help="Comma-separated case indices or IDs (e.g. 01,02,16)")
    ap.add_argument(
        "--target",
        type=str,
        default="reference",
        help="What to grade: 'reference' (reference_solution.sc), 'starter' (problem.sc), or a directory of candidate .sc solutions",
    )
    ap.add_argument("--cli", type=str, default=None, help="Path to solidcraft-cli binary")
    ap.add_argument("--jobs", type=int, default=4, help="Parallel worker count (default: 4)")
    ap.add_argument("--out", type=str, default=None, help="Write structured JSON report to this path")
    ap.add_argument("--markdown", type=str, default=None, help="Write Markdown leaderboard table to this path")
    ap.add_argument(
        "--allow-failures",
        action="store_true",
        help="Exit 0 even when cases fail (useful for starter negative tests)",
    )
    args = ap.parse_args()

    cli_path = resolve_cli(args.cli)
    case_dirs = discover_cases(args.cases, args.smoke)
    if not case_dirs:
        print("No matching benchmark cases found.", file=sys.stderr)
        return 2

    wall_t0 = time.perf_counter()
    results: list[dict[str, Any]] = []
    jobs = max(1, min(args.jobs, len(case_dirs)))
    if jobs == 1:
        for d in case_dirs:
            results.append(evaluate_case(d, args.target, cli_path))
    else:
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
            futs = {ex.submit(evaluate_case, d, args.target, cli_path): d for d in case_dirs}
            for fut in concurrent.futures.as_completed(futs):
                results.append(fut.result())
    results.sort(key=lambda r: r["index"])
    wall_s = round(time.perf_counter() - wall_t0, 3)

    passed = sum(1 for r in results if r["passed"])
    total = len(results)
    total_drc = sum(r["drc_total_violations"] for r in results)
    effs = [
        r["metrics"]["length_efficiency_vs_ref"]
        for r in results
        if r["passed"] and r["metrics"].get("length_efficiency_vs_ref")
    ]
    mean_eff = round(sum(effs) / len(effs), 4) if effs else 0.0
    mean_lat = round(sum(r["eval_latency_s"] for r in results) / total, 3) if total else 0.0

    total_restraints = sum(int(r.get("metrics", {}).get("clip_count", 0)) for r in results)
    total_bolted_p_clamps = sum(int(r.get("metrics", {}).get("bolted_p_clamps", 0)) for r in results)
    clip_kind_totals = {
        k: sum(int((r.get("metrics", {}).get("clip_kind_breakdown") or {}).get(k, 0)) for r in results)
        for k in CLIP_KINDS
    }
    total_restraint_advisories = sum(
        int(r.get("metrics", {}).get("restraint_advisories_count", 0)) for r in results
    )
    total_restraint_misclassifications = sum(
        len(r.get("metrics", {}).get("restraint_misclassifications") or []) for r in results
    )
    total_port_strain_advisories = sum(
        int(r.get("metrics", {}).get("port_strain_advisories_count", 0)) for r in results
    )
    total_vibration_sag_advisories = sum(
        int(r.get("metrics", {}).get("vibration_sag_advisories_count", 0)) for r in results
    )
    total_all_pairs_brep_collisions = sum(
        int(r.get("metrics", {}).get("all_pairs_brep_collisions", 0)) for r in results
    )
    sags = [
        float(r["metrics"]["max_bump_sag_3g_mm"])
        for r in results
        if r.get("metrics", {}).get("max_bump_sag_3g_mm") is not None
    ]
    freqs = [
        float(r["metrics"]["min_natural_freq_hz"])
        for r in results
        if r.get("metrics", {}).get("min_natural_freq_hz") is not None
    ]
    worst_sag_3g = round(max(sags), 3) if sags else None
    lowest_fn_hz = round(min(freqs), 2) if freqs else None

    by_tier: dict[int, dict[str, Any]] = {}
    for r in results:
        t = r["tier"]
        entry = by_tier.setdefault(
            t, {"tier_name": r["tier_name"], "passed": 0, "total": 0, "drc_violations": 0}
        )
        entry["total"] += 1
        if r["passed"]:
            entry["passed"] += 1
        entry["drc_violations"] += r["drc_total_violations"]
    for t, entry in by_tier.items():
        entry["pass_rate_pct"] = round(100.0 * entry["passed"] / entry["total"], 1) if entry["total"] else 0.0

    report = {
        "benchmark": "HarnessBench-25",
        "version": "1.0.0",
        "target": args.target,
        "cli": cli_path,
        "summary": {
            "passed": passed,
            "total": total,
            "pass_rate_pct": round(100.0 * passed / total, 1) if total else 0.0,
            "total_drc_violations": total_drc,
            "total_all_pairs_brep_collisions": total_all_pairs_brep_collisions,
            "total_restraints": total_restraints,
            "total_bolted_p_clamps": total_bolted_p_clamps,
            "clip_kind_totals": clip_kind_totals,
            "total_restraint_advisories": total_restraint_advisories,
            "total_restraint_misclassifications": total_restraint_misclassifications,
            "total_port_strain_advisories": total_port_strain_advisories,
            "total_vibration_sag_advisories": total_vibration_sag_advisories,
            "max_bump_sag_3g_mm": worst_sag_3g,
            "min_natural_freq_hz": lowest_fn_hz,
            "mean_length_efficiency": mean_eff,
            "mean_latency_s": mean_lat,
            "wall_time_s": wall_s,
            "by_tier": by_tier,
        },
        "cases": results,
    }

    md = render_markdown(report)
    print(md)

    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2) + "\n")
    if args.markdown:
        md_p = Path(args.markdown)
        md_p.parent.mkdir(parents=True, exist_ok=True)
        md_p.write_text(md)

    if passed == total or args.allow_failures:
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
