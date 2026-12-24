//! End-to-end engine tests for `harness.*`: parametric rebuilds, DRC fault detection,
//! kinematic joint-sweep checks, comment-preserving WireViz sync, 1:1 nailboard export
//! (SVG/DXF/PDF/PNG), From-To CSV BOM, naive builder's guide (MD/HTML), and hostile-input safety.

use serde_json::json;

use crate::Session;

fn run(s: &mut Session, cmd: &str, params: serde_json::Value) -> serde_json::Value {
    s.execute(cmd, &params).unwrap_or_else(|e| panic!("{cmd} failed: {e}"))
}

fn temp_dir(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-harness-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

const TEST_WIREVIZ: &str = r#"# Top comment preserved on sync
metadata:
  title: V2 Z-Knee Umbilical Test Harness
  pn: XG-V2-HARN-TEST
  revision: G

connectors:
  J_BASE_PDB:
    type: Base Power PDB
    pincount: 6
    mpn: XG-BASE-PDB-V2
    terminal_mpn: 43030-0001
    plating: tin
    pinlabels: [VBAT_12V, GND_PWR, CANH, CANL, BAY_12V, BAY_GND]
  J_BAY_BMI_BASE:
    type: Molex Mini-Fit BMI 8P
    subtype: female
    pincount: 4
    mpn: 15-06-0080
    manufacturer: Molex
    plating: tin
    pinlabels: [12V_MOD, GND_PWR, 5V_MOD, DXL_DATA]
  J_BAY_BMI_MOD:
    type: Molex Mini-Fit BMI 8P
    subtype: male
    pincount: 4
    mpn: 15-06-0085
    manufacturer: Molex
    plating: tin
    pinlabels: [12V_MOD, GND_PWR, 5V_MOD, DXL_DATA]
  J_SPINE:
    type: Spine DC-DC PCB
    pincount: 4
    mpn: XG-SPINE-V2-DCDC
    terminal_mpn: 43030-0001
    plating: tin
    pinlabels: [VBAT_TRUNK+, GND_PWR, CANH, CANL]

cables:
  # Keep this dynamic comment intact!
  W_UMB_PWR:
    gauge: 12 AWG
    length: 0.25 m # hand estimate
    wirecount: 2
    colors: [RD, BK]
    type: Ultra-Flex 680-Strand Silicone (DYNAMIC)
  W_UMB_SIG:
    gauge: 22 AWG
    length: 0.30 m
    wirecount: 2
    colors: [GN, WH]
    shield: true
    type: Shielded Flex Twisted-Pair (DYNAMIC)
  W_BASE_BAY:
    gauge: 16 AWG
    length: 0.10 m
    wirecount: 2
    colors: [RD, BK]
    type: Silicone Power Pair

connections:
  - [J_BASE_PDB: [1, 2], W_UMB_PWR: [1, 2], J_SPINE: [1, 2]]
  - [J_BASE_PDB: [3, 4], W_UMB_SIG: [1, 2], J_SPINE: [3, 4]]
  - [J_BASE_PDB: [5, 6], W_BASE_BAY: [1, 2], J_BAY_BMI_BASE: [1, 2]]
  - [J_BAY_BMI_BASE: [1-4], ===, J_BAY_BMI_MOD: [1-4]]
"#;

#[test]
fn harness_parametric_rebuild_sync_nailboard_and_build_guide() {
    let dir = temp_dir("e2e");
    let yml_path = dir.join("test_harness.yml");
    std::fs::write(&yml_path, TEST_WIREVIZ).unwrap();

    let mut s = Session::default();
    // Parametric top bracket height parameter: shifting this +30 mm must grow the harness by +30 mm!
    run(&mut s, "parameters.add", json!({"name": "spine_z", "expression": "220 mm"}));
    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 80, "width": 80, "height": 20, "operation": "new", "body_name": "BasePlate"}));
    run(
        &mut s,
        "solid.box",
        json!({"corner": [22, 10, 20], "length": 8, "width": 60, "height": 200, "operation": "new", "body_name": "SpineRail"}),
    );
    run(
        &mut s,
        "solid.box",
        json!({"corner": [0, 0, "spine_z"], "length": 80, "width": 80, "height": 20, "operation": "new", "body_name": "SpinePlate"}),
    );
    run(
        &mut s,
        "solid.box",
        json!({"corner": [120, 30, 115], "length": 15, "width": 20, "height": 20, "operation": "new", "body_name": "BayBmiMount"}),
    );

    // 1. Import WireViz netlist.
    let imp = run(&mut s, "harness.wireviz.import", json!({"path": yml_path.to_string_lossy()}));
    assert_eq!(imp["connectors_imported"], 4);
    assert_eq!(imp["cables_imported"], 3);
    assert_eq!(imp["mates_imported"], 1);

    // 2. Create ports (top port anchored to top face of parametric SpinePlate!) & strain-relief clips.
    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_BASE_PDB",
            "anchor": {"face": [40.0, 40.0, 20.0], "body": "BasePlate"},
            "exit_dir": [0, 0, 1],
            "stub_length": "12 mm",
            "internal_length": "10 mm"
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_BAY_BMI_BASE",
            "anchor": {"point": [120.0, 40.0, 125.0]},
            "body": "BayBmiMount",
            "exit_dir": [-1, 0, 0],
            "stub_length": "12 mm",
            "internal_length": "10 mm"
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_SPINE",
            "anchor": {"face": [40.0, 40.0, 220.0], "body": "SpinePlate"},
            "exit_dir": [0, 0, -1],
            "stub_length": "12 mm",
            "internal_length": "10 mm"
        }),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({
            "tag": "CLIP_LOW",
            "anchor": {"point": [40.0, 40.0, 125.0]},
            "axis": [0, 0, 1],
            "max_bundle_od": "20 mm",
            "is_strain_relief": true
        }),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({
            "tag": "CLIP_HIGH",
            "anchor": {"point": [40.0, 40.0, 180.0]},
            "axis": [0, 0, 1],
            "max_bundle_od": "20 mm",
            "is_strain_relief": true
        }),
    );

    // 3. Create branching 3D harness route.
    let route = run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_UMB",
            "nodes": [
                {"id": "n_base", "kind": "port", "refdes": "J_BASE_PDB"},
                {"id": "n_bmi", "kind": "port", "refdes": "J_BAY_BMI_BASE"},
                {"id": "n_spine", "kind": "port", "refdes": "J_SPINE"},
                {"id": "n_split", "kind": "branch", "position": [40.0, 40.0, 70.0]}
            ],
            "segments": [
                {"id": "seg_base", "from": "n_base", "to": "n_split", "covering": {"kind": "pet_braid", "wall_mm": 0.6}},
                {"id": "seg_bay", "from": "n_split", "to": "n_bmi", "waypoints": [[75.0, 40.0, 110.0]], "min_bend_factor": 4.0},
                {
                    "id": "seg_trunk",
                    "from": "n_split",
                    "to": "n_spine",
                    "clips": ["CLIP_LOW", "CLIP_HIGH"],
                    "is_dynamic": true,
                    "min_bend_factor": 6,
                    "slack_percent": 8
                }
            ]
        }),
    );
    assert_eq!(route["routed_wires"], 6);
    assert!(route["bodies"].as_array().unwrap().len() >= 3);
    let len_before = route["total_bundle_length_mm"].as_f64().unwrap();

    // 4. The high clip on the slack trunk needs a longer ear than the default.
    // Reject the undersized clamp before verifying both SpineRail holes.
    let short = run(&mut s, "harness.check", json!({"harness": "H_UMB", "check_clearance": false}));
    assert_eq!(short["ok"], false);
    assert!(short["clip_anchor_violations"].as_array().unwrap().iter().any(|v| {
        v["clip_tag"] == "CLIP_HIGH" && v["kind"] == "fastener_envelope"
    }));
    assert_eq!(short["mounting_holes"].as_array().unwrap().len(), 1);
    run(&mut s, "harness.clip.edit", json!({"tag": "CLIP_HIGH", "catalog_c_mm": 17.0}));
    let check = run(&mut s, "harness.check", json!({"harness": "H_UMB", "clearance_mm": 1.0}));
    assert_eq!(check["ok"], true, "expected clean DRC: {check}");
    assert_eq!(check["mounting_holes"].as_array().unwrap().len(), 2, "expected 2 verified SpineRail M4 holes: {check}");

    // 5. Parametric rebuild: shift `spine_z` from 220 mm to 250 mm (+30 mm) and verify exact +30 mm centerline
    //    delta, BOM-to-evaluated-wire parity, and physical bounds (incl. helical twist copper take-up on `seg_trunk`).
    let bom_before = run(&mut s, "harness.bom", json!({"harness": "H_UMB"}));
    let pwr_before = bom_before["wires"].as_array().unwrap().iter().find(|w| w["cable_id"] == "W_UMB_PWR").unwrap();
    let measured_before = pwr_before["measured_3d_mm"].as_f64().unwrap();
    let ws_before = s.world_state().unwrap();
    let route_before = ws_before.harness_routes.values().find(|r| r.name == "H_UMB").unwrap();
    let wire_before = route_before.wires.iter().find(|w| w.wire_id == pwr_before["wire_id"].as_str().unwrap()).unwrap();
    let centerline_before: f64 = route_before
        .segments
        .iter()
        .filter(|seg| seg.id == "seg_base" || seg.id == "seg_trunk")
        .map(|seg| seg.arc_length_mm)
        .sum();
    run(&mut s, "parameters.change", json!({"name": "spine_z", "expression": "250 mm"}));
    let bom_after = run(&mut s, "harness.bom", json!({"harness": "H_UMB"}));
    let pwr_wire = bom_after["wires"].as_array().unwrap().iter().find(|w| w["cable_id"] == "W_UMB_PWR").unwrap();
    let measured_after = pwr_wire["measured_3d_mm"].as_f64().unwrap();
    let ws_after = s.world_state().unwrap();
    let route_after = ws_after.harness_routes.values().find(|r| r.name == "H_UMB").unwrap();
    let wire_after = route_after.wires.iter().find(|w| w.wire_id == pwr_wire["wire_id"].as_str().unwrap()).unwrap();
    let centerline_after: f64 = route_after
        .segments
        .iter()
        .filter(|seg| seg.id == "seg_base" || seg.id == "seg_trunk")
        .map(|seg| seg.arc_length_mm)
        .sum();
    // Base (Z=20) straight up to SpinePlate bottom face (Z=220 -> Z=250) = exact 200.0 -> 230.0 mm centerline.
    assert!((centerline_before - 200.0).abs() < 0.5, "expected ~200 mm centerline before shift, got {centerline_before}");
    assert!((centerline_after - 230.0).abs() < 0.5, "expected ~230 mm centerline after +30 mm shift, got {centerline_after}");
    assert!(
        ((centerline_after - centerline_before) - 30.0).abs() < 0.5,
        "expected +30 mm centerline shift, got {centerline_before} -> {centerline_after}"
    );
    assert!(
        (measured_before - wire_before.arc_length_mm).abs() < 1e-6,
        "expected BOM measured_3d_mm ({measured_before}) to match individual wire arc_length_mm ({})",
        wire_before.arc_length_mm
    );
    assert!(
        (measured_after - wire_after.arc_length_mm).abs() < 1e-6,
        "expected BOM measured_3d_mm ({measured_after}) to match individual wire arc_length_mm ({})",
        wire_after.arc_length_mm
    );
    assert!(measured_after >= centerline_after, "expected individual wire arc length >= centerline ({centerline_after}), got {measured_after}");
    let wire_delta = measured_after - measured_before;
    assert!(
        (29.5..=35.0).contains(&wire_delta),
        "expected individual wire delta in [29.5, 35.0] mm (incl. twist take-up), got {measured_before} -> {measured_after} (delta={wire_delta}, before total={len_before})"
    );

    // 6. WireViz comment-preserving sync!
    let sync = run(
        &mut s,
        "harness.wireviz.sync",
        json!({"path": yml_path.to_string_lossy(), "harness": "H_UMB", "write_lengths": true, "round_up_mm": 5.0}),
    );
    assert_eq!(sync["written"], true);
    assert!(!sync["diffs"].as_array().unwrap().is_empty());
    let patched_yml = std::fs::read_to_string(&yml_path).unwrap();
    assert!(patched_yml.contains("# Top comment preserved on sync"));
    assert!(patched_yml.contains("# Keep this dynamic comment intact!"));
    assert!(patched_yml.contains("# hand estimate"));

    // 7. Export From-To CSV + JSON BOM.
    let csv_path = dir.join("H_UMB_from_to.csv");
    run(&mut s, "harness.bom", json!({"harness": "H_UMB", "path": csv_path.to_string_lossy()}));
    let csv_text = std::fs::read_to_string(&csv_path).unwrap();
    assert!(csv_text.starts_with("wire_id,cable_id,from_refdes"));
    assert!(csv_text.contains("W_UMB_PWR:1"));

    // 8. Export 1:1 Nailboard in ALL 4 formats (SVG, DXF, PDF, PNG)!
    for (ext, magic) in [("svg", b"<svg" as &[u8]), ("dxf", b"SECTION"), ("pdf", b"%PDF-"), ("png", b"\x89PNG")] {
        let nb_path = dir.join(format!("H_UMB_nailboard.{ext}"));
        let res = run(
            &mut s,
            "harness.nailboard.export",
            json!({
                "harness": "H_UMB",
                "path": nb_path.to_string_lossy(),
                "scale": 1.0,
                "sheet_size": "auto",
                "include_wire_table": true,
                "include_pinout_tables": true,
                "include_shop_notes": true
            }),
        );
        assert!(res["bytes"].as_u64().unwrap() > 100);
        let bytes = std::fs::read(&nb_path).unwrap();
        assert!(bytes.windows(magic.len()).any(|w| w == magic), "{ext} missing expected signature");
    }

    // 9. Export Naive Builder's Step-by-Step Guide in MD + HTML!
    let md_path = dir.join("H_UMB_guide.md");
    let html_path = dir.join("H_UMB_guide.html");
    run(&mut s, "harness.guide.export", json!({"harness": "H_UMB", "path": md_path.to_string_lossy(), "nailboard_file": "H_UMB_nailboard.pdf"}));
    run(&mut s, "harness.guide.export", json!({"harness": "H_UMB", "path": html_path.to_string_lossy(), "nailboard_file": "H_UMB_nailboard.pdf"}));
    let md_text = std::fs::read_to_string(&md_path).unwrap();
    assert!(md_text.contains("Before You Start"));
    assert!(md_text.contains("BEFORE Crimping End #2"));
    assert!(md_text.contains("Bench Multimeter Check"));
    assert!(md_text.contains("Install & Clamp onto the Robot"));
    assert!(md_text.contains("Frame P-Clamp Mounting Holes"));
    let html_text = std::fs::read_to_string(&html_path).unwrap();
    assert!(html_text.contains("<!DOCTYPE html>"));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn harness_drc_catches_faults_then_passes_when_fixed() {
    let dir = temp_dir("drc");
    let bad_yml = dir.join("bad.yml");
    std::fs::write(
        &bad_yml,
        r#"connectors:
  J1:
    type: Molex 2P
    pincount: 2
    plating: tin
    pinlabels: [P1, P2]
  J2:
    type: Molex 2P
    pincount: 2
    plating: gold
    pinlabels: [P1, P2]
cables:
  W1:
    gauge: 12 AWG
    length: 0.2 m
    wirecount: 2
    colors: [RD, BK]
connections:
  - [J1: [1, 2], W1: [1, 2], J2: [1, 2]]
  - [J1: [1, 2], ===, J2: [1, 2]]
"#,
    )
    .unwrap();

    let mut s = Session::default();
    run(&mut s, "harness.wireviz.import", json!({"path": bad_yml.to_string_lossy()}));
    // Hairpin U-turn: both ports exit +Z side-by-side 20 mm apart -> tight bend + dynamic without clips + Tin/Gold mismatch!
    run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": [0, 0, 0], "exit_dir": [0, 0, 1], "stub_length": "10 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": [20, 0, 0], "exit_dir": [0, 0, 1], "stub_length": "10 mm"}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_FAULT",
            "nodes": [
                {"id": "a", "kind": "port", "refdes": "J1"},
                {"id": "b", "kind": "port", "refdes": "J2"}
            ],
            "segments": [
                {"id": "s_bad", "from": "a", "to": "b", "is_dynamic": true, "min_bend_factor": 8}
            ]
        }),
    );

    let bad = run(&mut s, "harness.check", json!({"harness": "H_FAULT", "check_mates": false}));
    assert_eq!(bad["ok"], false, "expected faults: {bad}");
    assert!(!bad["bend_violations"].as_array().unwrap().is_empty(), "expected bend violation: {bad}");
    assert!(!bad["dynamic_strain_violations"].as_array().unwrap().is_empty(), "expected strain-relief violation: {bad}");
    assert!(!bad["plating_mismatches"].as_array().unwrap().is_empty(), "expected Tin<->Gold plating violation: {bad}");

    // Fix all 3 faults: match plating, spread J2 out cleanly, add strain-relief clips.
    run(&mut s, "harness.port.edit", json!({"refdes": "J2", "anchor": [0, 0, 220], "exit_dir": [0, 0, -1], "meta": {"plating": "tin"}}));
    run(&mut s, "harness.clip.create", json!({"tag": "SR_A", "anchor": [0, 0, 60], "axis": [0, 0, 1], "is_strain_relief": true}));
    run(&mut s, "harness.clip.create", json!({"tag": "SR_B", "anchor": [0, 0, 160], "axis": [0, 0, 1], "is_strain_relief": true}));
    run(&mut s, "harness.route.edit", json!({"harness": "H_FAULT", "set_clips": {"segment": "s_bad", "clips": ["SR_A", "SR_B"]}}));

    let clean = run(&mut s, "harness.check", json!({"harness": "H_FAULT", "check_mates": false}));
    assert_eq!(clean["ok"], true, "expected 0 violations after fixes: {clean}");

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn harness_kinematic_joint_sweep_drc() {
    let mut s = Session::default();
    // Create two assembly components connected by a slider joint (`LiftJoint`).
    run(&mut s, "component.create", json!({"name": "BaseComp"}));
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 20, "corner": [0, 0, 0], "body_name": "BaseBox"}));
    run(&mut s, "component.activate", json!({"component": 0}));
    run(&mut s, "component.create", json!({"name": "LiftComp"}));
    run(&mut s, "solid.box", json!({"length": 60, "width": 60, "height": 20, "corner": [0, 0, 120], "body_name": "LiftBox"}));
    run(&mut s, "component.activate", json!({"component": 0}));

    let base_occ = s.doc.occurrence_of(s.doc.find_component("BaseComp").unwrap()).unwrap().id;
    let lift_occ = s.doc.occurrence_of(s.doc.find_component("LiftComp").unwrap()).unwrap().id;
    run(&mut s, "occurrence.ground", json!({"occurrence": base_occ, "grounded": true}));
    run(
        &mut s,
        "joint.create",
        json!({"type": "slider", "a": {"face": [30, 30, 20]}, "b": {"face": [30, 30, 140]}, "flip": true, "name": "LiftJoint"}),
    );
    run(&mut s, "joint.drive", json!({"joint": "LiftJoint", "value": 120}));

    // Attach ports & strain-relief clips to each occurrence.
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "J_BASE", "occurrence": base_occ, "anchor": [30, 30, 20], "exit_dir": [0, 0, 1], "stub_length": "10 mm"}),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "J_LIFT", "occurrence": lift_occ, "anchor": [30, 30, 120], "exit_dir": [0, 0, -1], "stub_length": "10 mm"}),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({"tag": "CL_BASE", "occurrence": base_occ, "anchor": [30, 30, 35], "axis": [0, 0, 1], "is_strain_relief": true}),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({"tag": "CL_LIFT", "occurrence": lift_occ, "anchor": [30, 30, 105], "axis": [0, 0, 1], "is_strain_relief": true}),
    );
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_LIFT",
            "nodes": [
                {"id": "n0", "kind": "port", "refdes": "J_BASE"},
                {"id": "n1", "kind": "port", "refdes": "J_LIFT"}
            ],
            "segments": [{
                "id": "seg_lift",
                "from": "n0",
                "to": "n1",
                "clips": ["CL_BASE", "CL_LIFT"],
                "is_dynamic": true,
                "slack_percent": 5,
                "fallback_od": "6 mm"
            }]
        }),
    );

    // Sweeping from 120 -> 200 mm (+80 mm stretch vs 5% slack) must catch dynamic over-stretch!
    let over = run(
        &mut s,
        "harness.check",
        json!({
            "harness": "H_LIFT",
            "check_clearance": false,
            "check_clip_anchoring": false,
            "check_mates": false,
            "sweep_joints": [{"joint": "LiftJoint", "from": 120, "to": 200, "step": 40}]
        }),
    );
    assert_eq!(over["ok"], false, "expected over-stretch violation: {over}");
    assert_eq!(over["poses_checked"], 4, "nominal + 3 swept poses: {over}");
    assert!(!over["over_stretch_violations"].as_array().unwrap().is_empty(), "expected over-stretch violation: {over}");

    // Sweeping within the 5% slack envelope (120 -> 122 mm) must pass cleanly!
    let ok = run(
        &mut s,
        "harness.check",
        json!({
            "harness": "H_LIFT",
            "check_clearance": false,
            "check_clip_anchoring": false,
            "check_mates": false,
            "sweep_joints": [{"joint": "LiftJoint", "from": 120, "to": 122, "step": 1}]
        }),
    );
    assert_eq!(ok["ok"], true, "expected clean sweep inside slack envelope: {ok}");
}

#[test]
fn harness_hostile_params_never_panic() {
    let mut s = Session::default();
    let cmds = [
        "harness.port.create",
        "harness.port.edit",
        "harness.port.delete",
        "harness.port.list",
        "harness.clip.create",
        "harness.clip.edit",
        "harness.clip.delete",
        "harness.route.create",
        "harness.route.edit",
        "harness.route.delete",
        "harness.route.auto",
        "harness.netlist.set",
        "harness.netlist.get",
        "harness.wireviz.import",
        "harness.wireviz.sync",
        "harness.check",
        "harness.bom",
        "harness.nailboard.export",
        "harness.guide.export",
        "harness.library.list",
    ];
    let hostile = [
        json!({}),
        json!({"refdes": "", "anchor": "bad"}),
        json!({"tag": "", "anchor": [1e308, 0, 0]}),
        json!({"name": "", "nodes": [], "segments": []}),
        json!({"path": "/nonexistent/nope.yml"}),
        json!({"harness": 999999, "path": "/tmp/bad.exe"}),
        json!({"harness": "NOPE", "sweep_joints": [{"joint": "X", "from": 0, "to": 90, "step": -5}]}),
    ];
    for cmd in cmds {
        for payload in &hostile {
            let _ = s.execute(cmd, payload);
        }
    }
}

#[test]
fn harness_native_netlist_zero_yaml_e2e() {
    let dir = temp_dir("native-netlist");
    let mut s = Session::default();

    // Author the entire wiring netlist natively inside SolidCraft JSON (zero external YAML files!).
    let set = run(
        &mut s,
        "harness.netlist.set",
        json!({
            "merge_mode": "replace",
            "metadata": {"title": "Native Self-Contained Loom", "pn": "XG-NATIVE-001", "revision": "A"},
            "connectors": {
                "J_SRC": {
                    "type": "Molex Mini-Fit Jr 4P",
                    "mpn": "39-01-2040",
                    "terminal_mpn": "39-00-0038",
                    "pincount": 4,
                    "plating": "tin",
                    "pinlabels": ["12V", "GND", "CANH", "CANL"]
                },
                "J_DST": {
                    "type": "Molex Mini-Fit Jr 4P",
                    "mpn": "39-01-2040",
                    "terminal_mpn": "39-00-0038",
                    "pincount": 4,
                    "plating": "tin",
                    "pinlabels": ["12V", "GND", "CANH", "CANL"]
                }
            },
            "cables": {
                "W_PWR": {"gauge": "14 AWG", "wirecount": 2, "colors": ["RD", "BK"], "type": "Silicone Power"},
                "W_CAN": {"gauge": "22 AWG", "wirecount": 2, "colors": ["YE", "GN"], "shield": true, "type": "Shielded Twisted Pair"}
            },
            "connections": [
                {"from": "J_SRC:1", "cable": "W_PWR:1", "to": "J_DST:1"},
                {"from": "J_SRC:2", "cable": "W_PWR:2", "to": "J_DST:2"},
                {"from_refdes": "J_SRC", "from_pins": [3, 4], "cable_id": "W_CAN", "wires": [1, 2], "to_refdes": "J_DST", "to_pins": [3, 4]}
            ]
        }),
    );
    assert_eq!(set["connectors_total"], 2);
    assert_eq!(set["cables_total"], 2);
    assert_eq!(set["connections_total"], 4);

    let got = run(&mut s, "harness.netlist.get", json!({}));
    assert_eq!(got["metadata"]["pn"], "XG-NATIVE-001");
    assert_eq!(got["connections"].as_array().unwrap().len(), 4);

    // Place ports, route in 3D, run DRC, export From-To CSV + 1:1 Nailboard + Step-by-Step Guide!
    run(&mut s, "harness.port.create", json!({"refdes": "J_SRC", "anchor": [0, 0, 0], "exit_dir": [0, 0, 1], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_DST", "anchor": [0, 0, 180], "exit_dir": [0, 0, -1], "stub_length": "12 mm"}));
    let route = run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_NATIVE",
            "nodes": [
                {"id": "a", "kind": "port", "refdes": "J_SRC"},
                {"id": "b", "kind": "port", "refdes": "J_DST"}
            ],
            "segments": [
                {"id": "seg_main", "from": "a", "to": "b", "covering": {"kind": "pet_braid", "wall_mm": 0.6}}
            ]
        }),
    );
    assert_eq!(route["routed_wires"], 4);

    let drc = run(&mut s, "harness.check", json!({"harness": "H_NATIVE", "max_unsupported_span_mm": 200.0}));
    assert_eq!(drc["ok"], true, "{drc}");

    let csv_path = dir.join("H_NATIVE.csv");
    let nb_path = dir.join("H_NATIVE.pdf");
    let guide_path = dir.join("H_NATIVE.html");
    run(&mut s, "harness.bom", json!({"harness": "H_NATIVE", "path": csv_path.to_string_lossy()}));
    run(&mut s, "harness.nailboard.export", json!({"harness": "H_NATIVE", "path": nb_path.to_string_lossy()}));
    run(&mut s, "harness.guide.export", json!({"harness": "H_NATIVE", "path": guide_path.to_string_lossy()}));
    assert!(std::fs::read_to_string(&csv_path).unwrap().contains("W_CAN:2"));
    assert!(std::fs::read(&nb_path).unwrap().starts_with(b"%PDF-"));
    assert!(std::fs::read_to_string(&guide_path).unwrap().contains("Native Self-Contained Loom"));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn harness_auto_route_avoids_battery_inside_outer_shell_e2e() {
    let mut s = Session::default();

    // 1. Chassis floor plate [-140..140, -110..110, 0..8] + central battery block [-45..45, -50..50, 8..95]
    //    + solid outer keep-in envelope [-140..140, -110..110, 8..130].
    run(&mut s, "sketch.create", json!({"plane": "XY"}));
    run(&mut s, "sketch.rectangle.center", json!({"center": [0, 0], "corner": [140, 110]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"distance": 8, "operation": "new_body", "body_name": "Chassis_Floor"}));

    run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 8], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]}}));
    run(&mut s, "sketch.rectangle.center", json!({"center": [0, 0], "corner": [45, 50]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"distance": 87, "operation": "new_body", "body_name": "Battery_Block"}));

    run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 8], "x_dir": [1, 0, 0], "y_dir": [0, 1, 0]}}));
    run(&mut s, "sketch.rectangle.center", json!({"center": [0, 0], "corner": [140, 110]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"distance": 122, "operation": "new_body", "body_name": "Outer_Shell_Envelope"}));

    // 2. Ports on opposite sides of the central battery!
    run(&mut s, "harness.port.create", json!({"refdes": "J_LEFT", "anchor": [-110, 0, 26], "exit_dir": [1, 0, 0], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_RIGHT", "anchor": [110, 0, 26], "exit_dir": [-1, 0, 0], "stub_length": "12 mm"}));

    // Initial straight route crashes straight through Battery_Block!
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_AUTO",
            "nodes": [
                {"id": "L", "kind": "port", "refdes": "J_LEFT"},
                {"id": "R", "kind": "port", "refdes": "J_RIGHT"}
            ],
            "segments": [
                {"id": "s_main", "from": "L", "to": "R", "fallback_od": "8 mm", "min_bend_factor": 3.0}
            ]
        }),
    );

    // Localized B-Rep clearance check MUST catch the Battery_Block penetration!
    let bad_chk = run(&mut s, "harness.check", json!({"harness": "H_AUTO", "check_clearance": true, "clearance_mm": 2.0, "check_mates": false}));
    let hits = bad_chk["clearance_hits"].as_array().unwrap();
    assert!(
        hits.iter().any(|h| h["other_body"] == "Battery_Block" && h["overlap"] == true),
        "straight route must collide with Battery_Block: {bad_chk}"
    );

    // 3. Call `harness.route.auto` to detour around Battery_Block while staying strictly INSIDE Outer_Shell_Envelope!
    let auto = run(
        &mut s,
        "harness.route.auto",
        json!({
            "harness": "H_AUTO",
            "keep_inside": ["Outer_Shell_Envelope"],
            "avoid_bodies": ["Chassis_Floor", "Battery_Block"],
            "wall_bodies": ["Chassis_Floor", "Outer_Shell_Envelope"],
            "clearance_mm": 4.0,
            "grid_step_mm": 12.0,
            "apply": true
        }),
    );
    let segs = auto["routed_segments"].as_array().unwrap();
    assert_eq!(segs.len(), 1);
    assert!(!segs[0]["waypoints"].as_array().unwrap().is_empty(), "auto-router must insert detour waypoints: {auto}");

    // Verify 0 collisions against Battery_Block and Chassis_Floor!
    let clean_chk = run(&mut s, "harness.check", json!({"harness": "H_AUTO", "check_clearance": true, "clearance_mm": 2.0, "check_mates": false}));
    let battery_or_floor_hits: Vec<_> = clean_chk["clearance_hits"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|h| h["other_body"] == "Battery_Block" || h["other_body"] == "Chassis_Floor")
        .collect();
    assert!(battery_or_floor_hits.is_empty(), "auto-routed cable must completely clear Battery_Block and Chassis_Floor: {clean_chk}");
}

#[test]
fn harness_drc_catches_floating_overhanging_clips_molex_hard_turn_and_unplug_blocker() {
    let mut s = Session::default();
    // Real sheet-metal belly floor: X=0..220, Y=0..140, Z=0..4 (4 mm steel plate) + header standoffs.
    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 220, "width": 140, "height": 4, "operation": "new", "body_name": "BellyFloor"}));
    run(&mut s, "solid.box", json!({"corner": [32, 62, 4], "length": 16, "width": 16, "height": 10, "operation": "new", "body_name": "HeaderA"}));
    run(&mut s, "solid.box", json!({"corner": [190, 62, 4], "length": 12, "width": 16, "height": 14, "operation": "new", "body_name": "HeaderB"}));
    // Blocking wall placed right in front of J_BLOCKED's exit axis!
    run(&mut s, "solid.box", json!({"corner": [205, 50, 10], "length": 10, "width": 40, "height": 40, "operation": "new", "body_name": "BlockerWall"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "J_MOLEX_12P": {"type": "Molex Mini-Fit Jr 12P", "mpn": "39-01-2120", "pincount": 12, "plating": "tin"},
                "J_FAR_END":   {"type": "Molex Mini-Fit Jr 4P", "mpn": "39-01-2040", "pincount": 4, "plating": "tin"}
            },
            "cables": {
                "W_MAIN": {"gauge": "16 AWG", "colors": ["RD", "BK", "YE", "GN"]}
            },
            "connections": [
                {"from": "J_MOLEX_12P:1", "cable": "W_MAIN:1", "to": "J_FAR_END:1"},
                {"from": "J_MOLEX_12P:2", "cable": "W_MAIN:2", "to": "J_FAR_END:2"},
                {"from": "J_MOLEX_12P:3", "cable": "W_MAIN:3", "to": "J_FAR_END:3"},
                {"from": "J_MOLEX_12P:4", "cable": "W_MAIN:4", "to": "J_FAR_END:4"}
            ]
        }),
    );

    // 1. Intentional faults:
    //    - J_MOLEX_12P hits a 90° T-bone turn after only 6 mm
    //    - J_FAR_END has mating_clearance=25 mm blocked by BlockerWall at 15 mm
    //    - CL_FLOAT floats 48 mm in mid-air above BellyFloor
    //    - CL_OVERHANG sits flush at Z=12 but hangs right over the outer Y=139 edge of BellyFloor!
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "J_MOLEX_12P", "anchor": [40.0, 100.0, 14.0], "exit_dir": [0, 1, 0], "stub_length": "6 mm"}),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "J_FAR_END", "anchor": [190.0, 70.0, 24.0], "exit_dir": [1, 0, 0], "stub_length": "8 mm", "mating_clearance": "25 mm"}),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({"tag": "CL_FLOAT", "anchor": [110.0, 90.0, 52.0], "axis": [1, 0, 0], "max_bundle_od": "16 mm", "is_strain_relief": true}),
    );
    run(
        &mut s,
        "harness.clip.create",
        json!({"tag": "CL_OVERHANG", "anchor": [150.0, 142.0, 12.0], "axis": [1, 0, 0], "max_bundle_od": "16 mm", "is_strain_relief": true}),
    );
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_FAULTY",
            "nodes": [
                {"id": "P1", "kind": "port", "refdes": "J_MOLEX_12P"},
                {"id": "P2", "kind": "port", "refdes": "J_FAR_END"},
                {"id": "B_CRAMPED", "kind": "branch", "position": [40.0, 106.0, 14.0]}
            ],
            "segments": [
                {"id": "s_stub", "from": "P1", "to": "B_CRAMPED", "min_bend_factor": 4.0},
                {"id": "s_run", "from": "B_CRAMPED", "to": "P2", "clips": ["CL_FLOAT", "CL_OVERHANG"], "min_bend_factor": 4.0}
            ]
        }),
    );

    let bad_chk = run(&mut s, "harness.check", json!({"harness": "H_FAULTY", "check_clearance": false}));
    assert_eq!(bad_chk["ok"], false, "faulty harness must fail DRC: {bad_chk}");
    let port_v = bad_chk["port_exit_violations"].as_array().unwrap();
    assert!(
        port_v.iter().any(|v| v["refdes"] == "J_MOLEX_12P" && v["kind"] == "short_breakout_turn"),
        "must catch cramped 90° Molex turn: {bad_chk}"
    );
    assert!(
        port_v.iter().any(|v| v["refdes"] == "J_FAR_END" && v["kind"] == "unplug_blocked"),
        "must catch BlockerWall blocking unplug clearance: {bad_chk}"
    );
    let anchor_v = bad_chk["clip_anchor_violations"].as_array().unwrap();
    assert!(
        anchor_v.iter().any(|v| v["clip_tag"] == "CL_FLOAT" && v["kind"] == "floating"),
        "must catch floating clip CL_FLOAT: {bad_chk}"
    );
    assert!(
        anchor_v.iter().any(|v| v["clip_tag"] == "CL_OVERHANG" && v["kind"] == "edge_overhang"),
        "must catch edge-overhanging clip CL_OVERHANG: {bad_chk}"
    );

    // 2. Now fix EVERY issue: straight +X Molex exit from HeaderA's +X face (24 mm straight run), flip J_FAR_END away from wall,
    //    and bolt BOTH clips flush onto BellyFloor (Z=12, Y=70 — plenty of edge margin)!
    run(&mut s, "harness.port.edit", json!({"refdes": "J_MOLEX_12P", "anchor": [48.0, 70.0, 12.0], "body": "HeaderA", "exit_dir": [1, 0, 0], "stub_length": "14 mm"}));
    run(&mut s, "harness.port.edit", json!({"refdes": "J_FAR_END", "anchor": [190.0, 70.0, 14.0], "body": "HeaderB", "exit_dir": [-1, 0, 0], "stub_length": "10 mm", "mating_clearance": "25 mm"}));
    run(&mut s, "harness.clip.edit", json!({"tag": "CL_FLOAT", "anchor": [95.0, 70.0, 12.0], "axis": [1, 0, 0]}));
    run(&mut s, "harness.clip.edit", json!({"tag": "CL_OVERHANG", "anchor": [145.0, 70.0, 12.0], "axis": [1, 0, 0]}));
    run(&mut s, "harness.route.edit", json!({"harness": "H_FAULTY", "move_node": {"id": "B_CRAMPED", "position": [72.0, 70.0, 12.0]}}));

    let good_chk = run(&mut s, "harness.check", json!({"harness": "H_FAULTY", "check_clearance": true, "clearance_mm": 1.5}));
    assert_eq!(good_chk["ok"], true, "fixed flush-bolted harness must pass 100% cleanly: {good_chk}");
    let holes = good_chk["mounting_holes"].as_array().unwrap();
    assert_eq!(holes.len(), 2, "must export exact 2 M4 mounting holes on BellyFloor: {good_chk}");
    for h in holes {
        assert_eq!(h["frame_body"], "BellyFloor");
        assert_eq!(h["hole_diameter_mm"], 4.5);
        assert_eq!(h["edge_margin_ok"], true);
    }
}

#[test]
fn harness_breakout_collars_ring_lug_hardware_library_and_floating_breakout_drc() {
    let mut s = Session::default();

    // 1. Query built-in connector library (`harness.library.list`).
    let lib = run(&mut s, "harness.library.list", json!({}));
    let conns = lib["connectors"].as_array().unwrap();
    assert!(conns.len() >= 20, "expected >= 20 standard robotics connectors, got {}", conns.len());
    let filt = run(&mut s, "harness.library.list", json!({"filter": "ring_lug"}));
    assert_eq!(filt["connectors"].as_array().unwrap().len(), 4);

    // 2. Chassis floor plate: X=0..240, Y=0..160, Z=0..6 + physical stud pads & PCB header box.
    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 240, "width": 160, "height": 6, "operation": "new", "body_name": "ChassisFloor"}));
    run(&mut s, "solid.box", json!({"corner": [22, 32, 6], "length": 16, "width": 16, "height": 13.4, "operation": "new", "body_name": "StudPadA"}));
    run(&mut s, "solid.box", json!({"corner": [192, 32, 6], "length": 16, "width": 16, "height": 13.4, "operation": "new", "body_name": "StudPadB"}));
    run(&mut s, "solid.box", json!({"corner": [112, 112, 6], "length": 16, "width": 16, "height": 14.0, "operation": "new", "body_name": "PcbHeaderMF"}));

    // 3. Author netlist with illegal 16 AWG wire into Molex Micro-Fit 3.0 + valid 10 AWG ring-lug power run.
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "LUG_A": {"type": "Main Contactor M5 Ring Lug", "pincount": 1, "plating": "tin"},
                "LUG_B": {"type": "BF1 M5 Ring Lug", "pincount": 1, "plating": "tin"},
                "J_MF_BAD": {"type": "Molex Micro-Fit 3.0", "pincount": 2, "plating": "tin"}
            },
            "cables": {
                "W_PWR": {"gauge": "10 AWG", "colors": ["RD"]},
                "W_BAD_MF": {"gauge": "16 AWG", "colors": ["BK"]}
            },
            "connections": [
                {"from": "LUG_A:1", "cable": "W_PWR:1", "to": "LUG_B:1"},
                {"from": "J_MF_BAD:1", "cable": "W_BAD_MF:1", "to": "LUG_B:2"}
            ]
        }),
    );

    // 4. Create ports with `connector_id` + `pad_normal`:
    //    - LUG_A starts with illegal vertical exit (+Z) AND J_MF_BAD points straight DOWN into ChassisFloor!
    let p_lug_a = run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "LUG_A",
            "anchor": {"point": [30.0, 40.0, 20.0]},
            "connector_id": "ring_lug_m5",
            "pad_normal": [0, 0, 1],
            "exit_dir": [0, 0, 1]
        }),
    );
    assert_eq!(p_lug_a["connector_id"], "ring_lug_m5");
    assert_eq!(p_lug_a["stub_length_mm"], 12.0, "must auto-populate min_stub_mm from connector library");

    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "LUG_B",
            "anchor": {"point": [200.0, 40.0, 20.0]},
            "connector_id": "ring_lug_m4",
            "pad_normal": [0, 0, 1],
            "exit_dir": [-1, 0, 0]
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_MF_BAD",
            "anchor": {"face": [120.0, 120.0, 6.0], "body": "ChassisFloor"},
            "connector_id": "molex_microfit_3_0_rcpt",
            "pad_normal": [0, 0, 1],
            "exit_dir": [0, 0, -1]
        }),
    );

    // Route in `bundle` mode to verify tapered breakout collars + midair floating breakout DRC!
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_VERIFY",
            "wire_mode": "bundle",
            "nodes": [
                {"id": "a", "kind": "port", "refdes": "LUG_A"},
                {"id": "b", "kind": "port", "refdes": "LUG_B"},
                {"id": "m", "kind": "port", "refdes": "J_MF_BAD"},
                {"id": "br_float", "kind": "branch", "position": [115.0, 40.0, 70.0]}
            ],
            "segments": [
                {"id": "s_a", "from": "a", "to": "br_float", "min_bend_factor": 4.0},
                {"id": "s_b", "from": "br_float", "to": "b", "min_bend_factor": 4.0},
                {"id": "s_m", "from": "br_float", "to": "m", "min_bend_factor": 4.0}
            ]
        }),
    );

    // 5. Verify B-Rep hardware geometry:
    //    - ZERO Sphere faces on the breakout collar (`H_VERIFY:boot_br_float`)!
    //    - Real 3-part bolted RingLug hardware (`port_LUG_B`, `port_LUG_B_nut`, `port_LUG_B_sleeve`)!
    {
        let st = s.model.state();
        let boot = st.body("H_VERIFY:boot_br_float").expect("breakout collar body must exist");
        let n_faces = boot.body.face_count();
        assert!(n_faces >= 3, "tapered breakout collar should have >= 3 faces, got {n_faces}");
        for fi in 0..n_faces {
            let surf = solidcraft_kernel::face_surface(&boot.body, fi);
            assert!(!matches!(surf, Some(solidcraft_kernel::FaceSurface::Sphere { .. })), "breakout collar must NEVER be a sphere!");
        }
        assert!(st.body("H_VERIFY:port_LUG_B").is_some(), "RingLug metal tongue/barrel must exist");
        assert!(st.body("H_VERIFY:port_LUG_B_nut").is_some(), "RingLug concentric hex nut/washer must exist");
        assert!(st.body("H_VERIFY:port_LUG_B_sleeve").is_some(), "RingLug heat-shrink sleeve must exist");
    }

    // 6. DRC must catch ALL 4 fault classes simultaneously!
    let bad = run(&mut s, "harness.check", json!({"harness": "H_VERIFY", "check_clearance": false}));
    assert_eq!(bad["ok"], false, "faulty harness must fail DRC: {bad}");
    let pv = bad["port_exit_violations"].as_array().unwrap();
    assert!(pv.iter().any(|v| v["refdes"] == "LUG_A" && v["kind"] == "ring_lug_non_tangent_exit"), "must catch vertical RingLug: {bad}");
    assert!(pv.iter().any(|v| v["refdes"] == "J_MF_BAD" && v["kind"] == "crimp_awg_mismatch"), "must catch 16 AWG in Micro-Fit: {bad}");
    assert!(pv.iter().any(|v| v["refdes"] == "J_MF_BAD" && v["kind"] == "exit_into_owner_body"), "must catch exit pointing into floor: {bad}");
    let av = bad["clip_anchor_violations"].as_array().unwrap();
    assert!(av.iter().any(|v| v["clip_tag"] == "br_float" && v["kind"] == "floating_breakout"), "must catch midair floating breakout: {bad}");

    // 7. Fix every fault: horizontal LUG_A, legal 22 AWG wire on J_MF_BAD exiting +Z, drop breakout to Z=16 (10 mm above floor!).
    run(&mut s, "harness.port.edit", json!({"refdes": "LUG_A", "exit_dir": [1, 0, 0]}));
    run(&mut s, "harness.port.edit", json!({"refdes": "J_MF_BAD", "anchor": [120.0, 120.0, 20.0], "exit_dir": [0, 0, 1]}));
    run(&mut s, "harness.netlist.set", json!({"cables": {"W_BAD_MF": {"gauge": "22 AWG", "colors": ["BK"]}}}));
    run(&mut s, "harness.route.edit", json!({"harness": "H_VERIFY", "move_node": {"id": "br_float", "position": [125.0, 40.0, 18.0]}}));

    let clean = run(&mut s, "harness.check", json!({"harness": "H_VERIFY", "check_clearance": false}));
    assert_eq!(clean["ok"], true, "fixed harness must pass all Layer 1 + Layer 2a checks cleanly: {clean}");
}

#[test]
fn harness_individual_wires_braided_peelable_translucent_sheathing_and_wire_bend_drc() {
    let mut s = Session::default();

    // 5-cord multi-color harness between a 6-pin Micro-Fit 3.0 header and a 5-pin JST-EH connector
    // (proving exact 5 cords = 5 real swept B-Rep conductors + separate peelable/translucent sheathing!).
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "merge_mode": "replace",
            "connectors": {
                "J_A": {"type": "Molex Micro-Fit 3.0", "pincount": 6, "plating": "tin"},
                "J_B": {"type": "JST EH 5P", "pincount": 5, "plating": "tin"}
            },
            "cables": {
                "W_5CORD": {
                    "gauge": "22 AWG",
                    "insulation": "ptfe",
                    "wirecount": 5,
                    "colors": ["RD", "BK", "YE", "GN", "BU"],
                    "type": "5-Conductor Braided Signal Loom"
                }
            },
            "connections": [
                {"from": "J_A:1", "cable": "W_5CORD:1", "to": "J_B:1"},
                {"from": "J_A:2", "cable": "W_5CORD:2", "to": "J_B:2"},
                {"from": "J_A:3", "cable": "W_5CORD:3", "to": "J_B:3"},
                {"from": "J_A:4", "cable": "W_5CORD:4", "to": "J_B:4"},
                {"from": "J_A:5", "cable": "W_5CORD:5", "to": "J_B:5"}
            ]
        }),
    );

    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_A",
            "anchor": [0.0, 0.0, 20.0],
            "connector_id": "molex_microfit_3_0_rcpt",
            "pad_normal": [1, 0, 0],
            "exit_dir": [1, 0, 0],
            "stub_length": "10 mm"
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({
            "refdes": "J_B",
            "anchor": [180.0, 0.0, 20.0],
            "connector_id": "jst_eh",
            "pad_normal": [-1, 0, 0],
            "exit_dir": [-1, 0, 0],
            "stub_length": "10 mm"
        }),
    );

    // 1. Default `wire_mode: "individual"` with `lay_mode: "braided"` and `sheath_mode: "solid"`.
    let solid_route = run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_5CORD",
            "wire_mode": "individual",
            "sheath_mode": "solid",
            "nodes": [
                {"id": "a", "kind": "port", "refdes": "J_A"},
                {"id": "b", "kind": "port", "refdes": "J_B"}
            ],
            "segments": [{
                "id": "seg_braid",
                "from": "a",
                "to": "b",
                "lay_mode": "braided",
                "min_bend_factor": 5.0,
                "covering": {"kind": "pet_braid", "wall_mm": 0.6}
            }]
        }),
    );
    assert_eq!(solid_route["wire_mode"], "individual");
    assert_eq!(solid_route["sheath_mode"], "solid");
    assert_eq!(solid_route["swept_wires"], 5, "5 cords MUST sweep as 5 distinct B-Rep wires: {solid_route}");
    assert_eq!(solid_route["sheath_bodies"].as_array().unwrap().len(), 1, "must emit separate hollow sheath body");
    let solid_sheath_len = {
        let st = s.model.state();
        for idx in 1..=5 {
            assert!(st.body(&format!("H_5CORD:wire_W_5CORD_{idx}")).is_some(), "missing individual wire {idx}");
        }
        let sh = st.body("H_5CORD:sheath_seg_braid").expect("solid sheath body must exist");
        let bb = sh.body.exact_bounds().unwrap();
        bb.max.x - bb.min.x
    };

    let drc_ok = run(&mut s, "harness.check", json!({"harness": "H_5CORD", "check_clearance": false, "max_unsupported_span_mm": 200.0}));
    assert_eq!(drc_ok["ok"], true, "clean braided 5-cord harness must pass DRC: {drc_ok}");

    // 2. Toggle `sheath_mode: "translucent"` via `harness.route.edit` -> semi-transparent opacity ~0.28!
    let trans_route = run(&mut s, "harness.route.edit", json!({"harness": "H_5CORD", "sheath_mode": "translucent"}));
    assert_eq!(trans_route["sheath_mode"], "translucent");
    {
        let st = s.model.state();
        let sh = st.body("H_5CORD:sheath_seg_braid").expect("translucent sheath body must exist");
        let opacity = sh.body.paint().map(|p| p.opacity).unwrap_or(1.0);
        assert!(opacity < 0.4, "translucent sheath must carry semi-transparent opacity, got {opacity}");
    }

    // 3. Toggle `sheath_mode: "peeled"` with `sheath_peel_mm: 55` -> strictly shorter retracted sleeve + cuffs!
    let peeled_route = run(&mut s, "harness.route.edit", json!({"harness": "H_5CORD", "sheath_mode": "peeled", "sheath_peel_mm": 55}));
    assert_eq!(peeled_route["sheath_mode"], "peeled");
    {
        let st = s.model.state();
        let sh = st.body("H_5CORD:sheath_seg_braid").expect("peeled sheath body must exist");
        let bb = sh.body.exact_bounds().unwrap();
        let peeled_len = bb.max.x - bb.min.x;
        assert!(
            peeled_len < solid_sheath_len - 40.0,
            "peeled sheath ({peeled_len:.1} mm) must retract substantially vs solid ({solid_sheath_len:.1} mm)"
        );
        assert!(st.body("H_5CORD:sheath_cuff_seg_braid_a").is_some(), "peeled cut edge must have start cuff");
        assert!(st.body("H_5CORD:sheath_cuff_seg_braid_b").is_some(), "peeled cut edge must have end cuff");
    }

    // 4. Toggle `sheath_mode: "hidden"` -> sheath bodies removed cleanly while all 5 wires remain!
    let hidden_route = run(&mut s, "harness.route.edit", json!({"harness": "H_5CORD", "sheath_mode": "hidden"}));
    assert_eq!(hidden_route["sheath_mode"], "hidden");
    assert_eq!(hidden_route["swept_wires"], 5);
    assert!(hidden_route["sheath_bodies"].as_array().unwrap().is_empty());
    {
        let st = s.model.state();
        assert!(st.body("H_5CORD:sheath_seg_braid").is_none(), "hidden mode must omit sheath body");
        assert!(st.body("H_5CORD:wire_W_5CORD_1").is_some(), "bare wires must remain in hidden mode");
    }

    // 5. Kinked hairpin bend on individual wires -> per-wire bend DRC catches `wire:W_5CORD:*`!
    run(&mut s, "harness.port.edit", json!({"refdes": "J_B", "anchor": [8.0, 4.0, 20.0], "exit_dir": [1, 0, 0], "pad_normal": [1, 0, 0]}));
    let drc_kink = run(&mut s, "harness.check", json!({"harness": "H_5CORD", "check_clearance": false, "check_port_exit": false}));
    assert_eq!(drc_kink["ok"], false, "kinked individual wires must fail DRC: {drc_kink}");
    let bv = drc_kink["bend_violations"].as_array().unwrap();
    assert!(
        bv.iter().any(|v| v["segment_id"].as_str().is_some_and(|s| s.starts_with("wire:W_5CORD:"))),
        "per-wire bend DRC must report individual wire violation: {drc_kink}"
    );
}

#[test]
fn ring_lug_stud_size_governs_hex_nut_independent_of_wire_awg() {
    let mut s = Session::default();
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "BF1_80A": {"type": "Ring Lug 8 AWG", "pincount": 1, "plating": "tin"},
                "BF1_40A": {"type": "Ring Lug 10 AWG", "pincount": 1, "plating": "tin"},
                "J_END_8": {"type": "Ring Lug M5", "pincount": 1, "plating": "tin"},
                "J_END_10": {"type": "Ring Lug M5", "pincount": 1, "plating": "tin"}
            },
            "cables": {
                "W_8AWG":  {"gauge": "8 AWG",  "colors": ["RD"]},
                "W_10AWG": {"gauge": "10 AWG", "colors": ["RD"]}
            },
            "connections": [
                {"from": "BF1_80A:1", "cable": "W_8AWG:1",  "to": "J_END_8:1"},
                {"from": "BF1_40A:1", "cable": "W_10AWG:1", "to": "J_END_10:1"}
            ]
        }),
    );
    run(&mut s, "harness.port.create", json!({"refdes": "BF1_80A",  "connector_id": "ring_lug_m5", "anchor": [0.0,   0.0, 20.0], "exit_dir": [1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "BF1_40A",  "connector_id": "ring_lug_m5", "anchor": [0.0,  40.0, 20.0], "exit_dir": [1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_END_8",  "connector_id": "ring_lug_m5", "anchor": [120.0, 0.0, 20.0], "exit_dir": [-1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_END_10", "connector_id": "ring_lug_m5", "anchor": [120.0, 40.0, 20.0], "exit_dir": [-1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_LUGS",
            "nodes": [
                {"id": "p8a", "kind": "port", "refdes": "BF1_80A"},
                {"id": "p8b", "kind": "port", "refdes": "J_END_8"},
                {"id": "p10a", "kind": "port", "refdes": "BF1_40A"},
                {"id": "p10b", "kind": "port", "refdes": "J_END_10"}
            ],
            "segments": [
                {"id": "seg_8",  "from": "p8a",  "to": "p8b",  "min_bend_factor": 2.5},
                {"id": "seg_10", "from": "p10a", "to": "p10b", "min_bend_factor": 2.5}
            ]
        }),
    );

    let st = s.model.state();
    let bb8 = st.body("H_LUGS:port_BF1_80A_nut").expect("M5 nut on 8 AWG lug").body.exact_bounds().unwrap();
    let bb10 = st.body("H_LUGS:port_BF1_40A_nut").expect("M5 nut on 10 AWG lug").body.exact_bounds().unwrap();
    let w8 = bb8.max.x - bb8.min.x;
    let w10 = bb10.max.x - bb10.min.x;
    let h8 = bb8.max.z - bb8.min.z;
    let h10 = bb10.max.z - bb10.min.z;
    assert!((w8 - w10).abs() < 0.05 && (h8 - h10).abs() < 0.05, "identical M5 studs must produce identical nut sizes: 8AWG=({w8:.2}x{h8:.2}) vs 10AWG=({w10:.2}x{h10:.2})");
    assert!(w8 <= 10.5 && h8 <= 5.5, "M5 nut+washer must stay ISO M5 compact (<=10.5 mm OD x <=5.5 mm H), got {w8:.2}x{h8:.2}");
}

#[test]
fn harness_robotics_best_practice_drc_and_clips_suggest() {
    let mut s = Session::default();
    // Create a flat 260 x 140 x 3 mm steel floor deck at Z = 0..3 mm + stud/header pads.
    run(&mut s, "solid.box", json!({"corner": [0, -70, 0], "length": 260, "width": 140, "height": 3, "operation": "new", "body_name": "Steel_Deck"}));
    run(&mut s, "solid.box", json!({"corner": [12, -8, 3], "length": 16, "width": 16, "height": 8.4, "operation": "new", "body_name": "StudPad_JA"}));
    run(&mut s, "solid.box", json!({"corner": [232, -8, 3], "length": 16, "width": 16, "height": 8.4, "operation": "new", "body_name": "StudPad_JB"}));
    run(&mut s, "solid.box", json!({"corner": [12, 28, 3], "length": 12, "width": 14, "height": 7.0, "operation": "new", "body_name": "PcbCan_A"}));
    run(&mut s, "solid.box", json!({"corner": [236, 28, 3], "length": 12, "width": 14, "height": 7.0, "operation": "new", "body_name": "PcbCan_B"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "J_A": {"type": "Ring Lug M5", "pincount": 1, "plating": "tin"},
                "J_B": {"type": "Ring Lug M5", "pincount": 1, "plating": "tin"},
                "J_CAN_A": {"type": "JST-GH 4P", "pincount": 2, "plating": "tin"},
                "J_CAN_B": {"type": "JST-GH 4P", "pincount": 2, "plating": "tin"}
            },
            "cables": {
                "W_PWR": {"gauge": "8 AWG", "colors": ["RD"]},
                "W_CAN": {"gauge": "26 AWG", "colors": ["GN", "WH"], "insulation": "ptfe"}
            },
            "connections": [
                {"from": "J_A:1", "cable": "W_PWR:1", "to": "J_B:1"},
                {"from": "J_CAN_A:1", "cable": "W_CAN:1", "to": "J_CAN_B:1"},
                {"from": "J_CAN_A:2", "cable": "W_CAN:2", "to": "J_CAN_B:2"}
            ]
        }),
    );

    // 1. Arch `seg_pwr` high in midair (Z=48 mm) & run CAN 8 mm beside it!
    run(&mut s, "harness.port.create", json!({"refdes": "J_A", "connector_id": "ring_lug_m5", "anchor": [20, 0, 12], "exit_dir": [1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "8 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_B", "connector_id": "ring_lug_m5", "anchor": [240, 0, 12], "exit_dir": [-1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "8 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_CAN_A", "anchor": [20, 8, 12], "exit_dir": [1, 0, 0], "stub_length": "8 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_CAN_B", "anchor": [240, 8, 12], "exit_dir": [-1, 0, 0], "stub_length": "8 mm"}));

    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_ROBO",
            "nodes": [
                {"id": "pa", "kind": "port", "refdes": "J_A"},
                {"id": "pb", "kind": "port", "refdes": "J_B"},
                {"id": "ca", "kind": "port", "refdes": "J_CAN_A"},
                {"id": "cb", "kind": "port", "refdes": "J_CAN_B"}
            ],
            "segments": [
                {"id": "seg_pwr", "from": "pa", "to": "pb", "waypoints": [[90, 0, 48], [170, 0, 48]]},
                {"id": "seg_can", "from": "ca", "to": "cb", "waypoints": [[90, 8, 48], [170, 8, 48]]}
            ]
        }),
    );

    let bad = run(
        &mut s,
        "harness.check",
        json!({
            "harness": "H_ROBO",
            "check_clearance": false,
            "keepout_zones": [{"name": "PCB_TOP", "min": [100, -15, 25], "max": [160, 25, 65], "reason": "PCB service"}],
            "keep_inside_bounds": {"name": "FLOOR", "min": [0, -70, 0], "max": [260, 70, 40]}
        }),
    );
    assert_eq!(bad["ok"], false, "floating + keepout + EMI + heavy span must fail: {bad}");
    assert!(!bad["floating_wire_violations"].as_array().unwrap().is_empty(), "must catch floating midspan: {bad}");
    assert!(!bad["keepout_violations"].as_array().unwrap().is_empty(), "must catch PCB keepout & envelope: {bad}");
    assert!(!bad["emi_violations"].as_array().unwrap().is_empty(), "must catch parallel 8 AWG vs 26 AWG CAN EMI: {bad}");
    assert!(!bad["unsupported_span_violations"].as_array().unwrap().is_empty(), "must catch >120 mm heavy power span: {bad}");

    // 2. Lower wires flat onto the Steel_Deck floor, separate CAN to Y=+35 mm, and run `harness.clips.suggest` with apply=true!
    run(&mut s, "harness.port.edit", json!({"refdes": "J_CAN_A", "anchor": [20, 35, 10]}));
    run(&mut s, "harness.port.edit", json!({"refdes": "J_CAN_B", "anchor": [240, 35, 10]}));
    run(&mut s, "harness.route.edit", json!({"harness": "H_ROBO", "set_waypoints": {"segment": "seg_pwr", "waypoints": [[90, 0, 10], [170, 0, 10]]}}));
    run(&mut s, "harness.route.edit", json!({"harness": "H_ROBO", "set_waypoints": {"segment": "seg_can", "waypoints": [[90, 35, 10], [170, 35, 10]]}}));

    let sug = run(&mut s, "harness.clips.suggest", json!({"harness": "H_ROBO", "max_span_mm": 115.0, "apply": true}));
    assert!(!sug["suggestions"].as_array().unwrap().is_empty(), "must suggest backed clamps on Steel_Deck: {sug}");

    let good = run(
        &mut s,
        "harness.check",
        json!({
            "harness": "H_ROBO",
            "check_clearance": false,
            "keepout_zones": [{"name": "PCB_TOP", "min": [100, -15, 25], "max": [160, 25, 65]}],
            "keep_inside_bounds": {"name": "FLOOR", "min": [0, -70, 0], "max": [260, 70, 40]}
        }),
    );
    assert_eq!(good["ok"], true, "clamped floor-hugging separated harness must pass ALL checks: {good}");
}

#[test]
fn harness_drc_catches_floating_ring_lug_and_molex_ports_and_protects_exit_stubs() {
    let mut s = Session::default();
    // Contactor copper pad top at Z = 20.0 mm + thin M5 stud rising to Z = 28.0 mm.
    run(&mut s, "solid.box", json!({"corner": [0, -30, 0], "length": 160, "width": 60, "height": 4, "operation": "new", "body_name": "BasePlate"}));
    run(&mut s, "solid.box", json!({"corner": [12, -8, 4], "length": 16, "width": 16, "height": 16, "operation": "new", "body_name": "CopperPad"}));
    run(&mut s, "solid.box", json!({"corner": [18, -2, 20], "length": 4, "width": 4, "height": 8, "operation": "new", "body_name": "ThinStudShaft"}));
    run(&mut s, "solid.box", json!({"corner": [132, -8, 4], "length": 16, "width": 16, "height": 16, "operation": "new", "body_name": "PcbMolexHeader"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "LEV_A1": {"type": "Ring Lug M5 (Contactor)", "pincount": 1, "plating": "tin"},
                "J_MOLEX": {"type": "Molex Mini-Fit Jr 2P", "mpn": "39-01-2020", "pincount": 2, "plating": "tin"}
            },
            "cables": {"W_TEST": {"gauge": "16 AWG", "colors": ["RD"], "insulation": "ptfe"}},
            "connections": [{"from": "LEV_A1:1", "cable": "W_TEST:1", "to": "J_MOLEX:1"}]
        }),
    );

    // 1. Place LEV_A1 floating 2.2 mm up on ThinStudShaft (Z = 22.85 -> bottom at 22.2 vs CopperPad top 20.0)
    //    with a short 6 mm stub (smaller than the ~17 mm barrel+sleeve!) AND J_MOLEX floating 6 mm off PcbMolexHeader!
    run(&mut s, "harness.port.create", json!({"refdes": "LEV_A1", "connector_id": "ring_lug_m5", "anchor": [20, 0, 22.85], "exit_dir": [1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "6 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_MOLEX", "anchor": [126, 0, 16.0], "exit_dir": [-1, 0, 0], "stub_length": "6 mm"}));
    run(&mut s, "harness.clip.create", json!({"tag": "CL_MID", "anchor": {"face": [80, 0, 4], "body": "BasePlate"}, "axis": [1, 0, 0], "normal_offset": "14 mm", "is_strain_relief": true}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_SEAT",
            "nodes": [
                {"id": "p1", "kind": "port", "refdes": "LEV_A1"},
                {"id": "p2", "kind": "port", "refdes": "J_MOLEX"}
            ],
            "segments": [{"id": "s_main", "from": "p1", "to": "p2", "clips": ["CL_MID"], "min_bend_factor": 2.0}]
        }),
    );

    let bad = run(&mut s, "harness.check", json!({"harness": "H_SEAT", "check_clearance": false}));
    assert_eq!(bad["ok"], false, "floating ring lug & floating Molex must fail DRC: {bad}");
    let pv = bad["port_exit_violations"].as_array().unwrap();
    assert!(pv.iter().any(|v| v["refdes"] == "LEV_A1" && v["kind"] == "port_floating"), "must catch floating ring lug on stud shaft: {bad}");
    assert!(pv.iter().any(|v| v["refdes"] == "J_MOLEX" && v["kind"] == "port_floating"), "must catch floating Molex plug: {bad}");
    assert!(!pv.iter().any(|v| v["kind"] == "wire_exits_side_of_housing"), "auto exit-extent coupling must keep wire straight out of heat-shrink barrel: {bad}");

    // 2. Seat BOTH ports flush onto their physical faces (LEV_A1 at Z = 20.65 -> bottom flush on Z = 20.0; J_MOLEX at X = 132.0)!
    run(&mut s, "harness.port.edit", json!({"refdes": "LEV_A1", "anchor": [20, 0, 20.65]}));
    run(&mut s, "harness.port.edit", json!({"refdes": "J_MOLEX", "anchor": [132, 0, 16.0]}));
    let good = run(&mut s, "harness.check", json!({"harness": "H_SEAT", "check_clearance": false}));
    assert_eq!(good["ok"], true, "flush-seated ring lug + Molex must pass ALL DRC checks cleanly: {good}");
}

#[test]
fn harness_drc_catches_skewed_port_exit_not_face_normal() {
    let mut s = Session::default();
    // Base plate + vertical housing block (X=10..30, Y=-10..10, Z=4..24) + right-angle PCB board (X=120..160, Y=-15..15, Z=4..6).
    run(&mut s, "solid.box", json!({"corner": [0, -25, 0], "length": 170, "width": 50, "height": 4, "operation": "new", "body_name": "Floor"}));
    run(&mut s, "solid.box", json!({"corner": [10, -10, 4], "length": 20, "width": 20, "height": 20, "operation": "new", "body_name": "FuseHolder"}));
    run(&mut s, "solid.box", json!({"corner": [120, -15, 4], "length": 40, "width": 30, "height": 2, "operation": "new", "body_name": "PcbBoard"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "FUSE_OUT": {"type": "Inline Fuse Lead", "pincount": 1, "plating": "tin"},
                "J_PCB_RA": {"type": "Molex Mini-Fit Jr 2P Right-Angle", "pincount": 2, "plating": "tin"}
            },
            "cables": {"W_FUSE": {"gauge": "16 AWG", "colors": ["RD"], "insulation": "ptfe"}},
            "connections": [{"from": "FUSE_OUT:1", "cable": "W_FUSE:1", "to": "J_PCB_RA:1"}]
        }),
    );

    // 1. FUSE_OUT sits on the +X planar face (normal = [+1, 0, 0]) but exits skewed 39 deg diagonally!
    //    J_PCB_RA sits on the top horizontal face of PcbBoard (normal = [0, 0, +1]) exiting horizontally [-1, 0, 0] (90 deg right-angle header -> MUST NOT false-positive!).
    run(&mut s, "harness.port.create", json!({"refdes": "FUSE_OUT", "anchor": [30, 0, 14], "exit_dir": [0.78, 0.625, 0.0], "stub_length": "8 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_PCB_RA", "anchor": [124, 0, 6.0], "exit_dir": [-1, 0, 0], "stub_length": "8 mm"}));
    run(&mut s, "harness.clip.create", json!({"tag": "CL_F1", "anchor": {"face": [75, 0, 4], "body": "Floor"}, "axis": [1, 0, 0], "normal_offset": "10 mm"}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_NORMAL",
            "nodes": [
                {"id": "p1", "kind": "port", "refdes": "FUSE_OUT"},
                {"id": "p2", "kind": "port", "refdes": "J_PCB_RA"}
            ],
            "segments": [{"id": "s_fuse", "from": "p1", "to": "p2", "clips": ["CL_F1"], "min_bend_factor": 2.0}]
        }),
    );

    let bad = run(&mut s, "harness.check", json!({"harness": "H_NORMAL", "check_clearance": false}));
    assert_eq!(bad["ok"], false, "39-degree skewed planar wall exit must fail DRC: {bad}");
    let pv = bad["port_exit_violations"].as_array().unwrap();
    assert!(
        pv.iter().any(|v| v["refdes"] == "FUSE_OUT" && v["kind"] == "port_exit_not_face_normal"),
        "expected port_exit_not_face_normal on FUSE_OUT: {bad}"
    );
    assert!(
        !pv.iter().any(|v| v["refdes"] == "J_PCB_RA" && v["kind"] == "port_exit_not_face_normal"),
        "right-angle PCB header (~90 deg to board face) must NOT false-positive: {bad}"
    );

    // 2. Align FUSE_OUT exit_dir cleanly with its planar face normal [+1, 0, 0] -> must pass!
    run(&mut s, "harness.port.edit", json!({"refdes": "FUSE_OUT", "exit_dir": [1, 0, 0]}));
    let good = run(&mut s, "harness.check", json!({"harness": "H_NORMAL", "check_clearance": false}));
    assert_eq!(good["ok"], true, "face-normal aligned exit must pass DRC: {good}");
}

#[test]
fn harness_route_relax_auto_clocks_lug_and_heals_bend_violations() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -30, 0], "length": 180, "width": 60, "height": 4, "operation": "new", "body_name": "ChassisBase"}));
    run(&mut s, "solid.box", json!({"corner": [12, -8, 4], "length": 16, "width": 16, "height": 12, "operation": "new", "body_name": "StudPad1"}));
    run(&mut s, "solid.box", json!({"corner": [148, -8, 4], "length": 16, "width": 16, "height": 12, "operation": "new", "body_name": "StudPad2"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "LUG_1": {"type": "M5 Ring Lug", "pincount": 1, "plating": "tin"},
                "LUG_2": {"type": "M5 Ring Lug", "pincount": 1, "plating": "tin"}
            },
            "cables": {"W_HV": {"gauge": "10 AWG", "colors": ["RD"], "insulation": "silicone"}},
            "connections": [{"from": "LUG_1:1", "cable": "W_HV:1", "to": "LUG_2:1"}]
        }),
    );

    // Deliberately clock LUG_1 sideways (+Y) while destination is straight along +X, AND add a kinked waypoint right behind the exit!
    run(&mut s, "harness.port.create", json!({"refdes": "LUG_1", "connector_id": "ring_lug_m5", "anchor": [20, 0, 16.65], "exit_dir": [0, 1, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "LUG_2", "connector_id": "ring_lug_m5", "anchor": [156, 0, 16.65], "exit_dir": [-1, 0, 0], "pad_normal": [0, 0, 1], "stub_length": "12 mm"}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_RELAX",
            "nodes": [
                {"id": "p1", "kind": "port", "refdes": "LUG_1"},
                {"id": "b_mid", "kind": "branch", "position": [88, 2, 18]},
                {"id": "p2", "kind": "port", "refdes": "LUG_2"}
            ],
            "segments": [
                {"id": "s1", "from": "p1", "to": "b_mid", "waypoints": [[30, 8, 18], [52, -14, 18]], "min_bend_factor": 4.0},
                {"id": "s2", "from": "b_mid", "to": "p2", "min_bend_factor": 4.0}
            ]
        }),
    );

    // 1. Dry-run preview (`apply: false`) must report improvement without mutating the document.
    let dry = run(&mut s, "harness.route.relax", json!({"harness": "H_RELAX", "apply": false}));
    assert!(dry["bends_before"].as_u64().unwrap() > 0, "expected initial bend violations before relax: {dry}");
    assert_eq!(dry["applied"], false);
    assert_eq!(dry["bends_after"], 0, "relax solver should eliminate all bends in preview: {dry}");
    assert!(!dry["lugs_clocked"].as_array().unwrap().is_empty(), "expected LUG_1 to be auto-clocked: {dry}");

    // Confirm document was untouched by dry-run.
    let still_bad = run(&mut s, "harness.check", json!({"harness": "H_RELAX", "check_clearance": false, "check_unsupported_spans": false}));
    assert!(!still_bad["bend_violations"].as_array().unwrap().is_empty(), "dry-run must not mutate document");

    // 2. Apply relaxation (`apply: true`) -> bends drop to 0 and stay healed in `harness.check`!
    let applied = run(&mut s, "harness.route.relax", json!({"harness": "H_RELAX", "apply": true}));
    assert_eq!(applied["applied"], true);
    assert_eq!(applied["bends_after"], 0, "applied relax must achieve 0 segment bend violations: {applied}");
    let after_chk = run(&mut s, "harness.check", json!({"harness": "H_RELAX", "check_clearance": false, "check_unsupported_spans": false}));
    assert!(after_chk["bend_violations"].as_array().unwrap().is_empty(), "post-relax DRC must report 0 bend violations: {after_chk}");
}

#[test]
fn harness_library_load_registers_custom_connector_for_drc_and_ports() {
    let mut s = Session::default();
    let loaded = run(
        &mut s,
        "harness.library.load",
        json!({
            "connectors": [
                {
                    "id": "deutsch_dt06_4s_custom",
                    "family": "TE Deutsch DT06-4S Sealed Plug",
                    "gender": "plug",
                    "exit_mode": "fixed_axial",
                    "default_plating": "nickel",
                    "min_stub_mm": 14.0,
                    "mating_clearance_mm": 28.0,
                    "crimp_contacts": [
                        {"mpn": "0462-201-16141", "awg_min": 16, "awg_max": 20, "max_od_mm": 3.40, "plating": "nickel"}
                    ]
                }
            ]
        }),
    );
    assert_eq!(loaded["loaded"], 1, "expected 1 custom connector loaded: {loaded}");

    let listed = run(&mut s, "harness.library.list", json!({"filter": "deutsch_dt06_4s_custom"}));
    let conns = listed["connectors"].as_array().unwrap();
    assert_eq!(conns.len(), 1, "custom connector must appear in harness.library.list: {listed}");
    assert_eq!(conns[0]["source"], "custom");

    run(&mut s, "solid.box", json!({"corner": [0, -20, 0], "length": 140, "width": 40, "height": 4, "operation": "new", "body_name": "MountPlate"}));
    run(&mut s, "solid.box", json!({"corner": [8, -8, 4], "length": 12, "width": 16, "height": 16, "operation": "new", "body_name": "BulkheadA"}));
    run(&mut s, "solid.box", json!({"corner": [120, -8, 4], "length": 12, "width": 16, "height": 16, "operation": "new", "body_name": "BulkheadB"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "J_DT1": {"type": "Deutsch DT06-4S", "pincount": 4, "plating": "nickel"},
                "J_DT2": {"type": "Deutsch DT06-4S", "pincount": 4, "plating": "nickel"}
            },
            "cables": {"W_TOO_THIN": {"gauge": "26 AWG", "colors": ["WH"]}},
            "connections": [{"from": "J_DT1:1", "cable": "W_TOO_THIN:1", "to": "J_DT2:1"}]
        }),
    );
    run(&mut s, "harness.port.create", json!({"refdes": "J_DT1", "connector_id": "deutsch_dt06_4s_custom", "anchor": [20, 0, 12], "exit_dir": [1, 0, 0]}));
    run(&mut s, "harness.port.create", json!({"refdes": "J_DT2", "connector_id": "deutsch_dt06_4s_custom", "anchor": [120, 0, 12], "exit_dir": [-1, 0, 0]}));
    run(&mut s, "harness.route.create", json!({
        "name": "H_CUSTOM",
        "nodes": [{"id": "a", "kind": "port", "refdes": "J_DT1"}, {"id": "b", "kind": "port", "refdes": "J_DT2"}],
        "segments": [{"id": "s1", "from": "a", "to": "b"}]
    }));

    // 26 AWG must fail the custom connector's 16-20 AWG crimp window!
    let bad = run(&mut s, "harness.check", json!({"harness": "H_CUSTOM", "check_clearance": false, "check_unsupported_spans": false}));
    let pv = bad["port_exit_violations"].as_array().unwrap();
    assert!(
        pv.iter().any(|v| v["refdes"] == "J_DT1" && v["kind"] == "crimp_awg_mismatch"),
        "custom connector catalog must enforce 16-20 AWG limit in DRC: {bad}"
    );
}

#[test]
fn harness_multi_wire_ring_lug_builds_stacked_lug_and_passes_drc() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -25, 0], "length": 140, "width": 50, "height": 4, "operation": "new", "body_name": "Chassis"}));
    run(&mut s, "solid.box", json!({"corner": [12, -8, 4], "length": 16, "width": 16, "height": 14, "operation": "new", "body_name": "ContactorPad"}));
    run(&mut s, "solid.box", json!({"corner": [112, -8, 4], "length": 16, "width": 16, "height": 14, "operation": "new", "body_name": "DestPad"}));

    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "STUD_MAIN": {"type": "M5 Ring Lug", "pincount": 1, "plating": "tin"},
                "STUD_DEST": {"type": "M5 Ring Lug", "pincount": 1, "plating": "tin"}
            },
            "cables": {
                "W_MAIN_10": {"gauge": "10 AWG", "colors": ["RD"], "insulation": "silicone"},
                "W_SENSE_16": {"gauge": "16 AWG", "colors": ["YE"], "insulation": "ptfe"}
            },
            "connections": [
                {"from": "STUD_MAIN:1", "cable": "W_MAIN_10:1", "to": "STUD_DEST:1"},
                {"from": "STUD_MAIN:2", "cable": "W_SENSE_16:1", "to": "STUD_DEST:2"}
            ]
        }),
    );

    run(&mut s, "harness.port.create", json!({"refdes": "STUD_MAIN", "connector_id": "ring_lug_m5", "anchor": [20, 0, 18.65], "exit_dir": [1, 0, 0], "pad_normal": [0, 0, 1]}));
    run(&mut s, "harness.port.create", json!({"refdes": "STUD_DEST", "connector_id": "ring_lug_m5", "anchor": [120, 0, 18.65], "exit_dir": [-1, 0, 0], "pad_normal": [0, 0, 1]}));
    run(&mut s, "harness.clip.create", json!({"tag": "CL_MW", "anchor": {"face": [70, 0, 4], "body": "Chassis"}, "axis": [1, 0, 0], "normal_offset": "14 mm"}));
    let route = run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_STACK",
            "nodes": [
                {"id": "p1", "kind": "port", "refdes": "STUD_MAIN"},
                {"id": "p2", "kind": "port", "refdes": "STUD_DEST"}
            ],
            "segments": [{"id": "s1", "from": "p1", "to": "p2", "clips": ["CL_MW"], "min_bend_factor": 2.0}]
        }),
    );
    let bodies = route["bodies"].as_array().unwrap();
    assert!(bodies.iter().any(|b| b == "H_STACK:port_STUD_MAIN_sleeve"), "expected stacked lug heat-shrink sleeve: {route}");
    let chk = run(&mut s, "harness.check", json!({"harness": "H_STACK", "check_clearance": false}));
    assert_eq!(chk["ok"], true, "multi-wire stacked RingLug must pass ALL DRC checks: {chk}");
    assert!(chk["port_exit_violations"].as_array().unwrap().is_empty(), "stacked RingLug must not self-block wrench access: {chk}");
}

#[test]
fn drc_catches_foreign_sheath_clip_and_undersized_clip_standoff() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 180, "width": 120, "height": 5, "operation": "new", "body_name": "Wall"}));
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "J1": {"type": "Generic 1P", "pincount": 1, "plating": "tin"},
                "J2": {"type": "Generic 1P", "pincount": 1, "plating": "tin"},
                "J3": {"type": "Generic 1P", "pincount": 1, "plating": "tin"},
                "J4": {"type": "Generic 1P", "pincount": 1, "plating": "tin"}
            },
            "cables": {
                "W_TRUNK": {"gauge": "8 AWG", "colors": ["RD"], "insulation": "silicone"},
                "W_CROSS": {"gauge": "16 AWG", "colors": ["YE"], "insulation": "ptfe"}
            },
            "connections": [
                {"from": "J1:1", "cable": "W_TRUNK:1", "to": "J2:1"},
                {"from": "J3:1", "cable": "W_CROSS:1", "to": "J4:1"}
            ]
        }),
    );
    // Trunk runs along X at Z=15 with a thick PET braid; W_CROSS cuts straight across it at the same Z=15!
    run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": [20, 60, 15], "exit_dir": [1, 0, 0], "pad_normal": [1, 0, 0]}));
    run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": [160, 60, 15], "exit_dir": [-1, 0, 0], "pad_normal": [-1, 0, 0]}));
    run(&mut s, "harness.port.create", json!({"refdes": "J3", "anchor": [90, 20, 9.5], "exit_dir": [0, 1, 0], "pad_normal": [0, 1, 0]}));
    run(&mut s, "harness.port.create", json!({"refdes": "J4", "anchor": [90, 100, 9.5], "exit_dir": [0, -1, 0], "pad_normal": [0, -1, 0]}));
    // Undersized standoff clip: 8 AWG (6.0 mm OD) + 2x0.5 mm braid = 7.0 mm OD (r=3.5 mm), but normal_offset is only 2.2 mm!
    run(
        &mut s,
        "harness.clip.create",
        json!({"tag": "CL_LOW", "anchor": {"face": [60, 60, 5], "body": "Wall"}, "axis": [1, 0, 0], "normal_offset": "2.2 mm"}),
    );
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_CLIP",
            "wire_mode": "individual",
            "sheath_mode": "solid",
            "nodes": [
                {"id": "J1", "kind": "port", "refdes": "J1"},
                {"id": "J2", "kind": "port", "refdes": "J2"},
                {"id": "J3", "kind": "port", "refdes": "J3"},
                {"id": "J4", "kind": "port", "refdes": "J4"}
            ],
            "segments": [
                {"id": "SEG_TRUNK", "from": "J1", "to": "J2", "clips": ["CL_LOW"], "covering": {"kind": "braid", "wall_mm": 0.5}},
                {"id": "SEG_CROSS", "from": "J3", "to": "J4"}
            ]
        }),
    );
    let chk = run(
        &mut s,
        "harness.check",
        json!({"harness": "H_CLIP", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}),
    );
    assert_eq!(chk["ok"], false, "foreign sheath piercing and undersized standoff must fail DRC: {chk}");
    let ch = chk["clearance_hits"].as_array().unwrap();
    assert!(
        ch.iter().any(|h| h["harness_body"] == "H_CLIP:wire_W_CROSS_1" && h["other_body"] == "H_CLIP:sheath_SEG_TRUNK"),
        "expected foreign-sheath B-Rep overlap hit: {chk}"
    );
    let cav = chk["clip_anchor_violations"].as_array().unwrap();
    assert!(
        cav.iter().any(|v| v["clip_tag"] == "CL_LOW" && v["kind"] == "standoff_too_small"),
        "expected standoff_too_small clip anchor violation: {chk}"
    );
}

#[test]
fn wire_pierces_own_sheath_fails_p0_on_wall_pierce() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -30, 0], "length": 180, "width": 60, "height": 4, "operation": "new", "body_name": "Deck"}));
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "J1": {"type": "Generic 2P", "pincount": 2, "plating": "tin"},
                "J2": {"type": "Generic 2P", "pincount": 2, "plating": "tin"}
            },
            "cables": {
                "W_P": {"gauge": "16 AWG", "colors": ["RD", "BK"], "insulation": "ptfe"}
            },
            "connections": [
                {"from": "J1:1", "cable": "W_P:1", "to": "J2:1"},
                {"from": "J1:2", "cable": "W_P:2", "to": "J2:2"}
            ]
        }),
    );
    run(&mut s, "harness.port.create", json!({"refdes": "J1", "anchor": [15, 0, 16], "exit_dir": [1, 0, 0], "stub_length": "8 mm"}));
    run(&mut s, "harness.port.create", json!({"refdes": "J2", "anchor": [165, 0, 16], "exit_dir": [-1, 0, 0], "stub_length": "8 mm"}));
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_PIERCE",
            "wire_mode": "individual",
            "sheath_mode": "solid",
            "nodes": [
                {"id": "J1", "kind": "port", "refdes": "J1"},
                {"id": "J2", "kind": "port", "refdes": "J2"}
            ],
            "segments": [
                {"id": "s1", "from": "J1", "to": "J2", "covering": {"kind": "pet_braid", "wall_mm": 0.8}, "min_bend_factor": 2.0}
            ]
        }),
    );
    // Clean baseline: owned wires stay strictly inside the hollow bore (`0` own-sheath pierces).
    let clean = run(
        &mut s,
        "harness.check",
        json!({"harness": "H_PIERCE", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}),
    );
    assert_eq!(clean["all_pairs_brep_collisions"], 0, "baseline covered bundle must have 0 B-Rep hits: {clean}");

    // Displace owned wire `W_P:1` laterally by +3.0 mm so it physically slices through `:sheath_s1`'s hollow wall!
    run(&mut s, "solid.move", json!({"bodies": ["H_PIERCE:wire_W_P_1"], "translate": [0, 3.0, 0]}));
    let pierced = run(
        &mut s,
        "harness.check",
        json!({"harness": "H_PIERCE", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}),
    );
    assert_eq!(pierced["ok"], false, "wire piercing its own hollow sheath must FAIL P0: {pierced}");
    assert!(
        pierced["brep_collision_counts"]["wire_pierces_own_sheath"].as_u64().unwrap_or(0) >= 1,
        "expected wire_pierces_own_sheath P0 hit: {pierced}"
    );
}

#[test]
fn curved_covered_bmi_12p_passes_zero_own_sheath_pierce_and_zero_inflation() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [-40, -60, 0], "length": 240, "width": 160, "height": 4, "operation": "new", "body_name": "Deck"}));
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "BMI_12P": {"type": "Molex Mini-Fit BMI 12P Receptacle", "pincount": 12, "plating": "tin"},
                "J_DEST": {"type": "Molex Mini-Fit BMI 12P Receptacle", "pincount": 12, "plating": "tin"}
            },
            "cables": {
                "W_BMI": {"gauge": "20 AWG", "colors": ["RD","BK","OG","YE","GN","BU","VT","GY","WH","BN","PK","YE"], "insulation": "ptfe"}
            },
            "connections": (1..=12).map(|i| json!({"from": format!("BMI_12P:{i}"), "cable": format!("W_BMI:{i}"), "to": format!("J_DEST:{i}")})).collect::<Vec<_>>()
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "BMI_12P", "connector_id": "molex_minifit_bmi_rcpt", "anchor": [10, 0, 26], "exit_dir": [0, 1, 0], "stub_length": "3 mm"}),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "J_DEST", "connector_id": "molex_minifit_bmi_rcpt", "anchor": [140, 60, 26], "exit_dir": [-1, 0, 0], "stub_length": "3 mm"}),
    );
    run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_BMI",
            "wire_mode": "individual",
            "sheath_mode": "solid",
            "nodes": [
                {"id": "BMI_12P", "kind": "port", "refdes": "BMI_12P"},
                {"id": "J_DEST", "kind": "port", "refdes": "J_DEST"}
            ],
            "segments": [
                {
                    "id": "SEG_BMI_CURVE",
                    "from": "BMI_12P",
                    "to": "J_DEST",
                    "waypoints": [[25, 55, 26], [85, 62, 26]],
                    "covering": {"kind": "pet_braid", "wall_mm": 0.6},
                    "min_bend_factor": 2.0
                }
            ]
        }),
    );
    let chk = run(
        &mut s,
        "harness.check",
        json!({"harness": "H_BMI", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}),
    );
    assert!(
        chk["sheath_inflation_violations"].as_array().unwrap().is_empty(),
        "wide 2x6 BMI_12P curved sleeve must have 0 sheath_inflation_violations: {chk}"
    );
    assert_eq!(
        chk["brep_collision_counts"]["wire_pierces_own_sheath"].as_u64().unwrap_or(0),
        0,
        "wide 2x6 BMI_12P curved sleeve must have 0 wire_pierces_own_sheath hits: {chk}"
    );
    assert_eq!(chk["all_pairs_brep_collisions"], 0, "curved BMI_12P sleeve must have 0 all-pairs B-Rep hits: {chk}");
}

#[test]
fn bullet_4mm_phase_bank_renders_three_coaxial_barrels_never_jst_ph() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -30, 0], "length": 180, "width": 60, "height": 4, "operation": "new", "body_name": "Deck"}));
    run(
        &mut s,
        "harness.netlist.set",
        json!({
            "connectors": {
                "DV6_PHASE": {"type": "4mm Bullet Phase Bank (Motor B / Right)", "mpn": "DV6S-BULLET4-B", "pincount": 3, "plating": "gold"},
                "M365_END": {"type": "4mm Bullet Phase Bank (Hub)", "pincount": 3, "plating": "gold"}
            },
            "cables": {
                "W_PHASE": {"gauge": "14 AWG", "colors": ["YE", "BU", "GN"], "insulation": "silicone"}
            },
            "connections": [
                {"from": "DV6_PHASE:1", "cable": "W_PHASE:1", "to": "M365_END:3"},
                {"from": "DV6_PHASE:2", "cable": "W_PHASE:2", "to": "M365_END:2"},
                {"from": "DV6_PHASE:3", "cable": "W_PHASE:3", "to": "M365_END:1"}
            ]
        }),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "DV6_PHASE", "connector_id": "bullet_4mm", "anchor": [20, 0, 18], "exit_dir": [1, 0, 0], "stub_length": "6 mm"}),
    );
    run(
        &mut s,
        "harness.port.create",
        json!({"refdes": "M365_END", "connector_id": "bullet_4mm", "anchor": [160, 0, 18], "exit_dir": [-1, 0, 0], "stub_length": "6 mm"}),
    );
    let route = run(
        &mut s,
        "harness.route.create",
        json!({
            "name": "H_BULLET",
            "wire_mode": "individual",
            "nodes": [
                {"id": "DV6_PHASE", "kind": "port", "refdes": "DV6_PHASE"},
                {"id": "M365_END", "kind": "port", "refdes": "M365_END"}
            ],
            "segments": [{"id": "s_ph", "from": "DV6_PHASE", "to": "M365_END", "min_bend_factor": 2.0}]
        }),
    );
    let bodies: Vec<&str> = route["bodies"].as_array().unwrap().iter().filter_map(|v| v.as_str()).collect();
    for expected in [
        "H_BULLET:port_DV6_PHASE",
        "H_BULLET:port_DV6_PHASE_p2",
        "H_BULLET:port_DV6_PHASE_p3",
        "H_BULLET:port_DV6_PHASE_boot1",
        "H_BULLET:port_DV6_PHASE_boot2",
        "H_BULLET:port_DV6_PHASE_boot3",
    ] {
        assert!(bodies.contains(&expected), "expected real 4mm bullet body `{expected}` in {bodies:?}");
    }
    // Verify combined Y-span across all 3 barrels strictly encloses all 3 14 AWG pins (>= 16.5 mm; never 9.2 mm JST-PH!).
    let ws = s.world_state().unwrap();
    let (mut y_min, mut y_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for b in &ws.bodies {
        if b.name.starts_with("H_BULLET:port_DV6_PHASE") {
            let bb = b.body.exact_bounds().unwrap();
            y_min = y_min.min(bb.min.y);
            y_max = y_max.max(bb.max.y);
        }
    }
    let span_y = y_max - y_min;
    assert!(span_y >= 16.5, "4mm bullet 3-phase bank Y-span must be >= 16.5 mm (never 9.2 mm JST-PH!), got {span_y:.2} mm");

    let chk = run(
        &mut s,
        "harness.check",
        json!({"harness": "H_BULLET", "check_clearance": true, "clearance_mm": 0.0, "check_port_exit": false, "check_floating_wires": false}),
    );
    assert_eq!(chk["all_pairs_brep_collisions"], 0, "4mm bullet 3-phase bank must have 0 B-Rep collisions: {chk}");
}
