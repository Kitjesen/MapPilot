"""Tests for office_objectnav_benchmark geodesic L*, academic metrics, GOAT, FPR, and CLI."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from sim.evaluation import office_objectnav_benchmark as bench

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def office_geo() -> bench.OfficeGeodesicMap:
    return bench.OfficeGeodesicMap()


def test_geodesic_map_loads_525_colliders_and_server_ramp(office_geo: bench.OfficeGeodesicMap) -> None:
    assert office_geo.solid_collider_count == 525
    assert office_geo.resolution_m == pytest.approx(0.20)
    assert office_geo.robot_radius_m == pytest.approx(0.32)

    ds = office_geo.meta["default_start"]
    assert office_geo.is_navigable(float(ds[0]), float(ds[1]))
    for pid, info in office_geo.meta["pois"].items():
        xyz = info["xyz"]
        assert office_geo.is_navigable(float(xyz[0]), float(xyz[1])), f"POI {pid} should be navigable"

    # Perimeter walls and solid lobby kiosk must be blocked.
    assert not office_geo.is_navigable(0.11, 25.0)
    assert not office_geo.is_navigable(11.15, 4.30)

    # Raised server_room (+0.12m) is reachable via srv_ramp from server_approach.
    ix_srv, iy_srv = office_geo.world_to_grid(26.0, 44.2)
    assert float(office_geo.floor_z[iy_srv, ix_srv]) == pytest.approx(0.12, abs=0.01)

    srv_ext = [
        t for t in office_geo.targets_for_preset("office_fire_extinguisher")
        if t.zone == "server_room"
    ]
    assert srv_ext
    sol = office_geo.shortest_path_to_targets((26.0, 34.8), srv_ext, success_radius_m=1.5, include_path=True)
    assert sol.reachable is True
    assert sol.l_star_m is not None and sol.straight_line_m is not None
    assert sol.l_star_m >= sol.straight_line_m
    assert len(sol.path_xy) >= 10


def test_geodesic_l_star_respects_walls_and_vantage_los(tmp_path: Path) -> None:
    """Verify a solid dividing wall prevents through-wall vantage cheating and forces detour around doorway."""
    xml = """<mujoco>
      <worldbody>
        <geom name="ground_main" type="box" pos="5 5 -0.05" size="5 5 0.05" contype="1" conaffinity="1"/>
        <geom name="wall_mid_a" type="box" pos="5.0 3.0 1.4" size="0.10 3.0 1.4" contype="1" conaffinity="1"/>
        <geom name="wall_mid_b" type="box" pos="5.0 9.0 1.4" size="0.10 1.0 1.4" contype="1" conaffinity="1"/>
      </worldbody>
    </mujoco>"""
    xml_p = tmp_path / "mini_wall.xml"
    xml_p.write_text(xml, encoding="utf-8")

    # Target sits at (5.5, 2.0) just east of the dividing wall; start is at (4.4, 2.0) on the west side.
    # Straight distance is 1.1m (<1.5m), but the solid wall runs y=[0..6], with doorway only at y=[6..8]!
    meta = {
        "bounds_xy_m": [0.0, 0.0, 10.0, 10.0],
        "default_start": [4.4, 2.0, 0.48],
        "searchable_objects": [
            {"id": "box_east", "category": "backpack", "zone": "east", "xyz": [5.5, 2.0, 0.0], "support": "floor"},
        ],
    }
    meta_p = tmp_path / "mini_meta.json"
    meta_p.write_text(json.dumps(meta), encoding="utf-8")

    geo = bench.OfficeGeodesicMap(xml_p, meta_p, resolution_m=0.20, robot_radius_m=0.32)
    sol_15 = geo.shortest_path_to_preset((4.4, 2.0), "office_backpack", success_radius_m=1.5)
    sol_20 = geo.shortest_path_to_preset((4.4, 2.0), "office_backpack", success_radius_m=2.0)

    assert sol_15.reachable and sol_20.reachable
    assert sol_15.vantage_xy is not None
    # Vantage must be on the EAST side of the wall (x > 5.0), NOT through the wall on the west side.
    assert sol_15.vantage_xy[0] > 5.1
    # Robot must detour north through the y in [6, 8] doorway and back south (~8m), never ~1m through the wall!
    assert sol_15.l_star_m is not None and sol_15.straight_line_m is not None
    assert sol_15.l_star_m >= 7.5
    assert sol_15.l_star_m > 3.0 * sol_15.straight_line_m
    assert sol_20.l_star_m is not None and sol_20.l_star_m <= sol_15.l_star_m


def test_spl_and_soft_spl_formulas() -> None:
    assert bench.compute_spl(False, 10.0, 10.0) == 0.0
    assert bench.compute_spl(True, 10.0, 10.0) == pytest.approx(1.0)
    assert bench.compute_spl(True, 10.0, 20.0) == pytest.approx(0.5)
    assert bench.compute_spl(True, 10.0, 8.0) == pytest.approx(1.0)
    assert bench.compute_spl(True, 0.0, 0.0) == pytest.approx(1.0)

    assert bench.compute_soft_spl(0.0, 10.0, 10.0) == pytest.approx(1.0)
    assert bench.compute_soft_spl(2.5, 10.0, 20.0) == pytest.approx(0.75 * 0.5)
    assert bench.compute_soft_spl(12.0, 10.0, 10.0) == 0.0
    assert bench.compute_soft_spl(float("nan"), 10.0, 10.0) == 0.0


def test_absent_target_fpr_and_scoring(tmp_path: Path, office_geo: bench.OfficeGeodesicMap) -> None:
    def _make_run(name: str, *, found_verified: bool, phase: str) -> Path:
        rdir = tmp_path / name
        (rdir / "native" / "motion").mkdir(parents=True)
        (rdir / "navigation.json").write_text(
            json.dumps({"start": [14.5, 4.33, 0.48, 3.1416], "rgbd_visual_explore_instruction": "find the microwave"}),
            encoding="utf-8",
        )
        (rdir / "native" / "motion" / "motion.jsonl").write_text(
            "\n".join([
                json.dumps({"x": 14.5, "y": 4.33, "driving": True, "sim_time_s": 0.0}),
                json.dumps({"x": 12.0, "y": 15.5, "driving": True, "sim_time_s": 40.0}),
            ]) + "\n",
            encoding="utf-8",
        )
        (rdir / "summary.json").write_text(
            json.dumps({
                "contacts": {"contact_steps": 0},
                "exploration": {
                    "target_preset": "absent",
                    "instruction": "find the microwave",
                    "found_verified": found_verified,
                    "phase": phase,
                    "vlm_calls": 4,
                    "visual_search": {"fast_vision_calls": 15},
                    "depth_stats": {"glass_fraction": 0.18, "hole_fraction": 0.25},
                },
            }),
            encoding="utf-8",
        )
        return rdir

    tn_dir = _make_run("absent_tn", found_verified=False, phase="SEARCH_COVERAGE_EXHAUSTED")
    fp_dir = _make_run("absent_fp", found_verified=True, phase="COMPLETED")

    tn_rows = bench.score_run_dir(tn_dir, office_geo)
    fp_rows = bench.score_run_dir(fp_dir, office_geo)

    assert len(tn_rows) == 1 and tn_rows[0].is_absent and tn_rows[0].false_positive is False
    assert len(fp_rows) == 1 and fp_rows[0].is_absent and fp_rows[0].false_positive is True
    assert tn_rows[0].l_star_1_5m is None and tn_rows[0].sr_1_5m is None
    assert bench.compute_fpr(tn_rows) == pytest.approx(0.0)
    assert bench.compute_fpr([*tn_rows, *fp_rows]) == pytest.approx(0.5)


def test_goat_sequential_multigoal_aggregation(tmp_path: Path, office_geo: bench.OfficeGeodesicMap) -> None:
    rdir = tmp_path / "goat_chain"
    (rdir / "native" / "motion").mkdir(parents=True)
    (rdir / "navigation.json").write_text(
        json.dumps({"start": [17.5, 15.5, 0.48, 2.35]}),
        encoding="utf-8",
    )

    sol1 = office_geo.shortest_path_to_preset((17.5, 15.5), "office_traffic_cone", success_radius_m=1.5)
    assert sol1.reachable and sol1.vantage_xy is not None and sol1.l_star_m is not None
    sol2 = office_geo.shortest_path_to_preset(sol1.vantage_xy, "office_backpack", success_radius_m=1.5)
    assert sol2.reachable and sol2.vantage_xy is not None and sol2.l_star_m is not None
    sol3 = office_geo.shortest_path_to_preset(sol2.vantage_xy, "office_fire_extinguisher", success_radius_m=1.5)
    assert sol3.reachable and sol3.vantage_xy is not None and sol3.l_star_m is not None

    summary = {
        "contacts": {"contact_steps": 0},
        "exploration": {
            "depth_stats": {"glass_fraction": 0.21, "hole_fraction": 0.27},
            "vlm_calls": 6,
            "visual_search": {"fast_vision_calls": 18},
            "sequential_goals": [
                {
                    "instruction": "find the orange traffic cone",
                    "target_preset": "office_traffic_cone",
                    "start_xy": [17.5, 15.5],
                    "final_xy": list(sol1.vantage_xy),
                    "path_length_m": round(sol1.l_star_m * 2.0, 3),
                    "found_verified": True,
                    "memory_recall_used": False,
                    "final_distance_to_target_surface_m": 1.20,
                    "elapsed_s": 35.0,
                },
                {
                    "instruction": "find the backpack",
                    "target_preset": "office_backpack",
                    "final_xy": list(sol2.vantage_xy),
                    "path_length_m": round(sol2.l_star_m * 1.05, 3),
                    "found_verified": True,
                    "memory_recall_used": True,
                    "final_distance_to_target_surface_m": 1.15,
                    "elapsed_s": 14.0,
                },
                {
                    "instruction": "find the red fire extinguisher",
                    "target_preset": "office_fire_extinguisher",
                    "final_xy": list(sol3.vantage_xy),
                    "path_length_m": round(sol3.l_star_m * 1.05, 3),
                    "found_verified": True,
                    "memory_recall_used": True,
                    "final_distance_to_target_surface_m": 1.10,
                    "elapsed_s": 12.0,
                },
            ],
        },
    }
    (rdir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")

    rows = bench.score_run_dir(rdir, office_geo)
    assert len(rows) == 3
    assert all(r.sr_1_5m == 1.0 for r in rows)
    assert rows[0].spl_1_5m == pytest.approx(0.5, abs=0.02)
    assert rows[1].spl_1_5m == pytest.approx(1.0 / 1.05, abs=0.02)

    agg = bench.aggregate_evaluations(rows)
    goat = agg["goat"]
    assert goat is not None
    assert goat["cold_goals"] == 1
    assert goat["recalled_goals"] == 2
    assert goat["direct_memory_recall_hits"] == 2
    assert goat["memory_recalled_spl"] > goat["cold_spl"] + 0.40
    assert goat["path_reduction_pct"] > 40.0

    md = bench.format_markdown_report({
        "suite": "goat",
        "world": "office_floor_3000m2.xml",
        "solid_collider_count": 525,
        "grid_res_m": 0.20,
        "robot_radius_m": 0.32,
        "depth_noise": "orbbec_355",
        "aggregate": agg,
        "episodes": [r.to_dict() for r in rows],
    })
    assert "GOAT-Bench Sequential Multi-Goal Summary" in md
    assert "Path Reduction" in md


def test_curated_suites_are_navigable_and_reachable(office_geo: bench.OfficeGeodesicMap) -> None:
    for suite in ("quick", "standard", "goat", "absent"):
        specs = bench.build_suite_specs(suite)
        assert specs
        for spec in specs:
            sx, sy = spec.start_pose[0], spec.start_pose[1]
            assert office_geo.is_navigable(sx, sy), f"{spec.episode_id} start ({sx}, {sy}) is not navigable"
            cur_xy = (sx, sy)
            for inst, preset in zip(spec.instructions, spec.target_presets, strict=True):
                if preset == "absent":
                    continue
                sol15 = office_geo.shortest_path_to_preset(cur_xy, preset, instruction=inst, success_radius_m=1.5)
                sol20 = office_geo.shortest_path_to_preset(cur_xy, preset, instruction=inst, success_radius_m=2.0)
                assert sol15.reachable and sol15.l_star_m is not None and sol15.l_star_m > 0.0
                assert sol20.reachable and sol20.l_star_m is not None and sol20.l_star_m <= sol15.l_star_m + 1e-6
                if sol15.vantage_xy is not None:
                    cur_xy = sol15.vantage_xy


def test_score_existing_cli_on_real_office_artifacts(tmp_path: Path) -> None:
    artifacts_dir = REPO_ROOT / "artifacts"
    existing = sorted(p for p in artifacts_dir.glob("qa_explore_*") if (p / "summary.json").is_file())
    if not existing:
        pytest.skip("No completed qa_explore_* artifacts present in worktree")

    out_json = tmp_path / "retro.json"
    out_md = tmp_path / "retro.md"
    rc = bench.main([
        "--suite",
        "score-existing",
        "--artifacts-dir",
        str(artifacts_dir),
        "--out-json",
        str(out_json),
        "--out-md",
        str(out_md),
    ])
    assert rc == 0
    assert out_json.is_file() and out_md.is_file()

    payload = json.loads(out_json.read_text(encoding="utf-8"))
    assert payload["solid_collider_count"] == 525
    assert payload["aggregate"]["present_goals"] == len(existing)
    assert payload["aggregate"]["total_contact_steps"] == 0
    assert payload["aggregate"]["mean_l_star_1_5m"] > 1.0
    assert payload["aggregate"]["soft_spl_1_5m"] is not None

    md_text = out_md.read_text(encoding="utf-8")
    assert "SR@1.5m" in md_text and "SoftSPL" in md_text
    assert existing[0].name in md_text


# Verifies GOAT suite per-goal budgets and --per-goal-timeout-s CLI forwarding.
def test_goat_timeout_forwarding(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    goat_specs = {s.episode_id: s for s in bench.build_suite_specs("goat")}
    cone_bp = goat_specs["goat_cone_then_backpack"]
    chain3 = goat_specs["goat_reception_3goal_chain"]
    assert cone_bp.duration_s == pytest.approx(260.0)
    assert cone_bp.per_goal_timeout_s == pytest.approx(130.0)
    assert chain3.duration_s == pytest.approx(360.0)
    assert chain3.per_goal_timeout_s == pytest.approx(120.0)
    for spec in goat_specs.values():
        assert spec.per_goal_timeout_s is not None
        assert spec.per_goal_timeout_s * len(spec.instructions) <= spec.duration_s + 1e-6

    captured: list[list[str]] = []

    class _FakeProc:
        returncode = 0

    def _fake_run(cmd: list[str], **_kwargs: object) -> _FakeProc:
        captured.append(list(cmd))
        return _FakeProc()

    monkeypatch.setattr(bench.subprocess, "run", _fake_run)

    # Default per-goal timeout from GOAT spec.
    bench._run_live_episode(
        chain3,
        tmp_path / "ep_default",
        depth_noise="orbbec_355",
        vlm_backend="kimi",
        fast_vision=True,
        fast_vision_python="python",
        fast_vision_port=18765,
        use_saved_map=False,
        approach_distance_override=None,
    )
    assert "--per-goal-timeout-s" in captured[-1]
    idx = captured[-1].index("--per-goal-timeout-s")
    assert float(captured[-1][idx + 1]) == pytest.approx(120.0)

    # Explicit CLI override replaces spec default.
    bench._run_live_episode(
        chain3,
        tmp_path / "ep_override",
        depth_noise="orbbec_355",
        vlm_backend="kimi",
        fast_vision=True,
        fast_vision_python="python",
        fast_vision_port=18765,
        use_saved_map=False,
        approach_distance_override=None,
        per_goal_timeout_override=95.0,
    )
    idx_ov = captured[-1].index("--per-goal-timeout-s")
    assert float(captured[-1][idx_ov + 1]) == pytest.approx(95.0)

    # Single-goal episode does not emit --per-goal-timeout-s.
    single_spec = bench.build_suite_specs("quick")[0]
    bench._run_live_episode(
        single_spec,
        tmp_path / "ep_single",
        depth_noise="orbbec_355",
        vlm_backend="kimi",
        fast_vision=True,
        fast_vision_python="python",
        fast_vision_port=18765,
        use_saved_map=False,
        approach_distance_override=None,
    )
    assert "--per-goal-timeout-s" not in captured[-1]


# Verifies 3-goal GOAT scoring when G1 times out, G2 recalls, and G3 is unstarted.
def test_goat_truncated_chain_scoring(tmp_path: Path, office_geo: bench.OfficeGeodesicMap) -> None:
    rdir = tmp_path / "goat_3goal_trunc"
    (rdir / "native" / "motion").mkdir(parents=True)
    (rdir / "navigation.json").write_text(
        json.dumps({"start": [14.5, 4.33, 0.48, 3.1416]}),
        encoding="utf-8",
    )

    sol2 = office_geo.shortest_path_to_preset((12.0, 10.0), "office_traffic_cone", success_radius_m=1.5)
    assert sol2.reachable and sol2.vantage_xy is not None and sol2.l_star_m is not None

    summary = {
        "contacts": {"contact_steps": 5},
        "exploration": {
            "depth_stats": {"glass_fraction": 0.14, "hole_fraction": 0.22},
            "vlm_calls": 9,
            "visual_search": {"fast_vision_calls": 26},
            "goat_goals": [
                {
                    "index": 0,
                    "instruction": "find the backpack",
                    "target_preset": "office_backpack",
                    "start_xy": [14.5, 4.33],
                    "final_xy": [12.0, 10.0],
                    "path_length_m": 42.0,
                    "found_verified": False,
                    "phase": "GOAL_TIMEOUT",
                    "goal_timeout_triggered": True,
                    "memory_recall_used": False,
                    "memory_recollection_delta": 0,
                    "final_distance_to_target_surface_m": 4.5,
                    "min_distance_to_target_surface_m": 2.2,
                    "elapsed_s": 410.0,
                    "sim_elapsed_s": 120.0,
                    "vlm_calls": 6,
                    "fast_vision_calls": 19,
                },
                {
                    "index": 1,
                    "instruction": "find the orange traffic cone",
                    "target_preset": "office_traffic_cone",
                    "start_xy": [12.0, 10.0],
                    "final_xy": list(sol2.vantage_xy),
                    "path_length_m": round(sol2.l_star_m * 1.1, 3),
                    "found_verified": True,
                    "phase": "COMPLETED",
                    "goal_timeout_triggered": False,
                    "memory_recall_used": False,
                    "memory_recollection_delta": 1,
                    "final_distance_to_target_surface_m": 1.10,
                    "min_distance_to_target_surface_m": 1.05,
                    "elapsed_s": 105.0,
                    "sim_elapsed_s": 28.0,
                    "vlm_calls": 3,
                    "fast_vision_calls": 7,
                },
            ],
        },
    }
    (rdir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")

    spec = bench.build_suite_specs("goat")[1]
    rows = bench.score_run_dir(
        rdir,
        office_geo,
        episode_id=spec.episode_id,
        expected_instructions=spec.instructions,
        expected_target_presets=spec.target_presets,
    )
    assert len(rows) == 3

    # G1: timed out, sim_elapsed_s preferred over wall elapsed_s.
    assert rows[0].fast_vision_calls == 19
    assert rows[0].vlm_calls == 6
    assert rows[0].elapsed_s == pytest.approx(120.0)
    assert rows[0].sr_1_5m == 0.0
    assert rows[0].extra.get("goal_timeout_triggered") is True

    # G2: succeeded with memory recollection delta.
    assert rows[1].fast_vision_calls == 7
    assert rows[1].vlm_calls == 3
    assert rows[1].memory_recall_used is True
    assert rows[1].elapsed_s == pytest.approx(28.0)
    assert rows[1].sr_1_5m == 1.0

    # G3: unstarted trailing goal gets honest zero credit.
    assert rows[2].phase == "NOT_STARTED_BUDGET"
    assert rows[2].target_preset == "office_fire_extinguisher"
    assert rows[2].l_exec_m == 0.0
    assert rows[2].l_star_1_5m is not None and rows[2].l_star_1_5m > 0.0
    assert rows[2].sr_1_5m == 0.0
    assert rows[2].spl_1_5m == 0.0
    assert rows[2].soft_spl_1_5m == 0.0
    assert rows[2].oracle_sr_1_5m == 0.0
    assert rows[2].fast_vision_calls == 0

    agg = bench.aggregate_evaluations(rows)
    # Episode contacts must be deduplicated across the 3 legs (5, not 15).
    assert agg["total_contact_steps"] == 5
    assert agg["collision_free_rate"] == pytest.approx(0.0)

    goat = agg["goat"]
    assert goat is not None
    assert goat["cold_goals"] == 1
    assert goat["recalled_goals"] == 2
    assert goat["not_started_goals"] == 1
    assert goat["goal_timeouts"] == 1
    assert goat["direct_memory_recall_hits"] == 1
    assert goat["cold_sr"] == pytest.approx(0.0)
    assert goat["memory_recalled_sr"] == pytest.approx(0.5)
    # Cold goal failed, so path_reduction_pct must be None (never bogus +80%).
    assert goat["cold_path_ratio"] is None
    assert goat["recalled_path_ratio"] == pytest.approx(1.1, abs=0.05)
    assert goat["path_reduction_pct"] is None

    md = bench.format_markdown_report({
        "suite": "goat",
        "world": "office_floor_3000m2.xml",
        "solid_collider_count": 525,
        "grid_res_m": 0.20,
        "robot_radius_m": 0.32,
        "depth_noise": "orbbec_355",
        "aggregate": agg,
        "episodes": [r.to_dict() for r in rows],
    })
    assert "n/ax" not in md
    assert "Cold SR / SPL@1.5m" in md


# Verifies completion_robot_xy and completion_sim_time_s trim post-COMPLETED idle RL creep.
def test_completion_snapshot_trims_creep(tmp_path: Path, office_geo: bench.OfficeGeodesicMap) -> None:
    sol = office_geo.shortest_path_to_preset((36.0, 15.5), "office_fire_extinguisher", success_radius_m=1.5)
    assert sol.reachable and sol.vantage_xy is not None and sol.l_star_m is not None
    vx, vy = sol.vantage_xy

    # Drift 1.5m away after t=20.0s completion; robot_final_xy reflects the drifted idle pose.
    drifted_xy = (vx - 1.5, vy)
    rdir = tmp_path / "quick_ext_creep"
    (rdir / "native" / "motion").mkdir(parents=True)
    (rdir / "navigation.json").write_text(
        json.dumps({"start": [36.0, 15.5, 0.48, 0.0], "rgbd_visual_explore_instruction": "find the red fire extinguisher"}),
        encoding="utf-8",
    )
    motion_lines = [
        json.dumps({"x": 36.0, "y": 15.5, "driving": True, "sim_time_s": 0.0}),
        json.dumps({"x": vx, "y": vy, "driving": True, "sim_time_s": 20.0}),
        # Post-COMPLETED idle standing creep over 160s must be sliced out.
        json.dumps({"x": vx - 0.8, "y": vy, "driving": True, "sim_time_s": 90.0}),
        json.dumps({"x": drifted_xy[0], "y": drifted_xy[1], "driving": True, "sim_time_s": 180.0}),
    ]
    (rdir / "native" / "motion" / "motion.jsonl").write_text("\n".join(motion_lines) + "\n", encoding="utf-8")
    (rdir / "summary.json").write_text(
        json.dumps({
            "contacts": {"contact_steps": 0},
            "exploration": {
                "target_preset": "office_fire_extinguisher",
                "instruction": "find the red fire extinguisher",
                "found_verified": True,
                "phase": "COMPLETED",
                "robot_final_xy": [round(drifted_xy[0], 3), round(drifted_xy[1], 3)],
                "completion_robot_xy": [round(vx, 3), round(vy, 3)],
                "completion_sim_time_s": 20.0,
                "vlm_calls": 2,
                "visual_search": {"fast_vision_calls": 4},
            },
        }),
        encoding="utf-8",
    )

    rows = bench.score_run_dir(rdir, office_geo)
    assert len(rows) == 1
    ev = rows[0]
    assert ev.final_xy == (round(vx, 3), round(vy, 3))
    assert ev.elapsed_s == pytest.approx(20.0)
    assert ev.sr_1_5m == 1.0
    assert ev.final_surface_dist_m is not None and ev.final_surface_dist_m <= 1.5
    # L_exec excludes the 1.5m post-completion creep segment (distance is only start -> vantage).
    expected_leg = ((vx - 36.0) ** 2 + (vy - 15.5) ** 2) ** 0.5
    assert ev.l_exec_m == pytest.approx(expected_leg, abs=0.05)
    assert ev.spl_1_5m is not None and ev.spl_1_5m > 0.85


