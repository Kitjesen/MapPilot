"""Contract round-trip and validation tests for sim.tools.vln_sim.contracts."""

from __future__ import annotations

import pytest
from sim.tools.vln_sim.contracts import (
    ActorTrajectory,
    BaseWorldSpec,
    CameraModelSpec,
    CrowdSchedule,
    EmbodimentSpec,
    GaitBin,
    GaitJitterBank,
    IspDegradationSpec,
    MutatedWorldBundle,
    MutationRecipe,
    PlannerOptions,
    PlanQuery,
    PlanTrajectory,
    PointingLabel,
    RenderEpisodeJob,
    RVQManifest,
    SemanticObject,
    VLNEpisodeRecord,
    VLNFrameSample,
    read_json,
    resolve_thunder_embodiment,
    write_json,
)


def test_world_and_mutation_roundtrip(tmp_path):
    base = BaseWorldSpec(
        world_id="office_floor_3000m2",
        mjcf_path=r"sim\packages\worlds\office_floor_3000m2\physics\office_floor_3000m2.xml",
        kind="indoor",
    )
    assert "/" in base.to_dict()["mjcf_path"] and "\\" not in base.to_dict()["mjcf_path"]
    assert BaseWorldSpec.from_dict(base.to_dict()) == base

    recipe = MutationRecipe(seed=42, obstacle_count=15, glass_ratio=0.3, crowd_count=6)
    obj = SemanticObject(
        id="parcel_01",
        semantic_class="parcel_box",
        label_zh="快递纸箱",
        position_m=(1.5, -2.0, 0.25),
        size_m=(0.4, 0.3, 0.5),
    )
    bundle = MutatedWorldBundle(
        world_id="office_floor_3000m2",
        seed=42,
        mjcf_path="out/mutated.xml",
        semantic_entities_path="out/semantic.json",
        pcd_path="out/map.pcd",
        recipe=recipe,
        objects=(obj,),
        blocked_centers_xy=((4.0, 2.0),),
    )
    out_file = write_json(tmp_path / "bundle.json", bundle.to_dict())
    loaded = MutatedWorldBundle.from_dict(read_json(out_file))
    assert loaded == bundle


def test_planner_crowd_gait_render_roundtrip():
    opts = PlannerOptions(robot_radius=0.32, max_slope=0.40)
    assert PlannerOptions.from_dict(opts.to_dict()) == opts

    query = PlanQuery("q0", (0.0, 0.0, 0.4), (5.0, 2.0, 0.4), start_yaw=0.1)
    assert PlanQuery.from_dict(query.to_dict()) == query

    traj = PlanTrajectory(
        query_id="q0",
        ok=True,
        reached_goal=True,
        waypoints_xyz=((0.0, 0.0, 0.4), (2.5, 1.0, 0.4), (5.0, 2.0, 0.4)),
        yaws_rad=(0.38, 0.38, 0.38),
        elapsed_ms=12.4,
        goal_error_m=0.05,
        verified=True,
    )
    assert PlanTrajectory.from_dict(traj.to_dict()) == traj

    schedule = CrowdSchedule(
        seed=7,
        dt_s=0.1,
        num_steps=2,
        actors=(ActorTrajectory("ped_0", "ped_0_root", 0.1, ((0.0, 0.0, 0.0, 0.0), (0.1, 0.0, 0.0, 0.0))),),
    )
    assert CrowdSchedule.from_dict(schedule.to_dict()) == schedule

    bank = GaitJitterBank(
        robot_id="thunder_v4",
        dt_s=0.02,
        bins=(GaitBin("walk", 0.6, 0.0, 0.02, ((0.0, 0.0, 0.01, 0.02, -0.01, 0.0),)),),
    )
    assert GaitJitterBank.from_dict(bank.to_dict()) == bank

    job = RenderEpisodeJob(
        episode_id="ep_001",
        camera_poses_6dof=((0.0, 0.0, 0.5, 0.0, -0.1, 0.0),),
        wz_radps=(0.2,),
        camera=CameraModelSpec(model="panorama", width=512, height=256, hfov_deg=360.0),
        isp=IspDegradationSpec(seed=3, jpeg_quality=80),
    )
    assert RenderEpisodeJob.from_dict(job.to_dict()) == job


def test_episode_and_rvq_manifest_roundtrip():
    embod = resolve_thunder_embodiment()
    frame = VLNFrameSample(
        frame_idx=0,
        timestamp_s=0.0,
        rgb_relpath="frames/0000.jpg",
        depth_relpath="depth/0000.png",
        pose_6dof=(1.0, 2.0, 0.45, 0.0, -0.1, 0.5),
        pointing=PointingLabel(apos_xy=(500, 620), opos_xy=(480, 400), opos_visible=True),
        se2_waypoints=tuple((0.1 * (i + 1), 0.0, 0.0) for i in range(10)),
        z_deltas_m=tuple(0.0 for _ in range(10)),
    )
    ep = VLNEpisodeRecord(
        episode_id="ep_office_0001",
        world_id="office_floor_3000m2",
        seed=42,
        task_type="detour",
        instruction="Walk down the corridor and stop by the parcel box.",
        instruction_zh="沿走廊向前走，绕过障碍后停在快递纸箱旁。",
        target_object_id="parcel_01",
        embodiment=embod,
        camera=CameraModelSpec(),
        frames=(frame,),
        detour_applied=True,
    )
    assert VLNEpisodeRecord.from_dict(ep.to_dict()) == ep

    man = RVQManifest(stop_codes=(69, 178, 56))
    raw = man.to_dict()
    assert raw["feature_dim"] == 30
    assert raw["stop"] == {"l0": 69, "codes": [69, 178, 56]}
    assert RVQManifest.from_dict(raw) == man


def test_contract_validation_rejects_bad_inputs():
    with pytest.raises(ValueError):
        BaseWorldSpec(world_id="", mjcf_path="a.xml")
    with pytest.raises(ValueError):
        MutationRecipe(glass_ratio=1.5)
    with pytest.raises(ValueError):
        PointingLabel(apos_xy=(1000, 10))
    with pytest.raises(ValueError):
        PointingLabel(apos_state="fly")
    with pytest.raises(ValueError):
        EmbodimentSpec(radius_m=-0.1)
    with pytest.raises(ValueError):
        RenderEpisodeJob("ep", ((0.0,) * 6,), ())
