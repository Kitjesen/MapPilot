use std::path::Path;
use std::time::Instant;

use lingtu_mls_core::{
    GraphConfig, LtMlsGroundConfig, LtMlsMetricRegion, LtMlsPoint, LtMlsPose, PlannerState,
    SurfaceConfig,
};

fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

fn path_length(route: &[LtMlsPose]) -> f64 {
    route
        .windows(2)
        .map(|w| {
            let a = w[0].point;
            let b = w[1].point;
            (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z)
        })
        .sum()
}

fn run_map(
    label: &str,
    pcd_path: &Path,
    queries: &[(&str, [f64; 3], [f64; 3])],
    test_dynamic_block: Option<([f64; 3], [f64; 3], LtMlsMetricRegion)>,
) -> Vec<String> {
    if !pcd_path.exists() {
        eprintln!("[skip] {label}: {} not found", pcd_path.display());
        return Vec::new();
    }
    let res = 0.20;
    let surface_cfg = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 1.5,
    };
    let graph_cfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 3,
        wall_clearance_cells: 0,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 0.0,
        max_slope: 0.57735,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
    };

    let t0 = Instant::now();
    let state = PlannerState::from_pcd_path(pcd_path, res, surface_cfg, graph_cfg)
        .expect("direct PCD load + graph build");
    let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let art = state.artifact();
    let bounds = state.bounds().unwrap();
    println!(
        "\n=== {label} ({}) ===\n  direct PCD load+build: {build_ms:.1} ms | occupied={} observed={} inferred={} nodes={} edges={}\n  bounds: ({:.2},{:.2},{:.2})..({:.2},{:.2},{:.2})",
        pcd_path.display(),
        state.occupied().len(),
        art.surface.observed.len(),
        art.surface.inferred.len(),
        art.graph.nodes.len(),
        art.graph.edges.len(),
        bounds.min.x, bounds.min.y, bounds.min.z,
        bounds.max.x, bounds.max.y, bounds.max.z,
    );

    let gcfg = LtMlsGroundConfig {
        resolution: res,
        robot_radius: 0.155,
        body_height: 0.60,
        max_step: 0.45,
        max_slope: 0.57735,
        z_tolerance: 0.50,
        max_snap_cells: 3,
        max_iterations: 500_000,
        smooth: 1,
    };

    let mut entries = Vec::new();
    for &(name, s, g) in queries {
        let qt = Instant::now();
        let route = state
            .query_ground(
                pose(s[0], s[1], s[2]),
                pose(g[0], g[1], g[2]),
                gcfg,
                &[],
                || false,
            )
            .unwrap_or_else(|e| panic!("{name} failed: {e:?}"));
        let qms = qt.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  {name:32} len={:6.2} m  wps={:3}  query={:6.1} ms  z=[{:.2} -> {:.2}]",
            path_length(&route),
            route.len(),
            qms,
            route.first().unwrap().point.z,
            route.last().unwrap().point.z,
        );
        let pts: Vec<String> = route
            .iter()
            .map(|p| format!("[{:.4},{:.4},{:.4}]", p.point.x, p.point.y, p.point.z))
            .collect();
        entries.push(format!(
            "\"{name}\":{{\"query_ms\":{qms:.2},\"path\":[{}]}}",
            pts.join(",")
        ));
    }

    if let Some((s, g, region)) = test_dynamic_block {
        let qt = Instant::now();
        let detoured = state
            .query_ground(
                pose(s[0], s[1], s[2]),
                pose(g[0], g[1], g[2]),
                gcfg,
                &[region],
                || false,
            )
            .expect("dynamic blocked_region detour");
        let qms = qt.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  dynamic_no_go_detour             len={:6.2} m  wps={:3}  query={:6.1} ms  (zero rebuild)",
            path_length(&detoured),
            detoured.len(),
            qms,
        );
    }
    entries
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let data_dir = args.get(1).cloned().unwrap_or_else(|| {
        "/mnt/d/inovxio/brain/lingtu/build/official-global-planner-data/9a9cc431ea905a5878975cc6fbbce6c9618b31a4/octomap/pcd_files".to_string()
    });
    let dump_path = args.get(2).cloned();
    let dir = Path::new(&data_dir);
    let mut all = Vec::new();
    // Note: ground_z inputs subtract the legacy 0.35 m support_height from the official test coords.
    all.extend(run_map(
        "building2_9.pcd",
        &dir.join("building2_9.pcd"),
        &[
            ("building_cross_building_modeled", [9.3, 0.5, 0.0], [-6.1, -1.5, 0.0]),
            ("building_stairs_modeled", [7.9, -2.7, 0.0], [2.5, -0.3, 13.35]),
            ("building_landing_turn_go2_body", [9.3, 6.1, 0.80], [-9.9, 1.5, 0.20]),
        ],
        None,
    ));
    all.extend(run_map(
        "plaza3_10.pcd",
        &dir.join("plaza3_10.pcd"),
        &[("plaza_traverse_modeled", [-10.0, 0.0, 0.05], [10.0, 0.0, 0.05])],
        Some((
            [-10.0, 0.0, 0.05],
            [10.0, 0.0, 0.05],
            LtMlsMetricRegion {
                min: LtMlsPoint { x: -1.0, y: -3.0, z: -0.5 },
                max: LtMlsPoint { x: 1.0, y: 0.5, z: 2.0 },
            },
        )),
    ));
    if let Some(path) = dump_path {
        std::fs::write(&path, format!("{{{}}}", all.join(","))).expect("write dump json");
    }
}
