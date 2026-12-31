//! Pure-Rust DUFOMap saved-map dynamic-point cleaner (`prune`).
//! Direct Rust replacement for `src/maps/prune/cpp/prune.cpp` with zero C++ dependencies.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_map_core_rs::dufo::{clean_static_map, CleanStaticOptions};

const HELP_TEXT: &str = "\
Usage: prune --map-dir MAP_DIR [options]

DUFOMap saved-map cleanup using calibrated scan origins and recorded poses.

Options:
  --map-dir PATH              Saved map directory
  --out-clean PATH            Output cleaned PCD (default map.clean.pcd)
  --out-removed PATH          Output removed candidate PCD (default map.removed.pcd)
  --voxel-size M              DUFOMap resolution in meters (default 0.05)
  --max-range M               Max raycast range in meters (-1 disables cap, default -1)
  --keyframe-step M           Skip redundant scans closer than M meters (default 0, keep all)
  --sensor-origin X Y Z       LiDAR origin in scan coordinates; otherwise read scan_origin.txt
  --keep-under-floor          Keep below-floor returns that pass through an observed floor slab
  --keep-pose-corridor        Keep points inside the robot's swept pose corridor
  --remove-vertical-glass     Remove mirror-symmetric ghosts behind reflective vertical glass planes
  --keep-vertical-glass       Keep points behind reflective vertical glass planes (default)
  --dry-run                   Analyze and print JSON; write no files
  --apply                     Preserve map.before_clean.pcd (or the existing legacy backup), then replace map.pcd
  --overwrite                 Replace existing output files
  --help                      Show this message";

#[derive(Debug)]
enum ParseOutcome {
    Help,
    Run(CleanStaticOptions),
}

fn parse_args<I, S>(args: I) -> Result<ParseOutcome, String>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let items: Vec<String> = args.into_iter().map(|s| s.as_ref().to_owned()).collect();
    let mut opts = CleanStaticOptions {
        map_dir: PathBuf::new(),
        output_clean_pcd: None,
        output_removed_pcd: None,
        sensor_origin: None,
        voxel_size_m: 0.05,
        max_range_m: -1.0,
        keyframe_step_m: 0.0,
        overwrite: false,
        apply_to_map: false,
        dry_run: false,
        num_threads: 0,
        remove_under_floor: true,
        remove_pose_corridor: true,
        remove_vertical_glass: false,
        fill_vertical_glass_barrier: false,
        external_glass_planes: Vec::new(),
        collect_kept_xyz: false,
        skip_clean_pcd_write: false,
        skip_removed_and_backup_write: false,
    };

    let mut i = 0usize;
    while i < items.len() {
        let arg = items[i].as_str();
        match arg {
            "--help" | "-h" => return Ok(ParseOutcome::Help),
            "--map-dir" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.map_dir = PathBuf::from(val);
            }
            "--out-clean" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.output_clean_pcd = (!val.is_empty()).then(|| PathBuf::from(val));
            }
            "--out-removed" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.output_removed_pcd = (!val.is_empty()).then(|| PathBuf::from(val));
            }
            "--voxel-size" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.voxel_size_m = val
                    .parse::<f64>()
                    .map_err(|_| "--voxel-size requires a numeric value".to_owned())?;
            }
            "--max-range" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.max_range_m = val
                    .parse::<f64>()
                    .map_err(|_| "--max-range requires a numeric value".to_owned())?;
            }
            "--keyframe-step" => {
                let val = next_val(&items, &mut i, arg)?;
                opts.keyframe_step_m = val
                    .parse::<f64>()
                    .map_err(|_| "--keyframe-step requires a numeric value".to_owned())?;
            }
            "--sensor-origin" => {
                if i + 3 >= items.len() {
                    return Err(format!("unknown or incomplete argument: {arg}"));
                }
                let x = items[i + 1]
                    .parse::<f32>()
                    .map_err(|_| "--sensor-origin requires three numeric coordinates".to_owned())?;
                let y = items[i + 2]
                    .parse::<f32>()
                    .map_err(|_| "--sensor-origin requires three numeric coordinates".to_owned())?;
                let z = items[i + 3]
                    .parse::<f32>()
                    .map_err(|_| "--sensor-origin requires three numeric coordinates".to_owned())?;
                i += 3;
                opts.sensor_origin = Some([x, y, z]);
            }
            "--apply" => opts.apply_to_map = true,
            "--dry-run" => opts.dry_run = true,
            "--overwrite" => opts.overwrite = true,
            "--keep-under-floor" => opts.remove_under_floor = false,
            "--keep-pose-corridor" => opts.remove_pose_corridor = false,
            "--remove-vertical-glass" => opts.remove_vertical_glass = true,
            "--keep-vertical-glass" => opts.remove_vertical_glass = false,
            other => return Err(format!("unknown or incomplete argument: {other}")),
        }
        i += 1;
    }

    Ok(ParseOutcome::Run(opts))
}

fn next_val<'a>(items: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    if *i + 1 >= items.len() {
        return Err(format!("unknown or incomplete argument: {flag}"));
    }
    *i += 1;
    Ok(items[*i].as_str())
}

fn execute_args<I, S>(args: I) -> (u8, String, String)
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    match parse_args(args) {
        Ok(ParseOutcome::Help) => (0, format!("{HELP_TEXT}\n"), String::new()),
        Ok(ParseOutcome::Run(opts)) => {
            let result = clean_static_map(&opts);
            let code = if result.stats.success != 0 { 0 } else { 1 };
            (code, result.to_json(), String::new())
        }
        Err(msg) => {
            let stdout = if msg.starts_with("unknown or incomplete") {
                format!("{HELP_TEXT}\n")
            } else {
                String::new()
            };
            (2, stdout, format!("{msg}\n"))
        }
    }
}

fn main() -> ExitCode {
    let (code, stdout, stderr) = execute_args(env::args().skip(1));
    if !stderr.is_empty() {
        eprint!("{stderr}");
    }
    if !stdout.is_empty() {
        print!("{stdout}");
    }
    ExitCode::from(code)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs::{self, File, OpenOptions};
    use std::io::Write;
    use std::path::Path;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::{SystemTime, UNIX_EPOCH};

    use lingtu_map_core_rs::dufo::{
        partition_pcd, read_pcd_xyzi, write_cleaned_map, write_pcd_xyzi, LtMapDufoPointXyzi,
        LtMapDufoPose, PoseTransform, SaveMapOptions,
    };

    static FIXTURE_SEQ: AtomicU64 = AtomicU64::new(1);

    struct Fixture {
        root: PathBuf,
    }

    fn pt(x: f32, y: f32, z: f32) -> LtMapDufoPointXyzi {
        LtMapDufoPointXyzi {
            x,
            y,
            z,
            intensity: 1.0,
        }
    }

    impl Fixture {
        fn new(tag: &str) -> Self {
            let seq = FIXTURE_SEQ.fetch_add(1, Ordering::Relaxed);
            let nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos();
            let root = std::env::temp_dir().join(format!(
                "lingtu_prune_cli_test_{tag}_{}_{seq}_{nanos}",
                std::process::id()
            ));
            fs::create_dir_all(root.join("patches")).expect("create patches dir");

            let ghost = pt(2.025, 0.025, 0.025);
            let wall = pt(4.0, 0.0, 0.0);
            let unseen = pt(10.0, 10.0, 10.0);
            write_pcd_xyzi(&root.join("map.pcd"), &[ghost, wall, unseen]).unwrap();
            write_pcd_xyzi(&root.join("patches/a.pcd"), &[ghost, wall]).unwrap();
            let mut plane = Vec::new();
            for y in -20..=20 {
                for z in -20..=20 {
                    plane.push(pt(4.0, 0.05 * y as f32, 0.05 * z as f32));
                }
            }
            for name in ["b.pcd", "c.pcd", "d.pcd", "e.pcd"] {
                write_pcd_xyzi(&root.join("patches").join(name), &plane).unwrap();
            }
            write_pcd_xyzi(&root.join("patches/unmatched.pcd"), &[unseen]).unwrap();
            fs::write(
                root.join("poses.txt"),
                "a.pcd 0 0 0 1 0 0 0\nb.pcd 0 0 0 1 0 0 0\nc.pcd 0 0 0 1 0 0 0\n\
                 d.pcd 0 0 0 1 0 0 0\ne.pcd 0 0 0 1 0 0 0\n",
            )
            .unwrap();
            fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
            Self { root }
        }

        fn dir_str(&self) -> String {
            self.root.to_string_lossy().into_owned()
        }
    }

    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.root);
        }
    }

    fn payload(path: &Path) -> Vec<u8> {
        let data = fs::read(path).unwrap();
        let marker = b"DATA binary\n";
        let pos = data
            .windows(marker.len())
            .position(|w| w == marker)
            .expect("binary marker missing");
        data[pos + marker.len()..].to_vec()
    }

    #[test]
    fn parse_cli_flags_and_defaults() {
        let parsed = parse_args([
            "--map-dir",
            "/tmp/room903",
            "--out-clean",
            "/tmp/clean.pcd",
            "--out-removed",
            "/tmp/removed.pcd",
            "--voxel-size",
            "0.08",
            "--max-range",
            "12.5",
            "--keyframe-step",
            "0.25",
            "--sensor-origin",
            "0.1",
            "-0.2",
            "0.35",
            "--dry-run",
            "--overwrite",
            "--apply",
            "--keep-under-floor",
        ])
        .expect("parse should succeed");
        match parsed {
            ParseOutcome::Run(o) => {
                assert_eq!(o.map_dir, PathBuf::from("/tmp/room903"));
                assert_eq!(o.output_clean_pcd, Some(PathBuf::from("/tmp/clean.pcd")));
                assert_eq!(o.output_removed_pcd, Some(PathBuf::from("/tmp/removed.pcd")));
                assert!((o.voxel_size_m - 0.08).abs() < 1e-12);
                assert!((o.max_range_m - 12.5).abs() < 1e-12);
                assert!((o.keyframe_step_m - 0.25).abs() < 1e-12);
                assert_eq!(o.sensor_origin, Some([0.1, -0.2, 0.35]));
                assert!(o.dry_run && o.overwrite && o.apply_to_map);
                assert!(!o.remove_under_floor);
                assert!(!o.remove_vertical_glass);
            }
            ParseOutcome::Help => panic!("unexpected help"),
        }

        // vertical_glass defaults off and toggles cleanly via explicit CLI flags.
        match parse_args(["--map-dir", "/tmp/a", "--remove-vertical-glass"]).unwrap() {
            ParseOutcome::Run(o) => {
                assert!(o.remove_under_floor);
                assert!(o.remove_vertical_glass);
            }
            ParseOutcome::Help => panic!("unexpected help"),
        }
        match parse_args([
            "--map-dir",
            "/tmp/a",
            "--remove-vertical-glass",
            "--keep-vertical-glass",
        ])
        .unwrap()
        {
            ParseOutcome::Run(o) => assert!(!o.remove_vertical_glass),
            ParseOutcome::Help => panic!("unexpected help"),
        }
    }

    #[test]
    fn cli_exit_codes_and_help_parity_with_cpp() {
        // --help and -h exit 0 with usage on stdout, empty stderr.
        for flag in ["--help", "-h"] {
            let (code, out, err) = execute_args([flag]);
            assert_eq!(code, 0);
            assert!(out.contains("Usage: prune --map-dir MAP_DIR [options]"));
            assert!(err.is_empty());
        }

        // Unknown flag or missing argument prints stderr + help and exits 2.
        for bad in [
            vec!["--unknown-flag"],
            vec!["--map-dir"],
            vec!["--voxel-size"],
            vec!["--sensor-origin", "1.0", "2.0"],
        ] {
            let (code, out, err) = execute_args(&bad);
            assert_eq!(code, 2, "bad={bad:?}");
            assert!(err.contains("unknown or incomplete argument:"), "err={err}");
            assert!(out.contains("Usage: prune --map-dir MAP_DIR [options]"));
        }

        // Non-numeric values print specific error on stderr without help and exit 2.
        for (bad, expected_err) in [
            (vec!["--voxel-size", "abc"], "--voxel-size requires a numeric value"),
            (vec!["--max-range", "xyz"], "--max-range requires a numeric value"),
            (vec!["--keyframe-step", "bad"], "--keyframe-step requires a numeric value"),
            (
                vec!["--sensor-origin", "1.0", "2.0", "bad"],
                "--sensor-origin requires three numeric coordinates",
            ),
        ] {
            let (code, out, err) = execute_args(&bad);
            assert_eq!(code, 2, "bad={bad:?}");
            assert!(err.contains(expected_err), "err={err}");
            assert!(out.is_empty(), "numeric error should not print help");
        }

        // Missing --map-dir exits 1 with JSON report.
        let (code, out, err) = execute_args(Vec::<&str>::new());
        assert_eq!(code, 1);
        assert!(err.is_empty());
        assert!(out.contains("\"reason_code\": \"missing_map_dir\""));
    }

    #[test]
    fn cli_report_dry_run_and_conflicting_mode() {
        let f = Fixture::new("report_dry");
        let original = fs::read(f.root.join("map.pcd")).unwrap();

        // Dry run writes no artifacts and leaves source untouched.
        let preview_clean = f.root.join("preview/clean.pcd");
        let (code, out, _) = execute_args([
            "--map-dir",
            &f.dir_str(),
            "--dry-run",
            "--out-clean",
            &preview_clean.to_string_lossy(),
        ]);
        assert_eq!(code, 0, "out={out}");
        assert!(out.contains("\"dry_run\": true"));
        assert!(out.contains("\"applied\": false"));
        assert!(out.contains("\"removed_points\": 1"));
        assert!(out.contains("\"clean_pcd\": \"\""));
        assert!(!f.root.join("preview").exists());
        assert!(!f.root.join("map.removed.pcd").exists());
        assert_eq!(fs::read(f.root.join("map.pcd")).unwrap(), original);

        // --dry-run + --apply fails with conflicting_mode.
        let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run", "--apply"]);
        assert_eq!(code, 1);
        assert!(out.contains("\"reason_code\": \"conflicting_mode\""));

        // Default preview writes map.clean.pcd + map.removed.pcd without mutating map.pcd.
        let (code, out, _) = execute_args(["--map-dir", &f.dir_str()]);
        assert_eq!(code, 0, "out={out}");
        assert!(out.contains("\"source_points\": 3"));
        assert!(out.contains("\"kept_points\": 2"));
        assert!(out.contains("\"removed_points\": 1"));
        assert!(out.contains("\"patch_count\": 5"));
        assert!(out.contains("\"unmatched_patch_count\": 1"));
        assert!(out.contains("dufomap"));
        assert_eq!(fs::read(f.root.join("map.pcd")).unwrap(), original);
        assert_eq!(read_pcd_xyzi(&f.root.join("map.removed.pcd")).unwrap()[0].x, 2.025);
    }

    #[test]
    fn cli_empty_apply_and_repeat_apply_backups() {
        // Empty clean map must refuse --apply and preserve map.pcd without creating backups.
        {
            let f = Fixture::new("empty_apply");
            write_pcd_xyzi(&f.root.join("map.pcd"), &[pt(2.025, 0.025, 0.025)]).unwrap();
            let original = fs::read(f.root.join("map.pcd")).unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--apply"]);
            assert_eq!(code, 1);
            assert!(out.contains("\"reason_code\": \"empty_clean_map\""));
            assert!(out.contains("\"removed_points\": 1"));
            assert!(out.contains("\"kept_points\": 0"));
            assert_eq!(fs::read(f.root.join("map.pcd")).unwrap(), original);
            assert!(!f.root.join("map.before_clean.pcd").exists());
            assert!(!f.root.join("map.clean.pcd").exists());
        }

        // Repeat apply preserves canonical or legacy backup untouched.
        for legacy in [false, true] {
            let f = Fixture::new(if legacy { "repeat_legacy" } else { "repeat_canon" });
            let original = fs::read(f.root.join("map.pcd")).unwrap();
            let canonical_backup = f.root.join("map.before_clean.pcd");
            let legacy_backup = f.root.join("map.pcd.preclean");

            let (code, _, _) =
                execute_args(["--map-dir", &f.dir_str(), "--apply", "--overwrite"]);
            assert_eq!(code, 0);
            assert_eq!(read_pcd_xyzi(&f.root.join("map.pcd")).unwrap().len(), 2);
            assert_eq!(fs::read(&canonical_backup).unwrap(), original);
            assert!(!legacy_backup.exists());

            if legacy {
                fs::rename(&canonical_backup, &legacy_backup).unwrap();
            } else {
                write_pcd_xyzi(&legacy_backup, &[pt(9.0, 9.0, 9.0)]).unwrap();
            }
            let legacy_contents = fs::read(&legacy_backup).unwrap();

            let (code2, out2, _) =
                execute_args(["--map-dir", &f.dir_str(), "--apply", "--overwrite"]);
            assert_eq!(code2, 0, "out2={out2}");
            let expected = if legacy {
                &legacy_backup
            } else {
                &canonical_backup
            };
            assert_eq!(fs::read(expected).unwrap(), original);
            assert_eq!(fs::read(&legacy_backup).unwrap(), legacy_contents);
            if legacy {
                assert!(!canonical_backup.exists());
            }
        }
    }

    #[test]
    fn cli_output_aliases_truncated_thresholds_origin_scan_and_transform() {
        // Output alias safety.
        {
            let f = Fixture::new("aliases");
            let original = fs::read(f.root.join("map.pcd")).unwrap();
            for rel in [
                "map.pcd",
                "patches/../map.pcd",
                "poses.txt",
                "patches/a.pcd",
                "map.before_clean.pcd",
                "map.pcd.preclean",
                "map.pcd.tmpclean",
                "map.removed.pcd",
            ] {
                let target = f.root.join(rel);
                let (code, out, _) = execute_args([
                    "--map-dir",
                    &f.dir_str(),
                    "--overwrite",
                    "--out-clean",
                    &target.to_string_lossy(),
                ]);
                assert_eq!(code, 1, "rel={rel}");
                assert!(out.contains("\"reason_code\": \"bad_output_path\""), "out={out}");
            }
            assert_eq!(fs::read(f.root.join("map.pcd")).unwrap(), original);
        }

        // Truncated binary and ASCII sources.
        {
            let f = Fixture::new("truncated");
            let pcd = f.root.join("map.pcd");
            let len = fs::metadata(&pcd).unwrap().len();
            OpenOptions::new()
                .write(true)
                .open(&pcd)
                .unwrap()
                .set_len(len - 8)
                .unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--apply"]);
            assert_eq!(code, 1);
            assert!(out.contains("truncated"));
            assert!(!f.root.join("map.before_clean.pcd").exists());

            fs::write(
                &pcd,
                "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n\
                 WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 0 0\n",
            )
            .unwrap();
            let (code, _, _) = execute_args(["--map-dir", &f.dir_str(), "--apply"]);
            assert_eq!(code, 1);
            assert!(!f.root.join("map.before_clean.pcd").exists());
        }

        // Bad thresholds (NaN, 0, negative).
        {
            let f = Fixture::new("thresholds");
            for (flag, val, reason) in [
                ("--voxel-size", "NaN", "bad_voxel_size"),
                ("--voxel-size", "0", "bad_voxel_size"),
                ("--max-range", "0", "bad_max_range"),
                ("--keyframe-step", "-0.1", "bad_keyframe_step"),
            ] {
                let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), flag, val]);
                assert_eq!(code, 1);
                assert!(out.contains(reason), "flag={flag} val={val} out={out}");
            }
        }

        // Calibrated vs missing sensor origin.
        {
            let f = Fixture::new("origin");
            let (code, out, _) = execute_args([
                "--map-dir",
                &f.dir_str(),
                "--dry-run",
                "--sensor-origin",
                "3",
                "0",
                "0",
            ]);
            assert_eq!(code, 0);
            assert!(out.contains("\"removed_points\": 0"));

            fs::remove_file(f.root.join("scan_origin.txt")).unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run"]);
            assert_eq!(code, 1);
            assert!(out.contains("\"reason_code\": \"missing_sensor_origin\""));
        }

        // Invalid scan pose, non-finite scan point, empty scan.
        {
            let f = Fixture::new("invalid_scan");
            fs::write(f.root.join("poses.txt"), "a.pcd 0 0 0 0 0 0 0\n").unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run"]);
            assert_eq!(code, 1);
            assert!(out.contains("\"reason_code\": \"invalid_scan_pose\""));

            fs::write(f.root.join("poses.txt"), "a.pcd 0 0 0 1 0 0 0\n").unwrap();
            write_pcd_xyzi(&f.root.join("patches/a.pcd"), &[pt(f32::NAN, 0.0, 0.0)]).unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run"]);
            assert_eq!(code, 1);
            assert!(out.contains("\"reason_code\": \"invalid_scan_point\""));

            write_pcd_xyzi(&f.root.join("patches/a.pcd"), &[]).unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run"]);
            assert_eq!(code, 1);
            assert!(out.contains("\"reason_code\": \"no_matched_patch_evidence\""));
        }

        // Rigid pose transform invariance.
        {
            let f = Fixture::new("transform");
            let pose = LtMapDufoPose {
                tx: 10.0,
                ty: 5.0,
                tz: 1.0,
                qw: 0.707_106_781_186_547_6,
                qx: 0.0,
                qy: 0.0,
                qz: 0.707_106_781_186_547_6,
            };
            let xf = PoseTransform::from_pose(&pose);
            let transformed: Vec<LtMapDufoPointXyzi> = read_pcd_xyzi(&f.root.join("map.pcd"))
                .unwrap()
                .into_iter()
                .map(|p| {
                    let q = xf.apply_xyz(p.x, p.y, p.z);
                    LtMapDufoPointXyzi {
                        x: q[0],
                        y: q[1],
                        z: q[2],
                        intensity: p.intensity,
                    }
                })
                .collect();
            write_pcd_xyzi(&f.root.join("map.pcd"), &transformed).unwrap();
            let mut poses_txt = String::new();
            for name in ["a", "b", "c", "d", "e"] {
                poses_txt.push_str(&format!(
                    "{name}.pcd 10 5 1 0.7071067811865476 0 0 0.7071067811865476\n"
                ));
            }
            fs::write(f.root.join("poses.txt"), poses_txt).unwrap();
            let (code, out, _) = execute_args(["--map-dir", &f.dir_str(), "--dry-run"]);
            assert_eq!(code, 0, "out={out}");
            assert!(out.contains("\"removed_points\": 1"));
        }
    }

    #[test]
    fn io_partition_preserves_binary_fields_ascii_counts_and_mixed_types() {
        let f = Fixture::new("io_fields");
        let map_pcd = f.root.join("custom_binary.pcd");
        let clean_pcd = f.root.join("custom_clean.pcd");
        let removed_pcd = f.root.join("custom_removed.pcd");

        // 8-field binary PCD with comment and VIEWPOINT.
        let rows: [[f32; 8]; 3] = [
            [1.0, 2.0, 3.0, 4.0, 0.1, 0.2, 0.3, 0.4],
            [5.0, 6.0, 7.0, 8.0, 0.5, 0.6, 0.7, 0.8],
            [9.0, 10.0, 11.0, 12.0, 0.9, 1.0, 1.1, 1.2],
        ];
        {
            let mut out = File::create(&map_pcd).unwrap();
            write!(
                out,
                "# preserved comment\nVERSION 0.7\n\
                 FIELDS x y z intensity normal_x normal_y normal_z curvature\n\
                 SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n\
                 WIDTH 3\nHEIGHT 1\nVIEWPOINT 1 2 3 1 0 0 0\nPOINTS 3\nDATA binary\n"
            )
            .unwrap();
            for row in &rows {
                for v in row {
                    out.write_all(&v.to_le_bytes()).unwrap();
                }
            }
        }
        let saved = write_cleaned_map(
            &SaveMapOptions {
                map_pcd: map_pcd.clone(),
                clean_pcd: clean_pcd.clone(),
                removed_pcd: removed_pcd.clone(),
                backup_pcd: f.root.join("custom.before_clean.pcd"),
                tmp_map_pcd: f.root.join("custom.tmpclean"),
                overwrite: true,
                apply_to_map: false,
            },
            &[0, 1, 0],
        );
        assert_eq!(saved.stats.success, 1);
        let row_bytes = |r: &[f32; 8]| -> Vec<u8> {
            r.iter().flat_map(|v| v.to_le_bytes()).collect()
        };
        let mut expected_clean = row_bytes(&rows[0]);
        expected_clean.extend_from_slice(&row_bytes(&rows[2]));
        assert_eq!(payload(&clean_pcd), expected_clean);
        assert_eq!(payload(&removed_pcd), row_bytes(&rows[1]));
        let clean_text = String::from_utf8_lossy(&fs::read(&clean_pcd).unwrap()).into_owned();
        assert!(clean_text.contains("# preserved comment"));
        assert!(clean_text.contains("VIEWPOINT 1 2 3 1 0 0 0"));
        assert!(clean_text.contains("POINTS 2\n"));

        // Invalid mask length or mask value rejected.
        assert!(partition_pcd(&map_pcd, &clean_pcd, &removed_pcd, &[0, 1]).is_err());
        assert!(partition_pcd(&map_pcd, &clean_pcd, &removed_pcd, &[0, 2, 0]).is_err());

        // ASCII PCD with COUNT 3 field.
        let ascii_pcd = f.root.join("ascii_count.pcd");
        fs::write(
            &ascii_pcd,
            "VERSION 0.7\nFIELDS x y z descriptor intensity\nSIZE 4 4 4 4 4\n\
             TYPE F F F F F\nCOUNT 1 1 1 3 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n\
             1 2 3 10 20 30 4\n5 6 7 40 50 60 8\n",
        )
        .unwrap();
        let pts = read_pcd_xyzi(&ascii_pcd).unwrap();
        assert_eq!(pts.len(), 2);
        assert_eq!(pts[0].intensity, 4.0);
        assert_eq!(pts[1].intensity, 8.0);
        partition_pcd(&ascii_pcd, &clean_pcd, &removed_pcd, &[1, 0]).unwrap();
        let clean_ascii = fs::read_to_string(&clean_pcd).unwrap();
        assert!(clean_ascii.contains("5 6 7 40 50 60 8"));
        assert!(clean_ascii.contains("COUNT 1 1 1 3 1"));

        // Mixed float64/uint16 binary PCD.
        let mixed_pcd = f.root.join("mixed.pcd");
        {
            let mut out = File::create(&mixed_pcd).unwrap();
            write!(
                out,
                "VERSION 0.7\nFIELDS intensity z y x\nSIZE 2 8 8 8\nTYPE U F F F\n\
                 COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n"
            )
            .unwrap();
            out.write_all(&42u16.to_le_bytes()).unwrap();
            out.write_all(&3.5f64.to_le_bytes()).unwrap();
            out.write_all(&(-2.25f64).to_le_bytes()).unwrap();
            out.write_all(&1.75f64.to_le_bytes()).unwrap();
        }
        let mixed = read_pcd_xyzi(&mixed_pcd).unwrap();
        assert_eq!(mixed.len(), 1);
        assert_eq!(
            (mixed[0].x, mixed[0].y, mixed[0].z, mixed[0].intensity),
            (1.75, -2.25, 3.5, 42.0)
        );
    }
}
