import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def find_headless() -> Path:
    configured = os.environ.get("LINGTU_HEADLESS_EXE")
    if configured:
        candidates = [Path(configured)]
    else:
        exe = "octoplanner3d_headless.exe" if os.name == "nt" else "octoplanner3d_headless"
        candidates = [
            ROOT / "build/cargo-target/release" / exe,
            ROOT / "build/cargo-target/debug" / exe,
            ROOT / "target/release" / exe,
            ROOT / "target/debug" / exe,
        ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise unittest.SkipTest("build octoplanner3d_headless or set LINGTU_HEADLESS_EXE")


def write_floor_pcd(path: Path) -> None:
    points = [
        f"{(x + 0.5) * 0.2:.3f} {(y + 0.5) * 0.2:.3f} 0.0"
        for x in range(-10, 11)
        for y in range(-6, 7)
    ]
    header = [
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
        f"WIDTH {len(points)}",
        "HEIGHT 1",
        f"POINTS {len(points)}",
        "DATA ascii",
    ]
    path.write_text("\n".join(header + points) + "\n", encoding="utf-8")


def invoke(headless: Path, request: dict) -> tuple[int, dict]:
    completed = subprocess.run(
        [str(headless)], input=json.dumps(request), text=True,
        capture_output=True, timeout=120, check=False,
    )
    return completed.returncode, json.loads(completed.stdout)


class HeadlessBenchmarkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.headless = find_headless()

    def setUp(self) -> None:
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)

    def test_invalid_samples(self) -> None:
        for samples in [0, -1, 1.5, 2147483648]:
            with self.subTest(samples=samples):
                code, result = invoke(self.headless, {
                    "map_path": str(self.directory / "missing.pcd"),
                    "start": [0, 0, 0], "goal": [1, 0, 0],
                    "benchmark": {"samples": samples,
                                  "cache_directory": str(self.directory / "cache")},
                })
                self.assertEqual(code, 1)
                self.assertEqual(result["error"], "benchmark samples must be a positive integer")

    def test_warm_query_matches_normal_run(self) -> None:
        check_warm_query(self.headless, self.directory)


def check_warm_query(headless: Path, tmp_path: Path) -> None:
    map_path = tmp_path / "map.pcd"
    write_floor_pcd(map_path)
    request = {
        "map_path": str(map_path), "start": [-1.5, 0.1, 0.35], "goal": [1.5, 0.1, 0.35],
        "options": {"robot_radius": .15, "support_height_m": .35,
                    "search_resolution_m": .2,
                    "support_height_tolerance_m": .05, "max_slope": .7},
    }
    code, normal = invoke(headless, request)
    assert code == 0, normal
    assert normal["diagnostics"]["used_rust_graph"]
    assert "benchmark" not in normal
    request["benchmark"] = {"samples": 3, "cache_directory": str(tmp_path / "cache")}
    code, measured = invoke(headless, request)
    assert code == 0, measured
    assert measured["path"] == normal["path"]
    assert measured["reached_goal"] == normal["reached_goal"]
    assert measured["diagnostics"]["used_rust_graph"] == normal["diagnostics"]["used_rust_graph"]
    benchmark = measured["benchmark"]
    assert benchmark["same_result"]
    assert benchmark["samples"] == len(benchmark["query_ms"]) == 3
    assert benchmark["prepare_count"] == benchmark["map_load_count"] == 1
    assert benchmark["cache_load_count"] == 0
    assert benchmark["restored_prepare_count"] == benchmark["restored_cache_load_count"] == 1
    assert 0 <= benchmark["warm_query_median_ms"] <= benchmark["warm_query_p95_ms"]

    request["benchmark"]["cache_directory"] = str(tmp_path / "failed-cache")
    request["goal"] = [100, 100, 100]
    code, failed = invoke(headless, request)
    assert code == 2
    assert not failed["ok"]
    assert failed["error"]
    assert failed["benchmark"]["samples"] == 3
    assert failed["benchmark"]["same_result"]


if __name__ == "__main__":
    unittest.main()
