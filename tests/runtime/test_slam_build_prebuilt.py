import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD_SCRIPT = ROOT / "scripts/build/build_slam_core.sh"


def check_pure_cargo_build(tmp_path: Path, prebuilt: bool) -> None:
    shim = tmp_path / "bin"
    shim.mkdir()
    cmake = shim / "cmake"
    cmake.write_text("#!/bin/sh\necho 'cmake must not be invoked' >&2\nexit 99\n", encoding="utf-8")
    cmake.chmod(0o755)
    cargo = shim / "cargo"
    cargo.write_text(
        "#!/bin/sh\n"
        'printf "%s\\0" "$@" >> "$BUILD_ARGS_LOG"\n'
        'mkdir -p "$CARGO_TARGET_DIR/release"\n'
        'printf "#!/bin/sh\\n" > "$CARGO_TARGET_DIR/release/slamd"\n'
        'printf "#!/bin/sh\\n" > "$CARGO_TARGET_DIR/release/slamctl"\n'
        'chmod +x "$CARGO_TARGET_DIR/release/slamd" "$CARGO_TARGET_DIR/release/slamctl"\n',
        encoding="utf-8",
    )
    cargo.chmod(0o755)
    ldd = shim / "ldd"
    ldd.write_text("#!/bin/sh\necho 'libc.so.6 => /lib/x86_64-linux-gnu/libc.so.6'\n", encoding="utf-8")
    ldd.chmod(0o755)

    log = tmp_path / "args"
    out_dir = tmp_path / "out"
    target_dir = tmp_path / "target"
    env = dict(os.environ)
    env.pop("LINGTU_POSE_GRAPH_OPT_LIBRARY", None)
    env.update(
        PATH=f"{shim}:{env['PATH']}",
        BUILD_ARGS_LOG=str(log),
        CARGO_TARGET_DIR=str(target_dir),
        LINGTU_SLAM_OUT_DIR=str(out_dir),
        LINGTU_SLAM_BUILD_DDS_RUNTIME="ON",
        LINGTU_SLAM_BUILD_TESTS="OFF",
    )
    if prebuilt:
        env["LINGTU_POSE_GRAPH_OPT_LIBRARY"] = str(tmp_path / "prebuilt kernels" / "libpose_graph_opt.a")
    subprocess.run(
        ["bash", str(BUILD_SCRIPT)],
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )
    args = [arg for arg in log.read_bytes().decode().split("\0") if arg]
    assert args == ["build", "--release", "-p", "lingtu_slam_rt", "--bin", "slamd", "--bin", "slamctl"]
    assert not any("LINGTU_POSE_GRAPH_OPT_LIBRARY" in arg for arg in args)
    assert (out_dir / "slamd").is_file()
    assert (out_dir / "slamctl").is_file()


class SlamBuildScriptContractTest(unittest.TestCase):
    def test_build_slam_core_uses_pure_cargo_without_cmake(self) -> None:
        script = BUILD_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("cargo build", script)
        self.assertIn("-p lingtu_slam_rt --bin slamd --bin slamctl", script)
        self.assertIn("libddsc|libpcl_|libgtsam|libstdc", script)
        self.assertNotIn("cmake -S", script)
        self.assertNotIn("LINGTU_POSE_GRAPH_OPT_LIBRARY", script)


@unittest.skipIf(os.name == "nt", "Native Linux Bash build entry")
class SlamBuildPrebuiltTest(unittest.TestCase):
    def test_removed_frontend_environment_options_explain_ltlio_name(self) -> None:
        for option in ("LINGTU_SLAM_WITH_FASTLIO2", "LINGTU_SLAM_FASTLIO2"):
            with self.subTest(option=option):
                env = dict(os.environ)
                env[option] = "OFF"
                result = subprocess.run(
                    ["bash", str(BUILD_SCRIPT)],
                    env=env,
                    check=False,
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(result.returncode, 2)
                self.assertIn(
                    f"{option} was removed; use LINGTU_SLAM_LTLIO instead.",
                    result.stderr,
                )

    def test_pure_cargo_build_ignores_legacy_pgo_library(self) -> None:
        for prebuilt in (False, True):
            with self.subTest(prebuilt=prebuilt), tempfile.TemporaryDirectory() as directory:
                check_pure_cargo_build(Path(directory), prebuilt)


if __name__ == "__main__":
    unittest.main()
