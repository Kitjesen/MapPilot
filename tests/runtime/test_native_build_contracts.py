from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _read_repo_file(path: str) -> str:
    return (REPO_ROOT / path).read_text(encoding="utf-8", errors="ignore")


def test_pure_rust_bbs3d_localizer_owns_global_relocalization():
    bbs = _read_repo_file("src/kernels/slam/lidar_frontend/src/bbs3d.rs")
    reloc = _read_repo_file("src/kernels/slam/slam_rt/src/native_relocalizer.rs")

    assert "pub struct Bbs3dLocalizer" in bbs
    assert "pub struct Bbs3dGlobalLocalizer" in reloc
    assert not (REPO_ROOT / "src/localization/relocalization").exists()


def test_nav_cpp_propagates_openmp_to_local_planning():
    cmake = _read_repo_file("src/nav/cpp/cmake/NavCoreTargets.cmake")

    assert "find_package(OpenMP QUIET)" in cmake
    assert "target_link_libraries(lingtu_nav_local_planner PUBLIC" in cmake
    assert "OpenMP::OpenMP_CXX" in cmake
    assert "ament_" not in cmake


def test_nav_cpp_cmake_comments_are_ascii_to_avoid_mojibake():
    cmake = _read_repo_file("src/nav/cpp/CMakeLists.txt")

    for line in cmake.splitlines():
        if line.lstrip().startswith("#"):
            assert line.isascii(), line


def test_nav_cpp_does_not_enable_fast_math_globally():
    cmake = _read_repo_file("src/nav/cpp/CMakeLists.txt")
    targets = _read_repo_file("src/nav/cpp/cmake/NavCoreTargets.cmake")

    assert "-ffast-math" not in cmake
    assert "-ffast-math" not in targets
