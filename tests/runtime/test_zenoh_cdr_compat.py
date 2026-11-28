"""Cross-language OMG XCDR1 LE compatibility regression (Python <-> C++17)."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from message.generated.cdr_messages import (
    FinalVelocityCommand,
    Header,
    MapActivationOperation,
    MapActivationRequest,
    MapArtifactIdentity,
    MapIdentity,
    Odometry,
    Point,
    PointCloud2,
    PointField,
    Quaternion,
    Time,
    Twist,
    Vector3,
)

ROOT = Path(__file__).resolve().parents[2]


def test_python_cdr_roundtrip() -> None:
    cmd = FinalVelocityCommand(
        host_boot_id="host-1",
        producer_boot_id="navd-7",
        output_seq=99,
        source_boottime_ns=123456789,
        source_wall_ns=1700000000123456789,
        twist=Twist(
            linear=Vector3(x=0.6, y=-0.1, z=0.0),
            angular=Vector3(x=0.0, y=0.0, z=0.25),
        ),
    )
    raw = cmd.encode_cdr()
    assert raw[:4] == b"\x00\x01\x00\x00"
    assert FinalVelocityCommand.decode_cdr(raw) == cmd

    req = MapActivationRequest(
        request_id="req-9",
        operation=MapActivationOperation.MAP_ACTIVATION_STAGE,
        target=MapIdentity(
            present=True,
            map_id="room903",
            content_epoch=42,
            frame_id="map",
            artifacts=[MapArtifactIdentity(type="pcd", uri="/maps/room903/map.pcd")],
        ),
        previous=MapIdentity(),
        caller="mode_controller",
        reason="nav",
    )
    assert MapActivationRequest.decode_cdr(req.encode_cdr()) == req

    cloud = PointCloud2(
        header=Header(stamp=Time(sec=10, nanosec=25), frame_id="map"),
        height=1,
        width=2,
        fields=[PointField(name="x", offset=0, datatype=7, count=1)],
        is_bigendian=False,
        point_step=12,
        row_step=24,
        data=bytes(range(24)),
        is_dense=True,
    )
    assert PointCloud2.decode_cdr(cloud.encode_cdr()) == cloud

    odom = Odometry(
        header=Header(stamp=Time(sec=7, nanosec=8), frame_id="map"),
        child_frame_id="base_link",
    )
    odom.pose.pose.position = Point(x=1.25, y=-0.5, z=0.3)
    odom.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    odom.pose.covariance[0] = 0.05
    odom.pose.covariance[35] = 0.09
    assert Odometry.decode_cdr(odom.encode_cdr()) == odom


def test_cpp_cdr_header_compiles_and_matches_python_bytes(tmp_path: Path) -> None:
    compiler = shutil.which("clang++") or shutil.which("g++")
    if compiler is None:
        pytest.skip("C++ compiler is not installed")

    py_cmd = FinalVelocityCommand(
        host_boot_id="host-x",
        producer_boot_id="navd-y",
        output_seq=42,
        source_boottime_ns=123456,
        source_wall_ns=789012,
        twist=Twist(
            linear=Vector3(x=0.5, y=-0.25, z=0.0),
            angular=Vector3(x=0.0, y=0.0, z=0.125),
        ),
    )
    expected = py_cmd.encode_cdr()

    cpp_src = tmp_path / "cdr_check.cpp"
    cpp_bin = tmp_path / ("cdr_check.exe" if Path(compiler).suffix.lower() == ".exe" else "cdr_check")
    cpp_out = tmp_path / "cdr_out.bin"
    cpp_src.write_text(
        r"""
#include "message/generated/cdr_messages.hpp"
#include <fstream>
int main(int argc, char** argv) {
  if (argc < 2) return 3;
  lingtu::msg::FinalVelocityCommand cmd;
  cmd.host_boot_id = "host-x";
  cmd.producer_boot_id = "navd-y";
  cmd.output_seq = 42ULL;
  cmd.source_boottime_ns = 123456ULL;
  cmd.source_wall_ns = 789012ULL;
  cmd.twist.linear = {0.5, -0.25, 0.0};
  cmd.twist.angular = {0.0, 0.0, 0.125};
  const auto bytes = cmd.encode_cdr();
  const auto roundtrip = lingtu::msg::FinalVelocityCommand::decode_cdr(bytes.data(), bytes.size());
  if (roundtrip.output_seq != 42ULL || roundtrip.host_boot_id != "host-x") return 2;
  std::ofstream out(argv[1], std::ios::binary);
  out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  return out ? 0 : 4;
}
""",
        encoding="utf-8",
    )
    build = subprocess.run(
        [compiler, "-std=c++17", "-I", str(ROOT / "src"), str(cpp_src), "-o", str(cpp_bin)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert build.returncode == 0, build.stdout + build.stderr
    run = subprocess.run([str(cpp_bin), str(cpp_out)], capture_output=True, check=False)
    assert run.returncode == 0, run.stderr
    assert cpp_out.read_bytes() == expected
