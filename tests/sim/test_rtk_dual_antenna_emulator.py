from __future__ import annotations

import math

import pytest
from sim.runtime.sensors.rtk_dual_antenna import (
    DualAntennaRtkConfig,
    DualAntennaRtkEmulator,
    RtkFaultZone,
    enu_yaw_to_um982_heading_deg,
    nmea_checksum,
    um982_heading_deg_to_enu_yaw,
    unicore_crc32,
)

from runtime.msgs.gnss import GnssFixType

pytestmark = [pytest.mark.sim]


def test_um982_heading_enu_yaw_sign_convention_round_trip() -> None:
    # True North (0 deg) == +pi/2 ENU; East (90 deg) == 0 ENU; South (180 deg) == -pi/2 ENU.
    assert um982_heading_deg_to_enu_yaw(0.0) == pytest.approx(math.pi / 2.0, abs=1e-9)
    assert um982_heading_deg_to_enu_yaw(90.0) == pytest.approx(0.0, abs=1e-9)
    assert um982_heading_deg_to_enu_yaw(180.0) == pytest.approx(-math.pi / 2.0, abs=1e-9)

    for yaw_deg in (-170, -90, -35, 0, 42, 90, 145):
        yaw = math.radians(yaw_deg)
        hdg = enu_yaw_to_um982_heading_deg(yaw, baseline_yaw_offset_deg=-90.0)
        recovered = um982_heading_deg_to_enu_yaw(hdg, baseline_yaw_offset_deg=-90.0)
        assert math.sin(recovered - yaw) == pytest.approx(0.0, abs=1e-9)
        assert math.cos(recovered - yaw) == pytest.approx(1.0, abs=1e-9)


def test_dual_antenna_emulator_urban_canyon_fault_transitions_and_ascii_crc() -> None:
    cfg = DualAntennaRtkConfig(
        origin_latitude_deg=31.3025,
        origin_longitude_deg=121.5092,
        origin_altitude_m=6.0,
        antenna_offset_body_m=(0.0, 0.0, 0.35),
        baseline_length_m=0.50,
        rtk_fixed_xy_std_m=0.0,
        rtk_fixed_z_std_m=0.0,
        heading_fixed_std_deg=0.0,
        fault_zones=(
            RtkFaultZone(
                name="urban_canyon_multipath",
                min_east_m=20.0,
                max_east_m=40.0,
                min_north_m=-10.0,
                max_north_m=10.0,
                fix_type=GnssFixType.RTK_FLOAT,
                heading_fix_type=GnssFixType.RTK_FLOAT,
                multipath_spike_prob=1.0,
                multipath_spike_m=6.0,
                baseline_slip_m=0.14,
                rtcm_age_s=7.5,
            ),
            RtkFaultZone(
                name="underpass_no_fix",
                min_east_m=40.0,
                max_east_m=60.0,
                min_north_m=-10.0,
                max_north_m=10.0,
                fix_type=GnssFixType.NO_FIX,
                heading_fix_type=GnssFixType.NO_FIX,
            ),
        ),
    )
    emu = DualAntennaRtkEmulator(cfg)

    # 1. Open sky: RTK_FIXED + valid #UNIHEADINGA CRC-32 + 15 deg pitch lever-arm shift.
    e_open = emu.sample(
        stamp_s=1.0,
        body_enu_m=(5.0, 0.0, 0.0),
        pitch_rad=math.radians(15.0),
        yaw_enu_rad=0.0,
        emit_ascii=True,
    )
    assert e_open.fix.fix_type == GnssFixType.RTK_FIXED
    assert e_open.fix.is_rtk
    assert e_open.heading.is_fixed
    assert e_open.heading.baseline_m == pytest.approx(0.50, abs=1e-6)
    assert e_open.heading.heading_deg == pytest.approx(90.0, abs=1e-6)
    assert len(e_open.ascii_lines) == 3

    # Verify NMEA XOR checksums and Unicore #UNIHEADINGA 32-bit CRC.
    for line in e_open.ascii_lines[:2]:
        body, star_chk = line[1:].split("*")
        assert star_chk == nmea_checksum(body)
    uni_line = e_open.ascii_lines[2]
    assert uni_line.startswith("#UNIHEADINGA,")
    uni_body, uni_crc_hex = uni_line[1:].split("*")
    assert int(uni_crc_hex, 16) == unicore_crc32(uni_body.encode("ascii"))

    # 2. Urban canyon: RTK_FLOAT + baseline slip (0.64 m != 0.50 m) + stale RTCM (7.5 s).
    e_canyon = emu.sample(stamp_s=2.0, body_enu_m=(30.0, 0.0, 0.0), yaw_enu_rad=0.0)
    assert e_canyon.active_zone == "urban_canyon_multipath"
    assert e_canyon.fix.fix_type == GnssFixType.RTK_FLOAT
    assert e_canyon.rtcm_age_s == pytest.approx(7.5)
    assert e_canyon.heading.rtcm_age_s == pytest.approx(7.5)
    assert abs(e_canyon.heading.baseline_m - 0.50) > 0.10

    # 3. Underpass: NO_FIX with NaN coordinates (never leaking stale truth).
    e_tunnel = emu.sample(stamp_s=3.0, body_enu_m=(50.0, 0.0, 0.0), yaw_enu_rad=0.0)
    assert e_tunnel.active_zone == "underpass_no_fix"
    assert e_tunnel.fix.fix_type == GnssFixType.NO_FIX
    assert math.isnan(e_tunnel.fix.lat)
    assert not e_tunnel.heading.valid

    # 4. Exit tunnel -> clean RTK_FIXED recovery.
    e_exit = emu.sample(stamp_s=4.0, body_enu_m=(70.0, 0.0, 0.0), yaw_enu_rad=0.0)
    assert e_exit.active_zone is None
    assert e_exit.fix.fix_type == GnssFixType.RTK_FIXED
    assert e_exit.heading.is_fixed
