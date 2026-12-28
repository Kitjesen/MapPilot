"""Dual-antenna Unicore UM982 RTK & urban-canyon fault-injection emulator for sim/HIL tests.

Synthesizes synchronized ``GnssFix``, ``GnssHeading``, and wire-accurate NMEA/UM982 ASCII
telemetry (``$GPGGA``, ``$GPGST``, ``#UNIHEADINGA`` with NovAtel/Unicore CRC-32) without
altering the existing ``sim.runtime.sensors.gnss.GnssExtractor`` contract.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from runtime.msgs.gnss import GnssFix, GnssFixType, GnssHeading

_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)


def wrap_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped + 2.0 * math.pi if wrapped <= -math.pi else wrapped


def enu_yaw_to_um982_heading_deg(yaw_enu_rad: float, baseline_yaw_offset_deg: float = 0.0) -> float:
    """Inverse of ``heading_deg_to_enu_yaw_rad`` in ``lingtu_gnss_dds``."""
    raw_deg = math.degrees(0.5 * math.pi - yaw_enu_rad) - baseline_yaw_offset_deg
    return raw_deg % 360.0


def um982_heading_deg_to_enu_yaw(heading_deg: float, baseline_yaw_offset_deg: float = 0.0) -> float:
    """Match ``lingtu_gnss_dds::nmea::heading_deg_to_enu_yaw_rad`` bit-for-bit."""
    return wrap_pi(0.5 * math.pi - math.radians(heading_deg + baseline_yaw_offset_deg))


def unicore_crc32(data: bytes) -> int:
    """Reflected CRC-32 (0xEDB88320) used by Unicore UM982 ASCII logs (#UNIHEADINGA)."""
    crc = 0
    for byte in data:
        val = (crc ^ byte) & 0xFF
        for _ in range(8):
            val = (val >> 1) ^ 0xEDB88320 if (val & 1) else (val >> 1)
        crc = ((crc >> 8) ^ val) & 0xFFFFFFFF
    return crc


def nmea_checksum(sentence_body: str) -> str:
    """XOR checksum over bytes strictly between '$' and '*'."""
    xor = 0
    for b in sentence_body.encode("ascii"):
        xor ^= b
    return f"{xor:02X}"


def _rot_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def enu_to_lla(
    east: float,
    north: float,
    up: float,
    origin_lat_deg: float,
    origin_lon_deg: float,
    origin_alt_m: float,
) -> tuple[float, float, float]:
    lat0, lon0 = math.radians(origin_lat_deg), math.radians(origin_lon_deg)
    slat, clat = math.sin(lat0), math.cos(lat0)
    slon, clon = math.sin(lon0), math.cos(lon0)
    n0 = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * slat * slat)
    x = (n0 + origin_alt_m) * clat * clon - slon * east - slat * clon * north + clat * clon * up
    y = (n0 + origin_alt_m) * clat * slon + clon * east - slat * slon * north + clat * slon * up
    z = (n0 * (1.0 - _WGS84_E2) + origin_alt_m) * slat + clat * north + slat * up
    p = math.hypot(x, y)
    if p < 1e-8:
        return math.copysign(90.0, z), origin_lon_deg, abs(z) - _WGS84_A * math.sqrt(1.0 - _WGS84_E2)
    lat = math.atan2(z, p * (1.0 - _WGS84_E2))
    for _ in range(12):
        s = math.sin(lat)
        n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * s * s)
        lat = math.atan2(z + _WGS84_E2 * n * s, p)
    s = math.sin(lat)
    n = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * s * s)
    alt = p * math.cos(lat) + z * s - n * (1.0 - _WGS84_E2 * s * s)
    return math.degrees(lat), math.degrees(math.atan2(y, x)), alt


@dataclass(frozen=True, slots=True)
class RtkFaultZone:
    """Spatial ENU box injecting urban-canyon outages, float degradation, or multipath."""

    name: str
    min_east_m: float
    max_east_m: float
    min_north_m: float
    max_north_m: float
    fix_type: GnssFixType = GnssFixType.RTK_FLOAT
    heading_fix_type: GnssFixType = GnssFixType.RTK_FLOAT
    extra_std_m: float = 0.0
    multipath_spike_prob: float = 0.0
    multipath_spike_m: float = 0.0
    baseline_slip_m: float = 0.0
    rtcm_age_s: float = 0.5

    def contains(self, east: float, north: float) -> bool:
        return self.min_east_m <= east <= self.max_east_m and self.min_north_m <= north <= self.max_north_m


@dataclass(frozen=True, slots=True)
class DualAntennaRtkConfig:
    """Physical and noise configuration for simulated UM982 dual-antenna RTK."""

    origin_latitude_deg: float
    origin_longitude_deg: float
    origin_altitude_m: float = 0.0
    antenna_offset_body_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    baseline_length_m: float = 0.50
    baseline_yaw_offset_deg: float = 0.0
    rtk_fixed_xy_std_m: float = 0.015
    rtk_fixed_z_std_m: float = 0.030
    rtk_float_xy_std_m: float = 0.35
    rtk_float_z_std_m: float = 0.70
    heading_fixed_std_deg: float = 0.40
    heading_float_std_deg: float = 5.0
    seed: int = 42
    fault_zones: tuple[RtkFaultZone, ...] = ()


@dataclass(frozen=True, slots=True)
class DualAntennaRtkEpoch:
    """Synchronized dual-antenna RTK fix, heading, and raw UM982 ASCII lines."""

    fix: GnssFix
    heading: GnssHeading
    ascii_lines: tuple[str, ...]
    rtcm_age_s: float = 0.0
    active_zone: str | None = None


def _format_nmea_lat(lat_deg: float) -> tuple[str, str]:
    hemi = "N" if lat_deg >= 0.0 else "S"
    val = abs(lat_deg)
    deg = int(val)
    minutes = (val - deg) * 60.0
    return f"{deg:02d}{minutes:09.6f}", hemi


def _format_nmea_lon(lon_deg: float) -> tuple[str, str]:
    hemi = "E" if lon_deg >= 0.0 else "W"
    val = abs(lon_deg)
    deg = int(val)
    minutes = (val - deg) * 60.0
    return f"{deg:03d}{minutes:09.6f}", hemi


class DualAntennaRtkEmulator:
    """Deterministic dual-antenna UM982 RTK + urban-canyon fault-injection generator."""

    def __init__(self, config: DualAntennaRtkConfig) -> None:
        self.config = config
        self._seq = 0

    def sample(
        self,
        *,
        stamp_s: float,
        body_enu_m: tuple[float, float, float],
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
        yaw_enu_rad: float = 0.0,
        emit_ascii: bool = False,
    ) -> DualAntennaRtkEpoch:
        self._seq += 1
        rng = random.Random(f"{self.config.seed}:{self._seq}:{stamp_s:.6f}")

        zone = next(
            (z for z in self.config.fault_zones if z.contains(body_enu_m[0], body_enu_m[1])),
            None,
        )
        fix_type = zone.fix_type if zone is not None else GnssFixType.RTK_FIXED
        hdg_fix_type = zone.heading_fix_type if zone is not None else GnssFixType.RTK_FIXED
        rtcm_age_s = zone.rtcm_age_s if zone is not None else 0.4

        if fix_type == GnssFixType.NO_FIX:
            fix = GnssFix(
                lat=math.nan,
                lon=math.nan,
                alt=math.nan,
                fix_type=GnssFixType.NO_FIX,
                covariance=(math.nan,) * 9,
                num_sat=0,
                num_sat_used=0,
                seq=self._seq,
                ts=stamp_s,
            )
            heading = GnssHeading(
                yaw_enu_rad=0.0,
                yaw_std_rad=math.pi,
                heading_deg=0.0,
                pitch_rad=0.0,
                baseline_m=0.0,
                heading_fix_type=GnssFixType.NO_FIX,
                num_sat=0,
                num_sat_used=0,
                rtcm_age_s=rtcm_age_s,
                valid=False,
                ts=stamp_s,
            )
            lines: tuple[str, ...] = ()
            if emit_ascii:
                gga_body = "GPGGA,000000.00,,,,,0,00,99.9,0.0,M,0.0,M,,"
                lines = (f"${gga_body}*{nmea_checksum(gga_body)}",)
            return DualAntennaRtkEpoch(
                fix=fix,
                heading=heading,
                ascii_lines=lines,
                rtcm_age_s=rtcm_age_s,
                active_zone=zone.name if zone else None,
            )

        # Apply exact 3D body-to-ENU lever arm for ANT1.
        r = _rot_from_rpy(roll_rad, pitch_rad, yaw_enu_rad)
        ox, oy, oz = self.config.antenna_offset_body_m
        ant_enu = [
            body_enu_m[0] + r[0][0] * ox + r[0][1] * oy + r[0][2] * oz,
            body_enu_m[1] + r[1][0] * ox + r[1][1] * oy + r[1][2] * oz,
            body_enu_m[2] + r[2][0] * ox + r[2][1] * oy + r[2][2] * oz,
        ]

        base_xy = (
            self.config.rtk_fixed_xy_std_m
            if fix_type == GnssFixType.RTK_FIXED
            else self.config.rtk_float_xy_std_m
        )
        base_z = (
            self.config.rtk_fixed_z_std_m
            if fix_type == GnssFixType.RTK_FIXED
            else self.config.rtk_float_z_std_m
        )
        xy_std = base_xy + (zone.extra_std_m if zone else 0.0)
        z_std = base_z + (zone.extra_std_m * 1.5 if zone else 0.0)

        ant_enu[0] += rng.gauss(0.0, xy_std)
        ant_enu[1] += rng.gauss(0.0, xy_std)
        ant_enu[2] += rng.gauss(0.0, z_std)

        if zone is not None and zone.multipath_spike_m > 0.0 and rng.random() < zone.multipath_spike_prob:
            angle = rng.uniform(0.0, 2.0 * math.pi)
            ant_enu[0] += zone.multipath_spike_m * math.cos(angle)
            ant_enu[1] += zone.multipath_spike_m * math.sin(angle)

        lat, lon, alt = enu_to_lla(
            ant_enu[0],
            ant_enu[1],
            ant_enu[2],
            self.config.origin_latitude_deg,
            self.config.origin_longitude_deg,
            self.config.origin_altitude_m,
        )
        var_xy = xy_std * xy_std
        var_z = z_std * z_std
        cov = (var_xy, 0.0, 0.0, 0.0, var_xy, 0.0, 0.0, 0.0, var_z)
        sat_used = 22 if fix_type == GnssFixType.RTK_FIXED else 11
        hdop = 0.7 if fix_type == GnssFixType.RTK_FIXED else 1.8

        fix = GnssFix(
            lat=lat,
            lon=lon,
            alt=alt,
            fix_type=fix_type,
            covariance=cov,
            num_sat=sat_used + 4,
            num_sat_used=sat_used,
            seq=self._seq,
            ts=stamp_s,
        )

        # Dual-antenna heading synthesis.
        hdg_valid = hdg_fix_type != GnssFixType.NO_FIX
        hdg_std_deg = (
            self.config.heading_fixed_std_deg
            if hdg_fix_type == GnssFixType.RTK_FIXED
            else self.config.heading_float_std_deg
        )
        noisy_yaw = wrap_pi(yaw_enu_rad + math.radians(rng.gauss(0.0, hdg_std_deg)))
        heading_deg = enu_yaw_to_um982_heading_deg(noisy_yaw, self.config.baseline_yaw_offset_deg)
        baseline_m = self.config.baseline_length_m + (zone.baseline_slip_m if zone else 0.0)
        heading = GnssHeading(
            yaw_enu_rad=um982_heading_deg_to_enu_yaw(heading_deg, self.config.baseline_yaw_offset_deg),
            yaw_std_rad=math.radians(hdg_std_deg),
            heading_deg=heading_deg,
            pitch_rad=pitch_rad,
            baseline_m=baseline_m,
            heading_fix_type=hdg_fix_type,
            num_sat=sat_used + 2 if hdg_valid else 0,
            num_sat_used=sat_used if hdg_valid else 0,
            rtcm_age_s=rtcm_age_s,
            valid=hdg_valid,
            ts=stamp_s,
        )

        ascii_lines: tuple[str, ...] = ()
        if emit_ascii:
            lat_s, ns = _format_nmea_lat(lat)
            lon_s, ew = _format_nmea_lon(lon)
            gga_body = (
                f"GPGGA,120000.00,{lat_s},{ns},{lon_s},{ew},{int(fix_type)},"
                f"{sat_used:02d},{hdop:.1f},{alt:.3f},M,0.0,M,{rtcm_age_s:.1f},0000"
            )
            gst_body = f"GPGST,120000.00,0.01,0.02,0.01,0.0,{xy_std:.4f},{xy_std:.4f},{z_std:.4f}"
            pos_type = "NARROW_INT" if hdg_fix_type == GnssFixType.RTK_FIXED else "NARROW_FLOAT"
            sol_stat = "SOL_COMPUTED" if hdg_valid else "INSUFFICIENT_OBS"
            uni_body = (
                f"UNIHEADINGA,COM1,0,60.0,FINE,2290,123456.000,0,0,18;"
                f"{sol_stat},{pos_type},{baseline_m:.4f},{heading_deg:.4f},"
                f"{math.degrees(pitch_rad):.4f},0,{hdg_std_deg:.4f},0.8000,\"0\",{sat_used + 2},{sat_used},0,0,0,0,0,0"
            )
            crc = unicore_crc32(uni_body.encode("ascii"))
            ascii_lines = (
                f"${gst_body}*{nmea_checksum(gst_body)}",
                f"${gga_body}*{nmea_checksum(gga_body)}",
                f"#{uni_body}*{crc:08X}",
            )

        return DualAntennaRtkEpoch(
            fix=fix,
            heading=heading,
            ascii_lines=ascii_lines,
            rtcm_age_s=rtcm_age_s,
            active_zone=zone.name if zone else None,
        )
