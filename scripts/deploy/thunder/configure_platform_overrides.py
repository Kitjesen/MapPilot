#!/usr/bin/env python3
"""Apply board-agnostic systemd overrides (CPU isolation and local voice env).

Computes LingTu CPU affinity dynamically as the complement of co-located
realtime control domains (e.g. doso-brainstem.service) on the host's online
CPUs so non-S100P boards (Orin NX, AGX Orin, dual-board, x86) are never
artificially capped to 4 cores.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

CPU_DROPIN_NAME = "10-lingtu-cpu-affinity.conf"
DEFAULT_VOICE_AUDIO_URL = "http://127.0.0.1:8780"
_REALTIME_PEER_UNITS = ("doso-brainstem.service",)
_VOICE_PEER_UNITS = ("doso-voice-audio.service",)


def parse_cpu_spec(raw: str) -> set[int]:
    """Parse systemd/Linux CPU list syntax (e.g. '0-3', '4 5', '0-3,6-7')."""
    cpus: set[int] = set()
    for token in re.split(r"[\s,]+", raw.strip()):
        if not token:
            continue
        if "-" in token:
            parts = token.split("-", 1)
            try:
                lo, hi = int(parts[0]), int(parts[1])
            except ValueError:
                continue
            if 0 <= lo <= hi:
                cpus.update(range(lo, hi + 1))
        else:
            try:
                idx = int(token)
            except ValueError:
                continue
            if idx >= 0:
                cpus.add(idx)
    return cpus


def format_cpu_spec(cpus: set[int]) -> str:
    """Format sorted CPU indices into compact systemd range notation."""
    if not cpus:
        return ""
    ordered = sorted(cpus)
    ranges: list[str] = []
    start = prev = ordered[0]
    for cpu in ordered[1:]:
        if cpu == prev + 1:
            prev = cpu
            continue
        ranges.append(f"{start}-{prev}" if prev > start else str(start))
        start = prev = cpu
    ranges.append(f"{start}-{prev}" if prev > start else str(start))
    return ",".join(ranges)


def read_online_cpus(sysfs_online: Path = Path("/sys/devices/system/cpu/online")) -> set[int]:
    """Return online host CPU IDs from sysfs, falling back to os.cpu_count()."""
    try:
        parsed = parse_cpu_spec(sysfs_online.read_text(encoding="utf-8"))
        if parsed:
            return parsed
    except OSError:
        pass
    count = os.cpu_count() or 0
    return set(range(count)) if count > 0 else set()


def _unit_search_roots(systemd_dir: Path, extra_roots: tuple[Path, ...] = ()) -> tuple[Path, ...]:
    roots = [systemd_dir, *extra_roots]
    for default_root in (Path("/lib/systemd/system"), Path("/usr/lib/systemd/system")):
        if default_root not in roots:
            roots.append(default_root)
    return tuple(roots)


def _read_unit_cpu_affinity(unit_name: str, search_roots: tuple[Path, ...]) -> set[int]:
    """Read effective CPUAffinity= from base unit + drop-ins (reset on empty assignment)."""
    files: list[Path] = []
    # Match systemd precedence: vendor unit first, then /etc override, then drop-ins in lexical order.
    for root in reversed(search_roots):
        candidate = root / unit_name
        if candidate.is_file():
            files.append(candidate)
    dropins: dict[str, Path] = {}
    for root in reversed(search_roots):
        dropin_dir = root / f"{unit_name}.d"
        if dropin_dir.is_dir():
            for conf in sorted(dropin_dir.glob("*.conf")):
                dropins[conf.name] = conf
    files.extend(dropins[name] for name in sorted(dropins))

    cpus: set[int] = set()
    for path in files:
        try:
            lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
        except OSError:
            continue
        for line in lines:
            stripped = line.strip()
            if not stripped or stripped.startswith(("#", ";")):
                continue
            if stripped.startswith("CPUAffinity="):
                val = stripped.split("=", 1)[1].strip()
                if not val:
                    cpus.clear()
                else:
                    cpus.update(parse_cpu_spec(val))
    return cpus


def detect_reserved_realtime_cpus(
    systemd_dir: Path,
    extra_roots: tuple[Path, ...] = (),
) -> set[int]:
    """Return CPUs explicitly reserved by co-located realtime peer services."""
    roots = _unit_search_roots(systemd_dir, extra_roots)
    reserved: set[int] = set()
    for unit_name in _REALTIME_PEER_UNITS:
        reserved.update(_read_unit_cpu_affinity(unit_name, roots))
    return reserved


def resolve_lingtu_cpu_affinity(
    explicit_env: str | None,
    *,
    systemd_dir: Path,
    online_cpus: set[int] | None = None,
    extra_roots: tuple[Path, ...] = (),
) -> str | None:
    """Compute effective CPUAffinity for LingTu services, or None when uncapped."""
    if explicit_env is not None:
        raw = explicit_env.strip()
        if raw.lower() in {"", "none", "off", "all"}:
            return None
        if raw.lower() != "auto":
            parsed = parse_cpu_spec(raw)
            return format_cpu_spec(parsed) if parsed else None

    host_cpus = read_online_cpus() if online_cpus is None else set(online_cpus)
    if len(host_cpus) <= 1:
        return None
    reserved = detect_reserved_realtime_cpus(systemd_dir, extra_roots)
    if not reserved:
        return None
    allowed = host_cpus - reserved
    if not allowed or allowed == host_cpus:
        return None
    return format_cpu_spec(allowed)


def apply_cpu_affinity_dropins(
    systemd_dir: Path,
    units: list[str],
    affinity: str | None,
) -> tuple[int, int]:
    """Install or remove 10-lingtu-cpu-affinity.conf drop-ins for lt-*.service units."""
    written = 0
    removed = 0
    for unit in units:
        if not unit.endswith(".service"):
            continue
        dropin_dir = systemd_dir / f"{unit}.d"
        dropin = dropin_dir / CPU_DROPIN_NAME
        if affinity:
            dropin_dir.mkdir(parents=True, exist_ok=True)
            content = (
                "# Managed by LingTu install_services.sh to stay clear of co-located realtime cores.\n"
                "[Service]\n"
                f"CPUAffinity={affinity}\n"
            )
            dropin.write_text(content, encoding="utf-8")
            written += 1
        elif dropin.exists():
            dropin.unlink()
            removed += 1
    return written, removed


def has_local_voice_service(
    systemd_dir: Path,
    extra_roots: tuple[Path, ...] = (),
) -> bool:
    """Return True when a local DOSO voice audio systemd unit is installed."""
    roots = _unit_search_roots(systemd_dir, extra_roots)
    return any((root / unit).is_file() for root in roots for unit in _VOICE_PEER_UNITS)


def ensure_voice_env_file(
    env_file: Path,
    *,
    systemd_dir: Path,
    extra_roots: tuple[Path, ...] = (),
    url: str = DEFAULT_VOICE_AUDIO_URL,
) -> bool:
    """Create /etc/lingtu/voice.env when local doso-voice-audio.service is installed.

    Never overwrites an operator-edited voice.env file.
    """
    if env_file.exists():
        return False
    if not has_local_voice_service(systemd_dir, extra_roots):
        return False
    env_file.parent.mkdir(parents=True, exist_ok=True)
    env_file.write_text(
        "# Auto-generated for co-located doso-voice-audio.service; override in /etc/lingtu/gateway.env.\n"
        f"LINGTU_VOICE_AUDIO_URL={url}\n",
        encoding="utf-8",
    )
    return True


def pin_nic_irq_threads(
    nic_names: tuple[str, ...],
    affinity: str,
    *,
    proc_root: Path = Path("/proc"),
) -> int:
    """Best-effort pin PREEMPT_RT threaded IRQs for sensor NICs onto LingTu CPUs."""
    if not affinity or not proc_root.is_dir():
        return 0
    pinned = 0
    interrupts_file = proc_root / "interrupts"
    try:
        lines = interrupts_file.read_text(encoding="utf-8", errors="ignore").splitlines()
    except OSError:
        return 0
    irq_ids: list[str] = []
    for line in lines:
        if ":" not in line:
            continue
        irq_str = line.split(":", 1)[0].strip()
        if not irq_str.isdigit():
            continue
        if any(re.search(rf"\b{re.escape(nic)}\b", line) for nic in nic_names):
            irq_ids.append(irq_str)
    for irq_id in irq_ids:
        smp_list = proc_root / "irq" / irq_id / "smp_affinity_list"
        try:
            smp_list.write_text(f"{affinity}\n", encoding="utf-8")
            pinned += 1
        except OSError:
            pass
    # Also pin PREEMPT_RT irq/<id>-<nic> kernel threads (smp_affinity alone does not move them).
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            comm = (entry / "comm").read_text(encoding="utf-8", errors="ignore").strip()
        except OSError:
            continue
        if any(comm.startswith(f"irq/{irq_id}-") for irq_id in irq_ids):
            try:
                subprocess.run(
                    ["taskset", "-pc", affinity, entry.name],
                    check=False,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                pinned += 1
            except OSError:
                pass
    return pinned


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--systemd-dir", type=Path, default=Path("/etc/systemd/system"))
    parser.add_argument("--voice-env", type=Path, default=Path("/etc/lingtu/voice.env"))
    parser.add_argument("--pin-rt-irqs", action="store_true")
    parser.add_argument("units", nargs="*")
    args = parser.parse_args(argv)

    affinity = resolve_lingtu_cpu_affinity(
        os.environ.get("LINGTU_CPU_AFFINITY"),
        systemd_dir=args.systemd_dir,
    )
    written, removed = apply_cpu_affinity_dropins(args.systemd_dir, args.units, affinity)
    if affinity and written:
        print(f"Configured LingTu CPUAffinity={affinity} drop-ins ({written} service(s)).")
    elif removed:
        print(f"Cleared stale LingTu CPUAffinity drop-ins ({removed} service(s)).")

    if ensure_voice_env_file(args.voice_env, systemd_dir=args.systemd_dir):
        print(f"Configured local voice bridge default: {args.voice_env}")

    if args.pin_rt_irqs and affinity:
        pin_nic_irq_threads(("eth1",), affinity)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
