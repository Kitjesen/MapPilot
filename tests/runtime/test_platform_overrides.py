"""Tests for board-agnostic systemd CPU isolation and local voice env overrides."""

from __future__ import annotations

import importlib.util
from pathlib import Path

MODULE_PATH = (
    Path(__file__).resolve().parents[2]
    / "scripts"
    / "deploy"
    / "thunder"
    / "configure_platform_overrides.py"
)


def _load_module():
    spec = importlib.util.spec_from_file_location("configure_platform_overrides", MODULE_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_cpu_affinity_complements_colocated_brainstem_on_any_board(tmp_path):
    mod = _load_module()
    systemd_dir = tmp_path / "etc-systemd"
    systemd_dir.mkdir()
    (systemd_dir / "doso-brainstem.service").write_text(
        "[Service]\nCPUAffinity=4 5\n",
        encoding="utf-8",
    )

    # 6-core board (e.g. S100P) with Brainstem on 4,5 -> LingTu gets 0-3.
    assert (
        mod.resolve_lingtu_cpu_affinity(
            "auto",
            systemd_dir=systemd_dir,
            online_cpus=set(range(6)),
        )
        == "0-3"
    )

    # Future 8-core board with drop-in overriding Brainstem to 6-7 -> LingTu gets 0-5.
    dropin_dir = systemd_dir / "doso-brainstem.service.d"
    dropin_dir.mkdir()
    (dropin_dir / "10-rt.conf").write_text(
        "[Service]\nCPUAffinity=\nCPUAffinity=6-7\n",
        encoding="utf-8",
    )
    assert (
        mod.resolve_lingtu_cpu_affinity(
            "auto",
            systemd_dir=systemd_dir,
            online_cpus=set(range(8)),
        )
        == "0-5"
    )


def test_non_brainstem_board_stays_uncapped_and_clears_stale_dropin(tmp_path):
    mod = _load_module()
    systemd_dir = tmp_path / "etc-systemd"
    stale_dir = systemd_dir / "lt-nav.service.d"
    stale_dir.mkdir(parents=True)
    stale_dropin = stale_dir / mod.CPU_DROPIN_NAME
    stale_dropin.write_text("[Service]\nCPUAffinity=0-3\n", encoding="utf-8")

    # No doso-brainstem.service -> uncapped (e.g. Orin NX / AGX Orin / dual-board).
    affinity = mod.resolve_lingtu_cpu_affinity(
        "auto",
        systemd_dir=systemd_dir,
        online_cpus=set(range(8)),
    )
    assert affinity is None

    written, removed = mod.apply_cpu_affinity_dropins(
        systemd_dir,
        ["lt-nav.service", "lt-stack.target"],
        affinity,
    )
    assert written == 0
    assert removed == 1
    assert not stale_dropin.exists()


def test_explicit_cpu_affinity_and_local_voice_env(tmp_path):
    mod = _load_module()
    systemd_dir = tmp_path / "etc-systemd"
    systemd_dir.mkdir()
    voice_env = tmp_path / "etc-lingtu" / "voice.env"

    # Without doso-voice-audio.service, voice.env is not created.
    assert mod.ensure_voice_env_file(voice_env, systemd_dir=systemd_dir) is False
    assert not voice_env.exists()

    # With co-located doso-voice-audio.service, voice.env is created once and never clobbered.
    (systemd_dir / "doso-voice-audio.service").write_text("[Unit]\n", encoding="utf-8")
    assert mod.ensure_voice_env_file(voice_env, systemd_dir=systemd_dir) is True
    assert "LINGTU_VOICE_AUDIO_URL=http://127.0.0.1:8780" in voice_env.read_text(encoding="utf-8")

    voice_env.write_text("LINGTU_VOICE_AUDIO_URL=http://127.0.0.1:9999\n", encoding="utf-8")
    assert mod.ensure_voice_env_file(voice_env, systemd_dir=systemd_dir) is False
    assert "9999" in voice_env.read_text(encoding="utf-8")

    assert (
        mod.resolve_lingtu_cpu_affinity(
            "0-2,5",
            systemd_dir=systemd_dir,
            online_cpus=set(range(8)),
        )
        == "0-2,5"
    )
    assert (
        mod.resolve_lingtu_cpu_affinity(
            "none",
            systemd_dir=systemd_dir,
            online_cpus=set(range(8)),
        )
        is None
    )
