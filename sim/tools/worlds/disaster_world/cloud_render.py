"""Offload DisasterWorld build, Cycles GPU rendering, and <30MB preview GLB export to a cloud Linux GPU (AutoDL / SSH)."""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import sys
import tarfile
import tempfile
import time
from pathlib import Path
from typing import Any

import paramiko

from .asset_prep import prepare_procedural_templates
from .lingtu_export import export_lingtu_packages
from .schema import SceneConfig

ASSET_STAMP = ".assets_v6_synced"
BLENDER_VERSION = "4.5.3"
BLENDER_URLS = (
    f"https://mirrors.aliyun.com/blender/release/Blender4.5/blender-{BLENDER_VERSION}-linux-x64.tar.xz",
    f"https://mirrors.tuna.tsinghua.edu.cn/blender/release/Blender4.5/blender-{BLENDER_VERSION}-linux-x64.tar.xz",
    f"https://download.blender.org/release/Blender4.5/blender-{BLENDER_VERSION}-linux-x64.tar.xz",
)


def _parse_ssh_target(args: argparse.Namespace) -> tuple[str, int, str]:
    """Resolve (host, port, user) from --ssh-cmd, ~/.ssh/config alias, or explicit flags."""
    host = args.host or ""
    port = args.port
    user = args.user

    if args.ssh_cmd:
        tokens = shlex.split(args.ssh_cmd)
        i = 0
        while i < len(tokens):
            tok = tokens[i]
            if tok == "-p" and i + 1 < len(tokens):
                port = int(tokens[i + 1])
                i += 2
                continue
            if tok == "-l" and i + 1 < len(tokens):
                user = tokens[i + 1]
                i += 2
                continue
            if tok != "ssh" and not tok.startswith("-"):
                if "@" in tok:
                    u_part, h_part = tok.split("@", 1)
                    user = user or u_part
                    host = h_part
                else:
                    host = tok
            i += 1

    if not host:
        raise ValueError("Provide --host or --ssh-cmd (e.g. 'ssh -p 12345 root@connect.westb.seetacloud.com').")

    if "@" in host:
        u_part, h_part = host.split("@", 1)
        user = user or u_part
        host = h_part

    ssh_cfg_path = Path.home() / ".ssh" / "config"
    if ssh_cfg_path.is_file():
        cfg = paramiko.SSHConfig()
        with ssh_cfg_path.open("r", encoding="utf-8", errors="ignore") as f:
            cfg.parse(f)
        lookup = cfg.lookup(host)
        host = lookup.get("hostname", host)
        if port is None and "port" in lookup:
            port = int(lookup["port"])
        if not user and "user" in lookup:
            user = lookup["user"]

    return host, (port or 22), (user or "root")


def _connect_ssh(host: str, port: int, user: str, password: str | None, key_file: str | None) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    kwargs: dict[str, Any] = {
        "hostname": host,
        "port": port,
        "username": user,
        "timeout": 20,
        "banner_timeout": 20,
    }
    if password:
        kwargs["password"] = password
        kwargs["allow_agent"] = False
        kwargs["look_for_keys"] = False
    elif key_file:
        kwargs["key_filename"] = key_file
    client.connect(**kwargs)
    return client


def _exec_stream(client: paramiko.SSHClient, cmd: str, check: bool = True) -> tuple[int, str]:
    """Run a remote bash command and stream stdout/stderr live."""
    _, stdout, stderr = client.exec_command(f"bash -lc {shlex.quote(cmd)}", get_pty=True)
    lines: list[str] = []
    for line in iter(stdout.readline, ""):
        text = line.rstrip("\r\n")
        lines.append(text)
        print(f"  [cloud] {text}", flush=True)
    rc = stdout.channel.recv_exit_status()
    if check and rc != 0:
        raise RuntimeError(f"Remote command failed (exit={rc}): {cmd}")
    return rc, "\n".join(lines)


def _exec_quiet(client: paramiko.SSHClient, cmd: str) -> tuple[int, str]:
    _, stdout, stderr = client.exec_command(f"bash -lc {shlex.quote(cmd)}")
    out = stdout.read().decode("utf-8", errors="replace").strip()
    err = stderr.read().decode("utf-8", errors="replace").strip()
    rc = stdout.channel.recv_exit_status()
    return rc, (out if out else err)


def _collect_used_assets(repo_root: Path, cache_dir: Path) -> list[Path]:
    """Collect only the assets actually loaded by blender_builder.py (~496MB vs 1.95GB total)."""
    tpl_path = cache_dir / "asset_templates.json"
    if not tpl_path.is_file():
        prepare_procedural_templates(repo_root, cache_dir, pbr_size=1024)
    tpl = json.loads(tpl_path.read_text(encoding="utf-8"))
    builder_src = (repo_root / "sim" / "tools" / "worlds" / "disaster_world" / "blender_builder.py").read_text(encoding="utf-8")

    files: set[Path] = set()

    def _add(p: str | None) -> None:
        if not p:
            return
        fp = Path(p)
        if fp.is_file():
            files.add(fp.resolve())
            if fp.suffix.lower() == ".gltf":
                for sib in fp.parent.rglob("*"):
                    if sib.is_file():
                        files.add(sib.resolve())
        elif fp.is_dir():
            for sib in fp.rglob("*"):
                if sib.is_file():
                    files.add(sib.resolve())

    _add(tpl.get("pbr_dir"))
    for v in tpl.get("vehicles", {}).values():
        for p in v.values():
            _add(p)
    for t in tpl.get("trees", {}).values():
        for p in t.values():
            _add(p)
    for p in tpl.get("pyro_vdbs", {}).values():
        _add(p)
    for p in tpl.get("human", {}).values():
        _add(p)
    for m in tpl.get("disaster_scans", {}).values():
        if isinstance(m, dict):
            for p in m.values():
                _add(p)
    for k, p in tpl.get("scans", {}).items():
        if k in builder_src:
            _add(p)
    for k, p in tpl.get("kits", {}).items():
        if f'"{k}"' in builder_src:
            _add(p)

    # Include cache manifests so asset_prep.py relocates them seamlessly on Linux
    for sub in ("polyhaven_disaster", "polyhaven_v6_models", "pyro_vdb"):
        mf = cache_dir / sub / "manifest.json"
        if mf.is_file():
            files.add(mf.resolve())

    repo_res = repo_root.resolve()
    return sorted(f for f in files if f.is_relative_to(repo_res))


def _sftp_put_progress(sftp: paramiko.SFTPClient, local_path: Path, remote_path: str, label: str) -> None:
    total = local_path.stat().st_size
    last_pct = [-1]
    t0 = time.monotonic()

    def _cb(done: int, tot: int) -> None:
        pct = int(done * 100 / max(tot, 1))
        if pct >= last_pct[0] + 10 or done == tot:
            last_pct[0] = pct
            mb_s = (done / 1e6) / max(time.monotonic() - t0, 0.01)
            print(f"  [upload] {label}: {pct:3d}% ({done/1e6:.1f}/{tot/1e6:.1f} MB, {mb_s:.1f} MB/s)", flush=True)

    sftp.put(str(local_path), remote_path, callback=_cb)


def _sftp_get_progress(sftp: paramiko.SFTPClient, remote_path: str, local_path: Path, label: str) -> None:
    local_path.parent.mkdir(parents=True, exist_ok=True)
    last_pct = [-1]
    t0 = time.monotonic()

    def _cb(done: int, tot: int) -> None:
        pct = int(done * 100 / max(tot, 1))
        if pct >= last_pct[0] + 20 or done == tot:
            last_pct[0] = pct
            mb_s = (done / 1e6) / max(time.monotonic() - t0, 0.01)
            print(f"  [download] {label}: {pct:3d}% ({done/1e6:.1f}/{tot/1e6:.1f} MB, {mb_s:.1f} MB/s)", flush=True)

    sftp.get(remote_path, str(local_path), callback=_cb)


def _bootstrap_remote_blender(client: paramiko.SSHClient, remote_root: str) -> str:
    """Ensure headless Blender 4.5 LTS and minimal X11/GL shared libs exist on the cloud GPU."""
    blender_dir = f"{remote_root}/blender-4.5"
    blender_bin = f"{blender_dir}/blender"
    rc, ver = _exec_quiet(client, f"test -x {shlex.quote(blender_bin)} && {shlex.quote(blender_bin)} --version | head -n 1")
    if rc == 0 and "Blender 4.5" in ver:
        print(f"[2/6] Cloud Blender ready: {ver}", flush=True)
        return blender_bin

    print(f"[2/6] Installing headless Blender {BLENDER_VERSION} LTS on cloud GPU (one-time)...", flush=True)
    urls_bash = " ".join(shlex.quote(u) for u in BLENDER_URLS)
    install_script = f"""
set -e
mkdir -p {shlex.quote(remote_root)}
if [ -f /etc/network_turbo ]; then source /etc/network_turbo || true; fi
TAR_PATH={shlex.quote(remote_root)}/blender.tar.xz
if [ ! -s "$TAR_PATH" ]; then
  for url in {urls_bash}; do
    echo "Downloading $url ..."
    if curl -fL --retry 2 --connect-timeout 15 -o "$TAR_PATH" "$url"; then
      break
    fi
    rm -f "$TAR_PATH"
  done
fi
test -s "$TAR_PATH"
rm -rf {shlex.quote(blender_dir)}
mkdir -p {shlex.quote(blender_dir)}
tar -xf "$TAR_PATH" --strip-components=1 -C {shlex.quote(blender_dir)}
rm -f "$TAR_PATH"
if ldd {shlex.quote(blender_bin)} | grep -q "not found"; then
  echo "Installing minimal Blender headless libs..."
  apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends \
    libx11-6 libxi6 libxrender1 libxxf86vm1 libxfixes3 libgl1 libsm6 libxkbcommon0 libgomp1 >/dev/null
fi
{shlex.quote(blender_bin)} --version | head -n 1
"""
    _exec_stream(client, install_script, check=True)
    return blender_bin


def _sync_code_and_assets(
    client: paramiko.SSHClient,
    repo_root: Path,
    remote_repo: str,
    force_assets: bool,
) -> None:
    sftp = client.open_sftp()
    try:
        # 1. Always sync lightweight Python code (~60 KB, <1s)
        print("[3/6] Syncing disaster_world Python scripts to cloud...", flush=True)
        _exec_quiet(client, f"mkdir -p {shlex.quote(remote_repo)}")
        with tempfile.TemporaryDirectory() as td:
            code_tar = Path(td) / "code.tar.gz"
            with tarfile.open(code_tar, "w:gz") as tf:
                pkg_dir = repo_root / "sim" / "tools" / "worlds" / "disaster_world"
                for pyf in sorted(pkg_dir.glob("*.py")):
                    tf.add(pyf, arcname=pyf.relative_to(repo_root).as_posix())
            remote_code_tar = f"{remote_repo}/_code.tar.gz"
            _sftp_put_progress(sftp, code_tar, remote_code_tar, "code")
        _exec_quiet(client, f"tar -xzf {shlex.quote(remote_code_tar)} -C {shlex.quote(remote_repo)} && rm -f {shlex.quote(remote_code_tar)}")

        # 2. One-time asset bundle sync (skipped on all subsequent runs!)
        stamp_path = f"{remote_repo}/{ASSET_STAMP}"
        rc_stamp, _ = _exec_quiet(client, f"test -f {shlex.quote(stamp_path)}")
        if rc_stamp == 0 and not force_assets:
            print("[4/6] Cloud asset cache already synced (0 MB upload)!", flush=True)
            return

        cache_dir = repo_root / "sim" / "output" / "disaster_world" / "_asset_cache"
        used_files = _collect_used_assets(repo_root, cache_dir)
        total_mb = sum(f.stat().st_size for f in used_files) / 1e6
        print(f"[4/6] Packing {len(used_files)} used assets ({total_mb:.1f} MB) for one-time cloud upload...", flush=True)
        with tempfile.TemporaryDirectory() as td:
            # Uncompressed tar: JPG/GLB/VDB are already compressed, so packing takes ~2s instead of 60s.
            asset_tar = Path(td) / "assets.tar"
            with tarfile.open(asset_tar, "w") as tf:
                for fp in used_files:
                    tf.add(fp, arcname=fp.relative_to(repo_root).as_posix())
            remote_asset_tar = f"{remote_repo}/_assets.tar"
            _sftp_put_progress(sftp, asset_tar, remote_asset_tar, "assets (one-time)")
        print("      Extracting assets on cloud NVMe...", flush=True)
        _exec_stream(
            client,
            f"tar -xf {shlex.quote(remote_asset_tar)} -C {shlex.quote(remote_repo)} "
            f"&& rm -f {shlex.quote(remote_asset_tar)} && date > {shlex.quote(stamp_path)}",
            check=True,
        )
    finally:
        sftp.close()


def _download_results(
    client: paramiko.SSHClient,
    remote_out: str,
    local_out: Path,
) -> dict[str, Any]:
    """Pull back only Cycles PNGs, <30MB preview GLB, plan.json, damage_map.svg, and build_meta.json."""
    print("[6/6] Downloading cloud renders & lightweight preview GLB...", flush=True)
    local_out.mkdir(parents=True, exist_ok=True)
    local_cycles = local_out / "cycles_renders"
    local_cycles.mkdir(parents=True, exist_ok=True)

    sftp = client.open_sftp()
    try:
        for fname in ("plan.json", "damage_map.svg", "build_meta.json", "scene_preview.glb"):
            rpath = f"{remote_out}/{fname}"
            try:
                sftp.stat(rpath)
            except FileNotFoundError:
                continue
            _sftp_get_progress(sftp, rpath, local_out / fname, fname)

        r_cycles = f"{remote_out}/cycles_renders"
        try:
            pngs = sorted(f for f in sftp.listdir(r_cycles) if f.lower().endswith(".png"))
        except FileNotFoundError:
            pngs = []
        downloaded_pngs: list[str] = []
        for fn in pngs:
            dst = local_cycles / fn
            _sftp_get_progress(sftp, f"{r_cycles}/{fn}", dst, f"cycles/{fn}")
            downloaded_pngs.append(str(dst.resolve()))
    finally:
        sftp.close()

    # Rewrite remote paths in build_meta.json to point cleanly to local files
    meta_path = local_out / "build_meta.json"
    build_meta = json.loads(meta_path.read_text(encoding="utf-8"))
    preview_local = local_out / "scene_preview.glb"
    if preview_local.is_file():
        build_meta["preview_glb_path"] = str(preview_local.resolve())
        build_meta["preview_glb_bytes"] = preview_local.stat().st_size
        build_meta["glb_path"] = str(preview_local.resolve())
        build_meta["glb_bytes"] = preview_local.stat().st_size
    build_meta["cycles_renders"] = downloaded_pngs
    meta_path.write_text(json.dumps(build_meta, indent=2), encoding="utf-8")
    return build_meta


def main() -> None:
    ap = argparse.ArgumentParser(description="Run DisasterWorld build + Cycles GPU rendering 100% on a cloud SSH GPU.")
    ap.add_argument("--ssh-cmd", type=str, default=None, help="AutoDL SSH command verbatim, e.g. 'ssh -p 12345 root@connect.westb.seetacloud.com'")
    ap.add_argument("--host", type=str, default=None, help="SSH host or ~/.ssh/config alias")
    ap.add_argument("--port", type=int, default=None, help="SSH port (default 22 or from ~/.ssh/config)")
    ap.add_argument("--user", type=str, default=None, help="SSH username (default root)")
    ap.add_argument("--password", type=str, default=os.environ.get("CLOUD_SSH_PASSWORD"), help="SSH password (or env CLOUD_SSH_PASSWORD)")
    ap.add_argument("--key-file", type=str, default=None, help="SSH private key path")
    ap.add_argument("--remote-dir", type=str, default=None, help="Remote workspace dir (auto-uses /root/autodl-tmp if present)")
    ap.add_argument("--force-sync-assets", action="store_true", help="Re-upload the asset cache bundle")
    ap.add_argument("--cycles-samples", type=int, default=48)
    ap.add_argument("--disaster", choices=["earthquake", "fire", "hurricane", "tornado"], default="earthquake")
    ap.add_argument("--locality", choices=["urban", "suburban"], default="urban")
    ap.add_argument("--level", type=int, choices=[0, 1, 2, 3], default=3)
    ap.add_argument("--seed", type=int, default=20261224)
    ap.add_argument("--survivors", type=int, default=48)
    ap.add_argument("--secondary-fire", action="store_true", default=True)
    ap.add_argument("--with-usdc", action="store_true", help="Also build geometry.usdc on the cloud disk")
    ap.add_argument("--no-lingtu-package", action="store_true")
    args = ap.parse_args()

    host, port, user = _parse_ssh_target(args)
    repo_root = Path(__file__).resolve().parents[4]
    cfg = SceneConfig(
        disaster=args.disaster,
        locality=args.locality,
        level=args.level,
        seed=args.seed,
        survivor_count=args.survivors,
        secondary_fire=args.secondary_fire,
    )
    world_slug = cfg.world_slug()
    local_out = repo_root / "sim" / "output" / "disaster_world" / world_slug

    print(f"[1/6] Connecting to cloud GPU {user}@{host}:{port}...", flush=True)
    client = _connect_ssh(host, port, user, args.password, args.key_file)
    try:
        rc_gpu, gpu_info = _exec_quiet(client, "nvidia-smi --query-gpu=name,memory.total,memory.free --format=csv,noheader")
        if rc_gpu != 0 or not gpu_info:
            raise RuntimeError(f"No NVIDIA GPU detected on {host}: {gpu_info}")
        print(f"      Cloud GPU: {gpu_info}", flush=True)

        if args.remote_dir:
            remote_root = args.remote_dir.rstrip("/")
        else:
            _, chosen = _exec_quiet(
                client,
                "avail_tmp=$(df -k /root/autodl-tmp 2>/dev/null | awk 'NR==2{print $4}'); "
                "avail_home=$(df -k \"$HOME\" 2>/dev/null | awk 'NR==2{print $4}'); "
                "if [ -d /root/autodl-tmp ] && [ \"${avail_tmp:-0}\" -ge \"${avail_home:-0}\" ]; then "
                "echo /root/autodl-tmp/lingtu_disaster; else echo \"$HOME/lingtu_disaster\"; fi",
            )
            remote_root = chosen.strip() or "/root/lingtu_disaster"
        print(f"      Remote workspace: {remote_root}", flush=True)

        blender_bin = _bootstrap_remote_blender(client, remote_root)
        remote_repo = f"{remote_root}/repo"
        _sync_code_and_assets(client, repo_root, remote_repo, args.force_sync_assets)

        print(f"[5/6] Running Blender + Cycles GPU ({args.cycles_samples} spp) + <30MB Preview GLB on cloud...", flush=True)
        remote_out = f"{remote_repo}/sim/output/disaster_world/{world_slug}"
        cli_flags = [
            "python3", "-m", "sim.tools.worlds.disaster_world.cli",
            "--disaster", args.disaster,
            "--locality", args.locality,
            "--level", str(args.level),
            "--seed", str(args.seed),
            "--survivors", str(args.survivors),
            "--render-cycles",
            "--cycles-samples", str(args.cycles_samples),
            "--preview-glb",
            "--skip-full-glb",
            "--no-lingtu-package",
            "--blender", blender_bin,
        ]
        if args.secondary_fire:
            cli_flags.append("--secondary-fire")
        if not args.with_usdc:
            cli_flags.append("--skip-usdc")
        t_start = time.monotonic()
        run_cmd = f"cd {shlex.quote(remote_repo)} && {' '.join(shlex.quote(x) for x in cli_flags)}"
        _exec_stream(client, run_cmd, check=True)
        print(f"      Cloud GPU job finished in {time.monotonic() - t_start:.1f}s!", flush=True)

        build_meta = _download_results(client, remote_out, local_out)
    finally:
        client.close()

    if not args.no_lingtu_package:
        plan = json.loads((local_out / "plan.json").read_text(encoding="utf-8"))
        paths = export_lingtu_packages(plan, build_meta, repo_root)
        print(f"      Synced LingTu WorldPackage:    {paths['world_dir']}", flush=True)
        print(f"      Synced LingTu ScenarioPackage: {paths['scenario_dir']}", flush=True)

    print(
        f"CLOUD_RENDER_DONE pngs={len(build_meta.get('cycles_renders', []))} "
        f"preview_glb={build_meta.get('preview_glb_bytes', 0)/1e6:.2f}MB out={local_out}",
        flush=True,
    )


if __name__ == "__main__":
    main()
