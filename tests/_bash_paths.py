"""Fast cached Windows-to-Bash path conversion for shell contract tests."""

from __future__ import annotations

import os
import shutil
import subprocess
from functools import lru_cache
from pathlib import Path

import pytest


@lru_cache(maxsize=1)
def _windows_bash_flavor() -> str:
    """Probe the active ``bash`` path style once per process (``cyg``, ``wsl``, or ``none``)."""
    if shutil.which("bash") is None:
        return "none"
    res = subprocess.run(
        [
            "bash",
            "-c",
            "if command -v cygpath >/dev/null 2>&1; then echo cyg; "
            "elif command -v wslpath >/dev/null 2>&1; then echo wsl; "
            "else echo none; fi",
        ],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
        encoding="utf-8",
        errors="ignore",
    )
    if res.returncode != 0:
        return "none"
    return res.stdout.strip() or "none"


def to_bash_path(path: Path, *, require_wsl: bool = False) -> str:
    """Convert *path* to the active Bash flavor without spawning a login shell per path."""
    if os.name != "nt":
        return str(path)
    flavor = _windows_bash_flavor()
    if flavor == "none" or (require_wsl and flavor != "wsl"):
        pytest.skip("bash with cygpath or wslpath is required")
    resolved = path.resolve()
    posix = resolved.as_posix()
    if len(posix) >= 2 and posix[1] == ":":
        drive = posix[0].lower()
        rest = posix[2:]
        return f"/{drive}{rest}" if flavor == "cyg" else f"/mnt/{drive}{rest}"
    return posix
