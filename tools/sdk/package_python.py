"""Build the standalone Python SDK from the authoritative runtime sources."""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = ROOT / "sdk" / "python"
SOURCE = ROOT / "src" / "lingtu"


def stage_source(build_root: Path) -> Path:
    stage = build_root.resolve() / "python"
    if stage.exists():
        stage.resolve().relative_to(build_root.resolve())
        shutil.rmtree(stage)
    package = stage / "src" / "lingtu"
    package.mkdir(parents=True)
    shutil.copy2(SOURCE / "__init__.py", package / "__init__.py")
    shutil.copytree(
        SOURCE / "sdk",
        package / "sdk",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "tests"),
    )
    sdk_version_file = ROOT / "sdk" / "VERSION"
    if not sdk_version_file.is_file():
        raise ValueError(f"SDK version file missing: {sdk_version_file}")
    sdk_version = sdk_version_file.read_text(encoding="utf-8").splitlines()[0].strip()
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+(?:-[0-9A-Za-z.-]+)?(?:\+[0-9A-Za-z.-]+)?", sdk_version):
        raise ValueError(f"sdk/VERSION must be valid SemVer, got: {sdk_version!r}")
    metadata = (TEMPLATE / "pyproject.toml.in").read_text(encoding="utf-8")
    (stage / "pyproject.toml").write_text(metadata.replace("@VERSION@", sdk_version), encoding="utf-8")
    shutil.copy2(TEMPLATE / "README.md", stage / "README.md")
    return stage


def build_package(build_root: Path) -> Path:
    stage = stage_source(build_root)
    distribution = build_root.resolve() / "dist"
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys\n"
            "from setuptools.build_meta import build_sdist, build_wheel\n"
            "destination = sys.argv[1]\n"
            "build_sdist(destination)\n"
            "build_wheel(destination)\n",
            str(distribution),
        ],
        cwd=stage,
        check=True,
    )
    return distribution


if __name__ == "__main__":
    output = build_package(ROOT / "build" / "sdk")
    print(f"SDK wheel and source archive written to {output}")
