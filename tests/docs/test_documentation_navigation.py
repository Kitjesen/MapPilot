"""Regression checks for LingTu's maintained handbook."""

from __future__ import annotations

import re
from pathlib import Path
from urllib.parse import unquote

from tools.validate.validate_docs import _is_external_evidence_link

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
DOCS_ROOT = REPOSITORY_ROOT / "docs"

DOCUMENT_NAMES = (
    "README.md",
    "product.md",
    "getting-started.md",
    "architecture.md",
    "runtime.md",
    "simulation.md",
    "development.md",
    "operations.md",
    "api.md",
    "testing.md",
    "roadmap.md",
)
CURATED_PAGES = tuple(DOCS_ROOT / name for name in DOCUMENT_NAMES)
SUPPORT_DOCUMENT_NAMES = ("customer-deployment.md", "error-codes.md")

MARKDOWN_LINK = re.compile(r"(?<!!)\[[^\]]*\]\(([^)]+)\)")
FIELD_ENDPOINT = re.compile(
    r"\b(?!127\.0\.0\.1\b)(?:\d{1,3}\.){3}\d{1,3}\b|\bnatapp\b",
    re.IGNORECASE,
)
UNCLOSED_CODE_LINK = re.compile(r"\[[^\]\n]*`\([^\)\n]+\)")


def _local_link_path(source: Path, target: str) -> Path | None:
    """Return the target for a relative Markdown link, if it is local."""

    target = unquote(target.strip().strip("<>"))
    target = target.partition("#")[0]
    if not target or "://" in target or target.startswith(("mailto:", "tel:")):
        return None
    return (source.parent / target).resolve()


def _has_exact_local_path_case(source: Path, target: str) -> bool:
    """Check link spelling component-by-component on case-insensitive hosts."""

    target = unquote(target.strip().strip("<>"))
    target = target.partition("#")[0]
    if not target or "://" in target or target.startswith(("mailto:", "tel:")):
        return True

    current = source.parent
    for component in Path(target).parts:
        if component in ("", "."):
            continue
        if component == "..":
            current = current.parent
            continue
        if not current.is_dir() or component not in {entry.name for entry in current.iterdir()}:
            return False
        current /= component
    return True


def test_documentation_tree_contains_only_maintained_handbook_pages() -> None:
    expected = {f"docs/{name}" for name in (*DOCUMENT_NAMES, *SUPPORT_DOCUMENT_NAMES)}
    actual = {
        path.relative_to(REPOSITORY_ROOT).as_posix()
        for path in DOCS_ROOT.glob("*.md")
    }

    assert actual == expected
    assert all(path.parent == DOCS_ROOT for path in CURATED_PAGES)


def test_curated_documentation_links_resolve() -> None:
    missing: list[str] = []
    case_mismatches: list[str] = []
    for source in CURATED_PAGES:
        for target in MARKDOWN_LINK.findall(source.read_text(encoding="utf-8")):
            local_target = _local_link_path(source, target)
            if local_target is not None and _is_external_evidence_link(local_target):
                continue
            if local_target is not None and not local_target.exists():
                missing.append(
                    f"{source.relative_to(REPOSITORY_ROOT).as_posix()} -> {target}"
                )
            elif local_target is not None and not _has_exact_local_path_case(source, target):
                case_mismatches.append(
                    f"{source.relative_to(REPOSITORY_ROOT).as_posix()} -> {target}"
                )

    assert not missing, "broken curated documentation links:\n" + "\n".join(missing)
    assert not case_mismatches, "case-mismatched curated documentation links:\n" + "\n".join(case_mismatches)


def test_curated_documentation_pages_have_reader_metadata() -> None:
    required_markers = ("**Status:**", "**Audience:**", "**Runs on:**")

    for source in CURATED_PAGES:
        text = source.read_text(encoding="utf-8")
        assert text.startswith("# "), f"{source.relative_to(REPOSITORY_ROOT)} needs one H1 title"
        for marker in required_markers:
            assert marker in text, (
                f"{source.relative_to(REPOSITORY_ROOT)} is missing reader metadata: {marker}"
            )


def test_curated_documentation_does_not_embed_field_endpoints() -> None:
    leaked: list[str] = []
    for source in CURATED_PAGES:
        match = FIELD_ENDPOINT.search(source.read_text(encoding="utf-8"))
        if match:
            leaked.append(f"{source.relative_to(REPOSITORY_ROOT).as_posix()}: {match.group(0)}")

    assert not leaked, (
        "curated public documentation must use a target placeholder rather than a field endpoint:\n"
        + "\n".join(leaked)
    )


def test_curated_documentation_has_no_unclosed_code_links() -> None:
    malformed: list[str] = []
    for source in CURATED_PAGES:
        for line_number, line in enumerate(source.read_text(encoding="utf-8").splitlines(), start=1):
            if UNCLOSED_CODE_LINK.search(line):
                malformed.append(f"{source.relative_to(REPOSITORY_ROOT).as_posix()}:{line_number}: {line}")

    assert not malformed, "malformed inline Markdown links:\n" + "\n".join(malformed)


def test_curated_documentation_has_no_trailing_whitespace() -> None:
    trailing: list[str] = []
    for source in CURATED_PAGES:
        for line_number, line in enumerate(source.read_text(encoding="utf-8").splitlines(), start=1):
            if line.rstrip() != line:
                trailing.append(f"{source.relative_to(REPOSITORY_ROOT).as_posix()}:{line_number}")

    assert not trailing, "trailing whitespace in curated documentation:\n" + "\n".join(trailing)


def test_curated_documentation_has_no_replacement_characters() -> None:
    corrupted = [
        source.relative_to(REPOSITORY_ROOT).as_posix()
        for source in CURATED_PAGES
        if "\ufffd" in source.read_text(encoding="utf-8")
    ]

    assert not corrupted, "replacement characters in curated documentation:\n" + "\n".join(corrupted)
