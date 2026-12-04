"""Tests for the bidirectional Overleaf <-> cmd_framework paper sync pipeline."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sync_paper


def _git(cwd: Path, *args: str) -> str:
    res = subprocess.run(["git", *args], cwd=cwd, text=True, capture_output=True, check=True)
    return res.stdout.strip()


def test_parse_and_strip_bib_entries() -> None:
    text = """
@comment{ignore me}
@inproceedings{alpha2024,
  author  = {Doe, Jane},
  title   = {{Nested} Braces {Title}},
  url     = {https://example.com/paper},
  doi     = {10.1000/test},
  year    = {2024},
}
"""
    entries = sync_paper.parse_bib(text)
    assert [e.key for e in entries] == ["alpha2024"]
    stripped = sync_paper.strip_bib_fields(entries[0].raw)
    assert "url" not in stripped.lower()
    assert "doi" not in stripped.lower()
    assert "{{Nested} Braces {Title}}" in stripped
    assert stripped.splitlines()[-2].rstrip().endswith("{2024}")


def test_bidirectional_bib_sync_preserves_existing_and_strips_forward(tmp_path: Path) -> None:
    lit = tmp_path / "lit.bib"
    ms = tmp_path / "references.bib"
    lit.write_text(
        "@article{local2025,\n  author = {A},\n  title = {Local},\n  year = {2025},\n  url = {https://x.test}\n}\n",
        encoding="utf-8",
    )
    ms.write_text(
        "@inproceedings{overleaf2026,\n  author = {B},\n  title = {Overleaf},\n  year = {2026}\n}\n",
        encoding="utf-8",
    )

    rev = sync_paper.sync_bib_entries(ms, lit, strip_urls=False)
    assert rev == ["overleaf2026"]
    assert sync_paper.sync_bib_entries(ms, lit, strip_urls=False) == []

    fwd = sync_paper.sync_bib_entries(lit, ms, strip_urls=True)
    assert fwd == ["local2025"]
    ms_text = ms.read_text(encoding="utf-8")
    assert "overleaf2026" in ms_text
    assert "local2025" in ms_text
    assert "https://x.test" not in ms_text


def test_audit_manuscript_detects_missing_and_forbidden(tmp_path: Path) -> None:
    ms = tmp_path / "ms"
    (ms / "sections").mkdir(parents=True)
    (ms / "figures").mkdir()
    (ms / "figures" / "ok.png").write_bytes(b"png")
    (ms / "main.tex").write_text("\\input{sections/01_intro}\n\\bibliography{references}\n", encoding="utf-8")
    (ms / "sections" / "01_intro.tex").write_text(
        "% Commented Study 1 2R-DD should be ignored\n"
        "In Study 2 we cite~\\citep{known2020,missingBib}.\n"
        "\\includegraphics{missing.pdf}\n"
        "\\includegraphics{ok.png}\n",
        encoding="utf-8",
    )
    (ms / "sections" / "table_tasks.tex").write_text("% generated\nStudy 3 C1\n", encoding="utf-8")
    (ms / "references.bib").write_text("@article{known2020,\n  title={Known}\n}\n", encoding="utf-8")
    lit = tmp_path / "lit.bib"
    lit.write_text("@article{known2020,\n  title={Known},\n  url={https://k.test}\n}\n", encoding="utf-8")

    report = sync_paper.audit_manuscript(ms, lit_bib=lit, cmd_root=tmp_path)
    assert not report.ok
    assert report.missing_from_manuscript_bib == ["missingBib"]
    assert report.missing_from_lit_bib == []
    assert report.missing_assets == ["01_intro.tex: missing graphic missing.pdf"]
    assert len(report.prose_warnings) == 1
    assert "01_intro.tex:2" in report.prose_warnings[0]


def test_git_bidirectional_pull_rebase_with_overleaf_bare_remote(tmp_path: Path) -> None:
    remote = tmp_path / "remote.git"
    subprocess.run(["git", "init", "--bare", str(remote)], check=True)

    # Seed local clone (explicitly branch 'main') and a simulated Overleaf clone.
    local_ms = tmp_path / "local_ms"
    subprocess.run(["git", "clone", str(remote), str(local_ms)], check=True)
    _git(local_ms, "checkout", "-b", "main")
    _git(local_ms, "config", "user.email", "test@example.com")
    _git(local_ms, "config", "user.name", "Test")
    (local_ms / "sections").mkdir()
    (local_ms / "figures").mkdir()
    (local_ms / "main.tex").write_text("\\input{sections/01_intro}\n", encoding="utf-8")
    (local_ms / "sections" / "01_intro.tex").write_text("Initial text \\cite{base2020}.\n", encoding="utf-8")
    (local_ms / "references.bib").write_text("@article{base2020,\n  title={Base}\n}\n", encoding="utf-8")
    _git(local_ms, "add", ".")
    _git(local_ms, "commit", "-m", "initial")
    _git(local_ms, "push", "-u", "origin", "main")

    overleaf_clone = tmp_path / "overleaf_clone"
    subprocess.run(["git", "clone", "-b", "main", str(remote), str(overleaf_clone)], check=True)
    _git(overleaf_clone, "config", "user.email", "overleaf@example.com")
    _git(overleaf_clone, "config", "user.name", "Overleaf")
    (overleaf_clone / "sections" / "01_intro.tex").write_text(
        "Overleaf revised text \\cite{base2020,added2026}.\n", encoding="utf-8"
    )
    (overleaf_clone / "references.bib").write_text(
        "@article{base2020,\n  title={Base}\n}\n\n@article{added2026,\n  title={Added on Overleaf}\n}\n",
        encoding="utf-8",
    )
    _git(overleaf_clone, "add", ".")
    _git(overleaf_clone, "commit", "-m", "overleaf edit")
    _git(overleaf_clone, "push", "origin", "main")

    lit = tmp_path / "lit.bib"
    lit.write_text("@article{base2020,\n  title={Base}\n}\n", encoding="utf-8")
    added = sync_paper.pull_overleaf(local_ms, do_git=True, do_bib=True, lit_bib=lit)

    assert added == ["added2026"]
    assert "Overleaf revised text" in (local_ms / "sections" / "01_intro.tex").read_text(encoding="utf-8")
    assert "added2026" in lit.read_text(encoding="utf-8")

    # Simulate a local generated figure + lit_review bib addition pushed back to Overleaf/remote.
    (local_ms / "figures" / "fig_generated.png").write_bytes(b"png")
    (local_ms / "sections" / "01_intro.tex").write_text(
        "Overleaf revised text \\cite{base2020,added2026,localonly2025}.\n\\includegraphics{fig_generated.png}\n",
        encoding="utf-8",
    )
    lit.write_text(
        lit.read_text(encoding="utf-8")
        + "\n@article{localonly2025,\n  title={Local Only},\n  url={https://local.test}\n}\n",
        encoding="utf-8",
    )
    report = sync_paper.push_to_overleaf(
        local_ms,
        targets=None,
        do_git=True,
        sync_bib_forward=True,
        git_push=True,
        commit_msg="sync generated assets",
        lit_bib=lit,
    )
    assert report.ok
    assert "https://local.test" not in (local_ms / "references.bib").read_text(encoding="utf-8")
    assert "localonly2025" in (local_ms / "references.bib").read_text(encoding="utf-8")
    _git(overleaf_clone, "pull", "--rebase", "origin", "main")
    assert (overleaf_clone / "figures" / "fig_generated.png").exists()
