#!/usr/bin/env python3
"""Bidirectional sync between cmd_framework/paper/ and the Overleaf manuscript repo.

Overleaf (../ContactCentricDesign-RSS2027, synced via GitHub) owns LaTeX prose
(main.tex, sections/0*.tex) and Overleaf BibTeX additions.
cmd_framework/paper/ owns generated figures, generated LaTeX tables
(sections/table_*.tex), verified literature metadata (lit_review/refs.bib),
and SSoT consistency (paper-rss/writing-rules.md, paper-rss/).

Commands:
    python paper-rss/scripts/sync_paper.py status [--fetch]
    python paper-rss/scripts/sync_paper.py pull   [--no-git] [--no-bib]
    python paper-rss/scripts/sync_paper.py push   [--build TARGETS...] [--sync-bib] [--no-git] [--git-push -m MSG]
    python paper-rss/scripts/sync_paper.py audit
"""

from __future__ import annotations

import argparse
import dataclasses
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PAPER = ROOT / "paper-rss"
LIT_BIB = PAPER / "lit_review" / "refs.bib"
DEFAULT_MANUSCRIPT = ROOT.parent / "ContactCentricDesign-RSS2027"
CONDA_CMD_PYTHON = Path("/home/dk/miniconda3/envs/cmd/bin/python")

FIGURE_SCRIPTS = {
    "fig1": ("fig_cad.py", []),
    "fig2": ("fig_paper.py", ["fig2"]),
    "fig3": ("fig_paper.py", ["fig3"]),
    "fig4": ("fig_paper.py", ["fig4"]),
    "fig5": ("fig_paper.py", ["fig5"]),
    "protocols": ("fig_paper.py", ["protocols"]),
    "table": ("fig_paper.py", ["table"]),
}
ALL_BUILD_TARGETS = ("fig1", "fig2", "fig3", "fig4", "fig5", "table")
DEFAULT_COMMIT_MSG = "Sync paper figures, tables, and references"

FORBIDDEN_SSOT_PATTERNS: tuple[tuple[str, str], ...] = (
    ("Study label (use prose / Sec./Fig.)", r"\bStudy\s+[0-4]\b"),
    ("SSoT label C1/C2 (write claim in words)", r"\bC[12](?:\.[1-4])?\b"),
    ("SSoT hypothesis label H1-H5", r"\bH[1-5]\b"),
    ("Codebase joint name 2R-DD / 2R-remote", r"\b(?:2R-DD|2R-remote)\b"),
    ("Codebase term D_c / D_s / RCT", r"\b(?:D_c|D_s|RCT)\b"),
    ("Unresolved TODO macro", r"\\todo\{"),
)
PROSE_ALLOWED_COMMENT_PREFIXES = ("%",)
GENERATED_TABLES = frozenset({"table_tasks.tex", "table_robust.tex"})
STRIPPED_BIB_FIELDS = frozenset({"url", "doi", "urldate", "eprint", "archiveprefix", "primaryclass", "abstract"})


@dataclasses.dataclass(frozen=True)
class BibEntry:
    key: str
    raw: str


@dataclasses.dataclass
class AuditReport:
    cited_keys: list[str]
    missing_from_manuscript_bib: list[str]
    missing_from_lit_bib: list[str]
    missing_assets: list[str]
    pdf_issues: list[str]
    prose_warnings: list[str]
    manuscript_dirty: list[str]
    cmd_dirty: list[str]

    @property
    def ok(self) -> bool:
        return not (self.missing_from_manuscript_bib or self.missing_assets or self.pdf_issues)


def parse_bib(text: str) -> list[BibEntry]:
    """Parse balanced-brace BibTeX entries in source order."""

    entries: list[BibEntry] = []
    i, n = 0, len(text)
    while i < n:
        at = text.find("@", i)
        if at == -1:
            break
        brace = text.find("{", at)
        if brace == -1:
            break
        header = text[at + 1 : brace].strip().lower()
        if header in ("comment", "preamble", "string"):
            # Advance past balanced braces even for @comment/@preamble/@string.
            depth = 1
            j = brace + 1
            while j < n and depth > 0:
                if text[j] == "{":
                    depth += 1
                elif text[j] == "}":
                    depth -= 1
                j += 1
            i = j
            continue
        comma = text.find(",", brace + 1)
        if comma == -1:
            break
        key = text[brace + 1 : comma].strip()
        depth = 1
        j = brace + 1
        while j < n and depth > 0:
            if text[j] == "{":
                depth += 1
            elif text[j] == "}":
                depth -= 1
            j += 1
        if depth != 0:
            raise ValueError(f"Unclosed BibTeX entry for key {key!r}")
        entries.append(BibEntry(key=key, raw=text[at:j].strip()))
        i = j
    return entries


def strip_bib_fields(raw_entry: str, fields_to_strip: frozenset[str] = STRIPPED_BIB_FIELDS) -> str:
    """Remove specified BibTeX fields (e.g. url/doi) from a single entry for page-limited submission."""

    lines = raw_entry.splitlines()
    kept: list[str] = []
    skip_depth = 0
    for line in lines:
        if skip_depth > 0:
            skip_depth += line.count("{") - line.count("}")
            continue
        m = re.match(r"^\s*([A-Za-z0-9_-]+)\s*=", line)
        if m and m.group(1).lower() in fields_to_strip:
            delta = line.count("{") - line.count("}")
            if delta > 0:
                skip_depth = delta
            continue
        kept.append(line)
    # Clean trailing comma before final closing brace.
    for idx in range(len(kept) - 1, 0, -1):
        if kept[idx].strip() == "}":
            kept[idx - 1] = re.sub(r",\s*$", "", kept[idx - 1])
            break
    return "\n".join(kept)


def sync_bib_entries(src_bib: Path, dst_bib: Path, *, strip_urls: bool = False, dry_run: bool = False) -> list[str]:
    """Append entries present in ``src_bib`` but absent from ``dst_bib``; returns added keys."""

    src_entries = parse_bib(src_bib.read_text(encoding="utf-8"))
    dst_text = dst_bib.read_text(encoding="utf-8") if dst_bib.exists() else ""
    dst_keys = {entry.key for entry in parse_bib(dst_text)}
    added: list[BibEntry] = []
    for entry in src_entries:
        if entry.key not in dst_keys:
            raw = strip_bib_fields(entry.raw) if strip_urls else entry.raw
            added.append(BibEntry(key=entry.key, raw=raw))
            dst_keys.add(entry.key)
    if added and not dry_run:
        sep = "\n\n" if dst_text.strip() else ""
        dst_bib.write_text(dst_text.rstrip() + sep + "\n\n".join(e.raw for e in added) + "\n", encoding="utf-8")
    return [e.key for e in added]


def _run(cmd: list[str], cwd: Path, *, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=cwd, text=True, capture_output=True, check=check)


def _git_status_lines(repo: Path) -> list[str]:
    res = _run(["git", "status", "-s"], cwd=repo)
    return [line for line in res.stdout.splitlines() if line.strip()]


def collect_tex_files(ms: Path) -> list[Path]:
    files = [ms / "main.tex"] if (ms / "main.tex").exists() else []
    files.extend(sorted((ms / "sections").glob("*.tex")) if (ms / "sections").exists() else [])
    return files


def extract_citations(tex_files: list[Path]) -> list[str]:
    keys: set[str] = set()
    for path in tex_files:
        text = _strip_tex_comments(path.read_text(encoding="utf-8"))
        for group in re.findall(r"\\cite[tp]?\*?(?:\[[^\]]*\])*\{([^}]+)\}", text):
            keys.update(k.strip() for k in group.split(",") if k.strip())
    return sorted(keys)


def _strip_tex_comments(text: str) -> str:
    return "\n".join(re.sub(r"(?<!\\)%.*$", "", line) for line in text.splitlines())


def extract_asset_refs(ms: Path, tex_files: list[Path]) -> tuple[list[Path], list[str]]:
    """Return existing PDF figure paths referenced and any missing image/input paths."""

    pdf_figures: set[Path] = set()
    missing: list[str] = []
    for path in tex_files:
        text = _strip_tex_comments(path.read_text(encoding="utf-8"))
        for inc in re.findall(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}", text):
            cand = ms / "figures" / inc if not (ms / inc).exists() else ms / inc
            if not cand.exists() and cand.suffix == "":
                for ext in (".pdf", ".png", ".jpg"):
                    if cand.with_suffix(ext).exists():
                        cand = cand.with_suffix(ext)
                        break
            if not cand.exists():
                missing.append(f"{path.name}: missing graphic {inc}")
            elif cand.suffix.lower() == ".pdf":
                pdf_figures.add(cand)
        for inp in re.findall(r"\\input\{([^}]+)\}", text):
            cand = ms / inp if Path(inp).suffix else ms / f"{inp}.tex"
            if not cand.exists():
                missing.append(f"{path.name}: missing input {inp}")
    return sorted(pdf_figures), missing


def check_pdf_compliance(pdfs: list[Path]) -> list[str]:
    """Check Type 3 fonts (pdffonts) and transparency soft masks (pdfimages -list)."""

    issues: list[str] = []
    has_pdffonts = shutil.which("pdffonts") is not None
    has_pdfimages = shutil.which("pdfimages") is not None
    for pdf in pdfs:
        if has_pdffonts:
            out = _run(["pdffonts", str(pdf)], cwd=pdf.parent, check=False)
            for line in out.stdout.splitlines()[2:]:
                cols = line.split()
                if len(cols) >= 2 and cols[1].lower().startswith("type") and "3" in line:
                    issues.append(f"{pdf.name}: Type 3 font detected ({line.strip()})")
        if has_pdfimages:
            out = _run(["pdfimages", "-list", str(pdf)], cwd=pdf.parent, check=False)
            for line in out.stdout.splitlines()[2:]:
                cols = line.split()
                if len(cols) >= 3 and cols[2].lower() == "smask":
                    issues.append(f"{pdf.name}: soft mask (RGBA transparency) detected")
                    break
    return issues


def check_prose_ssot(tex_files: list[Path]) -> list[str]:
    """Flag forbidden SSoT §4.1 terms or unresolved TODOs in handwritten LaTeX prose."""

    warnings: list[str] = []
    for path in tex_files:
        if path.name in GENERATED_TABLES:
            continue
        for lineno, raw_line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            stripped = raw_line.strip()
            if stripped.startswith(PROSE_ALLOWED_COMMENT_PREFIXES):
                continue
            clean_line = re.sub(r"(?<!\\)%.*$", "", raw_line)
            for label, pattern in FORBIDDEN_SSOT_PATTERNS:
                if re.search(pattern, clean_line):
                    warnings.append(f"{path.name}:{lineno}: {label}")
    return warnings


def audit_manuscript(ms: Path, lit_bib: Path = LIT_BIB, cmd_root: Path = ROOT) -> AuditReport:
    tex_files = collect_tex_files(ms)
    cited = extract_citations(tex_files)
    ms_bib_path = ms / "references.bib"
    ms_bib_keys = {e.key for e in parse_bib(ms_bib_path.read_text(encoding="utf-8"))} if ms_bib_path.exists() else set()
    lit_keys = {e.key for e in parse_bib(lit_bib.read_text(encoding="utf-8"))} if lit_bib.exists() else set()
    pdfs, missing_assets = extract_asset_refs(ms, tex_files)
    pdf_issues = check_pdf_compliance(pdfs)
    prose_warnings = check_prose_ssot(tex_files)
    ms_dirty = _git_status_lines(ms) if (ms / ".git").exists() else []
    cmd_dirty = _git_status_lines(cmd_root) if (cmd_root / ".git").exists() else []
    return AuditReport(
        cited_keys=cited,
        missing_from_manuscript_bib=sorted(set(cited) - ms_bib_keys),
        missing_from_lit_bib=sorted((set(cited) & ms_bib_keys) - lit_keys),
        missing_assets=missing_assets,
        pdf_issues=pdf_issues,
        prose_warnings=prose_warnings,
        manuscript_dirty=ms_dirty,
        cmd_dirty=cmd_dirty,
    )


def print_audit(report: AuditReport, ms: Path) -> None:
    print(f"Manuscript: {ms}")
    print(f"  Cited keys: {len(report.cited_keys)}")
    if report.missing_from_manuscript_bib:
        print(f"  ERROR missing from references.bib: {report.missing_from_manuscript_bib}")
    if report.missing_from_lit_bib:
        print(f"  WARN  in references.bib but missing from paper-rss/lit_review/refs.bib: {report.missing_from_lit_bib}")
    if report.missing_assets:
        for item in report.missing_assets:
            print(f"  ERROR {item}")
    if report.pdf_issues:
        for item in report.pdf_issues:
            print(f"  ERROR {item}")
    if report.prose_warnings:
        print(f"  WARN  prose SSoT checks ({len(report.prose_warnings)}):")
        for item in report.prose_warnings[:15]:
            print(f"        {item}")
        if len(report.prose_warnings) > 15:
            print(f"        ... and {len(report.prose_warnings) - 15} more")
    if not any((report.missing_from_manuscript_bib, report.missing_from_lit_bib, report.missing_assets, report.pdf_issues)):
        print("  OK    citations, figure/table links, PDF fonts & smask checks all clean.")
    print(f"  Git dirty — manuscript: {len(report.manuscript_dirty)} file(s); cmd_framework: {len(report.cmd_dirty)} file(s)")


def pull_overleaf(ms: Path, *, do_git: bool = True, do_bib: bool = True, lit_bib: Path | None = None) -> list[str]:
    lit_path = LIT_BIB if lit_bib is None else lit_bib
    if do_git:
        before = _run(["git", "rev-parse", "HEAD"], cwd=ms).stdout.strip()
        dirty = _git_status_lines(ms)
        if dirty:
            # Stash only tracked changes or use --autostash carefully.
            res = _run(["git", "pull", "--rebase", "--autostash", "origin", "main"], cwd=ms, check=False)
        else:
            res = _run(["git", "pull", "--rebase", "origin", "main"], cwd=ms, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"git pull --rebase failed in {ms}:\n{res.stdout}\n{res.stderr}")
        after = _run(["git", "rev-parse", "HEAD"], cwd=ms).stdout.strip()
        if before != after:
            log = _run(["git", "log", "--oneline", f"{before}..{after}"], cwd=ms).stdout.strip()
            diff_stat = _run(["git", "diff", "--stat", before, after], cwd=ms).stdout.strip()
            print("Pulled from Overleaf/origin:")
            print(log)
            if diff_stat:
                print(diff_stat)
        else:
            print("Overleaf/origin: already up to date.")
    added_bib: list[str] = []
    if do_bib and (ms / "references.bib").exists() and lit_path.exists():
        added_bib = sync_bib_entries(ms / "references.bib", lit_path, strip_urls=False)
        if added_bib:
            shown = lit_path.relative_to(ROOT) if lit_path.is_relative_to(ROOT) else lit_path
            print(f"Synced {len(added_bib)} Overleaf BibTeX entry/entries -> {shown}: {added_bib}")
            print("  Reminder: record source URLs in paper-rss/lit_review/related_work_notes.md.")
    return added_bib


def build_targets(targets: list[str], ms: Path) -> None:
    python_bin = str(CONDA_CMD_PYTHON if CONDA_CMD_PYTHON.exists() else sys.executable)
    resolved = list(ALL_BUILD_TARGETS) if "all" in targets else targets
    # Preserve order while deduplicating underlying script calls.
    seen_fig_paper: list[str] = []
    run_fig_cad = False
    for target in resolved:
        if target not in FIGURE_SCRIPTS:
            raise ValueError(f"Unknown build target {target!r}; choose from {('all', *FIGURE_SCRIPTS)}")
        script, args = FIGURE_SCRIPTS[target]
        if script == "fig_cad.py":
            run_fig_cad = True
        else:
            seen_fig_paper.extend(args)
    if run_fig_cad:
        cmd = [python_bin, str(PAPER / "figures" / "fig_cad.py"), str(ms / "figures")]
        print("Running:", " ".join(cmd))
        subprocess.run(cmd, cwd=ROOT, check=True)
    if seen_fig_paper:
        for arg in dict.fromkeys(seen_fig_paper):
            cmd = [python_bin, str(PAPER / "figures" / "fig_paper.py"), arg]
            print("Running:", " ".join(cmd))
            subprocess.run(cmd, cwd=ROOT, check=True)


def push_to_overleaf(
    ms: Path,
    *,
    targets: list[str] | None = None,
    do_git: bool = True,
    sync_bib_forward: bool = False,
    git_push: bool = False,
    push_cmd: bool = False,
    commit_msg: str | None = None,
    lit_bib: Path | None = None,
) -> AuditReport:
    lit_path = LIT_BIB if lit_bib is None else lit_bib
    if do_git:
        pull_overleaf(ms, do_git=True, do_bib=True, lit_bib=lit_path)
    if targets:
        build_targets(targets, ms)
    if sync_bib_forward and lit_path.exists() and (ms / "references.bib").exists():
        added = sync_bib_entries(lit_path, ms / "references.bib", strip_urls=True)
        if added:
            print(f"Forwarded {len(added)} BibTeX entry/entries -> references.bib: {added}")
    report = audit_manuscript(ms, lit_bib=lit_path)
    print_audit(report, ms)
    if not report.ok:
        raise SystemExit("Audit failed; refusing to push broken assets/citations to Overleaf.")
    msg = commit_msg or DEFAULT_COMMIT_MSG
    if git_push:
        # Stage manuscript files without touching main.pdf or build junk.
        paths = [p for p in ("figures/", "sections/", "references.bib", "main.tex", ".gitignore") if (ms / p.rstrip("/")).exists()]
        if paths:
            _run(["git", "add", *paths], cwd=ms)
        staged = _run(["git", "diff", "--cached", "--name-only"], cwd=ms).stdout.strip()
        if staged:
            _run(["git", "commit", "-m", msg], cwd=ms)
            print(f"Committed manuscript changes ({len(staged.splitlines())} file(s)).")
        _run(["git", "push", "origin", "main"], cwd=ms)
        print(f"Pushed manuscript repo ({ms.name}) -> origin/main.")
    if push_cmd:
        _run(["git", "add", "paper-rss/"], cwd=ROOT)
        staged_cmd = _run(["git", "diff", "--cached", "--name-only"], cwd=ROOT).stdout.strip()
        if staged_cmd:
            _run(["git", "commit", "-m", msg], cwd=ROOT)
            print(f"Committed cmd_framework/paper changes ({len(staged_cmd.splitlines())} file(s)).")
        _run(["git", "push", "origin", "feature/2dof-fe"], cwd=ROOT)
        print("Pushed cmd_framework -> origin/feature/2dof-fe.")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Bidirectional sync between cmd_framework/paper and Overleaf.")
    parser.add_argument("--manuscript", type=Path, default=DEFAULT_MANUSCRIPT, help="Path to ContactCentricDesign-RSS2027")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_status = sub.add_parser("status", help="Show git status, BibTeX drift, and manuscript audit")
    p_status.add_argument("--fetch", action="store_true", help="Run git fetch in manuscript repo first")

    sub.add_parser("audit", help="Run citation, asset, PDF font/smask, and SSoT prose checks")

    p_pull = sub.add_parser("pull", help="Pull Overleaf updates and reverse-sync BibTeX + audit")
    p_pull.add_argument("--no-git", action="store_true", help="Skip git pull --rebase")
    p_pull.add_argument("--no-bib", action="store_true", help="Skip syncing references.bib -> lit_review/refs.bib")

    p_push = sub.add_parser("push", help="Pull first, optionally rebuild figures/tables, audit, and optionally push")
    p_push.add_argument("--build", nargs="*", default=[], help="Targets to build (all, fig1, fig2, fig3, fig4, fig5, protocols, table)")
    p_push.add_argument("--sync-bib", action="store_true", help="Forward-sync lit_review/refs.bib -> references.bib (URLs stripped)")
    p_push.add_argument("--no-git", action="store_true", help="Skip pulling Overleaf repo first")
    p_push.add_argument("--git-push", action="store_true", help="Commit & push manuscript repo to origin/main")
    p_push.add_argument("--push-cmd", action="store_true", help="Also commit & push cmd_framework/paper/ to origin/feature/2dof-fe")
    p_push.add_argument("-m", "--message", help="Commit message when --git-push / --push-cmd is set")

    args = parser.parse_args(argv)
    ms = args.manuscript.resolve()
    if not ms.exists():
        raise SystemExit(f"Manuscript directory not found: {ms}")

    if args.cmd == "status":
        if args.fetch:
            _run(["git", "fetch", "origin"], cwd=ms)
        ahead_behind = _run(["git", "rev-list", "--left-right", "--count", "HEAD...origin/main"], cwd=ms, check=False)
        if ahead_behind.returncode == 0:
            ahead, behind = ahead_behind.stdout.strip().split()
            print(f"Manuscript git vs origin/main: ahead {ahead}, behind {behind}")
        print_audit(audit_manuscript(ms), ms)
        return 0
    if args.cmd == "audit":
        report = audit_manuscript(ms)
        print_audit(report, ms)
        return 0 if report.ok else 1
    if args.cmd == "pull":
        pull_overleaf(ms, do_git=not args.no_git, do_bib=not args.no_bib)
        report = audit_manuscript(ms)
        print_audit(report, ms)
        return 0 if report.ok else 1
    if args.cmd == "push":
        push_to_overleaf(
            ms,
            targets=args.build or None,
            do_git=not args.no_git,
            sync_bib_forward=args.sync_bib,
            git_push=args.git_push,
            push_cmd=args.push_cmd,
            commit_msg=args.message,
        )
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
