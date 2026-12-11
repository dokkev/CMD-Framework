# paper-rss — Keep in Touch (RSS 2027)

The workspace of the Keep in Touch paper. The manuscript itself is in its own repository (below); this folder
holds what the paper says, how it is written, and what builds its figures.

## What each file is for

Read top-down: an earlier row decides, a later row follows it.

| File | Answers | Holds | Does not hold |
|---|---|---|---|
| [north-star.md](north-star.md) | Where is the paper going? | The problem, the question, what CoDe does, the contributions, the limits the paper states | Equations, numbers beyond the headline result |
| [SSoT.md](SSoT.md) | What does the paper say? | The mathematics the manuscript uses (pole, gap relation, contact and skeleton motion, coverage, the three Delta, the design problem, effect distortion) and what each experiment verifies, with the manuscript's numbers and where they appear | Anything that is not in the manuscript (that goes to `report/KiT/`) |
| [writing-rules.md](writing-rules.md) | How is this manuscript written? | Terms and words never used, symbols, the order each section tells its part, this paper's figures and table, build and submission checks, the review procedure | Claims and results (they are in SSoT.md) |
| `~/workspace/claude-common/paper/general-paper-guideline.md` ([claude-common](https://github.com/dokkev/claude-common)) | How is any paper of ours written? | Rules that hold for every paper: principles, sections, sentences, figures, review; shared by every project | Anything specific to one manuscript |

When a result or a claim changes, change `SSoT.md` (and `north-star.md` if the direction moved), then the manuscript.
When only the wording or the format changes, change `writing-rules.md`.

## The rest of the folder

| Path | Role |
|---|---|
| `figures/` | Scripts that draw the paper's figures and Table I from committed data in `report/KiT/study*/data`; they write PDF and PNG into the manuscript repository |
| `lit_review/` | `refs.bib` (verified entries with URLs; the manuscript's `references.bib` is copied from it) and `related_work_notes.md` |
| `orchestra/` | The review loop: reviewer prompts, each round's reviews, `refinement_log.md` (scores and common critiques), the number audit, the inputs `idea.md` and `experimental_log.md` |
| `scripts/`, `sync.sh` | Synchronisation with the manuscript repository and Overleaf |
| `outline.md` | The first outline (Stage 1, 2026-11-21); historical |

## Manuscript

The LaTeX lives in the private repository `dokkev/ContactCentricDesign-RSS2027`, synced with Overleaf and cloned at
`../ContactCentricDesign-RSS2027`. It is the only LaTeX copy: pull before editing. Figures, generated tables and
the bibliography are synchronised by [`sync.sh`](sync.sh) (`scripts/sync_paper.py`):

```bash
bash paper-rss/sync.sh                  # pull Overleaf, build figures and tables, sync the bibliography, audit, push
bash paper-rss/sync.sh fig1 fig4        # rebuild and push only the named targets (fig1, fig2, fig3, fig4, rl, table)
bash paper-rss/sync.sh --pull-only      # pull Overleaf, reverse-sync references.bib, audit
bash paper-rss/sync.sh --no-build       # sync without rebuilding figures
bash paper-rss/sync.sh --no-push        # pull, build and audit locally without pushing
```

Build locally: `conda run -n tex tectonic -X compile main.tex --outdir <scratch dir>` in the manuscript repository
(details and the font caveat in `writing-rules.md`). Do not commit the PDF.
