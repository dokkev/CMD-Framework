# paper-iros — Stay in Touch (IROS 2027)

The workspace of the Stay in Touch paper. The manuscript itself is in its own repository (below); this folder
holds what the paper says, how it is written, and what builds its figures. Keep in Touch (RSS 2027) is a separate
paper in `paper-rss/`; the two are never mixed.

## What each file is for

Read top-down: an earlier row decides, a later row follows it.

| File | Answers | Holds | Does not hold |
|---|---|---|---|
| [north-star.md](north-star.md) | Where is the paper going? | The problem, the question, the thesis and philosophy, the contributions, what is not claimed, the relation to Keep in Touch, the hand, the study structure SiT 0-5 | Equations and numbers |
| [SSoT.md](SSoT.md) | What does the paper say? | The definitions and mathematics the manuscript uses (unrealistic contact and how it is counted, the relaxation relation, why rigid parts cannot be both stiff and stable, off-pad and through-pad, the joint surfaces, the gap of a fixed-axis joint) and what each experiment verifies, with the manuscript's numbers and where they appear; the manuscript's lags behind current decisions | Anything that is not in the manuscript (that goes to `report/SiT/`) |
| [writing-rules.md](writing-rules.md) | How is this manuscript written? | Format, terms and names, the figure plan, DUMMY marking, location and build | Claims and results (they are in SSoT.md) |
| `~/workspace/claude-common/paper/general-paper-guideline.md` ([claude-common](https://github.com/dokkev/claude-common)) | How is any paper of ours written? | Rules that hold for every paper; shared by every project | Anything specific to one manuscript |

When a result or a claim changes, change the manuscript and `SSoT.md` together (and `north-star.md` if the direction
moved). A decision the manuscript does not yet reflect is listed in `SSoT.md` under "Manuscript lags". When only the
wording or the format changes, change `writing-rules.md`.

## The rest of the folder

| Path | Role |
|---|---|
| `figure_blueprint.html` | The user's figure blueprint; schematic, not results |
| `figures/` | `make_figures.py` draws the paper's figures from committed data in `report/SiT/data`; it writes PDF and PNG into `manuscript/figures` |
| `lit_review/` | Surveys and the literature matrix (`stay_in_touch_matrix.md`) |
| `orchestra/` | The review loop: the reviewer prompt, each round's reviews, `refinement_log.md` (scores and decisions per version) |
| `manuscript/` | The earlier working copy of the LaTeX (`main.tex`, `refs.bib`, `figures/`); the manuscript of record is the repository below |

## Outside this folder

| Path | Role |
|---|---|
| `report/SiT/hypotheses.md` | Hypothesis register: status and evidence per hypothesis |
| `report/SiT/decisions.md` | Research decision log (dated, with reasons) |
| `report/SiT/charter.md` | The research charter (the user's directives, condensed) |
| `report/SiT/penetration_spec.md` | The first penetration specification (classes and fixed allowances) used by the audit and benchmark scripts |
| `report/SiT/data`, `report/SiT/figures` | Committed data behind the paper's figures; report figures |
| `report/SiT/legacy/` | The previous `SSoT.md` of this folder |
| `docs/experimental/stay_in_touch/` | Experiment write-ups (`phase1_contact_benchmark.md`, `studies.md`, `plan.md`) |
| `sim/drake/contact_*.py`, `sim/isaaclab/scripts/stay_in_touch/` | Scripts |

## Manuscript

The LaTeX lives in the repository `dokkev/Stay-in-Touch-IROS2027`, synced with Overleaf and cloned at
`../Stay-in-Touch-IROS2027`. Pull before editing; push only on request.

Build locally: `conda run -n tex tectonic -X compile main.tex --outdir <scratch dir>` in the manuscript repository.
