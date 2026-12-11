# Stay in Touch — Writing Rules

How this manuscript is written: its format, its words, its figures and its build. What the paper claims is in [north-star.md](north-star.md) and [SSoT.md](SSoT.md) and is not repeated here. Rules that hold for any paper are in the shared `~/workspace/claude-common/paper/general-paper-guideline.md`; this file keeps only what is specific to this manuscript and wins where the two differ.

## 1. Precedence

`north-star.md` → `SSoT.md` → this file → the shared general paper guideline → the manuscript. When a higher source changes, the lower ones are fixed to match, in this order. `SSoT.md` holds only what the manuscript says: a new decision is recorded in `report/SiT/decisions.md` and listed under "Manuscript lags" until the manuscript is revised.

## 2. Format, location and build

- IROS 2027, IEEEtran conference format, anonymous. About six pages, five primary figures.
- The manuscript of record is the repository `dokkev/Stay-in-Touch-IROS2027`, synced with Overleaf and cloned at `../Stay-in-Touch-IROS2027` (`main.tex`, `refs.bib`, `figures/`). Pull before editing. Push only when the user asks.
- `paper-iros/manuscript/` is the earlier working copy. Do not edit it as the manuscript.
- Build: `conda run -n tex tectonic -X compile main.tex --outdir <scratch dir>` in the manuscript repository.
- Figures: PDF for the manuscript and a PNG preview beside it (`save_figure`). Figures for reports under `report/SiT/figures` are PNG only.

## 3. Terms and names

| Term | Used for |
|---|---|
| CoDe v1 | the hand of this paper (the prototype) |
| CFL (crossed four-bar linkage) | the mechanism at the PIP joint; CoDe names the design method and the hand, not the mechanism |
| proximal pad, distal pad | the two pads of a finger |
| off-pad, through-pad | the two failure kinds, as SSoT.md §2.3 defines them |
| unrealistic contact | a contact counted by the rule of SSoT.md §1 |
| pad-rigid-pad, pad-void-pad, pad-pad-pad | the three joint surfaces |
| training simulator, stiff reference, FEM reference | the roles of the simulators and models, as SSoT.md names them |

- Stay in Touch and Keep in Touch are never mixed. Keep in Touch is cited for the CFL, the clearance relation and the audited policy; none of its claims, measures or symbols is restated as a result of this paper.
- No first-ever claims, and no claim on the list of `north-star.md` "What is not claimed".

## 4. Figures

One row per figure of the manuscript. The user's blueprint is `figure_blueprint.html`; its drawings and curves are schematic and are never reproduced as results. Figures are drawn by `figures/make_figures.py` from the committed data in `report/SiT/data`.

| Fig. | Label | File | Shows | Blueprint slot |
|---|---|---|---|---|
| 1 | `fig:audit` | `fig1.pdf` | The audit: one episode, where the overlaps occur, the counterfactuals | Fig. 1 Problem |
| 2 | `fig:mechanism` | `fig4.pdf` | The contact model: pad curves, a stiffened rigid contact, the depth at which rigid contacts start | Fig. 4 Numerical effort |
| 3 | `fig:surfaces` | `fig3.pdf` | The three joint surfaces: sections, press, force direction, scripted tasks | Fig. 3 Mechanism |
| 4 | `fig:design` | `fig2.pdf` | The CFL: the finger over flexion, the gap against a fixed axis, the bridge | Fig. 2 Design |
| 5 | `fig:learning` | `fig5.pdf` | Learned policies per contact surface (DUMMY) | Fig. 5 Learning |

## 5. DUMMY marking

- A placeholder figure or number for a result not yet measured carries a visible DUMMY mark in the figure and `\dummy{}` (red) in the text.
- Dummy content is never a result: `SSoT.md` gives it one line saying what is planned and no numbers, and the review loop (`orchestra/`) does not score it as evidence.
- No PDF leaves the repository with a dummy in it.
