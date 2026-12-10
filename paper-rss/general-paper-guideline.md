# General paper guideline

These rules apply to any paper we write, not only the RSS 2027 manuscript. What one manuscript claims, its
words, figures, numbers and build live in that paper's SSoT (`paper-rss/writing-rules.md` for RSS 2027). Where the two
differ, the paper's SSoT wins.

Sources: Animesh Garg's "HowTo Research Paper" outline (§2.1), the user's rules from the RSS 2027 revisions (2026-11-24 to 2026-12-03) and Mingyo's comments on
the draft (2026-11-24 to 2026-12-02), marked (Mingyo).

## 1. Principles

- **Deliver, don't just present (user, 2026-12-03).** Getting the point across matters more than stating
  everything exactly. An equation or sentence that is complete and correct is useless if the reader cannot
  understand it in one easy read. When precision and clarity pull apart, choose the form the reader gets the
  first time, and leave the full precision to the figures, the repository or an appendix. Test each paragraph
  by asking whether a reader who reads it once, without going back, comes away with its point.
- **Review is spear against shield.** A reviewer can thrust anywhere at no risk. We have one shield and
  limited pages, so we choose where to defend and concentrate there. In the body, creating no point of
  attack matters as much as the novelty.
- **Every strength in, weaknesses stated by us.** Put everything we did well into the paper, with no gaps.
  State the weaknesses ourselves, plainly, in one big-picture paragraph of the Conclusion. A weakness the
  paper names is a stated scope, but one the reviewer finds is a reason to reject. No detailed self-critique
  in the body. Never make a claim that is true only with a caveat. Narrow the claim instead.
- **Don't open a can of worms.** Disclose nothing that hands a reviewer a weakness to pull on: once it is in
  the text, defending it takes one sentence after another, and the page limit cannot pay for them. Before
  writing a sentence, ask whether it opens a question we would then have to answer. Keep only what carries
  the story. The detail the body gives is the logic: why the claim follows, what it is compared against,
  what would refute it. Typical cans of worms:
  - **Implementation detail:** a length, a stiffness, a threshold, a seed count, a grid, a count of
    placements. Each invites "why this value?". Such details stay in the repository and out of the
    manuscript, figures and captions, and go to an appendix in a longer version. A number appears only if
    it is a result the story needs. The number of samples behind a correlation is part of the result and
    stands beside it ("rho over N designs").
  - **Design history:** when or why a choice was added, or an ablation that exposes the order. The paper is
    not the research plan. A choice found during the experiments is stated as the design with its reason.
    Answer a "post hoc" reading by the order of the text (the reason comes first), not by more detail.
  - **Search internals and bookkeeping:** which variables were free, per-item checks, selection margins.
  - **Side analyses:** post hoc analyses, uncorrected p-values, arguments the data do not test.
  Keep the high-level concept detailed instead. Check every sentence for this before writing, not after a
  review.
- **Spoon-feed the reader.** The reader should never have to infer, recompute or look elsewhere.
  - Say what to look at and what it shows, in the sentence that points to it.
  - Name the comparison and its outcome explicitly: which is better, by how much, and why.
  - Lead every figure, table and paragraph with its one takeaway.
  - Mark the proposed method's results so they stand out (bold in tables, the strong blue in figures).
  - Define a symbol where it is first used, and restate it when it returns after a gap.
  - Never leave a number without its meaning.
- **Captions claim no more than the text.** If the text says "more strongly associated", the caption does
  not say "predicts".
- **Label results honestly (Mingyo).** Simulation-only results are "preliminary results in simulation". If
  hardware exists, point to the figure that shows it.

- **Target reader (user, 2026-12-03).** An undergraduate who has learned the basics of kinematics and control should
  follow why the design was made, what was compared and what the results mean, without deriving every equation.
- **Situation, then name, then meaning (user, 2026-12-03).** Each new concept is introduced in three steps: the
  physical situation first (a thicker pad on the same finger moves the surfaces that touch the object), then its name
  and symbol (contact motion), then how its value is read in the results. Before an equation, ask the question it
  answers ("How wide must the gap be to flex without collision?"). Define a metric by what it tracks, from where, and
  how it becomes one number. Read a ratio metric in plain words once (an E of 50% is not a 50% loss in performance).

## 2. Sections

- **Every section, subsection and analysis opens with what it is for (Mingyo).** The high-level goal comes
  first, even if it repeats an earlier sentence. Then come the considerations or research questions that
  serve it, then the details. A design consideration comes before its rationale.
- **Abstract**, in the shape of "Attention Is All You Need":
  1. the dominant approach, in one plain sentence;
  2. what the best of them also do, which sets up the gap;
  3. the proposal in one sentence, named;
  4. what the experiments show, with one or two headline numbers and what they beat;
  5. one sentence that it generalizes beyond the main setting.
  Short declarative sentences, no hedges or qualifier chains, no implementation detail, every number a result.
- **Introduction:** no equations and no experimental numbers. Say a result in words and point to its section.
  It may say "we introduce", "our insight", "our main contributions".
- **Related work:** concise. Say what past work did, grouped by approach, and how we see the problem
  differently. Credit each line of work's achievement before its limit (Mingyo: "their achievement?"). Name
  the limit neutrally, as "they do not address X" rather than "they do not ask", and say what limitation it
  causes (Mingyo). Citations stay grouped. No single work is singled out by name.
- **Method and design sections:**
  - Use the reading order concrete before abstract, question before equation, equation before implication,
    concept before metric, requirement before solution. One paragraph has one purpose and closes within
    itself, so the reader reaches the authors' conclusion step by step.
  - Present each design choice by the requirement it serves and the failure it prevents, so the reader
    sees why the system looks as it does before seeing how well it works (Chi et al., UMI).
  - The subject is the design, the mechanism or the analysis, in the active voice ("The CFL places the pole
    ..."). The passive only where the actor does not matter.
  - Classical results (kinematics, known relations) are cited and stated, never listed as our contribution.
- **Results:**
  - Results are claims, not figure readings. They open with the questions they answer, and each paragraph
    title is its claim, written as a sentence.
  - Each paragraph runs: claim -> 1-3 numbers with a reference point (Fig./Table in parentheses) -> why
    (the mechanism) -> where it stops holding -> what it means for the contribution.
  - Never write "Fig. N shows ..." as a subject. Never restate a table: the table holds the numbers, the
    text interprets them.

### 2.1 Outline checklist (Animesh Garg, "HowTo Research Paper")

The order a paper's content is planned in; the same outline works for project planning and presentations.

- **Problem Statement**
  - This needs to clearly answer "What". Should be easy to understand for a broad audience in the area.
  - Clearly outline input/output.
  - In the paper you will need one figure to clarify this. This would be the "Money Figure" aka Fig 1.
- **Motivation and Impact**
  - This should answer the "Why"? Why do this. Is there a need or a potential paradigm shift.
  - And more importantly the "So What"? What changes if your proposed solution actually works.
- **Prior Work and State of the Art**
  - List key technical challenges of the problem, with how previous work addresses them.
  - Any other line of work that serves as inspiration for your solution.
  - Explicitly state what the SoTA does not do, and what key technical gap remains.
- **Our Intuition**
  - This should answer the "How" question?
  - Sometimes this can be included in the Fig 1.
- **Our Key Contributions**
  - This is a punchline summary. If this requires you to explain in nuances, rather than crisp outcome, then it needs work!
- **Technical Details**
  - Describe the approach in detail for comprehension.
  - Should mainly try to focus the key technical innovation, while presenting other material for completeness/comprehension.
  - In the paper you will need 1–2 figures to clarify this. This would be the "method" aka Fig 2 and Fig 3.
- **Experimental Setup & Metrics**
  - What is a good setup to evaluate your hypothesis, and what is an independent metric.
  - What data, other code, simulation will you use.
  - In empirical papers this would require figures to illustrate setup. If constrained for space put this figure in appendix but don't omit it.
- **Experiments**
  - Your super cool results. With both qualitative and quantitative results.

## 3. Sentences

- **Editing principles:**
  - Remove repetition, not reasoning. Explain why before how. Interpret results rather than narrate figures.
  - Edit by the role each sentence plays for the reader, not to cut words.
  - Cut: a repeated claim, a detailed recap of a previous section, what an equation already shows, numbers
    a figure shows directly, emphasis, re-explained concepts.
  - Keep: why an experiment is done, the link from one result to the next question, an equation's physical
    meaning and assumptions, the key numbers behind a claim, the step from observation to interpretation,
    the definition of each new concept.
- **Read once, front to back (user, 2026-12-03).** Avoid sentence structures that make the reader jump back
  and forth. Each sentence should be understood in the order it is read.
  - No "respectively" lists that pair items by position ("A and B use X and Y, respectively"). Write one
    clause per item.
  - No "the former / the latter".
  - No symbol or term used before it is defined, and no forward reference the sentence depends on.
  - No long subject held open while nested clauses run before the verb. Put the subject and verb early.
  - No pronoun whose referent sits in an earlier sentence among several candidates. Repeat the noun.
- **No roadmap sentences.** "In this subsection, we ..." wastes space. Each paragraph's first sentence is its
  point.
- **No framing phrases that only announce an analysis** ("As a simple model", "We now show"). State the
  conditions an equation needs, then the equation.
- **A self-evident fact is a subordinate clause**, never its own sentence. The main clause carries what
  follows from it.
- **No abstract or odd wording** ("lugs", "decides how it spends the budget", "absorb" (Mingyo)). Use plain
  physical terms.
- **No sentence split by an equation.** The sentence before a display equation is complete and ends with a
  colon or the equation's own period. The text after it starts a new sentence ("where ..." may follow a
  comma inside the equation).
- **One message per paragraph**, stated in its first sentence. Join sentences with explicit logical
  connectives (thus, in contrast, as a result). Few parentheses, no semicolons, one or two numbers per
  sentence.
- **State results directly.** No sentence that concedes or cuts down the work to forestall a reviewer
  ("That much is expected", "admittedly"). Answer an expected objection with the stronger result. Scope that
  is part of a result ("in simulation") stays.
- **No strong absolutes and no trivial claims.**
- **Define abbreviations at first use (Mingyo).**
- **One name per quantity.** Define a term once and never vary it.

## 4. Reference papers for register

- **Overall style (user, 2026-12-03):** Stephen King, *On Writing: A Memoir of the Craft* (2000; Korean
  edition 『유혹하는 글쓰기』). The other references below set the technical register. King sets how the prose
  reads:
  - **Omit needless words.** Second draft = first draft − 10%. Cut what does not carry the point, however
    well it sounds ("kill your darlings").
  - **Plain words.** Use the first plain word that fits, not a fancier one. Vocabulary is not dressed up.
  - **Few adverbs and qualifiers.** "The road to hell is paved with adverbs." A strong verb or a number
    replaces an adverb (not "significantly reduces" but "reduces from 222% to 10%").
  - **Active voice by default.** Use the passive only when the actor truly does not matter.
  - **The paragraph is the unit.** Each paragraph has one point and the rhythm of the page depends on it.
    Vary sentence length. Keep paragraphs short enough to see whole.
  - **Write for one ideal reader.** Picture one specific reader (a smart colleague outside the subfield) and
    ask whether they would follow and stay interested.
  - **Draft with the door closed, rewrite with the door open.** The first draft gets the story out. The
    rewrite asks what the story is and cuts everything that is not it.
- **Engineering register:** Bhatia, Johnson and Mason, "Direct Drive Hands" (RSS 2019), and Wensing et al.,
  "Proprioceptive Actuator Design in the MIT Cheetah" (T-RO 2017). In both, a physical requirement motivates
  a principle, a metric from first principles makes it measurable, simple models explain the trade-off, and
  the comparison follows from the metric. Wensing's register wins when they pull apart.
- **Design decisions:** Chi et al., "Universal Manipulation Interface" (RSS 2024): requirement, choice,
  consequence.
- **Delivery:** Vaswani et al., "Attention Is All You Need" (NeurIPS 2017).
- **Method-section style:** PLATO (arXiv 2602.05156): intuitive, short sentences, one lead-in sentence before
  an equation and one plain sentence of its meaning after it.

## 5. Figures and tables

- **Placement:** put a figure on the page where the text first discusses it (Mingyo). Define the float in the
  section that cites it.
- **Style:** follow figures4papers (https://github.com/ChenLiu-1996/figures4papers,
  `scientific-figure-making/SKILL.md` and `references/design-theory.md`):
  - top and right spines off;
  - frameless legends, or a separate legend strip when panels are crowded;
  - no grid or a faint one;
  - explicit y-limits around the data;
  - 2–4 curves per axis, with bands for spread;
  - the same font sizes, line widths and colour meaning across a row;
  - the method of interest in the strong blue, the comparator in a warm red family, references in grey;
  - hatching or markers where grey print must still separate series.
  The paper's SSoT wins where it differs (print size, label size, fonts, file formats).
- **Draw at print size**, labels 6–7 pt. Look at the page before committing.
- **No empty space.** A figure uses its whole canvas. Where a panel leaves room, enlarge its content or cut the
  height rather than leave an empty area.
- **Symmetry.** Parallel elements are drawn alike: equal panel widths, items centred in equal slots, arrows of
  one length, matching labels at the same size and position. Measure the PNG to check.
- **Symbols as in the text.** A figure writes every symbol exactly as the manuscript does (points italic
  capitals, vectors bold, frames calligraphic, descriptive subscripts upright). It never labels a measured
  quantity with the symbol of a bound. It may show symbols the text only reaches through its Fig. reference.
- **Physical meaning first.** No trend lines or optimizer fronts unless they are the point. Keep statistics
  to the one the claim needs, and put p-values in the text.
- **Tables carry no description.** The caption is a title only, and row and column labels read on their own.
  What a reader needs (the measure, its sign, the reference) goes in the text that cites the table.

## 6. Hypotheses, revision and review

- **A hypothesis shaped by the results is legitimate** and is labelled as such. Never write
  "pre-registered", which invites a demand for the record. State each hypothesis with what would refute it,
  and never present a rule found after the results as fixed before them.
- **No defensive growth in revisions.** Answer a critique by fixing the claim, the evidence or a figure, not by
  adding sentences that pre-empt objections. An added sentence must replace one. A critique that needs more
  than that, or that asks for scope already stated, is logged as not taken. Remove defensive text from
  earlier rounds when found.
- **Review rounds:** three independent reviewers use the venue's own review form verbatim. Each reads the
  built PDF (for the figures) and its text, and sees only the paper, no earlier reviews or repository files.
  Log the scores and the common critiques for each round.
