# Review loop (Stay in Touch)

Same procedure as `paper-rss/orchestra/` (PaperOrchestra AgentReview, Claude sub-agents): three independent reviewers
read the compiled PDF with `prompt_reviewer.txt` (copied from paper-rss, Apache-2.0 notice there), each version's
reviews go to `reviews/v<N>_r<k>.md`, and `refinement_log.md` records scores and decisions. A revision is kept when the
mean Overall does not drop (PaperOrchestra cases), and DUMMY content is not scored as evidence.
