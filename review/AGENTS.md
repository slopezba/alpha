# Review maintenance instructions

- Treat `data/papers.csv` as the canonical screening/coding table and regenerate derived outputs with `python3 analysis/scripts/analyze_corpus.py`.
- Every citation key in the manuscript must occur in both `bibliography/references.bib` and `data/papers.csv`.
- Do not commit copyrighted PDFs. `literature/pdf/` is for legally redistributable/open-access files and is ignored by Git; record unavailable items in `literature/unavailable/`.
- Distinguish screened evidence from contextual works and peer-reviewed publications from preprints.
- Never infer corpus-wide conclusions from an incomplete search; label interim counts explicitly.
- Keep `pdflatex` + `bibtex` compilation working from `review/manuscript/`.
