# Toward Generalist Underwater Robots

Reproducible workspace for a systematic/scoping review of the progression from model-based underwater robotics through task-specific learning and foundation models to physically interactive generalist systems.

## Status and scope

This commit establishes the review protocol, **seed corpus**, evidence model, executable analysis, manuscript, and audit machinery. Counts are explicitly described as interim until database exports and dual-reviewer screening are complete; the repository does not misrepresent a seed search as a finished PRISMA review.

## Reproduce

```bash
cd review
python3 analysis/scripts/validate.py
python3 analysis/scripts/analyze_corpus.py
cd manuscript
pdflatex -interaction=nonstopmode -halt-on-error main.tex
bibtex main
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

No copyrighted PDFs are versioned. Stable DOI/publisher URLs are retained in the evidence table and bibliography. See `data/coding_schema.md` for field definitions and `reports/literature_status.md` for limitations.
