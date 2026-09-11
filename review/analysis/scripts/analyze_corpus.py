#!/usr/bin/env python3
"""Generate transparent interim corpus counts using Python's standard library."""
import csv, json
from collections import Counter
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
rows=list(csv.DictReader((ROOT/'data/papers.csv').open()))
included=[r for r in rows if r['included']=='yes']
underwater_learning=[r for r in included if r['stage']=='learning' and r['underwater_evidence']=='yes']
counts=Counter(r['domain'] for r in underwater_learning)
out=ROOT/'analysis/outputs'; out.mkdir(exist_ok=True)
with (out/'domain_counts.csv').open('w',newline='') as f:
 w=csv.writer(f); w.writerow(['domain','n']); w.writerows(sorted(counts.items()))
nav_control=counts['navigation']+counts['control']
manip=counts['manipulation']+counts['physical_interaction']
(out/'corpus_summary.tex').write_text(
 f"\\newcommand{{\\IncludedCount}}{{{len(included)}}}\n"
 f"\\newcommand{{\\DirectLearningCount}}{{{len(underwater_learning)}}}\n"
 f"\\newcommand{{\\NavControlCount}}{{{nav_control}}}\n"
 f"\\newcommand{{\\LearningManipCount}}{{{manip}}}\n")
with (ROOT/'data/papers_master.json').open('w') as f: json.dump(rows,f,indent=2)
print(f'included={len(included)} direct_underwater_learning={len(underwater_learning)} nav_control={nav_control} manipulation_interaction={manip}')
