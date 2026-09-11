#!/usr/bin/env python3
import csv,re,sys
from pathlib import Path
R=Path(__file__).resolve().parents[2]
rows=list(csv.DictReader((R/'data/papers.csv').open()))
assert len({r['paper_id'] for r in rows})==len(rows), 'duplicate paper_id'
assert len({r['cite_key'] for r in rows})==len(rows), 'duplicate cite_key'
bib=(R/'bibliography/references.bib').read_text()
bibkeys=set(re.findall(r'@\w+\{([^,]+),',bib))
tex='\n'.join(p.read_text() for p in (R/'manuscript').rglob('*.tex'))
cites=set(k.strip() for group in re.findall(r'\\cite[t|p]?\{([^}]+)\}',tex) for k in group.split(','))
datakeys={r['cite_key'] for r in rows}
errors=[]
for k in sorted(cites):
 if k not in bibkeys: errors.append(f'missing BibTeX: {k}')
 if k not in datakeys: errors.append(f'missing data row: {k}')
for r in rows:
 if r['included']=='yes' and r['cite_key'] not in bibkeys: errors.append(f'included without BibTeX: {r["cite_key"]}')
if errors: print('\n'.join(errors)); sys.exit(1)
print(f'validated {len(rows)} records, {len(cites)} cited keys, {len(bibkeys)} BibTeX entries')
