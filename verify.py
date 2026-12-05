from pathlib import Path
import hashlib
r=Path(__file__).resolve().parent
for line in (r/'SHA256SUMS.txt').read_text().splitlines():
 h,p=line.split('  ',1); f=(r/p).resolve(); assert f.is_relative_to(r)
 assert hashlib.sha256(f.read_bytes()).hexdigest()==h,p
print('All public file SHA256 checks passed')
