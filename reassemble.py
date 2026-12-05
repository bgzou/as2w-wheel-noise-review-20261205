from pathlib import Path
import json,hashlib,gzip
r=Path(__file__).resolve().parent
for e in json.loads((r/'MANIFEST.json').read_text()):
 b=b''.join(gzip.decompress((r/p).read_bytes()) if p.endswith('.gz') else (r/p).read_bytes() for p in e['parts'])
 assert hashlib.sha256(b).hexdigest()==e['public_sha256'],e['source_id']
 d=r/'reassembled'/e['source_id'];d.parent.mkdir(parents=True,exist_ok=True);d.write_bytes(b)
print('All split text assets reassembled and SHA verified')
