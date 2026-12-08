"""Archive numerical traces without transient logs and check provenance."""
import gzip
import json
from pathlib import Path
import sys
from hashlib import sha256
from analysis import records


def archive(src, dest):
    rows = list(records(src))
    if not rows or len({r['sha'] for r in rows})!=1:
        raise ValueError('invalid experiment')
    dest.mkdir(parents=True)
    for r in rows:
        params = src/(r['profile']+'.yaml')
        assert sha256(params.read_bytes()).hexdigest() == r['config']
        (dest/params.name).write_bytes(params.read_bytes())
    (dest/'summary.csv').write_bytes((src/'summary.csv').read_bytes())
    with gzip.open(dest/'traces.jsonl.gz','wt') as out:
        for r in rows:
            out.write(json.dumps(r,separators=(',',':'),allow_nan=False)+'\n')


if __name__ == '__main__':
    archive(Path(sys.argv[1]),Path(sys.argv[2]))
