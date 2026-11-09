#!/usr/bin/env python3
"""Download a temporally subsampled, source-attributed rock dataset candidate."""
import concurrent.futures
import hashlib
import json
from pathlib import Path
import re
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[2]/'runtime/fcos_selftest_20261107/data/rocks'
REPO='akahukas/rock-segmentation-dataset'


def get(url):
    for retry in range(3):
        try:
            return urllib.request.urlopen(url,timeout=30)
        except OSError:
            if retry==2:raise
            time.sleep(1+retry)


def main():
    ROOT.mkdir(parents=True,exist_ok=True)
    with get('https://huggingface.co/api/datasets/'+REPO) as r:revision=json.load(r)['sha']
    url='https://huggingface.co/api/datasets/'+REPO+'/tree/'+revision+'?recursive=true&limit=1000'
    entries=[]
    while url:
        with get(url) as r:
            entries.extend(json.load(r));link=r.headers.get('Link','')
        match=re.search(r'<([^>]+)>; rel="next"',link)
        url=match.group(1) if match else None
    images=sorted(e['path'] for e in entries if e['path'].startswith('images/') and e['type']=='file')
    selected=[]
    for split in sorted({Path(p).parent.as_posix() for p in images}):
        # Adjacent source video frames are redundant for the initial dataset.
        selected.extend([p for p in images if Path(p).parent.as_posix()==split][::5])
    wanted=set(selected)|{str(Path(p.replace('images/','labels/',1)).with_suffix('.txt')) for p in selected}
    wanted.update(['README.md','LICENSE','classes.txt','data.yaml'])
    wanted.update(e['path']for e in entries if e['path'].startswith('assets/') and e['type']=='file')
    rows=[e for e in entries if e['path']in wanted and e['type']=='file']
    report=dict(source='https://huggingface.co/datasets/'+REPO,revision=revision,
                original_images=len(images),selected_images=len(selected),sampling='every fifth sorted frame per original split',files=[])
    def fetch(e):
        path=Path(e['path'])
        if path.is_absolute() or '..' in path.parts:raise ValueError(path)
        dst=ROOT/path;dst.parent.mkdir(parents=True,exist_ok=True)
        try:
            if not dst.exists() or dst.stat().st_size!=e['size']:
                with get('https://huggingface.co/datasets/'+REPO+'/resolve/'+revision+'/'+e['path'])as r:
                    data=r.read()
                if len(data)!=e['size']:raise ValueError('size mismatch')
                dst.write_bytes(data)
            sha=hashlib.sha256(dst.read_bytes()).hexdigest()
            expected=e.get('lfs',{}).get('oid')
            if expected and expected!=sha:raise ValueError('hash mismatch')
            return dict(path=e['path'],sha256=sha,bytes=dst.stat().st_size,ok=True)
        except Exception as exc:return dict(path=e['path'],ok=False,error=str(exc))
    with concurrent.futures.ThreadPoolExecutor(max_workers=8)as pool:
        for i,row in enumerate(pool.map(fetch,rows),1):
            report['files'].append(row)
            if i%40==0 or i==len(rows):
                (ROOT/'download_manifest.json').write_text(json.dumps(report,indent=2))
                print('rocks %d/%d'%(i,len(rows)),flush=True)
    if not all(r['ok']for r in report['files']):raise SystemExit('Incomplete download; rerun to resume')


if __name__=='__main__':main()
