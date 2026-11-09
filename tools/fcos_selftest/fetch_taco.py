#!/usr/bin/env python3
"""Fetch the exact task subset using TACO annotations and a public image mirror."""
import concurrent.futures
import hashlib
import json
from pathlib import Path
import time
import urllib.request

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT/'runtime/fcos_selftest_20261107/data/taco'
MAPPING = {59:'cigarette',30:'paper',31:'paper',32:'paper',33:'paper',4:'bottle',5:'bottle'}


def main():
    annotations = json.loads((DATA/'annotations.json').read_text())
    selected = {a['image_id'] for a in annotations['annotations'] if a['category_id'] in MAPPING}
    rows = [a for a in annotations['images'] if a['id'] in selected]
    with urllib.request.urlopen('https://huggingface.co/api/datasets/pictograph/taco',timeout=20) as response:
        revision = json.load(response)['sha']
    manifest = dict(annotation_source='https://github.com/pedropro/TACO',
        annotation_sha256=hashlib.sha256((DATA/'annotations.json').read_bytes()).hexdigest(),
        mirror='https://huggingface.co/datasets/pictograph/taco',revision=revision,
        category_mapping=MAPPING,selected_images=len(rows),files=[])

    def fetch(row):
        name = Path(row['file_name'])
        if name.is_absolute() or '..' in name.parts: raise ValueError('Invalid source filename')
        target = DATA/'images'/name
        target.parent.mkdir(parents=True,exist_ok=True)
        url='https://huggingface.co/datasets/pictograph/taco/resolve/'+revision+'/train/'+row['file_name'].replace('/','_')
        result=dict(image_id=row['id'],file_name=row['file_name'],url=url)
        for attempt in range(3):
            try:
                if not target.exists():
                    with urllib.request.urlopen(url,timeout=40) as response, target.with_suffix('.part').open('wb') as stream:
                        while True:
                            chunk=response.read(1024*1024)
                            if not chunk: break
                            stream.write(chunk)
                    target.with_suffix('.part').replace(target)
                with Image.open(target) as image:
                    if image.size != (row['width'],row['height']):
                        raise ValueError('Image dimensions disagree with original annotations')
                    image.verify()
                result.update(bytes=target.stat().st_size,sha256=hashlib.sha256(target.read_bytes()).hexdigest(),ok=True)
                return result
            except Exception as exc:
                result['error']=str(exc)
                time.sleep(attempt+1)
        result['ok']=False
        return result

    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        futures=[pool.submit(fetch,row) for row in rows]
        for i,future in enumerate(concurrent.futures.as_completed(futures),1):
            manifest['files'].append(future.result())
            if i%20==0 or i==len(rows):
                manifest['completed']=i
                manifest['downloaded']=sum(bool(r.get('ok')) for r in manifest['files'])
                (DATA/'download_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
                print('TACO %d/%d, verified %d'%(i,len(rows),manifest['downloaded']),flush=True)
    if manifest['downloaded'] != len(rows): raise SystemExit('Some images failed; rerun resumes verified files')


if __name__=='__main__':main()
