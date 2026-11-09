#!/usr/bin/env python3
"""Download new SALSA/OpenLitterMap cigarette images for annotation review.

TACO-derived members are excluded. The source's broad Paper/Plastic categories
are not silently converted into paper scraps or beverage bottles.
"""
import argparse
import collections
import concurrent.futures
import hashlib
import json
from pathlib import Path
import time
from urllib.parse import urlparse

from PIL import Image,ImageOps
import requests


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True)
    p.add_argument('--paper-review-with-plan',type=Path,help='Review source Paper boxes only on proposed training images; no automatic label mapping')
    args=p.parse_args()
    root=args.source.resolve();source=json.loads((root/'source.json').read_text());raw=(root/'annotations.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=source['annotation_sha256']:raise ValueError('Pinned source annotations changed')
    doc=json.loads(raw);by_image=collections.defaultdict(list)
    for annotation in doc['annotations']:by_image[annotation['image_id']].append(annotation)
    category=8 if args.paper_review_with_plan else 0
    rows=[r for r in doc['images']if not r['file_name'].startswith('batch_')and
        any(a['category_id']==category for a in by_image[r['id']])]
    if args.paper_review_with_plan:
        plan=json.loads(args.paper_review_with_plan.read_text());existing={r['image_id']:r['proposed_split']for r in plan['rows']}
        def training_candidate(row):
            if row['id']in existing:return existing[row['id']]=='train'
            bucket=int(hashlib.sha256(('20261108_salsa_'+str(row['id'])).encode()).hexdigest()[:8],16)%100
            return bucket>=30
        rows=[r for r in rows if training_candidate(r)]
    manifest_name='download_paper_review.json'if args.paper_review_with_plan else'download_manifest.json'
    out=root/'images';out.mkdir(exist_ok=True)
    def fetch(row):
        name=Path(row['file_name']);url=row['flickr_url']
        if name.name!=str(name)or urlparse(url).hostname!='cv4ld.blob.core.windows.net':raise ValueError('Unexpected source location')
        target=out/name;result=dict(image_id=row['id'],file_name=str(name),url=url,license=row['license'],
            width=row['width'],height=row['height'],annotations=by_image[row['id']],training_eligible=False)
        for attempt in range(4):
            try:
                if not target.exists():
                    response=requests.get(url,timeout=45);response.raise_for_status()
                    temporary=target.with_suffix('.part');temporary.write_bytes(response.content);temporary.replace(target)
                with Image.open(target)as image:image.verify()
                with Image.open(target)as image:
                    orientation=image.getexif().get(274,1)
                    if ImageOps.exif_transpose(image).size!=(row['width'],row['height']):raise ValueError('Source image/annotation size mismatch')
                result.update(ok=True,bytes=target.stat().st_size,sha256=hashlib.sha256(target.read_bytes()).hexdigest(),exif_orientation=orientation)
                return result
            except (requests.RequestException,OSError,ValueError)as error:
                result['error']=str(error);time.sleep(attempt+1)
        result['ok']=False;return result
    report=dict(source=source,annotation_licenses=doc['licenses'],selected_images=len(rows),
        criteria='New OpenLitterMap images with source '+('Paper'if args.paper_review_with_plan else'Cigarette')+' boxes; no TACO-derived files.',
        source_category=category,reserved_split_plan=str(args.paper_review_with_plan.resolve())if args.paper_review_with_plan else None,
        status='review_only',training_eligible=False,files=[])
    with concurrent.futures.ThreadPoolExecutor(max_workers=4)as pool:
        futures=[pool.submit(fetch,row)for row in rows]
        for future in concurrent.futures.as_completed(futures):
            report['files'].append(future.result())
            report['downloaded_images']=sum(bool(r.get('ok'))for r in report['files'])
            (root/manifest_name).write_text(json.dumps(report,indent=2))
            if len(report['files'])%10==0 or len(report['files'])==len(rows):
                print('SALSA '+str(len(report['files']))+'/'+str(len(rows))+' verified '+str(report['downloaded_images']),flush=True)
    if report['downloaded_images']!=len(rows):raise SystemExit('Some review images failed; manifest records each result')


if __name__=='__main__':main()
