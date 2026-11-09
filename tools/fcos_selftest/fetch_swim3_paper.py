#!/usr/bin/env python3
"""Fetch frozen SWiM3 paper training families using a sparse source checkout."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import re
import subprocess


def main():
    p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);args=p.parse_args()
    root=args.source.resolve();plan_path=root/'paper_selection_plan.json';plan=json.loads(plan_path.read_text())
    repository=root/'reference_labels'
    actual=subprocess.check_output(['git','-C',str(repository),'rev-parse','HEAD'],text=True).strip()
    if actual!=plan['source']['commit']:raise ValueError('Reference checkout differs from pinned source')
    groups=collections.defaultdict(list)
    for row in plan['rows']:
        if row['split']=='train':groups[row['group']].append(row)
    selected=[sorted(rows,key=lambda row:row['member']['path'])[0]for group,rows in sorted(groups.items())]
    patterns=(repository/'.git/info/sparse-checkout').read_text().splitlines()
    for row in selected:
        if any(len(v)!=5 for v in row['labels']):raise ValueError('Expected axis-aligned five-column YOLO labels')
        path=row['member']['path']
        if re.search(r'[\[\]*?\\]',path):raise ValueError('Sparse path requires pattern escaping')
        patterns.append('/'+path)
    # Git 2.25 supports set but has no sparse-checkout add subcommand.
    with (root/'sparse_images_fetch_verified.log').open('w')as log:
        subprocess.run(['git','-C',str(repository),'sparse-checkout','set','--no-cone',*sorted(set(patterns))],
            check=True,stdout=log,stderr=subprocess.STDOUT,timeout=900)
    files=[]
    for row in selected:
        path=repository/row['member']['path'];raw=path.read_bytes()
        if hashlib.sha1(b'blob '+str(len(raw)).encode()+b'\0'+raw).hexdigest()!=row['member']['sha']:
            raise ValueError('Source Git blob mismatch')
        files.append(dict(**row,sha256=hashlib.sha256(raw).hexdigest(),bytes=len(raw)))
    report=dict(source_plan_sha256=hashlib.sha256(plan_path.read_bytes()).hexdigest(),source_commit=actual,
        selection='One export per source filename family, frozen train only; explicit _aug versions excluded. No validation/test image fetch.',
        files=files,training_eligible=False,
        annotation_taxonomy='Old_version labels use classes.txt; class 5 visually matched paper in 12 training previews. Current Dataset labels instead contain three broad classes.',
        caveat='Filename families can share a physical object or scene; source holdouts are not evidence of scene independence.')
    (root/'paper_download_manifest.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(training_families=len(files),source_paper_boxes=sum(1 for r in files for v in r['labels']if int(v[0])==5),bytes=sum(r['bytes']for r in files))),flush=True)


if __name__=='__main__':main()
