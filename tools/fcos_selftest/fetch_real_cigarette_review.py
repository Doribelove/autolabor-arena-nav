#!/usr/bin/env python3
"""Fetch a review subset of original CC0 cigarette photos, not training labels."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.parse import quote
import zipfile

from PIL import Image,ImageDraw,ImageOps
import requests
from requests.adapters import HTTPAdapter
from urllib3.util.retry import Retry

from fetch_click_focus import RangeReader
from prepare_dpx import ROOT

REPO='Hasegawa1111/cigarette_butts_on_the_road_Photo'


def main():
    p=argparse.ArgumentParser();p.add_argument('--count',type=int,default=32);args=p.parse_args()
    out=ROOT/'runtime/fcos_goal_20261108/real_cigarette_photos';out.mkdir(exist_ok=True)
    session=requests.Session();session.mount('https://',HTTPAdapter(max_retries=Retry(total=4,backoff_factor=1,status_forcelist=[429,500,502,503,504])))
    response=session.get('https://huggingface.co/api/datasets/'+REPO,timeout=30);response.raise_for_status();meta=response.json()
    commit=meta['sha'];(out/'repository.json').write_text(json.dumps(meta,indent=2))
    response=session.get('https://huggingface.co/api/datasets/'+REPO+'/tree/'+commit,params=dict(recursive='true',limit=1000),timeout=30);response.raise_for_status()
    archive_info=next(r for r in response.json()if r['path'].endswith('.zip'))
    url='https://huggingface.co/datasets/'+REPO+'/resolve/'+commit+'/'+quote(archive_info['path'])+'?download=true'
    reader=RangeReader(url,archive_info['size']);rows=[]
    with zipfile.ZipFile(reader)as z:
        names=sorted(n for n in z.namelist()if Path(n).suffix.lower()in ('.jpg','.jpeg','.png')and'__MACOSX'not in n and not Path(n).name.startswith('.'))
        (out/'archive_inventory.json').write_text(json.dumps(z.namelist(),ensure_ascii=False,indent=2))
        # Spread the review across the delivered photo order, without detector scores.
        indices=sorted({round(i*(len(names)-1)/max(1,args.count-1))for i in range(min(args.count,len(names)))})
        for i in indices:
            name=names[i];payload=z.read(name) # zipfile verifies member CRC
            dest=out/('review_%04d'%i+Path(name).suffix.lower());dest.write_bytes(payload)
            with Image.open(dest)as im:w,h=ImageOps.exif_transpose(im).size
            rows.append(dict(file_name=dest.name,member=name,width=w,height=h,bytes=len(payload),sha256=hashlib.sha256(payload).hexdigest(),zip_crc=z.getinfo(name).CRC,
                annotation_status='unlabeled',training_eligible=False))
            print('Fetched '+dest.name,flush=True)
    report=dict(repository='https://huggingface.co/datasets/'+REPO,commit=commit,license='cc0-1.0 per author README',
        archive_bytes=archive_info['size'],archive_lfs_sha256=archive_info.get('lfs',{}).get('oid'),full_archive_hash_verified=False,
        total_photo_members=len(names),received_range_bytes=reader.received,images=rows,
        note='Original photographs for visual review. No annotations supplied; not used for training or evaluation.')
    (out/'manifest.json').write_text(json.dumps(report,indent=2))
    contact=Image.new('RGB',(1600,((len(rows)+3)//4)*320),'white');draw=ImageDraw.Draw(contact)
    for i,row in enumerate(rows):
        with Image.open(out/row['file_name'])as im:
            image=ImageOps.exif_transpose(im).convert('RGB');image.thumbnail((400,295))
        x=i%4*400;y=i//4*320;contact.paste(image,(x,y+22));draw.text((x,y),row['file_name'],fill='black')
    contact.save(out/'contact.jpg');print(json.dumps({k:v for k,v in report.items()if k!='images'}),flush=True)


if __name__=='__main__':main()
