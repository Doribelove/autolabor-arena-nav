#!/usr/bin/env python3
"""Fetch paper examples and selected confusers from the public CLICK ZIP.

HTTP ranges avoid downloading the entire 5.57 GB archive. ZIP CRCs are checked
per extracted member; the full upstream ZIP hash is not claimed as verified.
"""
import collections
import hashlib
import io
import json
from pathlib import Path
import random
import requests
import time
import zipfile
import zlib
import threading
from concurrent.futures import ThreadPoolExecutor,as_completed

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'runtime/fcos_focus_20261108'


class RangeReader(io.RawIOBase):
    def __init__(self,url,size):
        self.url=url;self.size=size;self.pos=0;self.start=0;self.cache=b'';self.received=0
        self.session=requests.Session()
    def seekable(self):return True
    def readable(self):return True
    def tell(self):return self.pos
    def seek(self,offset,whence=0):
        self.pos=offset if whence==0 else self.pos+offset if whence==1 else self.size+offset
        return self.pos
    def read(self,n=-1):
        if n<0:n=self.size-self.pos
        n=min(n,self.size-self.pos)
        if n<=0:return b''
        if not(self.start<=self.pos and self.pos+n<=self.start+len(self.cache)):
            end=min(self.size,self.pos+max(n,65536))-1
            for attempt in range(4):
                try:
                    r=self.session.get(self.url,headers={'Range':f'bytes={self.pos}-{end}','Accept-Encoding':'identity'},timeout=(20,90))
                    expected=f'bytes {self.pos}-{end}/{self.size}'
                    if r.status_code!=206 or r.headers.get('Content-Range')!=expected:
                        raise IOError('Server did not honor exact byte range')
                    if len(r.content)!=end-self.pos+1:raise IOError('Short range response')
                    self.start=self.pos;self.cache=r.content;self.received+=len(r.content);break
                except (requests.RequestException,IOError):
                    if attempt==3:raise
                    time.sleep(1+attempt)
        data=self.cache[self.pos-self.start:self.pos-self.start+n];self.pos+=n;return data


def main():
    meta=json.loads((OUT/'click_root_files.json').read_text())[0]['content_details']
    reader=RangeReader(meta['download_url'],meta['size']);dest=OUT/'click';dest.mkdir(exist_ok=True)
    manifest=[]
    with zipfile.ZipFile(reader)as archive:
        names=archive.namelist();(OUT/'click_zip_inventory.json').write_text(json.dumps(names))
        print('members',len(names),'annotations',[n for n in names if n.lower().endswith('.json')],flush=True)
        def fetch(name,source_archive=archive):
            p=Path(name)
            if p.is_absolute()or'..'in p.parts:raise ValueError('Invalid archive member')
            target=dest/p;target.parent.mkdir(parents=True,exist_ok=True)
            if not target.exists():
                data=source_archive.read(name);target.write_bytes(data)
            else:data=target.read_bytes()
            if zlib.crc32(data)&0xffffffff!=source_archive.getinfo(name).CRC:
                data=source_archive.read(name);target.write_bytes(data)
            manifest.append(dict(member=name,bytes=len(data),sha256=hashlib.sha256(data).hexdigest(),zip_crc=source_archive.getinfo(name).CRC))
            return target
        annotations=[n for n in names if n.lower().endswith('.json')and 'multi' in n.lower()]
        docs=[]
        for n in annotations:
            p=fetch(n);d=json.loads(p.read_text());docs.append((n,d));counts=collections.Counter(a['category_id']for a in d['annotations'])
            print(n,len(d['images']),{c['name']:counts[c['id']]for c in d['categories']},flush=True)
        if not docs:raise ValueError('No multiclass COCO annotations')
        rng=random.Random(20261108);selected=[]
        for n,d in docs:
            categories={c['id']:c['name']for c in d['categories']};paper={k for k,v in categories.items()if v.lower()=='crumbled paper'}
            if len(paper)!=1:raise ValueError('Unknown paper taxonomy')
            positive={a['image_id']for a in d['annotations']if a['category_id']in paper}
            # Known non-paper classes help distinguish white bags/foil/cups.
            for label in ['Plastic Bag','Paper Cup','Silver Foil']:
                candidates=sorted({a['image_id']for a in d['annotations']if categories[a['category_id']]==label}-positive)
                rng.shuffle(candidates);positive.update(candidates[:20 if 'train' in n else 5])
            for row in d['images']:
                if row['id']not in positive:continue
                split='train'if 'train' in n else 'val'if 'val' in n else 'test'
                base=Path(row['file_name']).name
                options=[m for m in names if Path(m).name==base and split in Path(m).parts and 'images' in Path(m).parts]
                if len(options)!=1:raise ValueError('Ambiguous source image: '+str((n,row,options)))
                selected.append(dict(annotation=n,image_id=row['id'],member=options[0],split=split))
        (OUT/'click_selection.json').write_text(json.dumps(selected,indent=2))
        local=threading.local();readers=[]
        def image_fetch(row):
            if not hasattr(local,'archive'):
                local.reader=RangeReader(meta['download_url'],meta['size']);readers.append(local.reader)
                local.archive=zipfile.ZipFile(local.reader)
            return fetch(row['member'],local.archive)
        with ThreadPoolExecutor(max_workers=4)as pool:
            for i,future in enumerate(as_completed([pool.submit(image_fetch,row)for row in selected])):
                future.result()
                if i%10==0:print('fetched',i+1,'/',len(selected),'network_bytes',reader.received+sum(r.received for r in readers),flush=True)
        reader.received+=sum(r.received for r in readers)
    report=dict(source='https://data.mendeley.com/datasets/htcvvz6fm2/2',license='CC BY 4.0',
        upstream_archive_sha256=meta['sha256_hash'],full_archive_verified=False,selection=selected,
        files=manifest,network_bytes=reader.received)
    (OUT/'click_download.json').write_text(json.dumps(report,indent=2));print('complete',len(selected),reader.received,flush=True)


if __name__=='__main__':main()
