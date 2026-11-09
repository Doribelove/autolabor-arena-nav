#!/usr/bin/env python3
"""Render measured validation/quantization progress without opening test sets."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[2]


def main():
    p=argparse.ArgumentParser();p.add_argument('--work',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    sources={}
    def read(path):
        raw=path.read_bytes();sources[str(path)]=hashlib.sha256(raw).hexdigest();return json.loads(raw)
    goal=read(ROOT/'config/fcos_optimization_goal.json');work=args.work;training={}
    names=dict(train_v3_real_only='v3 real only',train_v4_legacy_crops='v4 crop ablation',
        train_v5_road_real='v5 road data',train_v6_p2_real='v6 P2',train_v7_salsa='v7 reviewed data',
        train_v8_swim3='v8 paper data',train_v9_center_negatives='v9 center supervision',
        train_v10_taco_hard_crops='v10 hard crops',train_v11_fresh='v11 fresh30',
        train_v12_local_review='v12 local task labels',train_v13_natural_negatives='v13 natural negatives',
        train_v14_resolution1280='v14 resolution1280')
    for name,label in names.items():
        directory=work/name
        if not(directory/'run.json').exists():continue
        run=read(directory/'run.json');path=directory/'epochs.jsonl';epochs=[]
        if path.exists():
            raw=path.read_bytes();sources[str(path)]=hashlib.sha256(raw).hexdigest()
            # Only complete flushed JSONL lines are part of the snapshot.
            epochs=[json.loads(line)for line in raw.decode().splitlines(keepends=True)if line.endswith('\n')]
        training[name]=dict(label=label,status=run['status'],epochs=epochs,completed_epochs=run.get('completed_epochs',0),best_selection_score=run.get('best_selection_score'))
    variants={}
    for name,label in [('six_bpu_validation','INT8 O0'),('six_head16_stream_validation','Head INT16'),
            ('six_search8_validation','INT8 searched'),('six_o2_validation','INT8 O2'),('six_sensitive16_validation','4 projections INT16'),
            ('six_hardware_preprocess_validation','HW normalize'),('six_balanced128_validation','128 calibration'),
            ('six_normalized_o1_validation','HW normalize O1'),('six_bias8_validation','Bias8 isolated'),
            ('six_masked32_validation','Rear-mask calibration')]:
        path=work/name/'comparison.json'
        if path.exists():variants[label]=read(path)
    throughput=read(work/'six_saved_throughput/benchmark.json')if(work/'six_saved_throughput/benchmark.json').exists()else None
    optimized_throughput=read(work/'pipeline_preprocess4_benchmark/benchmark.json')if(work/'pipeline_preprocess4_benchmark/benchmark.json').exists()else None
    o1_throughput=read(work/'o1_pipeline_benchmark/comparison.json')if(work/'o1_pipeline_benchmark/comparison.json').exists()else None
    fig,axes=plt.subplots(2,2,figsize=(14,8.5),constrained_layout=True)
    for axis,category in zip(axes[0],['cigarette','paper']):
        for values in training.values():
            points=values['epochs']
            if points:axis.plot([r['epoch']for r in points],[100*r['validation']['per_class'][category]['ap50']for r in points],marker='.',label=values['label'])
        baseline=100*goal['current_baseline']['validation_ap50'][category]
        axis.axhline(baseline,color='black',ls=':',label='v1 baseline')
        axis.axhline(70,color='#238636',ls='--',label='target: 70% (final test)')
        axis.set(title=category.capitalize()+' / fixed public validation',xlabel='Epoch within experiment',ylabel='AP50 (%)',ylim=(0,105))
        axis.grid(alpha=.2);axis.legend(fontsize=8,loc='upper right')
    axis=axes[1,0];classes=goal['classes'];x=np.arange(len(classes));width=.75/max(1,len(variants))
    for i,(name,values)in enumerate(variants.items()):
        axis.bar(x+(i-(len(variants)-1)/2)*width,[100*values['ap50_drop'][c]for c in classes],width,label=name)
    axis.axhline(2,color='#d1242f',ls='--',label='maximum loss: 2 pp');axis.axhline(0,color='gray',lw=.6)
    axis.set(xticks=x,xticklabels=classes,ylabel='AP50 loss (percentage points)',title='Actual J6M quantization comparison / same 166 NV12 inputs')
    axis.tick_params(axis='x',rotation=15);axis.legend(fontsize=8);axis.grid(axis='y',alpha=.2)
    axis=axes[1,1];labels=list(variants);latencies=[variants[n]['bpu_timing_ms']['vendor_infer_ms']['p95']for n in labels]
    bars=axis.bar(labels,latencies,color=plt.get_cmap('tab10')(np.arange(len(labels))%10))
    for bar,value in zip(bars,latencies):axis.text(bar.get_x()+bar.get_width()/2,value+.3,'%.2f ms'%value,ha='center')
    axis.axhline(15,color='#d1242f',ls='--',label='target: P95 <= 15 ms');axis.set(ylabel='BPU task P95 (ms)',title='Board latency; capture / TF / map excluded',ylim=(0,max([25]+latencies)*1.15));axis.tick_params(axis='x',rotation=15,labelsize=8);axis.grid(axis='y',alpha=.2);axis.legend(fontsize=8,loc='upper left')
    if throughput:axis.text(.5,.88,'Saved four-view baseline: %.2f groups/s'%throughput['four_view_groups_per_s'],ha='center',transform=axis.transAxes,fontsize=9)
    if optimized_throughput:axis.text(.5,.82,'HW normalize + 4 CPU workers: %.2f groups/s (saved inputs)'%optimized_throughput['four_view_groups_per_s'],ha='center',transform=axis.transAxes,fontsize=9)
    if o1_throughput:axis.text(.5,.76,'Controlled O0 -> O1: %.2f -> %.2f saved groups/s'%(o1_throughput['four_view_groups_per_s']['baseline'],o1_throughput['four_view_groups_per_s']['candidate']),ha='center',transform=axis.transAxes,fontsize=9)
    timestamp=datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    fig.suptitle('FCOS optimization / measured progress / '+timestamp+'\nValidation results; final tests remain sealed. Vehicle accuracy is not measured.',fontsize=12)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True);fig.savefig(out/'progress.png',dpi=150);plt.close(fig)
    resolutions={}
    for size in [896,1280,1536]:
        path=work/'v4_full_resolution_v2'/('size_%d'%size)/'comparison.json'
        if not path.exists():continue
        base=read(path)['full']['per_class']
        refined_path=work/('refiner_linear_v4_backbone'if size==896 else'refiner_v4_on_full%d'%size)/'comparison.json'
        refined=read(refined_path)['refined']['per_class']if refined_path.exists()else None
        resolutions[str(size)]=dict(base={name:base[name]['ap50']for name in ['cigarette','paper']},
            refined={name:refined[name]['ap50']for name in ['cigarette','paper']}if refined else None)
    if resolutions:
        fig,axes=plt.subplots(1,2,figsize=(11,4.4),constrained_layout=True)
        sizes=sorted(map(int,resolutions))
        for axis,name in zip(axes,['cigarette','paper']):
            for kind,label,color in [('base','Full FCOS','#0969da'),('refined','Full FCOS + float ROI refiner','#bf8700')]:
                xs=[size for size in sizes if resolutions[str(size)][kind]is not None]
                ys=[100*resolutions[str(size)][kind][name]for size in xs]
                axis.plot(xs,ys,'o-',color=color,label=label)
                for x,y in zip(xs,ys):axis.annotate('%.1f'%y,(x,y),xytext=(0,8 if kind=='refined'else-15),textcoords='offset points',ha='center',color=color)
            axis.axhline(70,ls='--',color='#238636',label='Final-test target70%')
            axis.set(title=name.capitalize(),xlabel='Square model input size',ylabel='Fixed-validation AP50 (%)',xticks=sizes,ylim=(0,80))
            axis.grid(alpha=.2);axis.legend(loc='upper left',fontsize=8)
        fig.suptitle('Fixed v4 weights / same166 validation images / one full-view FCOS call\nFloat measurements; high-resolution BPU timing remains to be measured',fontsize=11)
        fig.savefig(out/'resolution_refiner.png',dpi=160);plt.close(fig)
    report=dict(created=timestamp,training=training,quantization=variants,throughput=throughput,optimized_throughput=optimized_throughput,o1_throughput=o1_throughput,resolutions=resolutions,source_sha256=sources,
        scope='Validation/board saved-input measurements only. No final-test results, independent vehicle labels or metric localization truth read/generated.')
    (out/'progress.json').write_text(json.dumps(report,indent=2));print(str(out/'progress.png'))


if __name__=='__main__':main()
