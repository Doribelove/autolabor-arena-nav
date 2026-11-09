#!/usr/bin/env python3
"""Read actual HBM tensor and device placement metadata via matching HBDK."""
import argparse
import collections
import hashlib
import importlib.metadata
import json
from pathlib import Path

from hbdk4.compiler.hbm import Hbm


def variable(value):
    t=value.type;q=t.quant_info
    quantization=None if q is None else dict(scales=list(map(float,q.scales)),zero_points=list(map(int,q.zero_points)),axis=q.channel_axis)
    return dict(name=value.name,shape=t.shape,dtype=str(t.np_dtype),semantic=value.input_semantic.name,
        quantization=quantization,children=[variable(c)for c in value.children])


def main():
    p=argparse.ArgumentParser();p.add_argument('--model',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    model=Hbm(str(args.model.resolve()));graphs=[]
    for graph in model.graphs:
        nodes=[dict(name=n.name,device=n.device.name,estimated_latency_us=n.estimated_latency_micros)for n in graph.nodes]
        graphs.append(dict(name=graph.name,num_cores=graph.num_cores,inputs=[variable(v)for v in graph.flatten_inputs],
            outputs=[variable(v)for v in graph.flatten_outputs],nodes=nodes,
            device_counts=dict(collections.Counter(n['device']for n in nodes))))
    report=dict(model=str(args.model.resolve()),sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
        bytes=args.model.stat().st_size,march=model.march_name,compiler=importlib.metadata.version('hbdk4-compiler'),graphs=graphs,
        scope='Actual compiled tensor/device placement metadata. Estimated latency fields are compiler estimates, not board measurements.')
    args.output.write_text(json.dumps(report,indent=2));print(json.dumps(dict(march=report['march'],graphs=[dict(name=g['name'],device_counts=g['device_counts'])for g in graphs])),flush=True)


if __name__=='__main__':main()
