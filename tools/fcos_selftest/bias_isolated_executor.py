#!/usr/bin/env python3
"""One fresh emulated Python process per quantized bias-correction layer.

Isolates ORT/custom-operator heaps after the in-process experiment aborted.
It changes no bias update formula or model data. The full float reference
still uses the original executor. No SDK files are modified.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
from hmct.executor import ORTExecutor
from hmct.ir import load_model
from bias_prefix_executor import dependency_prefix

ROOT = Path(__file__).resolve().parents[2]


class IsolatedBiasExecutor:
    _dataset = None
    _input_manifest = None
    _index = 0

    def __init__(self, model):
        self._model = load_model(model).proto

    def create_session(self):
        return self

    def forward_with_batch(self, input_data, batch_size=1, output_names=None, progressbar=None):
        if output_names is None or len(output_names) != 1:
            return ORTExecutor(self._model).create_session().forward_with_batch(
                input_data,batch_size=batch_size,output_names=output_names,progressbar=progressbar)
        if batch_size != 1:
            raise ValueError('Bias isolation currently supports SDK default batch1')
        work = Path(os.environ['FCOS_BIAS_ISOLATED_WORKDIR']).resolve()
        work.mkdir(parents=True,exist_ok=True)
        cls = type(self)
        if cls._dataset is None:
            cls._dataset = input_data  # retain identity, preventing id reuse
            directory = work/'inputs'
            directory.mkdir(exist_ok=False)
            rows = []
            for i in range(input_data.number_of_samples):
                files = {}
                for name,array in input_data.get_data(start=i,end=i+1).items():
                    path = directory/('%03d_%d.npy'%(i,len(files)))
                    np.save(path,array)
                    files[name] = str(path)
                rows.append(files)
            cls._input_manifest = work/'inputs.json'
            cls._input_manifest.write_text(json.dumps(rows,indent=2))
        elif cls._dataset is not input_data:
            raise ValueError('Unexpected different Dataset in one isolated bias pass')
        index = cls._index
        cls._index += 1
        logs = work/'logs'
        logs.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='node-',dir=work) as temporary:
            temporary = Path(temporary)
            model = dependency_prefix(self._model,output_names[0])
            path = temporary/'model.onnx'
            path.write_bytes(model.SerializeToString())
            job = temporary/'job.json'
            job.write_text(json.dumps(dict(model=str(path),inputs=str(cls._input_manifest),
                output_name=output_names[0],output_directory=str(temporary/'outputs'))))
            command = [str(ROOT/'runtime/igo_box64_20261107/build/box64'),sys.executable,'-B',
                str(ROOT/'tools/fcos_selftest/oe391_entry.py'),str(Path(__file__).resolve()),'--child',str(job)]
            start = time.monotonic()
            with (logs/('%04d.log'%index)).open('w') as log:
                code = subprocess.run(command,stdout=log,stderr=subprocess.STDOUT).returncode
            record = dict(index=index,output_name=output_names[0],returncode=code,elapsed_s=time.monotonic()-start,
                prefix_nodes=len(model.graph.node),command=command,
                executor_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
            (logs/('%04d.json'%index)).write_text(json.dumps(record,indent=2))
            if code:
                raise RuntimeError('Isolated bias layer failed; inspect '+str(logs/('%04d.log'%index)))
            names = json.loads((temporary/'outputs/outputs.json').read_text())
            arrays = [np.load(temporary/'outputs'/name) for name in names]
            if len(arrays) != input_data.number_of_samples or not all(np.isfinite(a).all() for a in arrays):
                raise ValueError('Invalid isolated bias output')
            return {output_names[0]: arrays}


def child(job_file):
    job = json.loads(Path(job_file).read_text())
    output = Path(job['output_directory'])
    output.mkdir()
    executor = ORTExecutor(job['model']).create_session()
    names = []
    for i,files in enumerate(json.loads(Path(job['inputs']).read_text())):
        arrays = {name:np.load(path) for name,path in files.items()}
        result = executor.forward(arrays,output_names=[job['output_name']])[job['output_name']]
        name = '%03d.npy'%i
        np.save(output/name,result)
        names.append(name)
    (output/'outputs.json').write_text(json.dumps(names))


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] != '--child':
        raise SystemExit('This module is used by the offline bias compiler')
    child(sys.argv[2])
