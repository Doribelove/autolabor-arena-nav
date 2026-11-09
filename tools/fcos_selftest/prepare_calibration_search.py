#!/usr/bin/env python3
"""Prepare a controlled int8 max/KL calibration comparison on existing data."""
import argparse
import hashlib
import json
from pathlib import Path


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--source-job',type=Path,required=True)
    p.add_argument('--calibration-manifest',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    config=json.loads((args.source_job/'compile.yaml').read_text())
    manifest=json.loads(args.calibration_manifest.read_text())
    if manifest['public_split']!='train' or manifest['reserved_vehicle_sessions']!=['indoor_spot']:
        raise ValueError('Expected the recorded training/outdoor calibration recipe')
    rows=manifest['calibration']
    cal=Path(config['calibration_parameters']['cal_data_dir']).resolve()
    if {Path(r['file']).resolve() for r in rows}!=set(cal.glob('*.npy')):
        raise ValueError('Calibration files differ from the manifest')
    for row in rows:
        if sha(row['file'])!=row['sha256'] or sha(row['path'])!=row['source_sha256']:
            raise ValueError('Calibration source/tensor changed')
    config['model_parameters'].pop('node_info',None)
    quant=dict(model_config=dict(activation=dict(calibration_type=['max','kl'],
        max_percentile=[.99995,1.0],per_channel=True),
        modelwise_search=dict(metric='cosine-similarity')))
    config['calibration_parameters']=dict(cal_data_dir=str(cal),quant_config=quant)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    config['model_parameters']['working_dir']=str(out/'build')
    (out/'compile.yaml').write_text(json.dumps(config,indent=2))
    recipe=dict(source_job=str(args.source_job.resolve()),
        source_config_sha256=sha(args.source_job/'compile.yaml'),
        onnx_sha256=sha(config['model_parameters']['onnx_model']),
        calibration_manifest=str(args.calibration_manifest.resolve()),
        calibration_manifest_sha256=sha(args.calibration_manifest),
        calibration=rows,quant_config=quant,
        official_reference='https://doc.oe.horizon.auto/3.9.1/guide/tools_guide/quantize_tools/hb_compile/quant_config.html',
        scope='Same float graph, calibration images and compiler options; int8 modelwise max/KL threshold search. No validation/test images used in calibration.')
    (out/'precision_recipe.json').write_text(json.dumps(recipe,indent=2))
    print(json.dumps(dict(output=str(out),calibration_images=len(rows))))


if __name__=='__main__':main()
