#!/usr/bin/env python3
"""Expose the calibrated GAP feature without changing the existing six-logit graph."""
import argparse
import copy
import hashlib
import json
from pathlib import Path

import onnx
from onnx import helper, TensorProto

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'
FEATURE='/pool/GlobalAveragePool_output_0_calibrated'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=False)
    parent=WORK/'ptq_six_residual';source=parent/'build/fcos_six_residual_ptq_model.onnx'
    source_job=json.loads((parent/'job.json').read_bytes());board=json.loads((WORK/'six_residual_postcompile/comparison.json').read_bytes())
    if board['model_sha256']!=sha(parent/'build/fcos_six_residual.hbm') or len(source_job['calibration'])!=64:
        raise ValueError('Original actual six-way BPU and64train calibration required')
    original=onnx.load(str(source));model=copy.deepcopy(original)
    if len(model.graph.output)!=1 or model.graph.output[0].name!='six_class_logits':
        raise ValueError('Original actual six-logit graph required')
    producers=[node for node in model.graph.node if FEATURE in node.output]
    consumers=[node for node in model.graph.node if FEATURE in node.input]
    if len(producers)!=1 or producers[0].op_type!='HzCalibration' or len(consumers)!=2:
        raise ValueError('Expected shared calibrated GAP input to linear/hidden classifiers')
    if {node.name for node in consumers}!={'/classifier/linear/Conv','/classifier/hidden/Conv'}:
        raise ValueError('Actual feature tap does not precede both classifier branches')
    model.graph.output.append(helper.make_tensor_value_info(FEATURE,TensorProto.FLOAT,[1,384,1,1]))
    # The existing graph already contains HMCT custom calibration operators.
    # Prove original nodes/parameters/IO are byte-identical rather than treating
    # the stock ONNX checker as an implementation of those custom operators.
    if (len(original.graph.node)!=len(model.graph.node)
            or any(a.SerializeToString()!=b.SerializeToString()for a,b in zip(original.graph.node,model.graph.node))
            or any(a.SerializeToString()!=b.SerializeToString()for a,b in zip(original.graph.initializer,model.graph.initializer))
            or original.graph.output[0].SerializeToString()!=model.graph.output[0].SerializeToString()):
        raise ValueError('Original calibrated computation changed')
    destination=output/'six_feature_tap_ptq.onnx';onnx.save(model,str(destination))
    verification=dict(passed=True,output_sha256=sha(destination),source_ptq_sha256=sha(source),
        source_hbm_sha256=board['model_sha256'],source_job_sha256=sha(parent/'job.json'),feature_tensor=FEATURE,
        original_nodes_parameters_and_output_byte_identical=True,appended_output_shape=[1,384,1,1],
        scope='Structural calibrated-model output tap only. Original weights/calibration/nodes/six-logit output unchanged. Actual HBM logits must be compared to original before reusing its features for adaptation.')
    (output/'verification.json').write_text(json.dumps(verification,indent=2))
    config=json.loads((parent/'compile.yaml').read_bytes())
    config['model_parameters'].update(working_dir=str(output/'build'),output_model_file_prefix='fcos_six_feature_tap')
    config['compiler_parameters']['optimize_level']='O0'
    (output/'compile.yaml').write_text(json.dumps(config,indent=2));(output/'source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(verification),flush=True)


if __name__=='__main__':main()
