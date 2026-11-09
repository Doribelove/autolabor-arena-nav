#!/usr/bin/env python3
"""Remove unreachable shape branches from a completed saved PTQ model.

Does not rerun or alter calibration, weights or any output-reachable node.
All retained node/tensor/I/O serialization identities are checked explicitly.
"""
import argparse
import collections
import copy
import hashlib
import json
from pathlib import Path

import onnx


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-job', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    parent = args.source_job.resolve()
    config = json.loads((parent / 'compile.yaml').read_bytes())
    source = parent / 'build' / (config['model_parameters']['output_model_file_prefix'] + '_ptq_model.onnx')
    model = onnx.load(str(source))
    by_output = {name: node for node in model.graph.node for name in node.output}
    needed = {value.name for value in model.graph.output}
    pending = list(needed)
    while pending:
        node = by_output.get(pending.pop())
        if node is None:
            continue
        for name in node.input:
            if name and name not in needed:
                needed.add(name)
                pending.append(name)
    kept = [node for node in model.graph.node if any(name in needed for name in node.output)]
    removed = [node for node in model.graph.node if not any(name in needed for name in node.output)]
    if not removed or any(node.op_type == 'Shape' for node in kept):
        raise ValueError('Expected only unreachable Shape nodes; review a different graph separately')
    result = copy.deepcopy(model)
    del result.graph.node[:]
    result.graph.node.extend(kept)
    initializers = [value for value in model.graph.initializer if value.name in needed]
    del result.graph.initializer[:]
    result.graph.initializer.extend(initializers)
    values = [value for value in model.graph.value_info if value.name in needed]
    del result.graph.value_info[:]
    result.graph.value_info.extend(values)
    quant = [value for value in model.graph.quantization_annotation if value.tensor_name in needed]
    del result.graph.quantization_annotation[:]
    result.graph.quantization_annotation.extend(quant)
    if [node.SerializeToString() for node in result.graph.node] != [node.SerializeToString() for node in kept]:
        raise ValueError('Reachable computation changed')
    if [value.SerializeToString() for value in result.graph.initializer] != [value.SerializeToString() for value in initializers]:
        raise ValueError('Retained weights/calibration constants changed')
    if ([value.SerializeToString() for value in result.graph.input] != [value.SerializeToString() for value in model.graph.input] or
        [value.SerializeToString() for value in result.graph.output] != [value.SerializeToString() for value in model.graph.output]):
        raise ValueError('Declared tensor interface changed')
    onnx.checker.check_model(result)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    destination = output / 'fcos_selftest6_pruned_ptq.onnx'
    onnx.save(result, str(destination))
    proof = dict(passed=True, source_model=str(source), source_sha256=sha(source), output_sha256=sha(destination),
        retained_nodes=len(kept), removed_nodes=len(removed), removed_by_type=dict(collections.Counter(node.op_type for node in removed)),
        retained_node_serialization_exact=True, retained_initializer_serialization_exact=True, input_output_serialization_exact=True,
        output_reachable_shape_nodes=0, calibration_rerun=False, weights_changed=False,
        proof='Backward reachability from every declared output; remove only nodes/tensors outside that closed dependency set. Every output ancestor and retained initializer remains byte-identical.',
        scope='Structural equivalence of output-reachable PTQ computation. Actual HBDK export/board accuracy still require execution.')
    (output / 'verification.json').write_text(json.dumps(proof, indent=2))
    config['model_parameters']['working_dir'] = str(output / 'build')
    (output / 'compile.yaml').write_text(json.dumps(config, indent=2))
    (output / 'source.json').write_text(json.dumps(dict(source_job=str(parent),
        source_job_process_sha256=sha(parent / 'process.json'), saved_ptq_model_sha256=proof['source_sha256'],
        actual_hbm_builder_model=str(destination), original_float_graph=config['model_parameters']['onnx_model'],
        scope='Resume HBDK export/convert/compile from existing actual quantization. Config retains original verified float-input contract; actual HBMBuilder input is the recorded pruned saved PTQ graph.'), indent=2))
    (output / 'preparation_source.py').write_bytes(Path(__file__).read_bytes())
    print(json.dumps(proof), flush=True)


if __name__ == '__main__':
    main()
