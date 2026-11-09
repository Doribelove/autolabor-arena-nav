#!/usr/bin/env python3
"""Offline bias-correction executor restricted to exact tensor dependencies.

This module is optional and is never installed into HMCT. A caller may bind
BiasPrefixExecutor only in the bias-correction module for one PTQ process,
after checking actual intermediate tensors against the original executor.
"""
from hmct.executor import ORTExecutor
from hmct.ir import load_model


def dependency_prefix(proto, output_name):
    """Preserve node order/attributes and ancestor formal Conv outputs.

    Removing the other formal outputs alone does not limit work in the
    installed ORT. Drop only nodes that cannot contribute to the requested
    output. Retain the original exposed ancestor outputs so their fusion
    boundaries stay the same as in HMCT's all-Conv-output reference graph.
    """
    if any(node.op_type in {'If', 'Loop', 'Scan'} for node in proto.graph.node):
        raise ValueError('This experiment does not support control-flow graphs')
    if output_name not in {value.name for value in proto.graph.output}:
        raise ValueError('Expected an already exposed bias-correction output')
    required = {output_name}
    keep = set()
    for index in range(len(proto.graph.node) - 1, -1, -1):
        node = proto.graph.node[index]
        if required.intersection(node.output):
            keep.add(index)
            required.update(name for name in node.input if name)
    retained_values = set(required)
    for index in keep:
        retained_values.update(proto.graph.node[index].output)
    result = type(proto)()
    result.CopyFrom(proto)
    del result.graph.node[:]
    result.graph.node.extend(node for index, node in enumerate(proto.graph.node) if index in keep)
    del result.graph.output[:]
    result.graph.output.extend(value for value in proto.graph.output if value.name in retained_values)
    del result.graph.value_info[:]
    result.graph.value_info.extend(value for value in proto.graph.value_info if value.name in retained_values)
    del result.graph.initializer[:]
    result.graph.initializer.extend(value for value in proto.graph.initializer if value.name in required)
    if not result.graph.node or output_name not in {value.name for value in result.graph.output}:
        raise ValueError('Invalid bias dependency prefix')
    return result


class BiasPrefixExecutor:
    """Deferred creation is needed because HMCT supplies fetch names later."""
    def __init__(self, model):
        self._model = load_model(model).proto

    def create_session(self):
        return self

    def forward_with_batch(self, input_data, batch_size=1, output_names=None, progressbar=None):
        model = dependency_prefix(self._model, output_names[0]) if output_names is not None and len(output_names) == 1 else self._model
        executor = ORTExecutor(model).create_session()
        return executor.forward_with_batch(input_data, batch_size=batch_size,
                                           output_names=output_names, progressbar=progressbar)
