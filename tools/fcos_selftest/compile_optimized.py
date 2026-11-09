#!/usr/bin/env python3
"""Use HMCT's documented skip_optimizer step on an already optimized graph.

Calibration, quantization and HBDK compilation all still run. SDK sources are
unchanged. This tests whether Box64 can continue after the optimization pass
that failed earlier; the active QEMU job remains independent.
"""
import argparse
import hashlib
import json
import logging
from pathlib import Path

from horizon_tc_ui.hb_compile import params_check,hbm_build,copy_compile_log_file
from horizon_tc_ui.compile.ptq_model_builder import PTQModelBuilder
from horizon_tc_ui.utils.tool_utils import init_root_logger


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--verification',type=Path,required=True);args=p.parse_args()
    config=json.loads(args.config.read_text());verified=json.loads(args.verification.read_text())
    graph=Path(config['model_parameters']['onnx_model']);digest=hashlib.sha256(graph.read_bytes()).hexdigest()
    if not verified.get('passed')or verified.get('output_sha256')!=digest:
        raise ValueError('Expected the graph with the actual float/batch verification')
    init_root_logger('hb_compile',file_level=logging.DEBUG)
    logging.info('Using already optimized, float-verified ONNX %s; only skip_optimizer is requested.',digest)
    conf=params_check(str(args.config));builder=PTQModelBuilder(model=conf.load_model,march=conf.march,conf=conf,name_prefix=conf.output_model_file_prefix_full)
    parameters=builder.get_quantize_params();parameters['skip_step']=['skip_optimizer']
    builder.build_model(params=parameters)
    hbm_build(conf,builder.calibration_model);copy_compile_log_file(conf.working_dir)
    logging.info('Verified optimized graph calibration/quantization/compilation completed.')


if __name__=='__main__':main()
