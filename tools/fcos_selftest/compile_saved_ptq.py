#!/usr/bin/env python3
"""Resume official HBDK HBM build from a verified saved PTQ artifact."""
import argparse
import hashlib
import json
from pathlib import Path

import onnx
from horizon_tc_ui.hb_compile import params_check, hbm_build, copy_compile_log_file
from horizon_tc_ui.utils.tool_utils import init_root_logger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--ptq', type=Path, required=True)
    parser.add_argument('--verification', type=Path, required=True)
    args = parser.parse_args()
    verification = json.loads(args.verification.read_bytes())
    if not verification['passed'] or hashlib.sha256(args.ptq.read_bytes()).hexdigest() != verification['output_sha256']:
        raise ValueError('Saved PTQ artifact differs from structural verification')
    init_root_logger('hb_compile')
    config = params_check(str(args.config))
    model = onnx.load(str(args.ptq))
    hbm_build(config, model)
    artifact = Path(config.working_dir) / (config.output_model_file_prefix + '.hbm')
    if not artifact.is_file() or not artifact.stat().st_size:
        raise RuntimeError('HBDK did not produce an HBM artifact')
    (args.config.parent / 'hbm_build_result.json').write_text(json.dumps(dict(completed=True,
        ptq_sha256=verification['output_sha256'], hbm_sha256=hashlib.sha256(artifact.read_bytes()).hexdigest(),
        hbm_bytes=artifact.stat().st_size, source='Official tc_ui hbm_build over saved/pruned PTQ; calibration unchanged.'), indent=2))
    copy_compile_log_file(config.working_dir)


if __name__ == '__main__':
    main()
