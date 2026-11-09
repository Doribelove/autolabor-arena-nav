#!/usr/bin/env python3
"""Check imports of the real converter/compiler, not just wheel metadata."""
import ctypes
import importlib.metadata
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
compiler=ROOT/'runtime/x86_solution_20261101/site/hbdk4/compiler/_mlir_libs'
ctypes.CDLL(str(compiler/'libhbtl.so'),mode=ctypes.RTLD_GLOBAL)
import hmct
print('hmct',hmct.__version__,flush=True)
from hmct.builder import build_onnx
print('HMCT builder imported',flush=True)
import hbdk4.compiler
print('compiler imported',hbdk4.compiler.__file__,flush=True)
import horizon_tc_ui.hb_compile
print('TC compile imported',flush=True)
print(json.dumps({name:importlib.metadata.version(name)for name in ['hmct','horizon-tc-ui','hbdk4-compiler','onnx','onnxruntime','numpy','torch']}),flush=True)
