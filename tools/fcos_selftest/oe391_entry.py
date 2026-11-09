#!/usr/bin/env python3
"""Load original compiler dependencies with Box64-compatible global visibility."""
import ctypes
from pathlib import Path
import runpy
import sys
import os

ROOT=Path(__file__).resolve().parents[2]
libraries=ROOT/'runtime/x86_solution_20261101/site/hbdk4/compiler/_mlir_libs'
names=['libhbtl.so']
if os.environ.get('FCOS_OE_ENGINE')=='box64':
    names+=['libhbmarch_clib.so','libhbdk_numba.so']
    if os.environ.get('FCOS_OE_PRELOAD','full')=='full':names+=['libHBDKPythonCAPI.so']
for name in names:
    ctypes.CDLL(str(libraries/name),mode=ctypes.RTLD_GLOBAL)
args=sys.argv[1:]
if args[0]=='-m':
    sys.argv=[args[1],*args[2:]];runpy.run_module(args[1],run_name='__main__',alter_sys=True)
else:
    sys.argv=args;runpy.run_path(args[0],run_name='__main__')
