#!/usr/bin/env python3
"""Execute the actual HBIR graph builder with NumPy ops against the C++ oracle.

This checks graph math, shape/layout and corner cases before slow compilation.
It is not a substitute for the compiler's lowering or real BPU validation.
"""
import argparse
import contextlib
import json
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from bridge import Bridge, synthetic
from graph import build, pack


def numeric_error(out, exact):
    d = np.abs(out-exact)
    angle = out[:, :, 2]-exact[:, :, 2]
    d[:, :, 2] = np.abs(np.arctan2(np.sin(angle),np.cos(angle)))
    return {'position_m':float(np.linalg.norm(d[:, :, :2],axis=2).max()),
            'yaw_rad':float(d[:, :, 2].max()), 'speed':float(d[:, :, 3].max()),
            'omega':float(d[:, :, 4].max()),
            'total_cost':float(np.abs(out[:, :, 5].sum(1)-exact[:, :, 5].sum(1)).max())}


def execute(inputs, channels, vector_time=False):
    class Value:
        def __init__(self, a):
            self.a = np.asarray(a)
            self.type = NS(shape=list(self.a.shape))
    def array(x):
        return x.a if isinstance(x, Value) else np.asarray(x)
    class TensorType:
        def __new__(cls, typ):
            return typ
        @staticmethod
        def get(shape, dtype):
            return NS(shape=shape)
    ir = NS(Module=NS(create=lambda: NS(body=None)),
            RankedTensorType=TensorType, F32Type=NS(get=lambda: None),
            FunctionType=NS(get=lambda *args: None),
            InsertionPoint=lambda *args: contextlib.nullcontext())
    def fn(*args):
        return NS(add_entry_block=lambda: None,
                  entry_block=NS(arguments=[Value(x) for x in inputs]))
    binary = {'add': np.add, 'mul': np.multiply, 'less': np.less,
              'greater': np.greater, 'less_equal': np.less_equal,
              'greater_equal': np.greater_equal, 'equal': np.equal,
              'logical_and': np.logical_and, 'min': np.minimum, 'max': np.maximum}
    hbir = NS(**{name: (lambda a, b, op=op: Value(op(array(a), array(b))))
                 for name, op in binary.items()})
    hbir.where = lambda c, a, b: Value(np.where(array(c), array(a), array(b)))
    hbir.constant = Value
    hbir.slice = lambda x, begin, end, step: Value(array(x)[tuple(
        slice(a, b, c) for a, b, c in zip(begin, end, step))])
    hbir.transpose = lambda x, axes: Value(np.transpose(array(x), axes))
    hbir.reduce_sum = lambda x, axes, keepDim: Value(np.sum(array(x), axis=tuple(axes), keepdims=keepDim))
    hbir.reduce_min = lambda x, axes, keepDim: Value(np.min(array(x), axis=tuple(axes), keepdims=keepDim))
    hbir.concat = lambda xs, axis: Value(np.concatenate([array(x) for x in xs], axis=axis))
    output = []
    build(ir, hbir, fn, lambda xs: output.extend(array(x) for x in xs), vector_channels=channels, vector_time=vector_time)
    return output[0]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--library', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    oracle = Bridge(args.library)
    rng = np.random.default_rng(20261107)
    cases = synthetic()
    rows = []
    limits = {'position_m': .02, 'yaw_rad': .01, 'speed': .005,
              'omega': .005, 'total_cost': .2}
    for i in range(24):
        c = cases[i % 4]
        r = c['robot'].copy()
        r[2] = [0., np.pi-.001, -np.pi+.001][i % 3]
        r[3] = [0., .7, -.25, .02][i % 4]
        r[4] = r[3] * .6
        ref = c['reference'].copy()
        if i >= 12:
            # Curved reference and nonzero map origin exercise ordered matching
            # and relative-coordinate packing, not just straight segments.
            ref[:, 1] = .4*np.sin(ref[:, 0]*1.7)
            ref[:-1, 2] = np.arctan2(np.diff(ref[:, 1]), np.diff(ref[:, 0]))
            ref[-1, 2] = ref[-2, 2]
            ref[:, :2] += [123., -87.]
            r[:2] += [123., -87.]
        params = np.array([1.35,.8,.3,.6,2.,.5,.1,4.,10.,
                           [0,1,-1][i % 3],1.,i % 2,5.,1.,5.,.5,1.])
        u = rng.normal(size=(48,10,2))*[.5,.5]
        u[:, :, 0] += .2
        if i == 0:
            u[:] = 0
        u = np.ascontiguousarray(u.reshape(48,20))
        inputs = pack(u, r, ref, params, i % 2)
        normal, channels = [execute(inputs, flag) for flag in (False, True)]
        time_vectorized = execute(inputs, True, True)
        # Layout should change storage alone, with identical arithmetic.
        assert np.array_equal(normal, channels), ('layout', i)
        assert np.array_equal(channels, time_vectorized), ('time vectorization', i)
        out = channels.reshape(48,21,6).astype(np.float64)
        out[:, :, :2] += r[None, None, :2]
        exact = oracle.oracle(u, r, np.ascontiguousarray(ref), params, i % 2)
        error = numeric_error(out, exact)
        canonical_error = numeric_error(out, oracle.oracle(u,r,np.ascontiguousarray(ref),params,i % 2,True))
        rows.append({'case': i, 'error': error,
                     'passed':all(error[k] <= v for k,v in limits.items()),
                     'canonical_error':canonical_error,
                     'canonical_passed':all(canonical_error[k] <= v for k,v in limits.items()),
                     'layout_identical':True, 'time_vectorized_identical':True})
    report = {'scope':'NumPy execution of graph builder vs original C++ double; not BPU',
              'cases':rows,'limits':limits,'passed':all(r['passed'] for r in rows),
              'canonical_passed':all(r['canonical_passed'] for r in rows)}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='cases'}))
    if not report['passed']:
        raise SystemExit(1)

if __name__ == '__main__':
    main()
