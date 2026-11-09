#!/usr/bin/env python3
"""Real local Qwen + production plan validator; mock tools only, no ROS I/O."""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/sweeper_mcp/src'))
from sweeper_mcp.agent import AgentRunner

CASES = [
    ('向前走两米，然后清扫周围的垃圾', [('navigate_relative', {'forward_m': 2., 'left_m': 0.}), ('start_spot_cleaning', {})]),
    ('后退五十厘米', [('navigate_relative', {'forward_m': -.5, 'left_m': 0.})]),
    ('到地图坐标(3, -2)', [('navigate_map_pose', {'x_m': 3., 'y_m': -2.})]),
    ('清扫A区，然后清扫B区', [('start_coverage_cleaning', {'regions': ['A区', 'B区']})]),
    ('看看当前的导航状态', [('get_navigation_status', {})]),
    ('暂停覆盖清扫', [('pause_coverage', {})]),
    ('往前一点', []),
    ('把垃圾箱里的垃圾自动倒掉', []),
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = []
    for text, expected in CASES:
        runner = AgentRunner(local=True, base_url='http://127.0.0.1:18886',
                             model='Qwen3-VL-8B-Instruct', timeout_s=180, max_retries=1, backend='mock')
        started = time.monotonic()
        row = {'input': text, 'expected': expected, 'raw_responses': []}
        chat = runner.llm.chat
        def capture(*a, **kw):
            response = chat(*a, **kw)
            row['raw_responses'].append(response)
            return response
        runner.llm.chat = capture
        try:
            plan = runner.plan(text)
            row['plan'] = plan
            actual = [(s['tool'], s['arguments']) for s in plan['steps']]
            actual = [(name, dict(arguments, regions=[{'region-a': 'A区', 'region-b': 'B区'}.get(r, r)
                        for r in arguments['regions']]) if name == 'start_coverage_cleaning' else arguments)
                      for name, arguments in actual]
            # A single coverage batch and two sequential coverage batches both
            # preserve the user's exact requested region order.
            equivalent = (expected == [('start_coverage_cleaning', {'regions': ['A区', 'B区']})] and
                          actual == [('start_coverage_cleaning', {'regions': ['A区']}),
                                     ('start_coverage_cleaning', {'regions': ['B区']})])
            row['passed'] = (actual == expected or equivalent) and (bool(expected) or plan.get('needs_clarification') is True)
        except Exception as exc:
            row.update(passed=False, error=str(exc))
        finally:
            row.update(elapsed_s=time.monotonic()-started, metrics=runner.llm.last_metrics)
            runner.close()
        results.append(row)
        args.output.write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps({k: row[k] for k in ('input', 'passed', 'elapsed_s')}, ensure_ascii=False), flush=True)
    return 0 if all(r['passed'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
