#!/usr/bin/env python3
"""Compare actual expanded production launches, not a duplicate parameter list."""
import json
from pathlib import Path
import yaml

directory = Path('validation/igo_20261107')
teb = yaml.safe_load((directory/'launch_teb.yaml').read_text())
igo = yaml.safe_load((directory/'launch_igo.yaml').read_text())
changed = {key for key in set(teb) | set(igo) if teb.get(key) != igo.get(key)}
allowed = {'/move_base/base_local_planner', '/move_base/local_planner_namespace'}
unexpected = sorted(key for key in changed if key not in allowed and not key.startswith('/move_base/IGOLocalPlannerROS/'))
assert not unexpected, unexpected
assert igo['/move_base/base_local_planner'] == 'igo_local_planner/IGOLocalPlannerROS'
assert igo['/move_base/base_global_planner'] == teb['/move_base/base_global_planner']
report = dict(global_planner=igo['/move_base/base_global_planner'],
              only_local_planner_changed=True, changed_parameters=sorted(changed),
              total_parameters=len(igo))
(directory/'launch_check.json').write_text(json.dumps(report, indent=2)+'\n')
print(json.dumps(report, indent=2))
