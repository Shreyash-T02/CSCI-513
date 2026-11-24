#!/usr/bin/env python3
"""Observe campus CBF decisions; --cartesian reproduces the pre-fix model."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run
from campus.scene import definition
from campus.runner import MuJoCoExperiment
from campus.cli import finite
from coord_core.config import load_params
from coord_core.cbf_api import cbf_filter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', choices=('intersection', 'delay_window'), default='delay_window')
    parser.add_argument('--map', choices=('full', 'scaled'), default='scaled')
    parser.add_argument('--seed', type=int, default=3)
    parser.add_argument('--seconds', type=float, default=35.)
    parser.add_argument('--cartesian', action='store_true')
    parser.add_argument('--out', type=Path, default=ROOT / 'results/cbf01_trace.json')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    scenario, extra = definition(args.scene, args.map)
    if args.cartesian:
        extra.pop('motion_contract', None)
    params = load_params(ROOT / 'config/params.yaml', overrides={'cbf.backend': 'lane_qp'})
    examples = {}
    calls = 0
    def traced(ego, peers, nominal, line, p):
        nonlocal calls
        result = cbf_filter(ego, peers, nominal, line, p)
        calls += 1
        detail = result[2]
        if detail.get('infeasible') and ego.v < .001:
            key = f'path{ego.path_id}:{detail["reason"]}'
            examples.setdefault(key, {'ego': asdict(ego), 'peers': [asdict(v) for v in peers],
                                      'stop_line': asdict(line) if line else None, 'diag': detail})
        return result
    with patch('coord_core.agent.cbf_filter', traced):
        world = MuJoCoExperiment(scenario, extra, params, seed=args.seed, map_profile=args.map,
                                 delay=extra['network']['delay'], loss=extra['network']['loss'],
                                 visual_model='primitive')
        summary = world.run(duration=min(args.seconds, scenario.duration))
    report = finite({'summary': summary, 'filter_calls': calls, 'stopped_infeasible_examples': examples})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'model': summary['lane_motion_model'], 'actual_pass': summary['pass'],
                      'reason_counts': summary['cbf_reasons'], 'examples': list(examples),
                      'out': str(args.out)}))
    return 0  # producing a diagnostic trace does not certify experiment completion


if __name__ == '__main__':
    raise SystemExit(main())
