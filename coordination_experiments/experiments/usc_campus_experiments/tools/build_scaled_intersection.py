#!/usr/bin/env python3
"""Build and preflight scaled routes on existing roads; install only on request."""
import argparse
import json
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run  # isolated source/vendor paths
from campus.scaled_routes import intersection_definitions
from campus.validation import check_scenario_routes
from fastsim.scenarios import load_scenario


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--install', action='store_true', help='write passing routes into config/scaled')
    args = parser.parse_args()
    output = ROOT / 'results/scaled_selection'
    output.mkdir(parents=True, exist_ok=True)
    definitions = intersection_definitions()
    reports = {}
    for name, raw in definitions.items():
        candidate = output / f'{name}.yaml'
        candidate.write_text(yaml.safe_dump(raw, sort_keys=False))
        reports[name] = check_scenario_routes(load_scenario(str(candidate)), raw,
                                              spacing=.025, map_profile='scaled')
    (output / 'route_checks.json').write_text(json.dumps(reports, indent=2) + '\n')
    print(json.dumps(reports, indent=2))
    if not all(report['pass'] for report in reports.values()):
        return 1
    if args.install:
        for name, raw in definitions.items():
            (ROOT / f'config/scaled/{name}.yaml').write_text(yaml.safe_dump(raw, sort_keys=False))
        print('Installed source-derived configs; controller completion still requires validation.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
