#!/usr/bin/env python
"""Deney paketini (scenarios/suite.yaml) sirayla kosturur. Yarim kalirsa kaldigi yerden devam eder.

    pixi run python scripts/run_suite.py                 # hepsi
    pixi run python scripts/run_suite.py --only E7 E8    # secili deneyler
    pixi run python scripts/run_suite.py --force         # mevcut sonuclarin uzerine yaz
"""
from __future__ import annotations

import argparse
import copy
import os
import subprocess
import sys
import time
import tempfile

import yaml

from run_experiment import validate_name

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--suite', default=os.path.join(ROOT, 'scenarios', 'suite.yaml'))
    ap.add_argument('--only', nargs='*', default=[])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    with open(a.suite, encoding='utf-8') as f:
        suite = yaml.safe_load(f)
    defaults = suite.get('defaults', {})
    jobs = []
    for exp, spec in suite['experiments'].items():
        if a.only and not any(exp == o or exp.startswith(o + '_') for o in a.only):
            continue
        for run in spec['runs']:
            for r in range(1, int(spec.get('repeats', 1)) + 1):
                sc = copy.deepcopy(defaults)
                sc.update(copy.deepcopy(run))
                sc['name'] = f"{run['name']}__r{r}"
                validate_name(exp)
                validate_name(sc['name'])
                jobs.append((exp, sc))
    print(f'{len(jobs)} kosu planlandi', flush=True)
    if not jobs:
        ap.error('Eslesen deney yok')
    t_all = time.time()
    for i, (exp, sc) in enumerate(jobs, 1):
        out = os.path.join(ROOT, 'results', 'runs', exp)
        if not a.force and os.path.exists(os.path.join(out, sc['name'], 'summary.json')):
            continue
        os.makedirs(out, exist_ok=True)
        with tempfile.TemporaryDirectory() as work:
            tmp = os.path.join(work, 'scenario.yaml')
            with open(tmp, 'w', encoding='utf-8') as f:
                yaml.safe_dump(sc, f, sort_keys=False)
            print(f'[{i}/{len(jobs)}] {exp}/{sc["name"]}  (gecen {time.time() - t_all:.0f}s)', flush=True)
            subprocess.run([sys.executable, os.path.join(ROOT, 'scripts', 'run_experiment.py'), '--scenario', tmp,
                            '--out', out], cwd=ROOT, check=True)
        time.sleep(1.5)     # DDS katilimcilarinin tamamen kapanmasi icin
    print(f'bitti: {time.time() - t_all:.0f}s', flush=True)


if __name__ == '__main__':
    main()
