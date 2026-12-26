"""Simulation-only threshold sweep; reuse validated Method E benchmark."""
import argparse
from datetime import datetime
from multiprocessing import freeze_support
from pathlib import Path
from energy_spatial_comparison import common_plan, run, save
from energy_aware_acceptance import EnergyAcceptancePolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=('stationary_field','shifting_field','both'), default='stationary_field')
    parser.add_argument('--thresholds', nargs='+', type=float, default=[0., .01, .05, .25])
    args = parser.parse_args()
    try:
        for threshold in args.thresholds:
            EnergyAcceptancePolicy(threshold)
        if len(set(args.thresholds)) != len(args.thresholds):
            raise ValueError('Duplicate thresholds')
    except (ValueError, TypeError) as exc:
        parser.error(str(exc))
    root = Path('data') / 'energy_threshold_sensitivity' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    root.mkdir(parents=True, exist_ok=False)
    print('OUTPUT:', root, flush=True)
    rows = []
    scenarios = ('stationary_field','shifting_field') if args.scenario == 'both' else (args.scenario,)
    for scenario in scenarios:
        common = common_plan(scenario)
        for i, threshold in enumerate(args.thresholds, 1):
            print(f'\n{scenario}: threshold {i}/{len(args.thresholds)} = {threshold:g} Wh', flush=True)
            folder = root / f'threshold_{i:02d}_{threshold:g}_Wh'
            row, passed = run(scenario, 'E', threshold, common, folder)
            rows.append(dict(row, experiment_index=i, functional_passed=passed))
            save(root / 'sensitivity.csv', rows)
            if not passed:
                print('REVIEW REQUIRED:', root, flush=True)
                raise SystemExit(1)
    print('\nThreshold summary:', flush=True)
    for row in rows:
        print(f"{row['scenario']} | {row['threshold_wh']:g} Wh | gain={row['battery_gain_wh']:.6f} Wh | duration={row['time_s']:.1f} s | activations={row['accepted']} | budget misses={row['step_budget_misses']} | checks={row['checks_passed']}/{row['checks_total']}", flush=True)
    print('OUTPUT:', root, flush=True)
    print('ALL SELECTED THRESHOLD SENSITIVITY CHECKS PASSED', flush=True)


if __name__ == '__main__':
    freeze_support()
    main()
