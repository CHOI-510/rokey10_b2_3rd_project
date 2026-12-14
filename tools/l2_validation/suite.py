"""Judge a set of recorder captures. Each output retains its evidence environment."""

import argparse
import json
from pathlib import Path

from judge import combine, evaluate, read

BASE_GATES = {'preflight', 'separation', 'correlation', 'capture_complete', 'authority', 'progress'}
SCENARIOS = {
    'bidirectional': BASE_GATES | {'negotiation', 'yield'},
    'moving-replan': BASE_GATES | {'negotiation', 'replan'},
    'moving-cancel': BASE_GATES | {'cancel'},
}
EXITS = {'PASS': 0, 'FAIL': 1, 'UNVERIFIED': 2}


def evaluate_suite(captures, environment):
    results = {}
    run_ids = set()
    for scenario, requirements in SCENARIOS.items():
        if scenario not in captures:
            results[scenario] = dict(verdict='UNVERIFIED', reason='capture missing')
            continue
        try:
            manifest, rows = read(captures[scenario])
            if manifest['run_id'] in run_ids:
                raise ValueError('a capture cannot stand in for several scenarios')
            run_ids.add(manifest['run_id'])
            if manifest['mode'] != 'live' or manifest['config'].get('environment') != environment:
                raise ValueError('capture mode or physical environment differs')
            outcome = evaluate(manifest, rows)
            gates = {gate: outcome['gates'][gate] for gate in sorted(requirements)}
            verdict = combine(list(gates.values()) + [
                status for status in outcome['gates'].values() if status == 'FAIL'])
            results[scenario] = dict(verdict=verdict, gates=gates, run_id=manifest['run_id'],
                                     pairs=outcome['pairs'], errors=outcome['errors'],
                                     measured_collision=outcome['measured_collision'])
        except (KeyError, OSError, TypeError, ValueError) as error:
            results[scenario] = dict(verdict='UNVERIFIED', reason=str(error))
    return dict(environment=environment, verdict=combine(r['verdict'] for r in results.values()), scenarios=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--environment', required=True, choices=('fake', 'gpu', 'hardware'))
    parser.add_argument('--capture', action='append', default=[], metavar='CASE=DIRECTORY')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    captures = {}
    for value in args.capture:
        name, sep, path = value.partition('=')
        if not sep or not path or name not in SCENARIOS or name in captures:
            parser.error(f'invalid capture {value}')
        captures[name] = Path(path)
    outcome = evaluate_suite(captures, args.environment)
    with args.output.open('x') as stream:
        json.dump(outcome, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(outcome['verdict'])
    return EXITS[outcome['verdict']]


if __name__ == '__main__':
    raise SystemExit(main())
