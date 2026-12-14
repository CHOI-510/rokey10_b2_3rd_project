"""Record, import, or assess multi-robot RMF L2 evidence."""
import argparse
import json
import math
from pathlib import Path
import re
import sys

from archive import Recorder, import_a02, lock_domain
from judge import evaluate, read

EXITS = {'PASS': 0, 'FAIL': 1, 'UNVERIFIED': 2}
CHECKS = ('negotiation', 'yield', 'replan', 'cancel', 'authority', 'progress')


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('expected a positive finite value')
    return value


def configuration(args):
    robots = {}
    for spec in args.robot:
        name, sep, radius = spec.partition('=')
        if not sep or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', name) or name in robots:
            raise ValueError(f'invalid or repeated robot {spec}')
        robots[name] = positive(radius)
    if len(robots) < 2:
        raise ValueError('at least two robot=radius arguments are required')
    return dict(robots=robots, fleet=args.fleet, level=args.level, clearance_m=args.clearance,
                gap_ns=round(args.max_gap * 1e9), still_ns=round(args.still * 1e9),
                yield_ns=round(args.yield_seconds * 1e9), require=args.require,
                reservations=args.reservation, environment=args.environment,
                progress_deadline_ns=round(args.progress_deadline * 1e9),
                control_db=str(args.control_db.resolve()) if getattr(args, 'control_db', None) else None)


def report(directory, result):
    with (directory / 'report.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    with (directory / 'REPORT.md').open('x') as stream:
        print('# RMF L2 validation', file=stream)
        print(f'\n**{result["verdict"]}** · {result["evidence_mode"]} · `{result["run_id"]}`', file=stream)
        print('\n| Gate | Verdict | Required |\n|---|---|---|', file=stream)
        for name, status in result['gates'].items():
            print(f'| {name} | {status} | {"yes" if name in result["required"] else ""} |', file=stream)
        print('\n| Robot pair | Interpolated minimum (m) | Threshold (m) | Coverage | Verdict |'
              '\n|---|---|---|---|---|', file=stream)
        for pair, data in result['pairs'].items():
            minimum = data['minimum_m']
            value = f'{minimum:.3f}' if minimum is not None else '—'
            print(f'| {pair} | {value} | {data["threshold_m"]:.3f} | {data["coverage"]:.1%} '
                  f'| {data["status"]} |', file=stream)
        print('\n| Robot | Participant | TF/odom | Fleet | Verdict |\n|---|---|---|---|---|', file=stream)
        for name, data in result['robots'].items():
            print(f'| {name} | {data["participant"]} | {data["tf_odom_fresh"]} | {data["fleet_updates"]} '
                  f'| {data["status"]} |', file=stream)
        print('\n[Action correlations, negotiations and cancellation details](report.json)', file=stream)
        print('\nDistance uses common-map, piecewise-linear position estimates over valid sample intervals. '
              'Coverage gaps prevent a positive separation verdict.', file=stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    for mode in ('live', 'import-a02', 'judge'):
        command = modes.add_parser(mode)
        command.add_argument('directory', type=Path)
        if mode == 'judge':
            command.add_argument('--output', type=Path, required=True)
            continue
        command.add_argument('--robot', action='append', required=True, metavar='ID=RADIUS_M')
        command.add_argument('--fleet', default='repair')
        command.add_argument('--level', default='L1')
        command.add_argument('--clearance', type=positive, required=True)
        command.add_argument('--max-gap', type=positive, default=0.25)
        command.add_argument('--still', type=positive, default=1.0)
        command.add_argument('--progress-deadline', type=positive, default=60)
        command.add_argument('--yield-seconds', type=positive, default=0.3)
        command.add_argument('--require', nargs='+', choices=CHECKS, default=['negotiation', 'yield', 'replan', 'cancel'])
        command.add_argument('--environment', choices=('fake', 'gpu', 'hardware', 'unspecified'), default='unspecified')
        command.add_argument('--reservation', action='append', default=[])
        if mode == 'live':
            command.add_argument('--control-db', type=Path)
            command.add_argument('--seconds', type=positive, default=90)
            command.add_argument('--port', type=int, default=0)
        else:
            command.add_argument('--source', type=Path, required=True)
    args = parser.parse_args()
    directory = args.directory.resolve()
    owned_output = None
    try:
        output = directory
        if args.mode != 'judge':
            config = configuration(args)
            if args.mode == 'live':
                from live import guard, live
                guard(directory)
                with lock_domain(), Recorder(directory, args.mode, config) as recorder:
                    owned_output = output, recorder.run_id
                    live(recorder, args.seconds, args.port)
            else:
                with Recorder(directory, args.mode, config) as recorder:
                    owned_output = output, recorder.run_id
                    import_a02(recorder, args.source.resolve())
        else:
            output = args.output.resolve()
            output.mkdir(mode=0o700, parents=True, exist_ok=False)
            owned_output = output, None
        result = evaluate(*read(directory))
        report(output, result)
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, ImportError, argparse.ArgumentTypeError) as error:
        if owned_output:
            output, run_id = owned_output
            try:
                report(output, dict(verdict='UNVERIFIED', evidence_mode=args.mode, run_id=run_id,
                                    gates={}, required=[], pairs={}, robots={}, errors=[str(error)]))
            except OSError:
                pass
        print(f'UNVERIFIED: {error}', file=sys.stderr)
        return EXITS['UNVERIFIED']
    print(result['verdict'])
    return EXITS[result['verdict']]


if __name__ == '__main__':
    sys.exit(main())
