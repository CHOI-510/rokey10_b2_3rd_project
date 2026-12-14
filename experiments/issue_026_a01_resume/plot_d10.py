"""Compare single observations of the same D10 Fake scenarios."""
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt


def main():
    here = Path(__file__).resolve().parent
    old_csv = next((here.parent / 'issue_026_a01').glob('run_*17436e47/measurements.csv'))
    new_log = next(here.glob('run_*ea2f64fa/measurements.jsonl'))
    with old_csv.open() as stream:
        previous = {row['scenario']: row for row in csv.DictReader(stream)}
    current = {row['scenario']: row for row in map(json.loads, new_log.read_text().splitlines())}
    assert previous.keys() == current.keys()

    fig, axis = plt.subplots(figsize=(8, 5), layout='constrained')
    for label, rows, offset, color in (
        ('A01 3c3103f', previous, -0.12, '#355f82'),
        ('A01 with A03 selection', current, 0.12, '#26754c'),
    ):
        axis.scatter([float(rows[name]['terminal_wall_s']) for name in previous],
                     [index + offset for index in range(len(previous))],
                     label=label, color=color, zorder=3)
    axis.set_yticks(range(len(previous)), [
        f'{name} ({current[name]["outcome"]})' for name in previous])
    axis.invert_yaxis()
    axis.set_xlim(left=0)
    axis.set_xlabel('Observed terminal time (wall seconds)')
    axis.set_title('D10 Fake dispatcher, one observation per scenario and run')
    axis.grid(axis='x', alpha=0.25)
    axis.legend(loc='lower left')
    fig.savefig(here / 'd10-terminal-wall.png', dpi=150)


if __name__ == '__main__':
    main()
