"""Generate the ROS configuration for the #40 validation scene."""
import argparse
from pathlib import Path

import yaml

BASE_CONFIG = Path(__file__).resolve().parents[3] / 'repair_common' / 'config'


def read_yaml(path):
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def load_cases(path):
    return read_yaml(path)['robots']


def write_ros_config(path, output):
    cases = load_cases(path)
    locations = read_yaml(BASE_CONFIG / 'locations.yaml')
    robots = read_yaml(BASE_CONFIG / 'robots.yaml')
    inventory = {'inventory': {}}
    for robot, case in cases.items():
        item, source = case['item'], case['source']
        for dock in (source, case['destination']):
            locations['locations'][dock]  # Reject unknown station IDs.
        existing = locations['items'].get(item, {'name': '드릴', 'place_preset': 'tray'})
        if existing.get('pick_from', source) != source:
            raise ValueError(f'{item}: source conflicts with the control configuration')
        locations['items'][item] = {**existing, 'pick_from': source}
        inventory['inventory'][item] = {'location': source, 'count': 1, 'min': 0}
        robots['robots'][robot]['arm_timeout_s'] = float(case['timeout_s']) + 25.0
    output.mkdir(parents=True, exist_ok=True)
    documents = {'locations': locations, 'robots': robots, 'inventory': inventory,
                 'equipment': read_yaml(BASE_CONFIG / 'equipment.yaml')}
    for name, doc in documents.items():
        (output / f'{name}.yaml').write_text(yaml.safe_dump(doc, allow_unicode=True), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--case', type=Path, default=Path(__file__).with_name('pr40.yaml'))
    args = parser.parse_args()
    write_ros_config(args.case, args.output)
