from pathlib import Path

import yaml

from repair_common.config_loader import load_cooperative_policy


def config_dir():
    source = Path(__file__).resolve().parents[1] / 'config'
    if (source / 'rmf_policy.yaml').is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('repair_openrmf')) / 'config'


def load_policy():
    policy = load_cooperative_policy()
    with (config_dir() / 'rmf_policy.yaml').open() as stream:
        extension = yaml.safe_load(stream)
    extension['cooperative'] = {**policy['cooperative'], **extension['cooperative']}
    return extension
