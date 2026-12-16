#!/usr/bin/env python3
"""Check local V2 model files without importing model runtimes or loading checkpoints."""

import argparse
import hashlib
import os
from pathlib import Path
import re


NAV_SHA = '5e6a5da93ca59e94880834edeb41cd0a8c0e10df3cfc520df0ce4b0a75b2e648'
MODELS = {
    'toolbox': 'REPAIR_TOOLBOX_WEIGHTS',
    'retail': 'REPAIR_RETAIL_WEIGHTS',
    'navigation': 'REPAIR_NAV_VISION_WEIGHTS',
    'seg13': 'SEG13_WEIGHTS',
    'bumper': 'COBOT3_SEG13_WEIGHTS',
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('models', nargs='+', choices=MODELS)
    parser.add_argument('--sha256', action='append', default=[], metavar='MODEL=SHA256')
    args = parser.parse_args()
    expected = {'navigation': NAV_SHA}
    for entry in args.sha256:
        name, _, digest = entry.partition('=')
        if name not in MODELS or not re.fullmatch('[0-9a-fA-F]{64}', digest):
            parser.error(f'invalid checksum entry: {entry}')
        expected[name] = digest.lower()

    failed = False
    for name in dict.fromkeys(args.models):
        variable = MODELS[name]
        raw = os.getenv(variable)
        if not raw:
            print(f'FAIL {name}: {variable} is unset')
            failed = True
            continue
        path = Path(raw).expanduser()
        try:
            size = path.stat().st_size
            if not path.is_file() or path.suffix.lower() != '.pt' or size == 0:
                raise ValueError('expected a nonempty .pt file')
            with path.open('rb') as stream:
                digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        except (ValueError, OSError) as error:
            print(f'FAIL {name}: {path}: {error}')
            failed = True
            continue
        if name in expected and digest != expected[name]:
            status = 'FAIL CHECKSUM'
            failed = True
        else:
            status = 'PASS CHECKSUM' if name in expected else 'PRESENT CHECKSUM_UNVERIFIED'
        print(f'{status} {name}: {path} bytes={size} sha256={digest}')
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
