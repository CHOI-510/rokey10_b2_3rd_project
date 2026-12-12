#!/usr/bin/env bash
bash -c 'scratch=$(mktemp -d /tmp/repair-sensor-api.XXXXXX) && git archive abf4584 isaacpjt/repair_shop/sensor_input.py isaacpjt/repair_shop/test/test_sensor_input.py | tar -x -C "$scratch" && PYTHONPATH="$scratch/isaacpjt/repair_shop" python3 -m pytest -q "$scratch/isaacpjt/repair_shop/test/test_sensor_input.py"'
