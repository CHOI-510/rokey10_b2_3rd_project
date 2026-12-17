#!/usr/bin/env bash
timeout -s INT 1600 ./run.sh system --robots 1 --domain 225 --headless --no-worker-walk --no-cctv --no-gui --no-web --tray-profile pocket --toolbox-slots --toolbox-direct-approach --nav2-params-file /tmp/v2-final.vpb3VR/nav2-pocket-comparison.yaml --apply-demo-inventory --db-path /tmp/v2-final.vpb3VR/pocket-comparison.db
