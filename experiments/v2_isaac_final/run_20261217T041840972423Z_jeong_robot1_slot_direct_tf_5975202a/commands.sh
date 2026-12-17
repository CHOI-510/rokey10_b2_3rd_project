#!/usr/bin/env bash
timeout -s INT 1600 ./run.sh system --robots 1 --domain 224 --headless --no-worker-walk --no-cctv --no-gui --no-web --tray-profile pocket --toolbox-slots --toolbox-direct-approach --apply-demo-inventory --db-path /tmp/v2-final.vpb3VR/slots-direct-tf.db
