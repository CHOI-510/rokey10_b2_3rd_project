#!/usr/bin/env bash
env ISAAC_DIR=/home/eunjeong/isaacsim-5.1.0 REPAIR_TOOLBOX_WEIGHTS=/home/eunjeong/toolbox_AB_seg_v2_best.pt REPAIR_RETAIL_WEIGHTS=/home/eunjeong/retail_3cls_seg_v2_best.pt PYTHONPATH=/home/eunjeong/pr51_vision_venv/lib/python3.12/site-packages timeout 600s ./run.sh standalone --plan /tmp/v2_arm_restore_live_pick_B.yaml --tray-profile pocket --domain 141 --headless --live
