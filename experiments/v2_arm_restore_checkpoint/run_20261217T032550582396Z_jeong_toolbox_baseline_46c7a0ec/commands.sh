#!/usr/bin/env bash
env ISAAC=/home/eunjeong/isaacsim-5.1.0 ROS_DOMAIN_ID=141 timeout 600s isaacpjt/repair_shop/toolbox_grasp/run.sh --out /tmp/v2_arm_restore_toolbox_A_waypoint --item toolbox_A --current-scene --waypoint-scan --attempt-pick --vision-python /home/eunjeong/pr51_vision_venv/bin/python --vision-weights /home/eunjeong/toolbox_AB_seg_v2_best.pt
