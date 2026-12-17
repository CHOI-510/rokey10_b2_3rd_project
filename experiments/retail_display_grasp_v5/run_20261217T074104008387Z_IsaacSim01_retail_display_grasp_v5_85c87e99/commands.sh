#!/usr/bin/env bash
timeout 600 isaacpjt/repair_shop/retail_grasp/run.sh --out /tmp/retail_v5_main_washer_fluid_far --gui --shot-camera --item washer_fluid --level 1 --row far --no-close-scan --vision-weights /home/rokey/Downloads/retail_3cls_seg_v2_best.pt
