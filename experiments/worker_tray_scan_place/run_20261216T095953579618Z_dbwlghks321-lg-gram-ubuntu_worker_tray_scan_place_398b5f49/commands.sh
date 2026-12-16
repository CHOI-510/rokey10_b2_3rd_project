#!/usr/bin/env bash
ssh <GPU_HOST> 'rm -rf /tmp/rr_matrix3; cd ~/tray_scan_test/isaacpjt/repair_shop/tray_place && ONLY="boxes mixed" ./run_matrix.sh /tmp/rr_matrix3'
