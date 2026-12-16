#!/usr/bin/env bash
ssh <GPU_HOST> 'rm -rf /tmp/rr_matrix2; cd ~/tray_scan_test/isaacpjt/repair_shop/tray_place && ./run_matrix.sh /tmp/rr_matrix2'
