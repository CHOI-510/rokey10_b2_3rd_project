#!/usr/bin/env bash
colcon --log-base /tmp/rmf-a01.Y1QGUzrN/colcon-log build --executor parallel --parallel-workers 3 --base-paths /home/eunjeong/rmf_sprint_A/worktrees/A01 --build-base /tmp/rmf-a01.Y1QGUzrN/build --install-base /tmp/rmf-a01.Y1QGUzrN/install --packages-up-to repair_bringup
