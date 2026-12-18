"""Verify centralized timing.yaml, motion.yaml, and single-baseline Nav2 parameters."""
from pathlib import Path

import pytest
import yaml

from repair_common.config_loader import load_timing

ROOT = Path(__file__).resolve().parents[2]


def test_timing_profiles_cover_required_sections_and_preserve_freshness():
    raw = yaml.safe_load((ROOT / 'repair_common/config/timing.yaml').read_text(encoding='utf-8'))
    assert raw['default_profile'] == 'realtime'
    for profile in ('realtime', 'gui_60hz'):
        cfg = load_timing(profile)
        assert cfg['pose_wait']['attempts'] == 50
        assert cfg['vehicle_interlock_wall_s'] == pytest.approx(5.0)
        assert cfg['sensor_freshness_s']['tf_age_s'] == pytest.approx(0.35)
        assert cfg['sensor_freshness_s']['scan_age_s'] == pytest.approx(0.35)
        assert cfg['pick_place']['stop_s'] > cfg['pick_place']['arm_wall_s']
        assert cfg['pick_place']['control_s'] > cfg['pick_place']['server_s']
        assert cfg['move_to']['control_s'] > cfg['move_to']['action_s']


def test_motion_yaml_absorbs_toolbox_pocket_parameters():
    motion = yaml.safe_load((ROOT / 'repair_common/config/manipulation/motion.yaml').read_text(encoding='utf-8'))
    pocket = motion['toolbox_pocket']
    assert pocket['regrasp_max_shift_m'] == pytest.approx(0.04)
    assert pocket['regrasp_max_tilt_deg'] == pytest.approx(10.0)
    assert pocket['close_rate_rad'] == pytest.approx(0.03)
    assert pocket['close_settle_ticks'] == 12
    assert pocket['close_still_rad'] == pytest.approx(0.002)
    assert pocket['tray_insert_goto2_pos_tol_m'] == pytest.approx(0.022)
    assert pocket['tray_insert_goto2_ang_tol_deg'] == pytest.approx(7.0)


def test_nav2_validated_forward_remains_single_baseline():
    assert not (ROOT / 'robotics/repair_navigation/params/nav2_omni_60hz.yaml').exists()
    nav = yaml.safe_load((ROOT / 'robotics/repair_navigation/params/nav2_validated_forward.yaml').read_text(encoding='utf-8'))
    mppi = nav['controller_server']['ros__parameters']['FollowPath']
    assert mppi['vx_max'] == pytest.approx(0.8)
    assert mppi['vx_min'] == pytest.approx(-0.25)
    assert mppi['PathAngleCritic']['mode'] == 0
    assert mppi['GoalAngleCritic']['threshold_to_consider'] == pytest.approx(0.4)
