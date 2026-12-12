import math

import pytest

from repair_navigation.tools.odom_compare import (
    FIELDS, SERIES, compare_series, interpolate_pose, normalize_samples, write_outputs,
)


def data_from_reference(reference, offsets=None):
    offsets = offsets or {}
    result = {'ground_truth': reference}
    for name in SERIES[1:]:
        tx, ty, dyaw = offsets.get(name, (0.0, 0.0, 0.0))
        c, s = math.cos(dyaw), math.sin(dyaw)
        result[name] = [
            (t, c * (x - tx) + s * (y - ty), -s * (x - tx) + c * (y - ty), yaw - dyaw)
            for t, x, y, yaw in reference
        ]
    return result


def test_common_time_alignment_removes_initial_origin_offset():
    reference = [(0.0, 1.0, 2.0, 0.2), (1.0, 2.0, 2.5, 0.4), (2.0, 3.0, 3.0, 0.6)]
    raw = data_from_reference(reference, {
        'wheel_odom': (-10, 4, -1.2), 'filtered': (2, -3, 0.7), 'amcl_pose': (100, 50, 2.1),
    })
    rows, summary = compare_series(raw)
    assert summary['samples'] == 3
    for row in rows:
        assert row['position_error_m'] == pytest.approx(0, abs=1e-9)
        assert row['yaw_error_rad'] == pytest.approx(0, abs=1e-9)


def test_cumulative_drift_tracks_path_length_difference_after_alignment():
    gt = [(0.0, 0, 0, 0), (1.0, 1, 0, 0), (2.0, 2, 0, 0)]
    raw = data_from_reference(gt)
    raw['wheel_odom'] = [(0.0, 10, 1, 0.0), (1.0, 11, 1, 0.0), (2.0, 12.4, 1, 0.0)]
    rows, summary = compare_series(raw)
    wheel = [row for row in rows if row['series'] == 'wheel_odom']
    assert wheel[-1]['position_error_m'] == pytest.approx(0.4)
    assert summary['final_cumulative_path_drift_m']['wheel_odom'] == pytest.approx(0.4)
    assert summary['position_rmse_m']['wheel_odom'] == pytest.approx(0.4 / math.sqrt(3))
    assert summary['source_timing']['wheel_odom']['max_gap_s'] == 1.0


def test_sampling_uses_overlap_only_and_interpolates_other_streams():
    gt = [(0, 0, 0, 0), (1, 1, 0, 0), (2, 2, 0, 0), (3, 3, 0, 0)]
    raw = data_from_reference(gt)
    for name in SERIES[1:]:
        raw[name] = [(0.5, 0.5, 0, 0), (1.5, 1.5, 0, 0), (2.5, 2.5, 0, 0)]
    rows, summary = compare_series(raw)
    assert summary['start_s'] == pytest.approx(0.5)
    assert summary['end_s'] == pytest.approx(2.5)
    assert [row['stamp_s'] for row in rows if row['series'] == 'ground_truth'] == [1, 2]


def test_yaw_interpolation_uses_shortest_arc():
    poses = [(0, 0, 0, math.radians(179)), (1, 0, 0, math.radians(-179))]
    result = interpolate_pose(poses, 0.5)
    assert abs(abs(result[2]) - math.pi) < math.radians(0.01)


def test_normalization_sorts_and_keeps_last_duplicate():
    poses = normalize_samples([(2, 2, 0, 0), (1, 1, 0, 0), (1, 3, 0, 0)])
    assert poses == [(1.0, 3.0, 0.0, 0.0), (2.0, 2.0, 0.0, 0.0)]


def test_missing_stream_and_no_common_interval_are_rejected():
    with pytest.raises(ValueError, match='missing odometry series'):
        compare_series({'ground_truth': [(1, 0, 0, 0)]})
    no_overlap = {name: [(float(i*10), 0, 0, 0)] for i, name in enumerate(SERIES)}
    with pytest.raises(ValueError, match='no common time interval'):
        compare_series(no_overlap)


def test_csv_json_and_plot_outputs_are_written(tmp_path):
    reference = [(0.0, 0, 0, 0), (1.0, 1, 0, 0)]
    rows, summary = compare_series(data_from_reference(reference))
    output = tmp_path / 'odom.csv'
    plot = tmp_path / 'odom.png'
    write_outputs(rows, summary, output, plot)
    assert output.read_text(encoding='utf-8').splitlines()[0] == ','.join(FIELDS)
    assert output.with_suffix('.json').is_file()
    assert plot.is_file() and plot.stat().st_size > 0
