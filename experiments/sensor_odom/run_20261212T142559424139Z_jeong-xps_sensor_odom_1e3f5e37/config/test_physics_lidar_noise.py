import math
import random

import pytest

from physics_lidar_noise import add_distance_noise


def test_default_noise_preserves_scan_values():
    scan = [0.15, 1.0, 20.0, math.inf, math.nan]
    result = add_distance_noise(scan, 0.0, 0.15, 20.0)
    assert result[:4] == scan[:4]
    assert math.isnan(result[4])


def test_noise_is_seeded_and_only_affects_valid_returns():
    scan = [1.0, math.inf, math.nan, 0.1, 21.0]
    first = add_distance_noise(scan, 0.1, 0.15, 20.0, random.Random(17))
    second = add_distance_noise(scan, 0.1, 0.15, 20.0, random.Random(17))
    assert first == second
    assert first[0] != 1.0
    assert math.isinf(first[1]) and math.isnan(first[2])
    assert first[3:] == scan[3:]


@pytest.mark.parametrize('sigma', [-0.1, math.inf, math.nan])
def test_invalid_sigma_rejected(sigma):
    with pytest.raises(ValueError):
        add_distance_noise([1.0], sigma, 0.15, 20.0)


def test_noise_that_crosses_range_limit_becomes_invalid():
    class FixedNoise:
        @staticmethod
        def gauss(_mean, _sigma):
            return -0.2

    result = add_distance_noise([0.16], 0.1, 0.15, 20.0, FixedNoise())
    assert math.isinf(result[0])
