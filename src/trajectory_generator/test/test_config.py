"""Functional tests of the trajectory configuration (without ROS)."""

from dataclasses import FrozenInstanceError

import pytest

from trajectory_generator.domain.config import TrajectoryGeneratorConfig


def make_config(**overrides):
    """Construct a valid direct scenario with optional field overrides."""
    values = {
        'trajectory_type': 'direct',
        'rest_position': 0.0,
        'target_position': 0.005,
        't_rise': 1.0,
        't_hold': 3.0,
        't_fall': 1.0,
    }
    values.update(overrides)
    return TrajectoryGeneratorConfig(**values)


@pytest.mark.parametrize('overrides', [
    {},
    {'trajectory_type': 'below', 'preload_position': 0.003,
     't_transition': 1.0, 't_pre_hold': 1.0},
    {'trajectory_type': 'above', 'preload_position': 0.007,
     't_transition': 1.0, 't_pre_hold': 1.0},
    {'t_hold': 0.0},
    {'trajectory_type': 'below', 'preload_position': 0.003,
     't_transition': 1.0, 't_pre_hold': 0.0},
    {'cycles': 2, 'delay': 2.0},
    {'rest_position': -0.01, 'target_position': -0.005},
], ids=['direct', 'below', 'above', 'zero-hold', 'zero-pre-hold',
        'repeated-cycles', 'negative-coordinate'])
def test_valid_configurations(overrides):
    """Accept valid scenarios and preserve supplied field values."""
    config = make_config(**overrides)
    for name, value in overrides.items():
        assert getattr(config, name) == value
    assert config.validate() is None


@pytest.mark.parametrize('overrides, message', [
    ({'trajectory_type': 'unknown'}, 'Unknown trajectory_type'),
    ({'target_position': 0.0}, 'rest_position must be below'),
    ({'rest_position': 0.01}, 'rest_position must be below'),
    ({'t_rise': 0.0}, 'Rise and fall times must be positive'),
    ({'t_rise': -1.0}, 'Rise and fall times must be positive'),
    ({'t_fall': 0.0}, 'Rise and fall times must be positive'),
    ({'t_hold': -1.0}, 'Times cannot be negative'),
    ({'t_pre_hold': -1.0}, 'Times cannot be negative'),
    ({'t_transition': -1.0}, 'Times cannot be negative'),
    ({'delay': -1.0}, 'Times cannot be negative'),
    ({'cycles': 0}, 'cycles must be a positive integer'),
    ({'cycles': 1.5}, 'cycles must be a positive integer'),
    ({'cycles': True}, 'cycles must be a positive integer'),
    ({'target_position': float('nan')}, 'must be finite'),
    ({'t_rise': float('inf')}, 'must be finite'),
    ({'preload_position': 0.003}, 'direct does not use'),
    ({'t_pre_hold': 1.0}, 'direct does not use'),
    ({'t_transition': 1.0}, 'direct does not use'),
    ({'trajectory_type': 'below', 't_transition': 1.0},
     'A finite preload_position is required'),
    ({'trajectory_type': 'below', 'preload_position': float('inf'),
      't_transition': 1.0}, 'A finite preload_position is required'),
    ({'trajectory_type': 'below', 'preload_position': 0.003},
     't_transition must be positive'),
    ({'trajectory_type': 'below', 'preload_position': 0.005,
      't_transition': 1.0}, 'below requires'),
    ({'trajectory_type': 'below', 'preload_position': 0.0,
      't_transition': 1.0}, 'below requires'),
    ({'trajectory_type': 'above', 'preload_position': 0.003,
      't_transition': 1.0}, 'above requires'),
], ids=['unknown-type', 'equal-positions', 'reversed-positions',
        'zero-rise', 'negative-rise', 'zero-fall', 'negative-hold',
        'negative-pre-hold', 'negative-transition', 'negative-delay',
        'zero-cycles', 'fractional-cycles', 'bool-cycles', 'nan-position',
        'infinite-time', 'direct-preload', 'direct-pre-hold',
        'direct-transition', 'missing-preload', 'infinite-preload',
        'zero-transition', 'below-at-target', 'below-at-rest',
        'above-below-target'])
def test_invalid_configurations(overrides, message):
    """Reject incorrect scenarios during object construction."""
    with pytest.raises(ValueError, match=message):
        make_config(**overrides)


def test_frozen_configuration():
    """Do not allow modification of an existing configuration."""
    config = make_config()
    with pytest.raises(FrozenInstanceError):
        config.cycles = 5
