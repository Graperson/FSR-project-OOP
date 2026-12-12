"""Functional tests of waypoint generation and interpolation (without ROS)."""

import pytest

from trajectory_generator.domain.config import TrajectoryGeneratorConfig
from trajectory_generator.domain.generator import TrajectoryGenerator


def make_config(**overrides):
    """Construct an example scenario with optional field overrides."""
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


@pytest.mark.parametrize('overrides, expected', [
    ({}, [(0, 0), (1, .005), (4, .005), (5, 0)]),
    ({'trajectory_type': 'below', 'preload_position': .003,
      't_pre_hold': 1., 't_transition': 1.},
     [(0, 0), (1, .003), (2, .003), (3, .005), (6, .005), (7, 0)]),
    ({'trajectory_type': 'above', 'preload_position': .007,
      't_pre_hold': 1., 't_transition': 1.},
     [(0, 0), (1, .007), (2, .007), (3, .005), (6, .005), (7, 0)]),
    ({'t_hold': 0.}, [(0, 0), (1, .005), (2, 0)]),
    ({'trajectory_type': 'below', 'preload_position': .003,
      't_pre_hold': 0., 't_transition': 1., 't_hold': 0.},
     [(0, 0), (1, .003), (2, .005), (3, 0)]),
    ({'trajectory_type': 'above', 'preload_position': .007,
      't_pre_hold': 0., 't_transition': 1.},
     [(0, 0), (1, .007), (2, .005), (5, .005), (6, 0)]),
    ({'cycles': 2, 'delay': 2.},
     [(0, 0), (1, .005), (4, .005), (5, 0), (7, 0),
      (8, .005), (11, .005), (12, 0)]),
    ({'cycles': 2, 'delay': 0.},
     [(0, 0), (1, .005), (4, .005), (5, 0),
      (6, .005), (9, .005), (10, 0)]),
    ({'cycles': 1, 'delay': 2.}, [(0, 0), (1, .005), (4, .005), (5, 0)]),
    ({'trajectory_type': 'below', 'preload_position': .003,
      't_pre_hold': 1., 't_transition': 1., 'cycles': 2, 'delay': 2.},
     [(0, 0), (1, .003), (2, .003), (3, .005), (6, .005), (7, 0),
      (9, 0), (10, .003), (11, .003), (12, .005), (15, .005), (16, 0)]),
    ({'rest_position': -.010, 'target_position': -.005},
     [(0, -.010), (1, -.005), (4, -.005), (5, -.010)]),
    ({'t_rise': .1, 't_hold': .2, 't_fall': .3, 'cycles': 2, 'delay': .1},
     [(0, 0), (.1, .005), (.3, .005), (.6, 0), (.7, 0),
      (.8, .005), (1., .005), (1.3, 0)]),
], ids=['direct', 'below', 'above', 'zero-hold', 'zero-both-holds',
        'above-zero-pre-hold', 'two-cycles', 'zero-delay', 'no-final-delay',
        'two-below-cycles', 'negative-coordinates', 'fractional-times'])
def test_waypoints(overrides, expected):
    """Check every waypoint against independently specified expectations."""
    config = make_config(**overrides)
    trajectory = TrajectoryGenerator().generate_trajectory(config)
    assert len(trajectory) == len(expected)
    for actual, wanted in zip(trajectory, expected):
        assert actual == pytest.approx(wanted)
    assert trajectory[0] == (0., config.rest_position)
    assert trajectory[-1][1] == config.rest_position
    assert all(b[0] > a[0] for a, b in zip(trajectory, trajectory[1:]))


@pytest.mark.parametrize('time_s, expected', [
    (0., 0.), (.5, .0025), (1., .005), (2., .005),
    (4., .005), (4.5, .0025), (5., 0.),
], ids=['start', 'rise', 'rise-end', 'hold', 'hold-end', 'fall', 'end'])
def test_interpolation_direct(time_s, expected):
    """Evaluate each phase and its boundaries."""
    generator = TrajectoryGenerator()
    trajectory = generator.generate_trajectory(make_config())
    assert generator.position_at(trajectory, time_s) == pytest.approx(expected)


def test_interpolation_above_and_delay():
    """Interpolate the descending approach and the pause between cycles."""
    generator = TrajectoryGenerator()
    trajectory = generator.generate_trajectory(make_config(
        trajectory_type='above', preload_position=.007,
        t_pre_hold=1., t_transition=1., cycles=2, delay=2.,
    ))
    assert generator.position_at(trajectory, 2.5) == pytest.approx(.006)
    assert generator.position_at(trajectory, 8.) == pytest.approx(0.)
    assert generator.position_at(trajectory, 11.5) == pytest.approx(.006)


@pytest.mark.parametrize('time_s', [-.1, 5.1, float('nan'), float('inf')],
                         ids=['before', 'after', 'nan', 'infinity'])
def test_invalid_interpolation_time(time_s):
    """Reject requests outside the finite trajectory interval."""
    generator = TrajectoryGenerator()
    trajectory = generator.generate_trajectory(make_config())
    with pytest.raises(ValueError):
        generator.position_at(trajectory, time_s)


def test_empty_trajectory():
    """Reject interpolation without any waypoints."""
    with pytest.raises(ValueError):
        TrajectoryGenerator().position_at([], 0.)


def test_deterministic_generation():
    """Repeated calls return equal, independent waypoint lists."""
    config = make_config(cycles=3, delay=.5)
    generator = TrajectoryGenerator()
    first = generator.generate_trajectory(config)
    second = generator.generate_trajectory(config)
    assert first == second
    assert first is not second
    first.clear()
    assert second == generator.generate_trajectory(config)


@pytest.mark.parametrize('overrides', [
    {'t_rise': 1e308, 't_hold': 0., 't_fall': 1e308},
    {'t_rise': 1e16, 't_hold': 1.},
], ids=['overflow', 'unrepresentable-time-increment'])
def test_unrepresentable_waypoint_times(overrides):
    """Reject numerical time overflow or loss of strict ordering."""
    config = make_config(**overrides)
    with pytest.raises(ValueError, match='Waypoint times must increase'):
        TrajectoryGenerator().generate_trajectory(config)
