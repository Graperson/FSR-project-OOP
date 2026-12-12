"""Build and evaluate piecewise-linear loading trajectories."""

from math import isfinite

from .config import TrajectoryGeneratorConfig


class TrajectoryGenerator:
    """Generate time-position waypoints without ROS dependencies."""

    def generate_trajectory(
        self, config: TrajectoryGeneratorConfig
    ) -> list[tuple[float, float]]:
        """Return waypoints (seconds, metres) for all loading cycles."""
        preload = config.preload_position
        target = config.target_position

        first_position = target if preload is None else preload
        phases = [(config.t_rise, first_position)]

        if preload is not None:
            phases.extend([
                (config.t_pre_hold, preload),
                (config.t_transition, target),
            ])

        phases.extend([
            (config.t_hold, target),
            (config.t_fall, config.rest_position),
        ])

        time_s = 0.0
        trajectory = [(time_s, config.rest_position)]

        for cycle in range(config.cycles):
            cycle_phases = phases.copy()
            if cycle < config.cycles - 1:
                cycle_phases.append((config.delay, config.rest_position))

            for duration, position in cycle_phases:
                if duration == 0:
                    continue

                next_time = time_s + duration
                if not isfinite(next_time) or next_time <= time_s:
                    raise ValueError('Waypoint times must increase and be finite')

                time_s = next_time
                trajectory.append((time_s, position))

        return trajectory

    def position_at(
        self, trajectory: list[tuple[float, float]], time_s: float
    ) -> float:
        """Interpolate a generated trajectory within its time interval."""
        if not trajectory or not isfinite(time_s):
            raise ValueError('A trajectory and finite time are required')

        if not trajectory[0][0] <= time_s <= trajectory[-1][0]:
            raise ValueError('Time is outside the trajectory interval')

        for i in range(1, len(trajectory)):
            t0, p0 = trajectory[i - 1]
            t1, p1 = trajectory[i]
            if t0 <= time_s < t1:
                alpha = (time_s - t0) / (t1 - t0)
                return (1.0 - alpha) * p0 + alpha * p1

        return trajectory[-1][1]
