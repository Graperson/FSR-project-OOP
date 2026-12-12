"""Configuration of a piecewise-linear loading scenario."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class TrajectoryGeneratorConfig:
    """Store scenario parameters in metres and seconds."""

    trajectory_type: str
    rest_position: float
    target_position: float
    t_rise: float
    t_hold: float
    t_fall: float
    preload_position: float | None = None
    t_pre_hold: float = 0.0
    t_transition: float = 0.0
    cycles: int = 1
    delay: float = 0.0

    def __post_init__(self) -> None:
        """Validate the configuration after construction."""
        self.validate()

    def validate(self) -> None:
        """Raise ValueError for inconsistent scenario parameters."""
        if self.trajectory_type not in ('direct', 'below', 'above'):
            raise ValueError('Unknown trajectory_type')

        values = (
            self.rest_position, self.target_position,
            self.t_rise, self.t_hold, self.t_fall,
            self.t_pre_hold, self.t_transition, self.delay,
        )
        if not all(isfinite(value) for value in values):
            raise ValueError('Positions and times must be finite')

        if self.rest_position >= self.target_position:
            raise ValueError('rest_position must be below target_position')

        if self.t_rise <= 0 or self.t_fall <= 0:
            raise ValueError('Rise and fall times must be positive')

        if min(
            self.t_hold, self.t_pre_hold, self.t_transition, self.delay
        ) < 0:
            raise ValueError('Times cannot be negative')

        if (
            not isinstance(self.cycles, int)
            or isinstance(self.cycles, bool)
            or self.cycles < 1
        ):
            raise ValueError('cycles must be a positive integer')

        if self.trajectory_type == 'direct':
            if (
                self.preload_position is not None
                or self.t_pre_hold != 0
                or self.t_transition != 0
            ):
                raise ValueError('direct does not use a preload phase')
            return

        preload = self.preload_position

        if preload is None or not isfinite(preload):
            raise ValueError('A finite preload_position is required')

        if self.t_transition <= 0:
            raise ValueError('t_transition must be positive')

        if self.trajectory_type == 'below':
            if not self.rest_position < preload < self.target_position:
                raise ValueError('below requires rest < preload < target')

        elif preload <= self.target_position:
            raise ValueError('above requires preload > target')
