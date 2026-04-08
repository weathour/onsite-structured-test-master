"""Safety-oriented output gating for planner commands."""

from domain.models.control_command import ControlCommand


class SafetyService:
    """Applies lightweight runtime-safe bounds before ROS publishing."""

    def __init__(
        self,
        max_acceleration=3.0,
        min_acceleration=-6.0,
        max_wheel_angle=45.0,
    ) -> None:
        self.max_acceleration = max_acceleration
        self.min_acceleration = min_acceleration
        self.max_wheel_angle = max_wheel_angle

    def apply(self, command: ControlCommand) -> ControlCommand:
        return ControlCommand(
            acceleration=max(
                self.min_acceleration,
                min(self.max_acceleration, command.acceleration),
            ),
            wheel_angle=max(
                -self.max_wheel_angle,
                min(self.max_wheel_angle, command.wheel_angle),
            ),
            speed=max(0.0, command.speed),
            light=command.light,
            gear=command.gear,
        )
