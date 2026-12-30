from dataclasses import dataclass, field

import numpy as np

from .. import rosys
from ..analysis import track
from ..geometry import Point, Pose, Spline
from ..helpers import ModificationContext, eliminate_2pi, eliminate_pi, ramp
from .drivable import Drivable
from .odometer import Odometer
from .path_segment import PathSegment
from .pose_provider import PoseProvider


@dataclass(slots=True, kw_only=True)
class DriveParameters(ModificationContext):
    linear_speed_limit: float = 0.5
    angular_speed_limit: float = 0.5
    minimum_turning_radius: float = 0.0
    can_drive_backwards: bool = True
    max_detection_age_ramp: tuple[float, float] | None = None
    hook_offset: float = 0.5
    carrot_offset: float = 0.6
    carrot_distance: float = 0.1
    carrot_step_fraction: float = 0.1
    hook_bending_factor: float = 0.0
    curvature_feedforward_gain: float = 0.0
    curvature_feedforward_limit: float = 5.0
    minimum_drive_distance: float = 0.01
    throttle_at_end_distance: float = 0.5
    throttle_at_end_min_speed: float = 0.01


@dataclass(slots=True, kw_only=True)
class DriveState:
    carrot_pose: Pose
    curvature: float
    backward: bool
    turn_angle: float


class DrivingAbortedException(Exception):
    pass


class Driver:
    """The driver module allows following a given path.

    It requires a wheels module (or any drivable hardware representation) to execute individual drive commands.
    It also requires a pose_provider to get a current prediction of the robot's pose.
    Its `parameters` allow controlling the specific drive behavior.
    """

    def __init__(self, wheels: Drivable, pose_provider: PoseProvider, *, parameters: DriveParameters | None = None) -> None:
        self.wheels = wheels
        self.pose_provider = pose_provider
        self.parameters = parameters or DriveParameters()
        self.state: DriveState | None = None
        self._abort = False

    @property
    def pose(self) -> Pose:
        """The current pose of the robot based on the pose_provider."""
        return self.pose_provider.pose

    def abort(self) -> None:
        """Abort the current drive routine."""
        self._abort = True

    @track
    async def drive_path(self,
                         path: list[PathSegment], *,
                         throttle_at_end: bool = True,
                         stop_at_end: bool = True) -> None:
        """Drive along a given path.

        :param path: The path to drive along, composed of PathSegments.
        :param throttle_at_end: Whether to throttle down when approaching the end of the path (default: ``True``).
        :param stop_at_end: Whether to stop at the end of the path (default: ``True``).
        :raises DrivingAbortedException: If the driving process is aborted.
        """
        for i, segment in enumerate(path):
            # NOTE: an earlier segment can be equal to the last one, e.g. when driving laps
            is_last = i == len(path) - 1
            await self.drive_spline(segment.spline,
                                    flip_hook=segment.backward,
                                    throttle_at_end=throttle_at_end and is_last,
                                    stop_at_end=stop_at_end and is_last)

    @track
    async def drive_to(self,
                       target: Point, *,
                       backward: bool = False,
                       throttle_at_end: bool = True,
                       stop_at_end: bool = True) -> None:
        """Drive to a given target point.

        :param target: The target point to drive to.
        :param backward: Whether to drive backwards (default: ``False``).
        :param throttle_at_end: Whether to throttle down when approaching the target point (default: ``True``).
        :param stop_at_end: Whether to stop at the target point (default: ``True``).
        :raises DrivingAbortedException: If the driving process is aborted.
        """
        if self.parameters.minimum_turning_radius:
            await self.drive_circle(target, backward=backward, stop_at_end=False)

        robot_position = self.pose.point
        approach_spline = Spline(
            start=robot_position,
            control1=robot_position.interpolate(target, 1/3),
            control2=robot_position.interpolate(target, 2/3),
            end=target,
        )
        await self.drive_spline(approach_spline, flip_hook=backward, throttle_at_end=throttle_at_end, stop_at_end=stop_at_end)

    @track
    async def drive_circle(self,
                           target: Point, *,
                           angle_threshold: float = np.deg2rad(5),
                           backward: bool = False,
                           stop_at_end: bool = True) -> None:
        """Drive in a circular path.

        When the angle between the robot's current direction and the target direction is less than ``angle_threshold``,
        the robot stops driving.

        :param target: The target point to drive towards.
        :param angle_threshold: The angle threshold to stop driving (radians, default: 5°).
        :param backward: Whether to drive backwards (default: ``False``).
        :param stop_at_end: Whether to stop the robot at the end of the circular path (default: ``False``).
        :raises DrivingAbortedException: If the driving process is aborted.
        """
        while True:
            if self._abort:
                self._abort = False
                raise DrivingAbortedException()
            target_yaw = self.pose.direction(target)
            if backward:
                target_yaw += np.pi
            angle = eliminate_2pi(target_yaw - self.pose.yaw)
            if abs(angle) < angle_threshold:
                break
            linear = 0.5 if not backward else -0.5
            sign = 1 if angle > 0 else -1
            if backward:
                sign *= -1
            angular = linear / self.parameters.minimum_turning_radius * sign
            await self.wheels.drive(*self._throttle(linear, angular))
            await rosys.sleep(0.1)
        if stop_at_end:
            await self.wheels.stop()

    @track
    async def drive_spline(self,
                           spline: Spline, *,
                           flip_hook: bool = False,
                           throttle_at_end: bool = True,
                           stop_at_end: bool = True) -> None:
        """Drive along a given spline.

        :param spline: The spline to drive along.
        :param flip_hook: Whether to flip the hook offset (default: ``False``).
        :param throttle_at_end: Whether to throttle down when approaching the end of the spline (default: ``True``).
        :param stop_at_end: Whether to stop at the end of the spline (default: ``True``).
        :raises DrivingAbortedException: If the driving process is aborted.
        """
        if spline.start.distance(spline.end) < self.parameters.minimum_drive_distance:
            if stop_at_end:
                await self.wheels.stop()
            return  # NOTE: skip tiny splines

        hook_offset = Point(x=self.parameters.hook_offset, y=0) * (-1 if flip_hook else 1)
        carrot_offset = Point(x=self.parameters.carrot_offset, y=0)
        carrot = Carrot(spline=spline, offset=carrot_offset)
        foot = 0.0  # NOTE: advanced monotonically so the feed-forward cannot fall back to an earlier lobe of the spline

        while True:
            if self._abort:
                self._abort = False
                raise DrivingAbortedException()
            velocity = self.pose_provider.current_velocity if isinstance(self.pose_provider, Odometer) else None
            dYaw = self.parameters.hook_bending_factor * velocity.angular if velocity else 0
            hook = self.pose.transform_pose(Pose(yaw=dYaw)).transform(hook_offset)
            if self.parameters.can_drive_backwards:
                can_move = carrot.move(hook,
                                       distance=self.parameters.carrot_distance,
                                       step_fraction=self.parameters.carrot_step_fraction)
            else:
                can_move = carrot.move_by_foot(self.pose)
            if not can_move:
                break

            turn_angle = eliminate_pi(hook.direction(carrot.offset_point) - self.pose.yaw)
            curvature = np.tan(turn_angle) / hook_offset.x

            drive_backward = hook.projected_distance(carrot.offset_point, self.pose.yaw) < 0
            if drive_backward and not self.parameters.can_drive_backwards:
                drive_backward = False
                curvature = (-1 if curvature > 0 else 1) / max(self.parameters.minimum_turning_radius, 0.001)
            elif self.parameters.curvature_feedforward_gain:  # NOTE: no feed-forward during the forced turn above
                if self.parameters.can_drive_backwards:
                    foot = spline.closest_point(self.pose.x, self.pose.y, t_min=foot)
                else:
                    foot = carrot.t  # NOTE: move_by_foot already projected the pose onto the spline
                feedforward = self.parameters.curvature_feedforward_gain * spline.curvature(foot)
                limit = self.parameters.curvature_feedforward_limit
                # NOTE: near-degenerate splines have huge curvature near their endpoints, which would stall the drive
                feedforward = min(max(feedforward, -limit), limit)
                curvature += feedforward * (-1 if flip_hook else 1)
            if curvature != 0 and abs(1 / curvature) < self.parameters.minimum_turning_radius:
                curvature = (-1 if curvature < 0 else 1) / self.parameters.minimum_turning_radius
            linear: float = self.parameters.linear_speed_limit * (-1 if drive_backward else 1)
            t = spline.closest_point(hook.x, hook.y)
            if t >= 1.0 and throttle_at_end:
                target_distance = self.pose.projected_distance(spline.pose(1.0))
                throttle_distance = self.parameters.throttle_at_end_distance
                min_linear_speed = self.parameters.throttle_at_end_min_speed
                linear *= ramp(target_distance, throttle_distance, 0.0, 1.0, min_linear_speed, clip=True)
            angular = linear * curvature

            self.state = DriveState(
                carrot_pose=carrot.pose,
                curvature=curvature,
                backward=drive_backward,
                turn_angle=turn_angle,
            )

            await self.wheels.drive(*self._throttle(linear, angular))
            await rosys.sleep(0.1)

        self.state = None
        if stop_at_end:
            await self.wheels.stop()

    def _throttle(self, linear: float, angular: float) -> tuple[float, float]:
        factor = self.throttle_factor()
        linear *= factor
        angular *= factor

        linear_limit = self.parameters.linear_speed_limit
        angular_limit = self.parameters.angular_speed_limit

        if abs(linear) > linear_limit:
            factor = linear_limit / abs(linear)
            angular *= factor
            linear *= factor
        if abs(angular) > angular_limit:
            factor = angular_limit / abs(angular)
            linear *= factor
            angular *= factor

        return linear, angular

    def throttle_factor(self) -> float:
        if self.parameters.max_detection_age_ramp is None:
            return 1
        if not isinstance(self.pose_provider, Odometer):
            raise ValueError('max_detection_age_ramp requires an odometer')
        if self.pose_provider.detection is None:
            return 0
        age_ramp = self.parameters.max_detection_age_ramp
        age = rosys.time() - self.pose_provider.detection.time
        return ramp(age, age_ramp[0], age_ramp[1], 1.0, 0.0, clip=True)


@dataclass(slots=True, kw_only=True)
class Carrot:
    spline: Spline
    offset: Point = field(default_factory=lambda: Point(x=0, y=0))
    t: float = 0
    _estimated_spline_length: float = field(init=False)

    def __post_init__(self) -> None:
        self._estimated_spline_length = self.spline.estimated_length()  # NOTE: compute once to avoid repeated computation

    @property
    def pose(self) -> Pose:
        if self.t < 1.0:
            return self.spline.pose(self.t)
        return Pose(
            x=self.spline.x(1.0) + (self.t - 1.0) * self.spline.gx(1.0),
            y=self.spline.y(1.0) + (self.t - 1.0) * self.spline.gy(1.0),
            yaw=self.spline.yaw(1.0),
        )

    @property
    def offset_point(self) -> Point:
        return self.pose.transform(self.offset)

    def move(self, hook: Point, distance: float, *, step_fraction: float = 0.01) -> bool:
        """Advance the carrot along the spline until it is at least ``distance`` ahead of the hook.

        Increments ``t`` in steps proportional to ``step_fraction * distance / spline_length``
        until the carrot-hook gap reaches ``distance`` or the spline end is reached.

        :param hook: The reference point to measure the carrot gap from.
        :param distance: The desired gap between hook and carrot.
        :param step_fraction: ``t`` increment factor — smaller means finer steps (default: 0.01).
        :return: ``True`` if the robot should keep driving, ``False`` when it has reached the end.
        """
        dt = step_fraction * distance / self._estimated_spline_length
        while hook.distance(self.offset_point) < distance:
            self.t += dt
            if self.t >= 1.0:
                return False
        return True

    def move_by_foot(self, pose: Pose) -> bool:
        """Snap the carrot to the closest spline point relative to the robot pose.

        Unlike ``move()``, this does not incrementally advance the carrot.
        It projects the robot pose onto the spline, bounded by ``t_min``/``t_max`` to prevent jumping backward.
        Used for forward-only driving where no hook offset is involved.

        :param pose: The current robot pose.
        :return: ``True`` if the robot should keep driving, ``False`` when it has reached the end.
        """
        self.t = self.spline.closest_point(pose.x, pose.y, t_min=self.t, t_max=1.0)
        return self.t < 1.0
