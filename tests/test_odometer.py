import numpy as np
from nicegui import Event

import rosys
from rosys.driving import Odometer
from rosys.geometry import Pose, Velocity
from rosys.testing import approx


class DummyVelocityProvider:
    VELOCITY_MEASURED = Event[list[Velocity]]()


async def test_odometer():
    wheels = DummyVelocityProvider()
    odometer = Odometer(wheels)
    odometer.handle_velocities([Velocity(linear=0.0, angular=0.0, time=0.0)])
    assert odometer.pose.x == 0.0

    for t in range(1, 11):
        odometer.handle_velocities([Velocity(linear=1.0, angular=0.0, time=t)])
    assert odometer.pose == Pose(x=10.0, time=10.0)
    assert odometer.get_pose(8.5) == Pose(x=8.5, time=8.5)

    odometer.handle_detection(Pose(x=5.5, time=5.0))
    assert odometer.pose == Pose(x=10.5, time=10.0)
    assert odometer.get_pose(8.5) == Pose(x=9.0, time=8.5)

    odometer.handle_detection(Pose(x=6.5, time=7.0))
    assert odometer.pose == Pose(x=9.5, time=10.0)
    assert odometer.get_pose(8.5) == Pose(x=8.0, time=8.5)

    odometer.handle_detection(Pose(x=7.5, time=7.5))
    assert odometer.pose == Pose(x=10.0, time=10.0)
    assert odometer.get_pose(8.5) == Pose(x=8.5, time=8.5)


async def test_keeping_pose_when_velocities_resume_after_a_gap(rosys_integration):
    odometer = Odometer(DummyVelocityProvider())
    odometer.handle_velocities([Velocity(linear=0.0, angular=0.0, time=0.0)])
    odometer.handle_detection(Pose(x=1.0, y=2.0, yaw=np.deg2rad(90), time=0.0))
    odometer.handle_velocities([Velocity(linear=1.0, angular=0.0, time=3.0)])
    approx(odometer.pose, Pose(x=1.0, y=5.0, yaw=np.deg2rad(90), time=3.0))

    rosys.set_time(20.0)
    odometer.prune_history()
    assert not odometer.history

    odometer.handle_velocities([Velocity(linear=1.0, angular=0.0, time=20.0)])
    approx(odometer.pose, Pose(x=1.0, y=5.0, yaw=np.deg2rad(90), time=20.0))
    odometer.handle_velocities([Velocity(linear=1.0, angular=0.0, time=21.0)])
    approx(odometer.pose, Pose(x=1.0, y=6.0, yaw=np.deg2rad(90), time=21.0))


def test_keeping_detection_before_first_velocity():
    odometer = Odometer(DummyVelocityProvider())
    odometer.handle_detection(Pose(x=7.0, y=3.0, time=0.0))
    odometer.handle_velocities([Velocity(linear=0.0, angular=0.0, time=1.0)])
    approx(odometer.pose, Pose(x=7.0, y=3.0, time=1.0))


def test_odometry_frame():
    local_pose = Pose(x=2.0, y=-0.5, yaw=np.deg2rad(45), time=1)
    detection = Pose(x=1.5, y=4.0, yaw=np.deg2rad(135), time=2)
    odometry_frame = Odometer._compute_odometry_frame(local_pose, detection)
    approx(odometry_frame, Pose(x=1.0, y=2.0, yaw=np.deg2rad(90), time=2))
