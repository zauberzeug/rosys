import copy

import cv2
import numpy as np
import pytest

from rosys.geometry import Point, Point3d, Pose3d, Rectangle, Rotation
from rosys.geometry.object3d import frame_registry
from rosys.testing import approx
from rosys.vision import CalibratableCamera, Calibration, Image, ImageSize, Intrinsics
from rosys.vision.calibration import CameraModel, OmnidirParameters


def demo_data() -> tuple[CalibratableCamera, list[Point3d]]:
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(x=0.1, y=0.2, z=3, roll=np.deg2rad(180+10), pitch=np.deg2rad(20), yaw=np.deg2rad(30))

    world_points = [
        Point3d(x=x, y=y, z=z)
        for x in [-1.0, 0.0, 1.0]
        for y in [-1.0, 0.0, 1.0]
        for z in [-1.0, 0.0, 1.0]
    ]
    return cam, world_points


def demo_fisheye_data() -> tuple[CalibratableCamera, list[Point3d]]:
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(width=800, height=600, x=0.1, y=0.2, z=3,
                                roll=np.deg2rad(180+10), pitch=np.deg2rad(20), yaw=np.deg2rad(30))
    assert cam.calibration

    cam.calibration.intrinsics.distortion = [0.1, 0.4, -0.5, 0.2]
    cam.calibration.intrinsics.model = CameraModel.FISHEYE
    world_points = [
        Point3d(x=x, y=y, z=z)
        for x in [-2.0, -0.5, 0.0, 0.5, 2.0]
        for y in [-1.0, -0.5, 0.0, 0.5, 1.0]
        for z in [-1.0, 0.0, 1.0]
    ]
    return cam, world_points


def demo_omnidirectional_data() -> tuple[CalibratableCamera, list[Point3d]]:
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(width=800, height=600, focal_length=700,
                                x=0.1, y=0.2, z=3,
                                roll=np.deg2rad(180+10), pitch=np.deg2rad(5), yaw=np.deg2rad(30))
    assert cam.calibration

    cam.calibration.intrinsics.distortion = [-0.3, 0.06, -0.001, 0.0002]
    cam.calibration.intrinsics.omnidir_params = OmnidirParameters(xi=0.7)
    cam.calibration.intrinsics.model = CameraModel.OMNIDIRECTIONAL

    world_points = [Point3d(x=x, y=y, z=1)
                    for x in np.linspace(-3.0, 3.0, 8)
                    for y in np.linspace(-3.0, 3.0, 8)
                    ]
    return cam, world_points


def test_calibration_from_points():
    cam, world_points = demo_data()
    assert cam.calibration is not None
    image_size = cam.calibration.intrinsics.size

    image_points = [cam.calibration.project_to_image(p) for p in world_points]
    assert not any(p is None for p in image_points)
    image_points = [p for p in image_points if p is not None]
    focal_length = cam.calibration.intrinsics.matrix[0][0]

    calibration = Calibration.from_points(world_points, image_points, image_size=image_size, f0=focal_length)

    approx(calibration.intrinsics.matrix, cam.calibration.intrinsics.matrix)
    approx(calibration.extrinsics.translation, cam.calibration.extrinsics.translation)
    approx(calibration.extrinsics.rotation.R, cam.calibration.extrinsics.rotation.R, abs=1e-6)


def test_calibration_with_custom_coordinate_frame():
    cam, world_points = demo_data()
    assert cam.calibration is not None
    image_size = cam.calibration.intrinsics.size

    frame_registry.clear()
    cam_frame = Pose3d(x=0.03, y=-0.02, z=0.0).as_frame('cam')
    cam.calibration.extrinsics.in_frame(cam_frame)

    image_points = [cam.calibration.project_to_image(p) for p in world_points]
    assert not any(p is None for p in image_points)
    image_points = [p for p in image_points if p is not None]
    focal_length = cam.calibration.intrinsics.matrix[0][0]

    calibration = Calibration.from_points(world_points, image_points, image_size=image_size, f0=focal_length)

    cam_to_world_refernce = cam.calibration.extrinsics.resolve()

    approx(calibration.intrinsics.matrix, cam.calibration.intrinsics.matrix)
    approx(calibration.extrinsics.translation, cam_to_world_refernce.translation)
    approx(calibration.extrinsics.rotation.R, cam_to_world_refernce.rotation.R, abs=1e-6)


def test_fisheye_calibration_from_points():
    cam, world_points = demo_fisheye_data()
    assert cam.calibration is not None
    image_size = cam.calibration.intrinsics.size

    image_points = [cam.calibration.project_to_image(p) for p in world_points]
    assert not any(p is None for p in image_points)
    image_points = [p for p in image_points if p is not None]
    focal_length = cam.calibration.intrinsics.matrix[0][0]
    calibration = Calibration.from_points(world_points, image_points, image_size=image_size, f0=focal_length,
                                          camera_model=CameraModel.FISHEYE)

    approx(calibration.intrinsics.matrix, cam.calibration.intrinsics.matrix)
    approx(calibration.extrinsics.translation, cam.calibration.extrinsics.translation)
    approx(calibration.extrinsics.rotation.R, cam.calibration.extrinsics.rotation.R, abs=1e-6)


def test_omnidirectional_calibration_from_points():
    cam, world_points_ = demo_omnidirectional_data()
    assert cam.calibration is not None
    image_size = cam.calibration.intrinsics.size

    def translated_calibrations(base_calibration: Calibration, n=6):
        for dz in np.linspace(0, 4, n):
            calibration = copy.deepcopy(base_calibration)
            calibration.extrinsics.z += dz
            yield calibration

    n_views = 10

    image_points = [[calib.project_to_image(p) for p in world_points_]
                    for calib in translated_calibrations(cam.calibration, n_views)]
    world_points = [world_points_ for _ in range(n_views)]
    assert not any(p is None for view in image_points for p in view)
    image_points = [[p for p in view if p is not None] for view in image_points]
    focal_length = cam.calibration.intrinsics.matrix[0][0]
    calibration = Calibration.from_points(world_points, image_points, image_size=image_size, f0=focal_length,
                                          camera_model=CameraModel.OMNIDIRECTIONAL)

    new_image_points = [calibration.project_to_image(p) for p in world_points[0]]
    rms = np.mean([np.linalg.norm((p - p_).tuple) for p, p_ in zip(image_points[0], new_image_points, strict=True)])
    approx(rms, 0, abs=1e-1)
    approx(calibration.extrinsics.rotation.R, cam.calibration.extrinsics.rotation.R, abs=1e-3)
    approx(calibration.extrinsics.translation, cam.calibration.extrinsics.translation, abs=1e-3)
    assert calibration.intrinsics.omnidir_params is not None
    approx(calibration.intrinsics.omnidir_params.rotation.R,
           cam.calibration.intrinsics.omnidir_params.rotation.R, abs=1e-3)
    approx(calibration.intrinsics.matrix, cam.calibration.intrinsics.matrix, abs=1e-1)
    approx(calibration.intrinsics.omnidir_params.xi, cam.calibration.intrinsics.omnidir_params.xi, abs=1e-1)


def test_projection():
    cam, world_points = demo_data()
    assert cam.calibration is not None

    heights = set(p.z for p in world_points)

    for height in heights:
        world_points_at_height = [p for p in world_points if p.z == height]
        image_points: list[Point] = cam.calibration.project_to_image(world_points_at_height)
        assert not any(p is None for p in image_points)
        reprojected_world_points_: list[Point3d] = cam.calibration.project_from_image(
            image_points, target_height=height)
        assert not any(p is None for p in reprojected_world_points_)
        assert np.allclose([p.tuple for p in world_points_at_height], [p.tuple for p in reprojected_world_points_], atol=1e-6), \
            f'batch projection of world points at height {height} did not reproject back to the original points'

    for i, world_point in enumerate(world_points):
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        world_point_ = cam.calibration.project_from_image(image_point, target_height=world_point.z)
        assert world_point_ is not None
        assert np.allclose(world_point.tuple, world_point_.tuple,
                           atol=1e-6), f'world_point {i} did not reproject back to the original point'


def test_projection_of_empty_array():
    cam, _ = demo_data()
    assert cam.calibration.project_to_image([]) == []
    assert len(cam.calibration.project_to_image(np.empty((0, 3), dtype=np.float64))) == 0
    assert cam.calibration.project_from_image([]) == []
    assert len(cam.calibration.project_from_image(np.empty((0, 2), dtype=np.float64))) == 0


def test_projection_with_custom_coordinate_frame():
    cam, world_points = demo_data()
    assert cam.calibration is not None

    frame_registry.clear()
    cam_frame = Pose3d(x=0.03, y=-0.02, z=0.0).as_frame('cam')
    cam.calibration.extrinsics.in_frame(cam_frame)

    heights = set(p.z for p in world_points)

    for height in heights:
        world_points_at_height = [p for p in world_points if p.z == height]
        image_points: list[Point] = cam.calibration.project_to_image(world_points_at_height)
        assert not any(p is None for p in image_points)
        reprojected_world_points_: list[Point3d] = cam.calibration.project_from_image(
            image_points, target_height=height)
        assert not any(p is None for p in reprojected_world_points_)
        assert np.allclose([p.tuple for p in world_points_at_height], [p.tuple for p in reprojected_world_points_], atol=1e-6), \
            f'batch projection of world points at height {height} did not reproject back to the original points'

    for world_point in world_points:
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        world_point_ = cam.calibration.project_from_image(image_point, target_height=world_point.z)
        assert world_point_ is not None
        assert np.allclose(world_point.tuple, world_point_.tuple, atol=1e-6)


def test_projection_with_frame_argument():
    cam, world_points = demo_data()
    assert cam.calibration is not None

    frame_registry.clear()
    cam_frame = Pose3d(x=1.0, y=-0.5, z=0.0).as_frame('cam')
    cam.calibration.extrinsics.in_frame(cam_frame)

    # transform world points into cam frame
    world_points_in_frame = [p.relative_to(cam_frame).in_frame(cam_frame) for p in world_points]

    for world_point, frame_point in zip(world_points, world_points_in_frame, strict=True):
        image_point_from_frame = cam.calibration.project_to_image(frame_point)
        assert image_point_from_frame is not None
        image_point_numpy_from_frame = cam.calibration.project_to_image(frame_point.array, frame=cam_frame)
        assert np.allclose(image_point_from_frame.tuple, image_point_numpy_from_frame.tolist(), atol=1e-6)
        image_point_from_world = cam.calibration.project_to_image(world_point)
        assert image_point_from_world is not None
        assert np.allclose(image_point_from_frame.tuple, image_point_from_world.tuple, atol=1e-6)

        # Without ``frame`` the result is in world coordinates (legacy behavior).
        world_point_ = cam.calibration.project_from_image(image_point_from_frame, world_point.z)
        assert world_point_ is not None
        assert np.allclose(world_point.tuple, world_point_.tuple, atol=1e-6)

        # With ``frame=cam_frame`` the result is in frame-local coordinates.
        frame_point_ = cam.calibration.project_from_image(image_point_from_frame, frame_point.z, frame=cam_frame)
        assert frame_point_ is not None
        assert frame_point_.frame_id == cam_frame.id
        assert np.allclose(frame_point.tuple, frame_point_.tuple, atol=1e-6)
        assert np.allclose(world_point.tuple, frame_point_.resolve().tuple, atol=1e-6)

        # The numpy-array overload must forward ``frame`` as well.
        image_array = np.array([image_point_from_frame.tuple], dtype=np.float64)
        frame_array = cam.calibration.project_from_image(image_array, frame_point.z, frame=cam_frame)
        assert not np.isnan(frame_array).any()
        assert np.allclose([frame_point.tuple], frame_array, atol=1e-6)


@pytest.mark.parametrize(('camera_z', 'roll', 'target_height'), [
    (1.0, np.pi, 0.0),
    (0.0, np.pi, -1.0),
    (-0.5, np.pi, -1.5),
    (1.0, 0.0, 2.0),
])
def test_project_from_image_relative_to_camera_height(camera_z: float, roll: float, target_height: float):
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=camera_z, roll=roll)
    assert cam.calibration is not None

    world_point = Point3d(x=0.1, y=0.2, z=target_height)
    image_point = cam.calibration.project_to_image(world_point)
    assert image_point is not None

    projected = cam.calibration.project_from_image(image_point, target_height=target_height)
    assert projected is not None
    approx(projected.tuple, world_point.tuple)

    # A target plane on the opposite side of the camera (behind the ray) must be rejected.
    behind_height = camera_z - (target_height - camera_z)
    assert cam.calibration.project_from_image(image_point, target_height=behind_height) is None
    assert cam.calibration.project_from_image(image_point, target_height=camera_z) is None


def test_fisheye_projection():
    cam, world_points = demo_fisheye_data()
    assert cam.calibration is not None

    for world_point in world_points:
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        world_point_ = cam.calibration.project_from_image(image_point, target_height=world_point.z)
        assert world_point_ is not None
        assert np.allclose(world_point.tuple, world_point_.tuple, atol=1e-6)


def test_omnidirectional_projection():
    cam, world_points = demo_omnidirectional_data()
    assert cam.calibration is not None

    for world_point in world_points:
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        world_point_ = cam.calibration.project_from_image(image_point, target_height=world_point.z)
        assert world_point_ is not None
        assert np.allclose(world_point.tuple, world_point_.tuple, atol=1e-6)


def test_array_projection():
    cam, world_points = demo_data()
    assert cam.calibration is not None

    world_points = [p for p in world_points if p.z == 1]
    world_point_array = np.array([p.tuple for p in world_points])
    image_point_array = cam.calibration.project_to_image(world_point_array)

    for i, world_point in enumerate(world_points):
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        assert np.allclose(image_point.tuple, image_point_array[i])  # pylint: disable=unsubscriptable-object

    world_point_array_ = cam.calibration.project_from_image(image_point_array, target_height=1)
    assert np.allclose(world_point_array, world_point_array_, atol=1e-6)


def test_array_projection_with_custom_coordinate_frame():
    cam, world_points = demo_data()
    assert cam.calibration is not None

    frame_registry.clear()
    cam_frame = Pose3d(x=0.03, y=-0.02, z=0.0).as_frame('cam')
    cam.calibration.extrinsics.in_frame(cam_frame)

    world_points = [p for p in world_points if p.z == 1]
    world_point_array = np.array([p.tuple for p in world_points])
    image_point_array = cam.calibration.project_to_image(world_point_array)

    for i, world_point in enumerate(world_points):
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        assert np.allclose(image_point.tuple, image_point_array[i])  # pylint: disable=unsubscriptable-object

    world_point_array_ = cam.calibration.project_from_image(image_point_array, target_height=1)
    assert np.allclose(world_point_array, world_point_array_, atol=1e-6)


def test_fisheye_array_projection():
    cam, world_points = demo_fisheye_data()
    assert cam.calibration is not None

    world_points = [p for p in world_points if p.z == 1]

    world_point_array = np.array([p.tuple for p in world_points])
    image_point_array = cam.calibration.project_to_image(world_point_array)
    for i, world_point in enumerate(world_points):
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        assert np.allclose(image_point.tuple, image_point_array[i])  # pylint: disable=unsubscriptable-object
    world_point_array_ = cam.calibration.project_from_image(image_point_array, target_height=1)
    assert np.allclose(world_point_array, world_point_array_, atol=1e-6)


def test_omnidirectional_array_projection():
    cam, world_points = demo_omnidirectional_data()
    assert cam.calibration is not None

    world_points = [p for p in world_points if abs(p.z) <= 1]
    world_point_array = np.array([p.tuple for p in world_points])
    image_point_array = cam.calibration.project_to_image(world_point_array)

    for i, world_point in enumerate(world_points):
        image_point = cam.calibration.project_to_image(world_point)
        assert image_point is not None
        assert np.allclose(image_point.tuple, image_point_array[i])  # pylint: disable=unsubscriptable-object
    world_point_array_ = cam.calibration.project_from_image(image_point_array, target_height=1)
    assert np.allclose(world_point_array, world_point_array_, atol=1e-6)


def test_project_from_behind():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=1, roll=np.deg2rad(180 + 10))
    assert cam.calibration is not None

    assert cam.calibration.project_to_image(Point3d(x=0, y=1, z=1)) is not None
    assert cam.calibration.project_to_image(Point3d(x=0, y=-1, z=1)) is None


def test_fisheye_project_from_behind():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=1, roll=np.deg2rad(180 + 10))
    assert cam.calibration is not None

    cam.calibration.intrinsics.distortion = [0.1, 0.2, 0.3, 0.4]
    cam.calibration.intrinsics.model = CameraModel.FISHEYE
    assert cam.calibration.project_to_image(Point3d(x=0, y=1, z=1)) is not None
    assert cam.calibration.project_to_image(Point3d(x=0, y=-1, z=1)) is None


def test_omnidirectional_project_from_behind():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=1, roll=np.deg2rad(180 + 10))
    assert cam.calibration is not None

    cam.calibration.intrinsics.distortion = [0.1, 0.2, 0.3, 0.4]
    cam.calibration.intrinsics.omnidir_params = OmnidirParameters(xi=0.8)
    cam.calibration.intrinsics.model = CameraModel.OMNIDIRECTIONAL
    assert cam.calibration.project_to_image(Point3d(x=0, y=1, z=1)) is not None
    assert cam.calibration.project_to_image(Point3d(x=0, y=-1, z=1)) is not None


def test_rational_projection_round_trip_across_the_whole_image():
    """Drives a grid over the entire image of a strongly distorting rational model, corners included,
    and pins that every pixel reaches the ground plane and comes back onto itself.
    """
    intrinsics = Intrinsics(model=CameraModel.PINHOLE,
                            matrix=[[1450.0, 0.0, 1290.0], [0.0, 1450.0, 960.0], [0.0, 0.0, 1.0]],
                            distortion=[0.982, 1.568, 0.0, 0.0, 0.107, 1.328, 1.939, 0.578,
                                        0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                            size=ImageSize(width=2560, height=1920))
    calibration = Calibration(intrinsics=intrinsics,
                              extrinsics=Pose3d(x=0.1, y=0.2, z=1.0, rotation=Rotation.from_euler(np.pi, 0.0, 0.0)))
    image_points = np.array([[x, y]
                             for x in np.linspace(0, 2559, 20)
                             for y in np.linspace(0, 1919, 20)], dtype=np.float64)

    ground_points = calibration.project_from_image(image_points)
    assert not np.isnan(ground_points).any()

    reprojected_points = calibration.project_to_image(ground_points)
    assert np.max(np.linalg.norm(reprojected_points - image_points, axis=1)) < 0.01


def test_undistort_points():
    """Test """
    cam, _ = demo_data()
    assert cam.calibration is not None

    # Test with list[Point]
    points = [Point(x=120, y=90), Point(x=180, y=210), Point(x=240, y=150)]
    undistorted_points = cam.calibration.undistort_points(points)
    assert isinstance(undistorted_points, list)
    assert all(isinstance(p, Point) for p in undistorted_points)

    # single point
    undistorted_point = cam.calibration.undistort_points(points[0])
    assert isinstance(undistorted_point, Point)

    # Test with numpy array
    points_array = np.array([point.tuple for point in points], dtype=np.float32)
    undistorted_array = cam.calibration.undistort_points(points_array)
    assert isinstance(undistorted_array, np.ndarray)
    assert undistorted_array.shape == (3, 2)

    distorted_array = cam.calibration.distort_points(undistorted_array)
    assert np.allclose(points_array, distorted_array, atol=1e-6)

    # Test with crop parameter
    undistorted_points_crop = cam.calibration.undistort_points(points, crop=True)
    assert len(undistorted_points_crop) == len(points)

    # check that point, points and array have the same effect
    assert np.allclose(np.array([p.tuple for p in undistorted_points]), undistorted_array)
    assert np.allclose(undistorted_points[0].tuple, undistorted_point.tuple)


def test_undistort_image_with_crop():
    cam, _ = demo_data()
    assert cam.calibration is not None

    # Create a test image
    test_image = Image.from_array(np.zeros((600, 800, 3), dtype=np.uint8), camera_id='1', time=0.0)

    # Test without crop
    undistorted = cam.calibration.undistort_image(test_image, crop=False)
    assert undistorted.size == test_image.size

    # Test with crop
    undistorted_crop = cam.calibration.undistort_image(test_image, crop=True)
    assert undistorted_crop.size.width <= test_image.size.width
    assert undistorted_crop.size.height <= test_image.size.height


@pytest.mark.parametrize('crop', [True, False])
def test_distort_points_overload(crop: bool):
    cam, _ = demo_data()
    assert cam.calibration is not None

    points = [Point(x=100.0, y=100.0), Point(x=200.0, y=200.0), Point(x=300.0, y=300.0)]

    # list of points
    distorted_points = cam.calibration.distort_points(points, crop=crop)
    assert isinstance(distorted_points, list)
    assert all(isinstance(p, Point) for p in distorted_points)

    # single point
    distorted_point = cam.calibration.distort_points(points[0], crop=crop)
    assert isinstance(distorted_point, Point)

    # numpy array
    points_array = np.array([point.tuple for point in points], dtype=np.float32).reshape((-1, 2))
    distorted_array = cam.calibration.distort_points(points_array, crop=crop)
    assert isinstance(distorted_array, np.ndarray)
    assert distorted_array.shape == (3, 2)

    assert np.allclose(np.array([p.tuple for p in distorted_points]), distorted_array, atol=1e-4)
    assert np.allclose(distorted_points[0].tuple, distorted_point.tuple, atol=1e-4)


@pytest.mark.parametrize('distortion', [
    [0.11, -0.12, 0.13, -0.14],
    [0.11, -0.12, 0.13, -0.14, 0.15],
    [20.13, 5.89, 0.0001, -0.00025, 0.0706, 21.58, 13.108, 0.8059],
    [20.13, 5.89, 0.0001, -0.00025, 0.0706, 21.58, 13.108, 0.8059, 0.0001, -0.0003, 0.0678, -0.0012],
    [20.13, 5.89, 0.0001, -0.00025, 0.0706, 21.58, 13.108, 0.8059, 0.0001, -0.0003, 0.0678, -0.0012, 0.0004, -0.0005],
])
def test_distort_points_pinhole(distortion: list[float]):
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=4)
    assert cam.calibration is not None

    cam.calibration.intrinsics.distortion = distortion
    cam.calibration.intrinsics.model = CameraModel.PINHOLE

    points = np.array([[100, 100], [200, 200], [300, 300], [400, 400]], dtype=np.float32)
    undistorted_points = cam.calibration.undistort_points(points)
    redistorted_points = cam.calibration.distort_points(undistorted_points)
    assert np.allclose(points, redistorted_points, atol=1e-3)


@pytest.mark.parametrize('crop', [True, False])
def test_distort_points_fisheye(crop: bool):
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=4, roll=np.deg2rad(180 + 10))
    assert cam.calibration is not None

    cam.calibration.intrinsics.distortion = [-0.014, -0.0023, 0.001, 0.001]
    cam.calibration.intrinsics.model = CameraModel.FISHEYE

    points = np.array([[100, 100], [200, 200], [300, 300], [400, 400]], dtype=np.float32)
    undistorted_points = cam.calibration.undistort_points(points, crop=crop)
    redistorted_points = cam.calibration.distort_points(undistorted_points, crop=crop)
    assert np.allclose(points, redistorted_points, atol=1e-6)


def test_undistort_points_omnidirectional():
    """Undistorts image points through an omnidirectional calibration with a rotated inner frame."""
    calibration = _distorted_calibration(CameraModel.OMNIDIRECTIONAL)
    assert calibration.intrinsics.omnidir_params is not None
    calibration.intrinsics.omnidir_params.rotation = Rotation.from_euler(0.1, 0.2, 0.3)

    undistorted = calibration.undistort_points(np.array([[100.0, 100.0], [640.0, 480.0], [1200.0, 900.0]]))

    assert undistorted.shape == (3, 2)
    assert np.isfinite(undistorted).all()


def _distorted_calibration(camera_model: CameraModel = CameraModel.PINHOLE) -> Calibration:
    distortion = [-0.35, 0.15, 0.001, -0.002, -0.03] if camera_model == CameraModel.PINHOLE else \
        [-0.05, 0.01, -0.002, 0.001]
    omnidir_params = OmnidirParameters(xi=0.8) if camera_model == CameraModel.OMNIDIRECTIONAL else None
    intrinsics = Intrinsics(model=camera_model,
                            matrix=[[720.0, 0.0, 660.0], [0.0, 720.0, 500.0], [0.0, 0.0, 1.0]],
                            distortion=distortion,
                            omnidir_params=omnidir_params,
                            size=ImageSize(width=1280, height=960))
    extrinsics = Pose3d(x=0.3, y=0.0, z=0.6, rotation=Rotation.from_euler(np.pi, 0.0, 0.0))
    return Calibration(intrinsics=intrinsics, extrinsics=extrinsics)


def test_scale():
    """Scaling to a higher-resolution stream only rescales projected pixels."""
    calibration = _distorted_calibration()
    scaled = Calibration(intrinsics=calibration.intrinsics.scale(ImageSize(width=2560, height=1920)),
                         extrinsics=calibration.extrinsics)
    world_point = Point3d(x=0.45, y=0.1, z=0.0)
    original_pixel = calibration.project_to_image(world_point)
    scaled_pixel = scaled.project_to_image(world_point)
    assert original_pixel is not None
    assert scaled_pixel is not None
    approx(scaled_pixel.x, original_pixel.x * 2)
    approx(scaled_pixel.y, original_pixel.y * 2)
    assert scaled.intrinsics.size == ImageSize(width=2560, height=1920)


def test_intrinsics_scale_and_crop_leave_original_untouched():
    """Scaling and cropping intrinsics leave the original untouched."""
    intrinsics = _distorted_calibration(CameraModel.OMNIDIRECTIONAL).intrinsics
    scaled = intrinsics.scale(ImageSize(width=2560, height=1920))
    cropped = intrinsics.crop(Rectangle(x=300, y=200, width=640, height=480))
    assert scaled.matrix[0][0] == 1440.0
    assert cropped.matrix[0][2] == 360.0
    scaled.distortion[0] = 0.0
    assert cropped.omnidir_params is not None
    cropped.omnidir_params.xi = 0.0
    assert intrinsics.matrix[0][0] == 720.0
    assert intrinsics.distortion[0] == -0.05
    assert intrinsics.omnidir_params is not None
    assert intrinsics.omnidir_params.xi == 0.8


def _assert_same_intrinsics(a: Intrinsics, b: Intrinsics) -> None:
    assert a.model == b.model
    assert np.allclose(a.matrix, b.matrix)
    assert np.allclose(a.distortion, b.distortion)
    assert a.omnidir_params == b.omnidir_params
    assert a.size == b.size


@pytest.mark.parametrize('camera_model', [CameraModel.PINHOLE, CameraModel.FISHEYE, CameraModel.OMNIDIRECTIONAL])
def test_scale_up_and_down_restores_intrinsics(camera_model: CameraModel):
    """Scaling to another size and back yields the original intrinsics."""
    intrinsics = _distorted_calibration(camera_model).intrinsics
    restored = intrinsics.scale(ImageSize(width=1920, height=1920)).scale(intrinsics.size)
    _assert_same_intrinsics(restored, intrinsics)


def test_two_crops_equal_one_combined_crop():
    """Cropping twice is the same as cropping once with the offsets added up."""
    intrinsics = _distorted_calibration().intrinsics
    first = intrinsics.crop(Rectangle(x=300, y=200, width=800, height=600))
    twice = first.crop(Rectangle(x=100, y=50, width=640, height=480))
    once = intrinsics.crop(Rectangle(x=400, y=250, width=640, height=480))
    _assert_same_intrinsics(twice, once)


def test_scale_and_crop_commute():
    """Cropping the scaled image equals scaling the cropped image, when the crop is scaled along."""
    intrinsics = _distorted_calibration().intrinsics
    scaled = intrinsics.scale(ImageSize(width=2560, height=1920))
    scale_then_crop = scaled.crop(Rectangle(x=600, y=400, width=1280, height=960))
    cropped = intrinsics.crop(Rectangle(x=300, y=200, width=640, height=480))
    crop_then_scale = cropped.scale(ImageSize(width=1280, height=960))
    _assert_same_intrinsics(scale_then_crop, crop_then_scale)


def test_crop():
    """Cropping only shifts projected pixels by the crop offset."""
    calibration = _distorted_calibration()
    cropped = Calibration(intrinsics=calibration.intrinsics.crop(Rectangle(x=300, y=200, width=640, height=480)),
                          extrinsics=calibration.extrinsics)
    world_point = Point3d(x=0.45, y=0.1, z=0.0)
    original_pixel = calibration.project_to_image(world_point)
    cropped_pixel = cropped.project_to_image(world_point)
    assert original_pixel is not None
    assert cropped_pixel is not None
    approx(cropped_pixel.x, original_pixel.x - 300)
    approx(cropped_pixel.y, original_pixel.y - 200)
    assert cropped.intrinsics.size == ImageSize(width=640, height=480)


@pytest.mark.parametrize('camera_model', [CameraModel.PINHOLE, CameraModel.FISHEYE, CameraModel.OMNIDIRECTIONAL])
def test_scale_then_crop_round_trip(camera_model: CameraModel):
    """A pixel in the scaled and cropped image projects onto the same ground point as in the original."""
    calibration = _distorted_calibration(camera_model)
    intrinsics = calibration.intrinsics.scale(ImageSize(width=2560, height=1920)) \
        .crop(Rectangle(x=600, y=400, width=1280, height=720))
    scaled = Calibration(intrinsics=intrinsics, extrinsics=calibration.extrinsics)
    world_point = Point3d(x=0.45, y=0.1, z=0.0)
    scaled_pixel = scaled.project_to_image(world_point)
    assert scaled_pixel is not None
    projected = scaled.project_from_image(scaled_pixel)
    assert projected is not None
    approx(projected.tuple, world_point.tuple, abs=1e-4)


def test_crop_rejects_invalid_crops():
    """Fractional coordinates would desync from the integer pixel crop; out-of-bounds crops would be clamped."""
    intrinsics = _distorted_calibration().intrinsics
    with pytest.raises(ValueError, match='integer'):
        intrinsics.crop(Rectangle(x=600.5, y=400, width=640, height=480))
    with pytest.raises(ValueError, match='inside'):
        intrinsics.crop(Rectangle(x=700, y=400, width=640, height=480))


@pytest.mark.parametrize('crop', [False, True])
def test_fisheye_undistorted_camera_matrix_off_center_wide_fov(crop: bool):
    """Off-center wide-angle fisheye whose edge midpoint exceeds the invertible range must not collapse new_K."""
    intrinsics = Intrinsics(
        model=CameraModel.FISHEYE,
        matrix=[[663.7521, 0.0, 781.6425], [0.0, 663.7521, 582.4059], [0.0, 0.0, 1.0]],
        distortion=[-0.124801, 0.002720, 0.0, 0.0],
        size=ImageSize(width=1440, height=1080),
    )
    calibration = Calibration(intrinsics=intrinsics)
    new_K = calibration.get_undistorted_camera_matrix(crop=crop)
    assert new_K[0, 0] > 200.0
    assert new_K[1, 1] > 200.0
    approx(new_K[0, 2], 720.0)
    approx(new_K[1, 2], 540.0)

    points = np.array([[781.64, 582.41], [600.0, 450.0], [1000.0, 700.0]], dtype=np.float32)
    undistorted = calibration.undistort_points(points, crop=crop)
    redistorted = calibration.distort_points(undistorted, crop=crop)
    assert np.allclose(points, redistorted, atol=1e-2)


@pytest.mark.parametrize('crop', [False, True])
def test_fisheye_undistorted_camera_matrix_180deg(crop: bool):
    """Circular 180-degree fisheye must yield a finite, non-collapsed undistorted camera matrix."""
    intrinsics = Intrinsics(
        model=CameraModel.FISHEYE,
        matrix=[[350.0, 0.0, 720.0], [0.0, 350.0, 540.0], [0.0, 0.0, 1.0]],
        distortion=[0.0, 0.0, 0.0, 0.0],
        size=ImageSize(width=1440, height=1080),
    )
    calibration = Calibration(intrinsics=intrinsics)
    new_K = calibration.get_undistorted_camera_matrix(crop=crop)
    assert new_K[0, 0] > 150.0
    assert new_K[1, 1] > 150.0


@pytest.mark.parametrize('crop', [False, True])
def test_fisheye_undistorted_camera_matrix_preserves_well_behaved(crop: bool):
    """Moderate fisheyes within the safe FOV keep OpenCV's estimateNewCameraMatrixForUndistortRectify output."""
    intrinsics = Intrinsics(
        model=CameraModel.FISHEYE,
        matrix=[[687.5494, 0.0, 720.0], [0.0, 687.5494, 540.0], [0.0, 0.0, 1.0]],
        distortion=[-0.014925, -0.002387, 0.0, 0.0],
        size=ImageSize(width=1440, height=1080),
    )
    calibration = Calibration(intrinsics=intrinsics)
    new_K = calibration.get_undistorted_camera_matrix(crop=crop)
    expected = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        np.array(intrinsics.matrix),
        np.array(intrinsics.distortion),
        (1440, 1080),
        np.eye(3),
        balance=0.5 if crop else 1.0,
        new_size=(1440, 1080),
        fov_scale=1,
    )
    assert np.allclose(new_K, expected)
