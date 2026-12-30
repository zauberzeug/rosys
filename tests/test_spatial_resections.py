import numpy as np
import pytest

from rosys.geometry import Point3d, Rotation
from rosys.vision import CalibratableCamera, SpatialResection
from rosys.vision.calibration import CameraModel, OmnidirParameters


def demo_data(parallel_lines: bool = False) -> tuple[CalibratableCamera, np.ndarray, np.ndarray]:
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(x=0.1, y=3.2, z=0.1,
                                roll=np.deg2rad(95), pitch=np.deg2rad(20), yaw=np.deg2rad(10),
                                distortion=[0.0, 0.0, 0.0, 0.0, 0.0])

    world_points = np.array([
        [x, y, z]
        for x in [-1, 0, 1]
        for y in [-1, 0, 1]
        for z in [-1, 0, 1]
    ], dtype=np.float32)

    n_points = len(world_points)

    world_lines = np.zeros((n_points, 6), dtype=np.float32)
    world_lines[:, :3] = world_points.copy()

    np.random.seed(42)
    if parallel_lines:
        directions = np.array([[0.1, 0.1, 0.1]] * n_points)
        directions[::2] *= -1
    else:
        directions = np.random.randn(n_points, 3) / 10
    offset_factors = np.random.randn(n_points, 1) / 10

    world_lines[:, 3:] = directions
    world_lines[:, :3] += directions * offset_factors

    return cam, world_points, world_lines


@pytest.mark.parametrize('guess', ('good', 'bad', 'none'))
@pytest.mark.parametrize('algorithm', (None, 'ITERATIVE'))
def test_spatial_resection_with_points(guess: str, algorithm: str | None):
    """Test the spatial resection with points."""
    cam, world_points, _ = demo_data()
    assert cam.calibration is not None
    intrinsics = cam.calibration.intrinsics

    # Generate image points
    image_points = cam.calibration.project_to_image(world_points)

    if guess == 'good':
        p0 = Point3d(x=0.0, y=3.0, z=0.0)
        r0 = Rotation.from_euler(np.pi/2, 0, 0)
    elif guess == 'bad':
        p0 = Point3d(x=0.0, y=3.0, z=0.0)
        r0 = Rotation.from_euler(np.pi, 0, 0)
    else:
        p0 = None
        r0 = None

    # LSA
    result = SpatialResection(intrinsics).pnp_with_lsa(
        world_points=world_points,
        image_points=image_points,
        algorithm=algorithm,
        p0=p0,
        r0=r0,
    )

    # Check the camera pose
    ground_truth_translation = cam.calibration.extrinsics.point_3d
    ground_truth_rotation = cam.calibration.extrinsics.rotation
    translation_ok = np.allclose(result.camera_pose.point_3d.array, ground_truth_translation.array, atol=0.001)
    rotation_ok = np.allclose(result.camera_pose.rotation.quaternion, ground_truth_rotation.quaternion, atol=0.001)

    if guess == 'bad' and algorithm == 'ITERATIVE':
        # assert not result.success # NOTE: unfortunately OpenCV does not notice the wrong result here
        assert not translation_ok
        assert not rotation_ok
    else:
        assert result.success
        assert translation_ok
        assert rotation_ok


@pytest.mark.parametrize('parallel_lines', (False, True))
def test_spatial_resection_with_line_points(parallel_lines: bool):
    """Test the spatial resection with line points.

    The resection is performed in two ways:
    - with non-parallel lines only.
    - with parallel lines and additional world points.
    """
    cam, world_points, world_lines = demo_data(parallel_lines=parallel_lines)
    assert cam.calibration is not None
    intrinsics = cam.calibration.intrinsics

    # Generate image points
    image_line_points = cam.calibration.project_to_image(world_points)

    # LSA
    result = SpatialResection(intrinsics).lsa_with_lines(
        p0=Point3d(x=0.0, y=3.0, z=0.0),
        r0=Rotation.from_euler(np.pi/2, 0, 0),
        s0=np.linspace(-1, 1, len(world_lines)),
        world_lines=world_lines,
        image_line_points=image_line_points,
        world_points=world_points[3:] if parallel_lines else None,
        image_points=image_line_points[3:] if parallel_lines else None,
    )

    # Check the camera pose
    ground_truth_translation = cam.calibration.extrinsics.point_3d
    ground_truth_rotation = cam.calibration.extrinsics.rotation
    assert np.allclose(result.camera_pose.point_3d.array, ground_truth_translation.array, atol=0.001)
    assert np.allclose(result.camera_pose.rotation.quaternion, ground_truth_rotation.quaternion, atol=0.001)

    # Check the estimated object space points on lines
    for line_point, world_point in zip(result.estimated_points_on_lines, world_points, strict=False):
        assert np.allclose(line_point.array, world_point, atol=5)


@pytest.mark.parametrize('algorithm', (None, 'IPPE'))
@pytest.mark.parametrize('tilt', (0.0, 30.0))
@pytest.mark.parametrize('offset', (0.0, 0.8))
@pytest.mark.parametrize('shift', (0.0, 0.15))
@pytest.mark.parametrize('grid_shape', ((6, 6), (6, 5)))
def test_spatial_resection_with_planar_points(grid_shape: tuple[int, int], shift: float, offset: float, tilt: float,
                                              algorithm: str | None):
    """Test the spatial resection with a flat target whose plane is offset and tilted against z = 0.

    The target is a square or an oblong grid, centred under the camera or shifted sideways.
    The camera hovers 0.6 m above the target, whatever plane the target sits on.
    """
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(width=1920, height=1080, distortion=[0.0, 0.0, 0.0, 0.0, 0.0],
                                x=0.1, y=0.2, z=offset + 0.6)
    assert cam.calibration is not None

    columns, rows = grid_shape
    grid = np.array([[x, y, 0.0] for x in np.linspace(-0.2, 0.2, columns) for y in np.linspace(-0.2, 0.2, rows)])
    rotation = np.array(Rotation.from_euler(0.0, np.deg2rad(tilt), 0.0).matrix)
    world_points = grid @ rotation.T + np.array([shift, 0.0, offset])
    image_points = cam.calibration.project_to_image(world_points)

    result = SpatialResection(cam.calibration.intrinsics).pnp_with_lsa(
        world_points=world_points,
        image_points=image_points,
        algorithm=algorithm,
    )

    assert result.success
    ground_truth_translation = cam.calibration.extrinsics.point_3d
    ground_truth_rotation = cam.calibration.extrinsics.rotation
    assert np.allclose(result.camera_pose.point_3d.array, ground_truth_translation.array, atol=0.001)
    assert np.allclose(result.camera_pose.rotation.quaternion, ground_truth_rotation.quaternion, atol=0.001)


def test_spatial_resection_with_a_rational_distortion_model():
    """Resects a camera pose from a noise-free planar target seen through a strongly distorting rational model,
    with observations reaching the border of the image.
    """
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(width=2560, height=1920, focal_length=1450,
                                x=0.1, y=0.2, z=1.0,
                                distortion=[0.982, 1.568, 0.0, 0.0, 0.107, 1.328, 1.939, 0.578,
                                            0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert cam.calibration is not None

    world_points = np.array([[x, y, 0.0]
                             for x in np.linspace(-0.8, 0.8, 9)
                             for y in np.linspace(-0.6, 0.6, 7)])
    image_points = cam.calibration.project_to_image(world_points)

    result = SpatialResection(cam.calibration.intrinsics).pnp_with_lsa(world_points=world_points,
                                                                       image_points=image_points)

    assert result.success
    assert np.allclose(result.camera_pose.point_3d.array, cam.calibration.extrinsics.point_3d.array, atol=1e-6)
    assert np.allclose(result.camera_pose.rotation.quaternion,
                       cam.calibration.extrinsics.rotation.quaternion, atol=1e-6)


def test_spatial_resection_with_an_omnidirectional_camera():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(width=1280, height=960, focal_length=720,
                                x=0.3, y=0.1, z=1.5,
                                roll=np.pi + 0.2, pitch=0.1, yaw=0.4,
                                distortion=[-0.05, 0.01, -0.002, 0.001])
    assert cam.calibration is not None
    cam.calibration.intrinsics.model = CameraModel.OMNIDIRECTIONAL
    cam.calibration.intrinsics.omnidir_params = OmnidirParameters(xi=0.8)

    world_points = np.array([[x, y, 0.0]
                             for x in np.linspace(-0.8, 0.8, 9)
                             for y in np.linspace(-0.6, 0.6, 7)])
    image_points = cam.calibration.project_to_image(world_points)

    result = SpatialResection(cam.calibration.intrinsics).pnp_with_lsa(world_points=world_points,
                                                                       image_points=image_points)

    assert result.success
    assert np.allclose(result.camera_pose.point_3d.array, cam.calibration.extrinsics.point_3d.array, atol=1e-4)
    assert np.allclose(result.camera_pose.rotation.quaternion,
                       cam.calibration.extrinsics.rotation.quaternion, atol=1e-4)
