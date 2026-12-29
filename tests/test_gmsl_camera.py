import asyncio
import logging
import os
import shutil
from unittest.mock import AsyncMock, patch

import pytest
from test_camera_reconnect import FakeGstreamerProcess, forward_until, gdp_packet, wait_in_real_time

import rosys
from rosys import rosys as rosys_core
from rosys.geometry import Rectangle
from rosys.testing import forward
from rosys.vision import GmslCamera, GmslCameraProvider, ImageRotation
from rosys.vision.gmsl_camera.gmsl_device import GmslDevice, build_argus_command
from rosys.vision.gstreamer import GDPPayloadType, parse_caps_dimensions, read_tail


def gstreamer_available():
    """Let `GmslCamera.connect()` proceed on a machine without the Argus GStreamer stack."""
    return patch('shutil.which', return_value='/usr/bin/gst-launch-1.0')


def test_build_command_auto_by_default() -> None:
    command = build_argus_command(5)
    assert 'nvarguscamerasrc sensor-id=5' in command
    assert 'exposuretimerange' not in command
    assert 'gainrange' not in command
    assert 'ispdigitalgainrange' not in command
    assert 'gdppay ! fdsink' in command
    assert 'format=RGB' in command


def test_build_command_pins_manual_exposure_in_nanoseconds() -> None:
    command = build_argus_command(0, auto_exposure=False, exposure=0.25)
    assert 'exposuretimerange="250000000 250000000"' in command


def test_build_command_pins_manual_gain_and_isp_digital_gain() -> None:
    command = build_argus_command(0, auto_gain=False, gain=4.0)
    assert 'gainrange="4.0 4.0"' in command
    assert 'ispdigitalgainrange="1 1"' in command, 'expected the ISP not to compensate the pinned analog gain'


def test_build_command_sets_resolution_and_framerate() -> None:
    command = build_argus_command(0, width=1920, height=1200, fps=4)
    assert 'width=1920,height=1200,framerate=4/1' in command


@pytest.mark.parametrize(('rotation', 'flip_method'), [
    (ImageRotation.RIGHT, 3),
    (ImageRotation.UPSIDE_DOWN, 2),
    (ImageRotation.LEFT, 1),
])
def test_build_command_rotates_in_the_hardware_converter(rotation: ImageRotation, flip_method: int) -> None:
    command = build_argus_command(0, rotation=rotation)
    assert f'nvvidconv flip-method={flip_method} ! video/x-raw,format=BGRx !' in command


def test_build_command_without_transform_leaves_the_converter_alone() -> None:
    command = build_argus_command(0)
    assert 'framerate=30/1 ! nvvidconv ! video/x-raw,format=BGRx !' in command


def test_build_command_drops_the_frames_a_slow_reader_misses_before_the_color_conversion() -> None:
    command = build_argus_command(0)
    assert ' ! queue max-size-buffers=1 leaky=downstream ! videoconvert ! ' in command
    assert command.count('queue') == 1, 'expected no second queue that would hold older frames'


def test_build_command_crops_on_aligned_coordinates_before_rotating() -> None:
    command = build_argus_command(0, rotation=ImageRotation.RIGHT,
                                  crop=Rectangle(x=101, y=51, width=1000, height=600))
    assert 'nvvidconv left=100 top=50 right=1104 bottom=654 ! video/x-raw(memory:NVMM),width=1004,height=604 ! ' \
        'nvvidconv flip-method=3 ! video/x-raw,format=BGRx !' in command


def test_build_command_keeps_the_aligned_crop_inside_the_frame() -> None:
    command = build_argus_command(0, width=1920, height=1200,
                                  crop=Rectangle(x=-10, y=1100, width=3000, height=500))
    assert 'nvvidconv left=0 top=1100 right=1920 bottom=1200 ! video/x-raw(memory:NVMM),width=1920,height=100 !' \
        in command


def test_build_command_ignores_a_crop_outside_the_frame() -> None:
    command = build_argus_command(0, width=1920, height=1200, crop=Rectangle(x=2000, y=0, width=100, height=100))
    assert 'left=' not in command


def test_build_command_widens_crops_the_converter_cannot_handle() -> None:
    command = build_argus_command(0, width=1920, height=1200, crop=Rectangle(x=1919, y=0, width=1, height=1200))
    assert 'nvvidconv left=1904 top=0 right=1920 bottom=1200 !' in command, 'expected at least 16 pixels'
    command = build_argus_command(0, width=1920, height=1200, rotation=ImageRotation.LEFT,
                                  crop=Rectangle(x=0, y=1100, width=1920, height=100))
    assert 'nvvidconv left=0 top=1080 right=1920 bottom=1200 !' in command, 'expected at most 16:1 when rotating'
    command = build_argus_command(0, width=1920, height=1200, rotation=ImageRotation.LEFT,
                                  crop=Rectangle(x=0, y=0, width=16, height=1200))
    assert 'nvvidconv left=0 top=0 right=76 bottom=1200 !' in command, 'expected at most 16:1 when rotating'


def _device_building_the_command(**kwargs) -> GmslDevice:
    with patch.object(GmslDevice, '_start_capture_task'):
        return GmslDevice(0, on_new_image_data=lambda array, timestamp: None, **kwargs)


def test_build_command_logs_a_crop_that_is_widened(caplog: pytest.LogCaptureFixture) -> None:
    device = _device_building_the_command(rotation=ImageRotation.LEFT, crop=Rectangle(x=0, y=0, width=16, height=1200))
    with caplog.at_level(logging.INFO):
        device.build_command()
    assert 'is widened to left=0 top=0 right=76 bottom=1200' in caplog.text


def test_build_command_logs_a_crop_once_per_crop(caplog: pytest.LogCaptureFixture) -> None:
    device = _device_building_the_command(rotation=ImageRotation.LEFT, crop=Rectangle(x=0, y=0, width=16, height=1200))
    with caplog.at_level(logging.INFO):
        device.build_command()
        device.build_command()  # a reconnect
    assert caplog.text.count('is widened') == 1
    device.crop = Rectangle(x=0, y=0, width=20, height=1200)
    with caplog.at_level(logging.INFO):
        device.build_command()
    assert caplog.text.count('is widened') == 2


def test_build_command_logs_a_crop_again_after_it_was_turned_off(caplog: pytest.LogCaptureFixture) -> None:
    crop = Rectangle(x=0, y=0, width=16, height=1200)
    device = _device_building_the_command(rotation=ImageRotation.LEFT, crop=crop)
    with caplog.at_level(logging.INFO):
        device.build_command()
        device.crop = None
        device.build_command()
        device.crop = crop
        device.build_command()
    assert caplog.text.count('is widened') == 2


@pytest.mark.parametrize('crop', [
    Rectangle(x=5000, y=5000, width=100, height=100),
    Rectangle(x=100, y=100, width=0, height=100),  # inside the frame, but without area
])
def test_build_command_logs_a_crop_that_is_empty_or_outside_the_frame_and_ignored(
        crop: Rectangle, caplog: pytest.LogCaptureFixture) -> None:
    device = _device_building_the_command(crop=crop)
    with caplog.at_level(logging.INFO):
        device.build_command()
    assert 'is empty or lies outside the 1920x1200 frame and is ignored' in caplog.text


@pytest.mark.parametrize('crop', [
    None,
    Rectangle(x=100, y=50, width=1000, height=600),
    Rectangle(x=100.7, y=50.2, width=999.9, height=600.4),  # whole pixels are no deviation
    Rectangle(x=100, y=-10, width=1000, height=610),  # starts above the frame, ends on row 600
    Rectangle(x=-10, y=1100, width=3000, height=500),  # the part inside the frame is what other cameras crop, too
])
def test_build_command_does_not_log_a_crop_it_applies_as_requested(crop: Rectangle | None,
                                                                   caplog: pytest.LogCaptureFixture) -> None:
    device = _device_building_the_command(crop=crop)
    with caplog.at_level(logging.INFO):
        device.build_command()
    assert 'crop' not in caplog.text


@pytest.mark.parametrize('parameter', ['sensor_id', 'exposure', 'gain', 'fps', 'width', 'height'])
def test_build_command_rejects_values_that_would_add_pipeline_elements(parameter: str) -> None:
    value = '1 1" ! fakesink  videotestsrc num-buffers=1 ! filesink location=/tmp/x  nvarguscamerasrc gainrange="1'
    arguments = {'sensor_id': 0} | {parameter: value}
    with pytest.raises(ValueError):
        build_argus_command(**arguments, auto_exposure=False, auto_gain=False)  # type: ignore[arg-type]


def test_build_command_warns_about_an_exposure_longer_than_the_frame_period(caplog: pytest.LogCaptureFixture) -> None:
    device = _device_building_the_command(auto_exposure=False, exposure=0.25, fps=4)
    device.build_command()
    assert 'exceeds the frame period' not in caplog.text
    device.fps = 30
    device.build_command()
    assert 'exceeds the frame period' in caplog.text


def test_parse_caps_dimensions() -> None:
    caps = 'video/x-raw, format=(string)RGB, width=(int)1920, height=(int)1200, framerate=(fraction)30/1'
    assert parse_caps_dimensions(caps) == (1920, 1200)


def test_parse_caps_dimensions_rejects_caps_without_a_size() -> None:
    with pytest.raises(ValueError):
        parse_caps_dimensions('video/x-raw, format=(string)RGB')


async def test_read_tail_keeps_the_last_bytes_until_eof() -> None:
    stream = asyncio.StreamReader()
    stream.feed_data(b'x' * 10_000 + b'ERROR: no camera')
    stream.feed_eof()
    assert await read_tail(stream, 20) == b'xxxxERROR: no camera'


def test_to_dict_round_trip() -> None:
    camera = GmslCamera(id='gmsl-5', sensor_id=5, connect_after_init=False,
                        auto_exposure=False, exposure=0.25, fps=4)
    data = camera.to_dict()
    assert data['sensor_id'] == 5
    assert data['exposure'] == 0.25
    restored = GmslCamera.from_dict(data)
    assert restored.sensor_id == 5
    assert restored.parameters['exposure'] == 0.25
    assert restored.parameters['fps'] == 4


def test_id_defaults_to_sensor_id() -> None:
    assert GmslCamera(sensor_id=3, connect_after_init=False).id == 'gmsl-3'
    assert GmslCamera(id='front', sensor_id=3, connect_after_init=False).id == 'front'


def test_provider_restores_its_cameras() -> None:
    provider = GmslCameraProvider()
    provider.add_camera(GmslCamera(sensor_id=2, auto_exposure=False, exposure=0.25, connect_after_init=False))
    restored = GmslCameraProvider()
    restored.restore_from_dict(provider.backup_to_dict())
    camera = restored.cameras['gmsl-2']
    assert camera.sensor_id == 2
    assert camera.parameters['auto_exposure'] is False
    assert camera.parameters['exposure'] == 0.25


def test_add_camera_if_missing_keeps_a_restored_camera_with_its_saved_settings() -> None:
    saved = GmslCamera(sensor_id=0, auto_exposure=False, exposure=0.25, connect_after_init=False)
    provider = GmslCameraProvider()
    provider.restore_from_dict({'cameras': {saved.id: saved.to_dict()}})
    restored = provider.cameras['gmsl-0']
    startup_handlers = list(rosys_core.startup_handlers)

    camera = provider.add_camera_if_missing(sensor_id=0, exposure=0.5)

    assert camera is restored
    assert camera.parameters['exposure'] == 0.25
    assert rosys_core.startup_handlers == startup_handlers


def test_add_camera_if_missing_warns_about_a_different_sensor_id(caplog: pytest.LogCaptureFixture) -> None:
    saved = GmslCamera(sensor_id=0, id='front', connect_after_init=False)
    provider = GmslCameraProvider()
    provider.restore_from_dict({'cameras': {saved.id: saved.to_dict()}})

    with caplog.at_level(logging.WARNING):
        camera = provider.add_camera_if_missing(sensor_id=1, id='front')

    assert camera.sensor_id == 0
    assert 'camera front: keeps its saved sensor_id 0, ignoring sensor_id 1' in caplog.text


def test_add_camera_if_missing_adds_a_new_camera() -> None:
    provider = GmslCameraProvider()

    camera = provider.add_camera_if_missing(sensor_id=1, id='front', exposure=0.5, connect_after_init=False)

    assert provider.cameras == {'front': camera}
    assert camera.sensor_id == 1
    assert camera.parameters['exposure'] == 0.5


def test_provider_not_operable_without_gstreamer() -> None:
    if shutil.which('gst-launch-1.0') is not None:
        pytest.skip('gst-launch-1.0 is installed; cannot test the non-operable case')
    assert GmslCameraProvider.is_operable() is False


async def test_gmsl_camera_capture(rosys_integration):
    """Hardware test: requires a Jetson with a connected GMSL camera and a working Argus stack.

    Set ``GMSL_TEST_SENSOR_ID`` to the Argus sensor_id of a connected camera (default 0).
    Without it the test is skipped if the camera delivers no frames; with it, that fails the test.
    """
    if not GmslCameraProvider.is_operable():
        pytest.skip('gst-launch-1.0 is not installed. This test requires a Jetson with the Argus GStreamer stack.')
    sensor_id_is_explicit = 'GMSL_TEST_SENSOR_ID' in os.environ
    sensor_id = int(os.environ.get('GMSL_TEST_SENSOR_ID', '0'))
    camera = GmslCamera(id='gmsl-test', sensor_id=sensor_id, connect_after_init=False)
    await camera.connect()
    await asyncio.sleep(3.0)
    try:
        if not camera.images and not sensor_id_is_explicit:
            pytest.skip(f'No frames from sensor_id {sensor_id}; requires a physical GMSL camera on a Jetson.')
        assert camera.images, f'expected frames from sensor_id {sensor_id}'
        assert camera.images[-1].size.width > 0
    finally:
        await camera.disconnect()


async def test_connect_without_gst_launch_leaves_no_device(rosys_integration, caplog: pytest.LogCaptureFixture):
    camera = GmslCamera(sensor_id=0, connect_after_init=False)
    with patch('shutil.which', return_value=None):
        await camera.connect()
    assert camera.device is None
    assert not camera.is_connected
    assert 'gst-launch-1.0 is not available' in caplog.text


async def _never_streaming(self: GmslDevice) -> None:
    """Stand-in for a pipeline that runs but delivers no frame."""
    await rosys.sleep(60.0)


async def test_parameters_set_before_the_first_frame_reach_the_device(rosys_integration):
    first_frame = asyncio.Event()

    async def session(self: GmslDevice) -> None:
        await first_frame.wait()
        await self._enter_streaming()  # pylint: disable=protected-access
        await rosys.sleep(60.0)

    camera = GmslCamera(sensor_id=0, connect_after_init=False)
    with gstreamer_available(), patch.object(GmslDevice, '_run_session', session):
        await camera.connect()
        try:
            assert camera.device is not None
            assert not camera.is_connected, 'expected no connection before the first frame'
            await camera.set_parameters({'exposure': 0.25})
            first_frame.set()
            await forward(until=lambda: camera.is_connected)
            assert camera.device.exposure == 0.25, 'expected the parameter to reach the device once it streams'
        finally:
            await camera.disconnect()


async def test_a_none_parameter_while_disconnected_keeps_the_cached_value(rosys_integration):
    camera = GmslCamera(sensor_id=0, connect_after_init=False, auto_exposure=False, exposure=0.25)
    await camera.set_parameters({'exposure': None, 'fps': 7})
    assert camera.parameters['exposure'] == 0.25, 'expected None to mean unchanged'
    assert camera.to_dict()['exposure'] == 0.25
    assert camera.parameters['fps'] == 7
    with gstreamer_available(), patch.object(GmslDevice, '_run_session', _never_streaming):
        await camera.connect()
        try:
            assert camera.device is not None
            assert camera.device.exposure == 0.25
            camera.device.build_command()  # a None would make the pipeline fail in every session
        finally:
            await camera.disconnect()


async def test_parameters_set_while_the_pipeline_does_not_stream_restart_it(rosys_integration):
    camera = GmslCamera(sensor_id=0, connect_after_init=False, fps=200)
    with gstreamer_available(), \
            patch.object(GmslDevice, '_run_session', _never_streaming), \
            patch.object(GmslDevice, 'restart_gstreamer', new_callable=AsyncMock) as restart:
        await camera.connect()
        try:
            assert camera.device is not None
            assert not camera.is_connected
            await camera.set_parameters({'fps': 30})
            await forward(1.0)
            assert camera.device.fps == 30, 'expected a value that keeps the pipeline from streaming to be correctable'
            assert camera.parameters['fps'] == 30
            restart.assert_called_once()
        finally:
            await camera.disconnect()


async def test_parameters_changed_during_a_restart_do_not_cause_another_restart(rosys_integration):
    sessions: list[tuple[int, float]] = []

    async def slowly_ending_session(self: GmslDevice) -> None:
        sessions.append((self.fps, self.gain))
        try:
            await asyncio.sleep(60.0)
        except asyncio.CancelledError:
            await asyncio.sleep(0.3)  # the pipeline takes a moment to stop
            raise

    camera = GmslCamera(sensor_id=0, connect_after_init=False)
    with gstreamer_available(), patch.object(GmslDevice, '_run_session', slowly_ending_session):
        await camera.connect()
        try:
            await asyncio.sleep(0.05)
            assert sessions == [(30, 1.0)]
            await camera.set_parameters({'fps': 7})
            await asyncio.sleep(0.1)  # the restart waits for the old session to end
            await camera.set_parameters({'gain': 2.0})
            await asyncio.sleep(0.6)
            assert sessions == [(30, 1.0), (7, 2.0)], 'expected the restart to pick up both changes'
        finally:
            await camera.disconnect()


async def _connected_session(self: GmslDevice) -> None:
    """Stand-in for a pipeline that delivers frames right away but spawns nothing."""
    await self._enter_streaming()  # pylint: disable=protected-access
    await rosys.sleep(60.0)


async def test_reapplying_parameters_on_connect_does_not_restart_the_pipeline(rosys_integration):
    camera = GmslCamera(sensor_id=0, connect_after_init=False)
    with gstreamer_available(), \
            patch.object(GmslDevice, '_run_session', _connected_session), \
            patch.object(GmslDevice, 'restart_gstreamer', new_callable=AsyncMock) as restart:
        await camera.connect()
        try:
            await forward(until=lambda: camera.is_connected)
            await forward(1.0)  # give a debounced restart the chance to run
            restart.assert_not_called()

            await camera.set_parameters({'fps': 7})
            await forward(1.0)
            restart.assert_called_once()
        finally:
            await camera.disconnect()


async def test_rotation_and_crop_reach_the_device_and_restart_the_pipeline(rosys_integration):
    camera = GmslCamera(sensor_id=0, connect_after_init=False, rotation=ImageRotation.RIGHT,
                        crop=Rectangle(x=10, y=20, width=300, height=200))
    with gstreamer_available(), \
            patch.object(GmslDevice, '_run_session', _connected_session), \
            patch.object(GmslDevice, 'restart_gstreamer', new_callable=AsyncMock) as restart:
        await camera.connect()
        try:
            assert camera.device is not None
            assert camera.device.crop == Rectangle(x=10, y=20, width=300, height=200), \
                'expected the crop set before connecting'
            await forward(until=lambda: camera.is_connected)
            assert camera.device.rotation == ImageRotation.RIGHT, 'expected the rotation set before connecting'

            camera.rotate_clockwise()
            await forward(1.0)
            assert camera.device.rotation == ImageRotation.UPSIDE_DOWN
            assert restart.call_count == 1

            camera.crop = Rectangle(x=0, y=0, width=640, height=480)
            await forward(1.0)
            assert camera.device.crop == Rectangle(x=0, y=0, width=640, height=480)
            assert restart.call_count == 2

            camera.crop = Rectangle(x=0, y=0, width=640, height=480)
            await forward(1.0)
            assert restart.call_count == 2, 'expected an unchanged crop not to restart the pipeline'
        finally:
            await camera.disconnect()


async def test_several_changes_at_once_restart_the_pipeline_only_once(rosys_integration):
    camera = GmslCamera(sensor_id=0, connect_after_init=False)
    with gstreamer_available(), \
            patch.object(GmslDevice, '_run_session', _connected_session), \
            patch.object(GmslDevice, 'restart_gstreamer', new_callable=AsyncMock) as restart:
        await camera.connect()
        try:
            await forward(until=lambda: camera.is_connected)

            await camera.set_parameters({'exposure': 0.1, 'gain': 2.0, 'fps': 7})
            await forward(1.0)
            restart.assert_called_once()

            camera.rotate_clockwise()
            camera.crop = Rectangle(x=0, y=0, width=640, height=480)
            await forward(1.0)
            assert restart.call_count == 2
        finally:
            await camera.disconnect()


class SlowlyExitingProcess:
    """Stand-in for a gstreamer process that outlives its SIGTERM for a moment."""

    def __init__(self) -> None:
        self.stdout = asyncio.StreamReader()
        self.stderr = asyncio.StreamReader()
        self.returncode: int | None = None
        self._exited = asyncio.Event()

    def terminate(self) -> None:
        if self.returncode is not None:
            raise ProcessLookupError
        asyncio.get_running_loop().call_later(0.1, self._exit)

    def _exit(self) -> None:
        self.returncode = -15
        self.stdout.feed_eof()
        self.stderr.feed_eof()
        self._exited.set()

    async def wait(self) -> int | None:
        await self._exited.wait()
        return self.returncode


async def test_shutdown_returns_only_after_the_pipeline_process_exited(rosys_integration):
    process = SlowlyExitingProcess()
    with patch('asyncio.create_subprocess_exec', AsyncMock(return_value=process)) as spawn:
        device = GmslDevice(0, on_new_image_data=lambda image, timestamp: None)
        try:
            await asyncio.sleep(0.05)
            spawn.assert_called_once()
        finally:
            await device.shutdown()
        assert process.returncode is not None, 'expected the sensor to be free for the next pipeline'


async def test_device_is_connected_once_the_first_frame_arrives(rosys_integration, caplog: pytest.LogCaptureFixture):
    process = FakeGstreamerProcess()
    frames: list = []
    connect_calls = 0

    def count_connect() -> None:
        nonlocal connect_calls
        connect_calls += 1

    with patch('asyncio.create_subprocess_exec', AsyncMock(return_value=process)):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: frames.append(array),
                            on_connect=count_connect)
        try:
            await asyncio.sleep(0.05)
            assert device.is_active
            assert not device.is_connected, 'expected no connection while gstreamer has not delivered a frame'
            assert connect_calls == 0, 'expected on_connect to wait for the first frame'

            process.stdout.feed_data(gdp_packet(GDPPayloadType.CAPS, b'video/x-raw, width=(int)2, height=(int)2'))
            process.stdout.feed_data(gdp_packet(GDPPayloadType.BUFFER, bytes(2 * 2 * 3 + 2)))
            await wait_in_real_time(lambda: 'unexpected buffer size' in caplog.text,
                                    message='expected the mis-sized buffer to be reported')
            assert not frames, 'expected a mis-sized buffer to be skipped'
            assert not device.is_connected

            process.stdout.feed_data(gdp_packet(GDPPayloadType.BUFFER, bytes(2 * 2 * 3)))
            await wait_in_real_time(lambda: len(frames) == 1, message='expected the frame to reach the callback')
            assert frames[0].shape == (2, 2, 3)
            assert device.is_connected
            assert connect_calls == 1
        finally:
            await device.shutdown()
        assert not device.is_connected


async def test_device_starts_a_new_session_when_the_pipeline_exits(rosys_integration,
                                                                   caplog: pytest.LogCaptureFixture):
    crashed = FakeGstreamerProcess()
    crashed.returncode = 1
    crashed.stderr.feed_data(b'no camera on this port')
    crashed.stdout.feed_eof()
    crashed.stderr.feed_eof()
    spawn = AsyncMock(side_effect=[crashed, FakeGstreamerProcess()])
    with patch('asyncio.create_subprocess_exec', spawn):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: None, reconnect_interval=0.2)
        try:
            await forward_until(lambda: spawn.call_count == 2, message='expected a new session after the exit')
        finally:
            await device.shutdown()
    assert [record for record in caplog.records
            if 'exited with code 1' in record.getMessage() and 'no camera on this port' in record.getMessage()]


async def test_device_reports_a_missing_gst_launch_without_a_traceback(rosys_integration,
                                                                       caplog: pytest.LogCaptureFixture):
    spawn = AsyncMock(side_effect=FileNotFoundError('gst-launch-1.0'))
    with caplog.at_level(logging.INFO), patch('asyncio.create_subprocess_exec', spawn):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: None, reconnect_interval=0.2)
        try:
            await forward_until(lambda: spawn.call_count >= 2, message='expected the device to keep trying')
        finally:
            await device.shutdown()
    assert [record for record in caplog.records if 'could not start gstreamer pipeline' in record.getMessage()]
    assert not [record for record in caplog.records if record.exc_info], 'expected no traceback'


async def test_device_keeps_a_noisy_pipeline_from_blocking_on_stderr(rosys_integration,
                                                                     caplog: pytest.LogCaptureFixture):
    """The pipe buffer holds 64 KiB, so a pipeline that logs more than that hangs unless its stderr is drained."""
    real_spawn = asyncio.create_subprocess_exec

    async def noisy_pipeline(*_args, **kwargs):
        return await real_spawn('sh', '-c', 'yes noise | head -c 300000 >&2; echo boom >&2; exit 1', **kwargs)

    with patch('asyncio.create_subprocess_exec', noisy_pipeline):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: None)
        try:
            await wait_in_real_time(lambda: 'boom' in caplog.text, step=0.05,
                                    message='expected the session to end with the end of the stderr in its warning')
        finally:
            await device.shutdown()


async def test_device_reads_a_whole_frame_without_pausing_the_pipe(rosys_integration):
    """With the default 64 KiB limit, the reader pauses and resumes the pipe about a hundred times per frame."""
    spawn = AsyncMock(return_value=FakeGstreamerProcess())
    with patch('asyncio.create_subprocess_exec', spawn):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: None, width=1920, height=1200)
        try:
            await wait_in_real_time(lambda: spawn.call_count == 1, message='expected a session to start')
        finally:
            await device.shutdown()
    assert spawn.call_args.kwargs['limit'] >= 1920 * 1200 * 3


async def test_device_awaits_an_async_frame_callback(rosys_integration):
    process = FakeGstreamerProcess()
    frames: list = []

    async def record(array, timestamp) -> None:
        await asyncio.sleep(0)
        frames.append(array)

    with patch('asyncio.create_subprocess_exec', AsyncMock(return_value=process)):
        device = GmslDevice(0, on_new_image_data=record)
        try:
            process.stdout.feed_data(gdp_packet(GDPPayloadType.CAPS, b'video/x-raw, width=(int)2, height=(int)2'))
            process.stdout.feed_data(gdp_packet(GDPPayloadType.BUFFER, bytes(2 * 2 * 3)))
            await wait_in_real_time(lambda: device.is_connected, message='expected the first frame to connect')
            assert len(frames) == 1, 'expected the device to await the callback before it reports a connection'
        finally:
            await device.shutdown()


async def test_device_terminates_the_pipeline_when_the_frame_callback_raises(rosys_integration):
    """Argus serves a sensor to one session only, so the next session needs the old pipeline gone."""
    failing = FakeGstreamerProcess()
    failing.stdout.feed_data(gdp_packet(GDPPayloadType.CAPS, b'video/x-raw, width=(int)2, height=(int)2'))
    failing.stdout.feed_data(gdp_packet(GDPPayloadType.BUFFER, bytes(2 * 2 * 3)))
    spawn = AsyncMock(side_effect=[failing, FakeGstreamerProcess()])

    def fail(array, timestamp) -> None:
        raise RuntimeError('callback failed')

    with patch('asyncio.create_subprocess_exec', spawn):
        device = GmslDevice(0, on_new_image_data=fail, reconnect_interval=0.2)
        try:
            await forward_until(lambda: spawn.call_count == 2, message='expected a new session after the failure')
            assert failing.returncode is not None, 'expected the failed session to release the sensor'
        finally:
            await device.shutdown()


async def test_a_pending_restart_does_not_revive_a_device_that_is_shut_down(rosys_integration):
    spawn = AsyncMock(return_value=FakeGstreamerProcess())
    with patch('asyncio.create_subprocess_exec', spawn):
        device = GmslDevice(0, on_new_image_data=lambda array, timestamp: None)
        await wait_in_real_time(lambda: spawn.call_count == 1, message='expected a session to start')
        device.fps = 7
        device.request_restart()
        await device.shutdown()
        await forward(1.0)
        await asyncio.sleep(0.1)
    assert not device.is_active
    assert spawn.call_count == 1, 'expected no new session after the shutdown'
