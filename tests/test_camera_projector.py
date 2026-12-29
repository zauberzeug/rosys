import threading
from types import SimpleNamespace

import numpy as np
import pytest

from rosys.testing import forward
from rosys.vision import CalibratableCamera, CameraProjector, camera_objects


def test_release_without_acquire_raises():
    projector = CameraProjector(SimpleNamespace(cameras={}))
    with pytest.raises(AssertionError):
        projector.release()


@pytest.mark.usefixtures('rosys_integration')
async def test_repeater_only_runs_while_acquired():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=3)
    provider = SimpleNamespace(cameras={'1': cam})
    projector = CameraProjector(provider, interval=0.1)

    await forward(0.5)
    assert not projector.projections, 'no consumer -> repeater is not running'

    projector.acquire()
    projector.acquire()
    await forward(0.5)
    assert '1' in projector.projections

    projector.release()
    cam2 = CalibratableCamera(id='2')
    cam2.set_perfect_calibration(z=3)
    provider.cameras['2'] = cam2
    await forward(0.5)
    assert '2' in projector.projections, 'one of two consumers released -> repeater keeps running'

    projector.release()
    cam3 = CalibratableCamera(id='3')
    cam3.set_perfect_calibration(z=3)
    provider.cameras['3'] = cam3
    await forward(0.5)
    assert '3' not in projector.projections, 'all consumers released -> repeater is stopped'

    projector.acquire()
    await forward(0.5)
    assert '3' in projector.projections, 're-acquiring restarts the repeater'


@pytest.mark.usefixtures('rosys_integration')
async def test_finalizer_in_worker_thread_does_not_stop_a_new_consumer():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(z=3)
    projector = CameraProjector(SimpleNamespace(cameras={'1': cam}), interval=0.1)
    consumer = camera_objects.__new__(camera_objects)  # NOTE: the finalizer needs no scene
    consumer.camera_projector = projector
    consumer._holds_projector = False  # pylint: disable=protected-access
    consumer._acquire_projector()  # pylint: disable=protected-access

    thread = threading.Thread(target=consumer.__del__)  # e.g. run by a collection in a worker thread
    thread.start()
    thread.join()  # NOTE: block the event loop like a page that is being built
    projector.acquire()
    await forward(0.5)
    assert '1' in projector.projections, 'the late release must not stop the repeater for the new consumer'


def test_projection():
    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(
        x=0.1, y=0.2, z=3, roll=np.deg2rad(180 + 10), pitch=np.deg2rad(20), width=1600, height=1200)
    coordinates = CameraProjector.project(cam, rows=3, columns=4)
    assert CameraProjector.allclose(coordinates, [
        [[-17.36746838820115, 13.46952851869435], [-3.5078721380854008, 6.316241144047431],
         [0.6428106822103088, 4.173968997098186], [2.6401056200399307, 3.143114677506913]],
        [[-11.05223001066152, 1.369641252187346], [-2.9432681705678023, 0.880611015464217],
         [0.38412285609758134, 0.6799447830255427], [2.1962247395294354, 0.5706616675668484]],
        [[-8.252270308627121, -3.9950330039533677], [-2.5856246784528123, -2.5625418011538383],
         [0.19612169506058386, -1.8593343891253478], [1.8490245289440204, -1.4414912905535386]],
    ])

    cam = CalibratableCamera(id='1')
    cam.set_perfect_calibration(roll=np.deg2rad(180+70), width=1600, height=1200)
    coordinates = CameraProjector.project(cam, rows=3, columns=4,)
    assert CameraProjector.allclose(coordinates, [
        [None, None, None, None],
        [[-4.103585153610006, 2.747477419454624], [-1.3678618050061633, 2.747477419454624],
         [1.367861456461518, 2.747477419454624], [4.103585153610006, 2.747477419454624]],
        [[-1.0543420148614624, 0.43545998724974166], [-0.3514473606752154, 0.43545998724974166],
         [0.35144727112297025, 0.43545998724974166], [1.0543420148614624, 0.43545998724974166]],
    ])


def test_allclose():
    assert CameraProjector.allclose([[[-1, 1], [1, 1]], [[-1, -1], [1, -1]]],
                                    [[[-1, 1], [1, 1]], [[-1, -1], [1, -1]]]) is True
    assert CameraProjector.allclose([[[-1, 1], [1, 1]], [[-1, -1], [1, -0]]],
                                    [[[-1, 1], [1, 1]], [[-1, -1], [1, -1]]]) is False
    assert CameraProjector.allclose([[[-1, 1], [1, 1]], [[-1, -1], None]],
                                    [[[-1, 1], [1, 1]], [[-1, -1], [1, -1]]]) is False
    assert CameraProjector.allclose([[[-1, 1], [1, 1]], [[-1, -1], None]],
                                    [[[-1, 1], [1, 1]], [[-1, -1], None]]) is True
