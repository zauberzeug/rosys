import abc
import asyncio
import warnings
from typing import Generic, TypeVar

from nicegui import Event, background_tasks

from .. import persistence, rosys
from .camera.camera import Camera
from .image import Image
from .image_route import create_image_route

T = TypeVar('T', bound=Camera)


class CameraProvider(Generic[T], persistence.Persistable, metaclass=abc.ABCMeta):
    """A camera provider holds a dictionary of cameras and manages additions and removals.

    The camera dictionary should not be modified directly but by using the camera provider's methods.
    This way respective events are emitted and consistency can be taken care of.

    The camera provider also creates an HTTP route to access camera images.
    """

    def __init__(self) -> None:
        super().__init__()

        self.CAMERA_ADDED = Event[T]()
        """a new camera has been added (argument: camera)"""

        self.CAMERA_REMOVED = Event[str]()
        """a camera has been removed (argument: camera id)"""

        self.NEW_IMAGE = Event[Image]()
        """a new image is available from any camera (argument: image)"""

        self._cameras: dict[str, T] = {}

    def backup_to_dict(self) -> dict:
        return {
            'cameras': {id: camera.to_dict() for id, camera in self._cameras.items()},
        }

    def restore_from_dict(self, data: dict[str, dict]) -> None:
        persistence.replace_dict(self._cameras, Camera, data.get('cameras', {}))
        for camera in self._cameras.values():
            camera.NEW_IMAGE.subscribe(self.NEW_IMAGE.emit)

    @property
    def cameras(self) -> dict[str, T]:
        return self._cameras

    @property
    def images(self) -> list[Image]:
        return sorted((i for c in self.cameras.values() for i in c.images), key=lambda i: i.time)

    def add_camera(self, camera: T, *, replace: bool = False) -> T:
        """Add a camera and return the camera the provider holds under its id.

        If the provider already holds a camera with this id, that camera is kept and the given one is kept from connecting,
        so a camera restored from persistence keeps its settings.
        With ``replace=True`` the held camera is disconnected and replaced instead.
        """
        known = self._cameras.get(camera.id)
        if known is camera:
            return camera
        if known is not None:
            if not replace:
                _keep_from_connecting(camera)
                create_image_route(known)
                return known
            _keep_from_connecting(known)
            known.NEW_IMAGE.unsubscribe(self.NEW_IMAGE.emit)
            create_image_route(camera)
        self._cameras[camera.id] = camera
        self.CAMERA_ADDED.emit(camera)
        camera.NEW_IMAGE.subscribe(self.NEW_IMAGE.emit)
        self.request_backup()
        return camera

    def remove_camera(self, camera_id: str) -> None:
        del self._cameras[camera_id]
        self.CAMERA_REMOVED.emit(camera_id)
        self.request_backup()

    def remove_all_cameras(self) -> None:
        for camera_id in list(self.cameras):
            self.remove_camera(camera_id)

    def prune_images(self, max_age_seconds: float | None = None):
        warnings.warn('Pruning images is not required anymore because images is now a deque',
                      DeprecationWarning, stacklevel=2)
        for camera in self.cameras.values():
            if max_age_seconds is None:
                camera.images.clear()
            else:
                while camera.images and camera.images[0].time < rosys.time() - max_age_seconds:
                    del camera.images[0]

    @property
    def first_connected_camera(self) -> T | None:
        return next((camera for camera in self.cameras.values() if camera.is_connected), None)

    @abc.abstractmethod
    async def update_device_list(self) -> None:
        """Add cameras for newly discovered devices and rebind known ones whose access has changed."""


def _keep_from_connecting(camera: Camera) -> None:
    """Withdraw the camera's pending connect at startup, or disconnect it once rosys is running."""
    if camera.connect in rosys.startup_handlers:
        rosys.startup_handlers.remove(camera.connect)
        return
    try:
        asyncio.get_running_loop()
    except RuntimeError:
        return  # NOTE: without an event loop nothing can have connected yet
    background_tasks.create(camera.disconnect(), name=f'disconnect camera {camera.id}')
