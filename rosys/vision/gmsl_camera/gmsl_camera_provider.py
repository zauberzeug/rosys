from __future__ import annotations

import logging
import shutil

from ..camera_provider import CameraProvider
from .gmsl_camera import GmslCamera

log = logging.getLogger('rosys.gmsl_camera_provider')


class GmslCameraProvider(CameraProvider[GmslCamera]):
    """Provides GMSL2/FPD-Link cameras, which cannot be discovered and are added explicitly via ``add_camera()``."""

    def restore_from_dict(self, data: dict[str, dict]) -> None:
        for camera_data in data.get('cameras', {}).values():
            self.add_camera(GmslCamera.from_dict(camera_data))

    def add_camera_if_missing(self, *, sensor_id: int = 0, id: str | None = None, **kwargs) -> GmslCamera:  # pylint: disable=redefined-builtin
        """Return the camera with this id, creating and adding it only if the provider does not hold one yet.

        A camera restored from persistence is kept with its saved settings, and ``sensor_id`` and ``kwargs`` are ignored then.
        """
        camera_id = id or f'gmsl-{sensor_id}'
        if camera_id in self.cameras:
            camera = self.cameras[camera_id]
            if camera.sensor_id != sensor_id:
                log.warning('camera %s: keeps its saved sensor_id %s, ignoring sensor_id %s',
                            camera_id, camera.sensor_id, sensor_id)
            return camera
        camera = GmslCamera(sensor_id=sensor_id, id=camera_id, **kwargs)
        self.add_camera(camera)
        return camera

    async def update_device_list(self) -> None:
        pass  # GMSL cameras cannot be discovered

    @staticmethod
    def is_operable() -> bool:
        return shutil.which('gst-launch-1.0') is not None
