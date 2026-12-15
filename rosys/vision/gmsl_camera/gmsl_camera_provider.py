from __future__ import annotations

import shutil

from ..camera_provider import CameraProvider
from .gmsl_camera import GmslCamera


class GmslCameraProvider(CameraProvider[GmslCamera]):
    """Provides GMSL2/FPD-Link cameras, which cannot be discovered and are added explicitly via ``add_camera()``."""

    def restore_from_dict(self, data: dict[str, dict]) -> None:
        for camera_data in data.get('cameras', {}).values():
            self.add_camera(GmslCamera.from_dict(camera_data), replace=True)

    async def update_device_list(self) -> None:
        pass  # GMSL cameras cannot be discovered

    @staticmethod
    def is_operable() -> bool:
        return shutil.which('gst-launch-1.0') is not None
