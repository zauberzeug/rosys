from typing import Self

import numpy as np
from nicegui import ui
from nicegui.elements.scene.objects import Cylinder, Group, Object3D, Text, Texture

from .. import run
from ..helpers import call_on_loop
from .calibratable_camera_provider import CalibratableCameraProvider
from .camera import CalibratableCamera
from .camera_projector import CameraProjector
from .image_processing import validate_jpeg_quality


class CameraObjects(Group):
    """This module provides a UI element for displaying cameras in a 3D scene.

    It requires a camera provider as a source of cameras as well as a camera projector to show the current images projected on the ground plane.
    The camera projector can be shared between clients: every visible CameraObjects holds it via acquire()/release(),
    so it only computes projections while at least one consumer needs them.
    Hiding this element via ``visible(False)`` also pauses its update timer, so an invisible element causes no load.
    The `px_per_m` argument can be used to scale the camera frustums.
    With `debug=True` camera IDs are shown (default: `False`).
    The projected images are requested shrunk and at a reduced JPEG quality, because a 3D scene shows
    them small anyway; `image_quality` raises or lowers that quality (90 is what the routes serve by default).
    """

    def __init__(self,
                 camera_provider: CalibratableCameraProvider,
                 camera_projector: CameraProjector,
                 *,
                 px_per_m: float = 10000,
                 debug: bool = False,
                 interval: float = 1.0,
                 image_shrink_factor: int = 2,
                 image_quality: int = 60,
                 ) -> None:
        super().__init__()
        validate_jpeg_quality(image_quality)

        self.camera_provider = camera_provider
        self.camera_projector = camera_projector
        self.px_per_m = px_per_m
        self.debug = debug
        self.textures: dict[str, Texture] = {}
        self.image_shrink_factor = image_shrink_factor
        self.image_quality = image_quality

        self._holds_projector = False
        self._acquire_projector()
        self._timer = ui.timer(interval, self.update)

    def visible(self, value: bool = True) -> Self:
        if value:
            self._acquire_projector()
            self._timer.activate()
        else:
            self._release_projector()
            self._timer.deactivate()
        return super().visible(value)

    def __del__(self) -> None:
        try:
            if self._holds_projector:
                self._holds_projector = False
                # NOTE: hand over counting and stopping together so that a late stop cannot hit a new consumer
                call_on_loop(self.camera_projector.release)
        except Exception:
            pass  # NOTE: finalizers can run during interpreter teardown where anything may be gone already

    def _acquire_projector(self) -> None:
        if not self._holds_projector:
            self.camera_projector.acquire()
            self._holds_projector = True

    def _release_projector(self) -> None:
        if self._holds_projector:
            self.camera_projector.release()
            self._holds_projector = False

    @property
    def calibrated_cameras(self) -> dict[str, CalibratableCamera]:
        return {id: camera for id, camera in self.camera_provider.cameras.items() if camera.calibration}

    def find_objects(self, type_: str) -> dict[str, Object3D]:
        return {
            (obj.name or '').split('_', 1)[1]: obj
            for obj in self.scene.objects.values()
            if (obj.name or '').split('_', 1)[0] == type_
        }

    async def update(self) -> None:
        await self.update_cameras()
        await self.update_images()

    async def update_cameras(self) -> None:
        camera_groups = self.find_objects('camera')
        for uid, camera_group in camera_groups.items():
            if uid not in self.calibrated_cameras:
                camera_group.delete()
        for uid, camera in self.calibrated_cameras.items():
            assert camera.calibration is not None
            if uid not in camera_groups:
                with self:
                    with Group().with_name(f'camera_{uid}') as camera_groups[uid]:
                        with Group() as pyramid:
                            Cylinder(0, np.sqrt(0.5), 1, 4) \
                                .rotate(-np.pi / 2, 0, np.pi / 4) \
                                .move(z=0.5) \
                                .material('#0088ff')
                            if self.debug:
                                Text(uid)
                        pyramid.scale(
                            camera.calibration.intrinsics.size.width / self.px_per_m,
                            camera.calibration.intrinsics.size.height / self.px_per_m,
                            camera.calibration.intrinsics.matrix[0][0] / self.px_per_m,
                        )
            world_extrinsics = camera.calibration.extrinsics.resolve()
            camera_groups[uid].move(*world_extrinsics.translation)
            camera_groups[uid].rotate_R(world_extrinsics.rotation.R)

    async def update_images(self) -> None:
        newest_images = [camera.latest_captured_image
                         for camera in self.calibrated_cameras.values()
                         if camera.latest_captured_image is not None]

        current_uids = [image.camera_id for image in newest_images]
        for uid, texture in list(self.textures.items()):
            if uid not in current_uids:
                texture.delete()
                del self.textures[uid]

        z = 0.0
        for image in sorted(newest_images, key=lambda i: i.time):
            camera = self.calibrated_cameras.get(image.camera_id)
            if camera is None:
                continue
            projection = self.camera_projector.projections.get(camera.id)
            if projection is None:
                continue
            coordinates = [[point and [point[0], point[1], 0] for point in row] for row in projection.coordinates]

            url = f'{camera.get_image_url(image)}?shrink={self.image_shrink_factor}&compression={self.image_quality}'
            if image.camera_id not in self.textures:
                with self:
                    self.textures[image.camera_id] = Texture(url, coordinates).with_name(f'image_{image.id}')
            texture = self.textures[image.camera_id]

            z += 0.001
            texture.move(z=z)
            if texture.args[0] != url:
                texture.set_url(url)
            if not await run.cpu_bound(CameraProjector.allclose, texture.args[1], coordinates):
                texture.set_coordinates(coordinates)
