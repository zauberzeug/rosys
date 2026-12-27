from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from PIL import Image as PILImage

import rosys
from rosys.analysis import TimelapseRecorder, timelapse_recorder
from rosys.vision import Image


@pytest.mark.usefixtures('rosys_integration')
async def test_video_keeps_title_frames_but_skips_isolated_frames_of_another_camera(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    async def run_inline(callback: Callable, *args: Any) -> Any:
        return callback(*args)

    async def skip_command(*_: Any, **__: Any) -> str:
        return ''

    monkeypatch.setattr(timelapse_recorder, 'STORAGE_PATH', tmp_path)
    monkeypatch.setattr(timelapse_recorder, 'VIDEO_PATH', tmp_path / 'videos')
    monkeypatch.setattr(rosys.run, 'cpu_bound', run_inline)
    monkeypatch.setattr(rosys.run, 'sh', skip_command)

    recorder = TimelapseRecorder()
    for i, camera_id in enumerate(['cam1'] * 15 + ['cam2'] + ['cam1'] * 15):
        await recorder.save(Image.from_array(np.zeros((6, 8, 3), dtype=np.uint8), camera_id=camera_id, time=2000.0 + i))
    await recorder.compress_video()

    source_file, = tmp_path.glob('*/source.txt')
    frames = [line.rstrip("'").rsplit('_', 1)[-1] for line in source_file.read_text().splitlines()]
    assert frames == ['INFO.jpg'] * 20 + ['CAM1.jpg'] * 30


def test_svg_overlay_covers_the_whole_portrait_image(tmp_path: Path) -> None:
    image = Image.from_array(np.zeros((80, 40, 3), dtype=np.uint8), camera_id='cam1', time=2000.0)
    overlay = '<rect x="0" y="60" width="40" height="20" fill="white" />'

    timelapse_recorder._save_image(image, tmp_path, (40, 80), [], overlay=overlay)

    saved_file, = tmp_path.glob('*.jpg')
    pixels = np.asarray(PILImage.open(saved_file).convert('L'))
    assert pixels[65:75, 5:35].min() > 200
