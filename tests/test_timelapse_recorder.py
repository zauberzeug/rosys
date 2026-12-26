from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rosys
from rosys.analysis import TimelapseRecorder, timelapse_recorder
from rosys.vision import Image


@pytest.fixture
def storage(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Record into a temporary directory and keep the list of frames instead of running ffmpeg."""
    async def run_inline(callback: Callable, *args: Any) -> Any:
        return callback(*args)

    async def skip_command(*_: Any, **__: Any) -> str:
        return ''

    monkeypatch.setattr(timelapse_recorder, 'STORAGE_PATH', tmp_path)
    monkeypatch.setattr(timelapse_recorder, 'VIDEO_PATH', tmp_path / 'videos')
    monkeypatch.setattr(rosys.run, 'cpu_bound', run_inline)
    monkeypatch.setattr(rosys.run, 'sh', skip_command)
    return tmp_path


async def compress(recorder: TimelapseRecorder, storage: Path, camera_ids: list[str]) -> list[str]:
    """Save one image per second and return the camera ID (or "INFO") of each frame in the video."""
    for i, camera_id in enumerate(camera_ids):
        await recorder.save(Image.from_array(np.zeros((6, 8, 3), dtype=np.uint8), camera_id=camera_id, time=2000.0 + i))
    await recorder.compress_video()
    source_file, = storage.glob('*/source.txt')
    return [line.rstrip("'").rsplit('_', 1)[-1].removesuffix('.jpg') for line in source_file.read_text().splitlines()]


@pytest.mark.usefixtures('rosys_integration')
async def test_video_starts_with_all_title_frames(storage: Path) -> None:
    frames = await compress(TimelapseRecorder(), storage, ['cam1'] * 30)
    assert frames == ['INFO'] * 20 + ['CAM1'] * 30


@pytest.mark.usefixtures('rosys_integration')
async def test_isolated_frames_of_another_camera_are_skipped(storage: Path) -> None:
    frames = await compress(TimelapseRecorder(), storage, ['cam1'] * 15 + ['cam2'] + ['cam1'] * 15)
    assert frames == ['INFO'] * 20 + ['CAM1'] * 30
