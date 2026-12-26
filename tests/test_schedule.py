import time
from collections.abc import Iterator
from datetime import datetime

import pytest

import rosys
from rosys.automation import Schedule
from rosys.testing import forward

MUENSTER = (51.98, 7.43)


@pytest.fixture(autouse=True)
def german_time(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    monkeypatch.setenv('TZ', 'Europe/Berlin')
    time.tzset()
    yield
    monkeypatch.undo()
    time.tzset()


@pytest.mark.usefixtures('rosys_integration')
async def test_daylight_follows_the_date() -> None:
    schedule = Schedule(location=MUENSTER)

    rosys.set_time(datetime(2026, 1, 1, 12).timestamp())
    assert [hour for hour in range(24) if not schedule.is_dark(hour, 0)] == list(range(9, 17))

    rosys.set_time(datetime(2026, 6, 21, 12).timestamp())
    assert [hour for hour in range(24) if not schedule.is_dark(hour, 0)] == list(range(6, 22))


@pytest.mark.usefixtures('rosys_integration')
async def test_running_schedule_activates_at_the_current_sunrise() -> None:
    states: list[str] = []
    rosys.set_time(datetime(2026, 1, 1, 12).timestamp())
    schedule = Schedule(location=MUENSTER,
                        on_activate=lambda: states.append('active'),
                        on_deactivate=lambda: states.append('inactive'))
    schedule.is_enabled = True
    await forward(seconds=2)
    assert states == ['active']

    rosys.set_time(datetime(2026, 6, 21, 3).timestamp())
    await forward(seconds=2)
    assert states == ['active', 'inactive']

    rosys.set_time(datetime(2026, 6, 21, 6).timestamp())
    await forward(seconds=2)
    assert states == ['active', 'inactive', 'active']
