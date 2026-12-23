from datetime import timedelta

import pytest

from rosys.analysis import Day, KpiLogger, date_to_str, str_to_date
from rosys.analysis.kpi_page_ import _group_by_week, _label
from rosys.testing import forward


async def test_log_incident(kpi_logger: KpiLogger):
    kpi_logger.increment('problem #42')
    assert len(kpi_logger.days) == 1
    assert kpi_logger.days[0].incidents['problem #42'] == 1

    await forward(seconds=1)
    kpi_logger.increment('problem #42')
    assert kpi_logger.days[0].incidents['problem #42'] == 2


def test_increment_on_rising_edge(kpi_logger: KpiLogger):
    day = kpi_logger.today()
    kpi_logger.increment_on_rising_edge('test_id', False)
    assert 'test_id' not in day.incidents
    kpi_logger.increment_on_rising_edge('test_id', True)
    assert day.incidents['test_id'] == 1
    kpi_logger.increment_on_rising_edge('test_id', True)
    assert day.incidents['test_id'] == 1, 'repetitive tracking "True" should not be counted'
    kpi_logger.increment_on_rising_edge('test_id', False)
    assert day.incidents['test_id'] == 1
    kpi_logger.increment_on_rising_edge('test_id', True)
    assert day.incidents['test_id'] == 2, 'if tracking "False" before, the state should be counted as "new"'
    kpi_logger.increment_on_rising_edge('test_id2', True)
    assert day.incidents['test_id'] == 2, 'each id should be tracked individually'
    assert day.incidents['test_id2'] == 1, 'the second id should be tracked'


@pytest.mark.parametrize('days, expected_days, expected_months, expected_sums', [
    (28, 28, 0, []),
    (90, 90, 0, []),
    (120, 103, 1, [17]),
    (180, 103, 3, [16, 31, 30]),
])
def test_packing_old_days_into_month(
        kpi_logger: KpiLogger, days: int, expected_days: int, expected_months: int, expected_sums: list[int]):
    today = str_to_date('2022-03-13').date()
    kpi_logger.days = [
        Day(date=date_to_str(today - timedelta(days=d)), incidents=dict(problem=1, success=1))
        for d in range(days)
    ][::-1]
    kpi_logger.pack()
    assert len(kpi_logger.days) == expected_days
    assert len(kpi_logger.months) == expected_months
    for i, expected in enumerate(expected_sums):
        assert kpi_logger.months[i].incidents['problem'] == expected
        assert kpi_logger.months[i].incidents['success'] == expected


@pytest.mark.parametrize('last_sunday, expected_labels', [
    ('2026-06-28', ['#24', '#25', '#26']),
    ('2026-01-04', ['#51', '#52', '#1']),
    ('2027-01-03', ['#51', '#52', '#53']),
])
def test_grouping_days_by_week_over_new_year(last_sunday: str, expected_labels: list[str]):
    sunday = str_to_date(last_sunday).date()
    days = [Day(date=date_to_str(sunday - timedelta(days=d)), incidents=dict(problem=1)) for d in range(21)][::-1]
    weeks = _group_by_week(days)
    assert [_label(week) for week in weeks] == expected_labels
    assert [week.incidents['problem'] for week in weeks] == [7, 7, 7]
