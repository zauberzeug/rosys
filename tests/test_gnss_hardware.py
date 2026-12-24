import logging
import os
import pty
import time
from collections.abc import AsyncGenerator
from types import SimpleNamespace

import pytest
import serial

from rosys.hardware import GnssHardware
from rosys.hardware.gnss import GnssMeasurement
from rosys.hardware.gnss.nmea import timestamp_from_nmea
from rosys.testing import forward


def gga(timestamp: str) -> str:
    return f'$GPGGA,{timestamp},4807.03800,N,01131.00000,E,4,12,0.9,545.4,M,46.9,M,,*47\r\n'


def gst(timestamp: str) -> str:
    return f'$GPGST,{timestamp},0.01,0.02,0.01,45.0,0.011,0.012,0.02*6A\r\n'


def hrp(timestamp: str) -> str:
    return f'$PSSN,HRP,{timestamp},110926,90.0,0.0,0.0,0.1,0.1,0.1,12,4,*52\r\n'


def sentences(timestamp: str) -> str:
    return gga(timestamp) + gst(timestamp) + hrp(timestamp)


SENTENCES = sentences('120000.00')
SENTENCES_WITHOUT_TIME = ('$GPGGA,,,,,,0,00,,,M,,M,,*66\r\n'
                          '$PSSN,HRP,,,,,,,,,00,0,,*48\r\n'
                          '$GPGST,,,,,,,,*57\r\n')


@pytest.fixture
async def receiver(rosys_integration: None) -> AsyncGenerator[tuple[GnssHardware, int], None]:
    controller, device = pty.openpty()
    gnss = GnssHardware(antenna_pose=None, max_measurement_age=float('inf'))
    gnss.serial_connection = serial.Serial(os.ttyname(device))
    yield gnss, controller
    gnss.serial_connection.close()
    os.close(controller)
    os.close(device)


def send(gnss: GnssHardware, controller: int, text: str) -> None:
    """Write to the receiver and block until the bytes have arrived at the serial connection.

    Linux delivers pty data asynchronously, so it may take longer than ``forward()``, which only advances simulated time.
    """
    assert gnss.serial_connection is not None
    os.write(controller, text.encode())
    deadline = time.monotonic() + 2.0
    while gnss.serial_connection.in_waiting < len(text):
        assert time.monotonic() < deadline, 'data did not arrive at the serial connection'
        time.sleep(0.001)


async def test_measurement_from_a_complete_sentence_set(receiver: tuple[GnssHardware, int]) -> None:
    gnss, controller = receiver
    send(gnss, controller, SENTENCES)
    await forward(seconds=0.1)
    assert gnss.last_measurement is not None
    assert gnss.last_measurement.pose.degree_tuple[0] == pytest.approx(48.1173)
    assert gnss.last_measurement.gps_quality == 4


async def test_measurement_from_sentences_split_across_reads(receiver: tuple[GnssHardware, int]) -> None:
    gnss, controller = receiver
    split = SENTENCES.index('$GPGST') + 20
    send(gnss, controller, SENTENCES[:split])
    await forward(seconds=0.1)
    send(gnss, controller, SENTENCES[split:])
    await forward(seconds=0.1)
    assert gnss.last_measurement is not None


async def test_measurement_after_a_receiver_without_time(receiver: tuple[GnssHardware, int]) -> None:
    gnss, controller = receiver
    for _ in range(100):
        send(gnss, controller, SENTENCES_WITHOUT_TIME)
        await forward(seconds=0.1)
    assert gnss.last_measurement is None
    send(gnss, controller, SENTENCES)
    await forward(seconds=0.1)
    assert gnss.last_measurement is not None


@pytest.mark.parametrize(('reads', 'expected_gnss_times'), [
    pytest.param([sentences('120000.00') + sentences('120001.00')], ['120001.00'],
                 id='newest set in a read wins'),
    pytest.param([gga('120001.00') + hrp('120001.00') + gst('120000.00')], [],
                 id='mismatched timestamps do not emit'),
    pytest.param([sentences('120000.00'), gga('120000.00'), gst('120000.00')], ['120000.00'],
                 id='repeated sentence does not re-emit'),
    pytest.param([sentences('120000.00'), sentences('120001.00')], ['120000.00', '120001.00'],
                 id='consecutive sets emit once each'),
])
async def test_which_sentence_sets_are_emitted(receiver: tuple[GnssHardware, int],
                                               reads: list[str], expected_gnss_times: list[str]) -> None:
    gnss, controller = receiver
    measurements: list[GnssMeasurement] = []
    gnss.NEW_MEASUREMENT.subscribe(measurements.append)
    for read in reads:
        send(gnss, controller, read)
        await forward(seconds=0.1)
    assert [m.gnss_time for m in measurements] == [timestamp_from_nmea(t) for t in expected_gnss_times]


async def test_reconnect_after_losing_the_device(receiver: tuple[GnssHardware, int],
                                                 monkeypatch: pytest.MonkeyPatch) -> None:
    gnss, controller = receiver
    assert gnss.serial_connection is not None
    lost_connection = gnss.serial_connection
    port = SimpleNamespace(device=lost_connection.port, description='Septentrio USB')
    monkeypatch.setattr('rosys.hardware.gnss.gnss_hardware.list_ports.comports', lambda: [port])
    monkeypatch.setattr(gnss, '_connect_to_device', serial.Serial)

    def read_all() -> bytes:
        raise OSError(5, 'Input/output error')
    monkeypatch.setattr(lost_connection, 'read_all', read_all)
    await forward(seconds=0.3)
    assert not lost_connection.is_open
    assert gnss.is_connected
    send(gnss, controller, SENTENCES)
    await forward(seconds=0.1)
    assert gnss.last_measurement is not None


async def test_reconnect_when_the_link_goes_silent_without_an_error(receiver: tuple[GnssHardware, int]) -> None:
    gnss, controller = receiver
    os.write(controller, SENTENCES.encode())
    await forward(seconds=0.1)
    assert gnss.last_measurement is not None
    lost_connection = gnss.serial_connection
    assert lost_connection is not None
    # the receiver keeps the port open but stops transmitting (firmware hang, antenna or RTK
    # base link outage): read_all() keeps returning no bytes, raising nothing, forever
    await forward(seconds=gnss._link_timeout + 0.1)  # noqa: SLF001
    assert not lost_connection.is_open


@pytest.mark.usefixtures('rosys_integration')
async def test_connect_without_device(monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture) -> None:
    ports: list[SimpleNamespace] = []
    monkeypatch.setattr('rosys.hardware.gnss.gnss_hardware.list_ports.comports', lambda: ports)
    gnss = GnssHardware(antenna_pose=None, reconnect_interval=0.1, max_measurement_age=float('inf'))
    monkeypatch.setattr(gnss, '_connect_to_device', serial.Serial)
    controller, device = pty.openpty()
    try:
        await forward(seconds=0.05)
        assert not gnss.is_connected
        assert [r.getMessage() for r in caplog.records if r.levelno == logging.ERROR] == ['No GNSS device found']

        ports.append(SimpleNamespace(device=os.ttyname(device), description='Septentrio USB'))
        await forward(seconds=0.3)
        assert gnss.is_connected
        send(gnss, controller, SENTENCES)
        await forward(seconds=0.1)
        assert gnss.last_measurement is not None
    finally:
        if gnss.serial_connection is not None:
            gnss.serial_connection.close()
        os.close(controller)
        os.close(device)
