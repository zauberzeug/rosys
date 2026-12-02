import re
from typing import ClassVar

import serial
from nicegui import ui
from serial.tools import list_ports

from ... import rosys
from ...geometry import GeoPose, Pose
from .gnss import Gnss, GnssMeasurement
from .nmea import Gga, GpsQuality, Gst, Pssn


class GnssHardware(Gnss):
    """This hardware module connects to a Septentrio SimpleRTK3b (Mosaic-H) GNSS receiver."""
    NMEA_TYPES: ClassVar[set[str]] = {'GPGGA', 'GPGST', 'PSSN,HRP'}
    NMEA_PATTERN = re.compile(r'\$(?P<type>[A-Z,]+),(?P<timestamp>\d{6}(?:\.\d+)?)[^*]*\*[0-9A-Fa-f]{2}')

    def __init__(self, *, antenna_pose: Pose | None, reconnect_interval: float = 3.0, max_measurement_age: float = 0.05,
                          link_timeout: float = 2.0) -> None:
        """
        :param antenna_pose: the pose of the main antenna in the robot's coordinate frame (yaw: direction to the auxiliary antenna)
        :param reconnect_interval: the interval to wait before reconnecting to the device
        :param max_measurement_age: the maximum age of measurements to be accepted in seconds
        :param link_timeout: force a reconnect if an open connection delivers no bytes at all for this long
        """
        super().__init__()
        self.antenna_pose = antenna_pose or Pose(x=0.0, y=0.0, yaw=0.0)
        self._reconnect_interval = reconnect_interval
        self._max_measurement_age = max_measurement_age
        self._link_timeout = link_timeout
        self.serial_connection: serial.Serial | None = None
        self._last_data_time: float | None = None
        rosys.on_startup(self._run)

    @property
    def is_connected(self) -> bool:
        if self.serial_connection is None:
            self.log.debug('Device not connected')
            return False
        if not self.serial_connection.isOpen():
            self.log.debug('Device not open')
            return False
        return True

    async def _run(self) -> None:
        buffer = ''
        latest_messages: dict[str, tuple[str, str]] = {}  # type -> (timestamp, sentence)
        while True:
            await rosys.sleep(0.01)
            if not self.is_connected and not await self._connect():
                continue
            assert self.serial_connection is not None
            try:
                result = self.serial_connection.read_all().decode('utf-8', errors='replace')
            except OSError as e:
                self.log.error('Lost connection to GNSS device: %s', e)
                self.serial_connection.close()
                continue
            if not result:
                if self._last_data_time is not None and rosys.time() - self._last_data_time > self._link_timeout:
                    self.log.error('No data from GNSS device for %.1fs, reconnecting',
                                   rosys.time() - self._last_data_time)
                    self.serial_connection.close()
                continue
            self._last_data_time = rosys.time()
            *lines, buffer = (buffer + result).split('\n')
            sentences: dict[str, str] | None = None
            for line in lines:
                match = self.NMEA_PATTERN.search(line)
                if match is None:
                    continue
                type_, nmea_timestamp = match['type'], match['timestamp']
                if type_ not in self.NMEA_TYPES:
                    self.log.debug('Skipping unknown type: %s', type_)
                    continue
                sentence = match.group(0)
                self.log.debug('%s, %s: %s', type_, nmea_timestamp, sentence)
                latest_messages[type_] = (nmea_timestamp, sentence[:sentence.find('*')])
                timestamps = {timestamp for timestamp, _ in latest_messages.values()}
                if self.NMEA_TYPES <= latest_messages.keys() and len(timestamps) == 1:
                    sentences = {msg_type: text for msg_type, (_, text) in latest_messages.items()}
                    latest_messages.clear()
            if sentences is None:
                continue
            try:
                measurement = self._parse_measurement(sentences['GPGGA'], sentences['GPGST'], sentences['PSSN,HRP'])
            except ValueError as e:
                self.log.debug('Failed to parse measurement: %s', e)
                continue
            measurement_age = measurement.age
            if abs(measurement_age) > self._max_measurement_age:
                self.log.warning('measurement age = %.3f (exceeds threshold of %s)',
                                 measurement_age, self._max_measurement_age)
                continue
            self.log.debug('dt: %.3f - %s', measurement_age, measurement)
            self.last_measurement = measurement
            self.NEW_MEASUREMENT.emit(measurement)

    async def _connect(self) -> bool:
        try:
            serial_device_path = self._find_device()
            self.serial_connection = self._connect_to_device(serial_device_path)
        except RuntimeError as e:
            self.log.error('%s', e)
            await rosys.sleep(self._reconnect_interval)
            return False
        self.log.info('Connected to GNSS device: %s', serial_device_path)
        # NOTE: Allow time for the device to stabilize after connection
        await rosys.sleep(0.1)
        assert self.serial_connection is not None
        self.serial_connection.reset_input_buffer()
        self._last_data_time = rosys.time()
        return True

    def _parse_measurement(self, gga_msg: str, gst_msg: str, pssn_msg: str) -> GnssMeasurement:
        gga = Gga.from_sentence(gga_msg)
        gst = Gst.from_sentence(gst_msg)
        pssn = Pssn.from_sentence(pssn_msg)
        last_heading = pssn.heading + self.antenna_pose.yaw_deg
        antenna_pose = GeoPose.from_degrees(gga.latitude, gga.longitude, last_heading)
        robot_pose = antenna_pose.relative_shift_by(x=-self.antenna_pose.x, y=-self.antenna_pose.y)
        return GnssMeasurement(time=rosys.time(),
                               gnss_time=gga.timestamp,
                               pose=robot_pose,
                               latitude_std_dev=gst.latitude_std_dev,
                               longitude_std_dev=gst.longitude_std_dev,
                               heading_std_dev=pssn.heading_std_dev,
                               gps_quality=GpsQuality(gga.gps_quality),
                               num_satellites=gga.num_satellites,
                               hdop=gga.hdop,
                               altitude=gga.altitude)

    def _find_device(self) -> str:
        for port in list_ports.comports():
            self.log.debug('Found port: %s - %s', port.device, port.description)
            if 'Septentrio' in port.description:
                self.log.debug('Found GNSS device: %s', port.device)
                return port.device
        raise RuntimeError('No GNSS device found')

    def _connect_to_device(self, port: str, *, baudrate: int = 921600, timeout: float = 0.2) -> serial.Serial:
        self.log.debug('Connecting to GNSS device "%s"...', port)
        try:
            return serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
        except OSError as e:
            raise RuntimeError(f'Could not connect to GNSS device {port}: {e}') from e

    def developer_ui(self) -> None:
        with ui.column():
            super().developer_ui()
            ui.number('Max Measurement Age', min=0.0, step=0.01, suffix='s', format='%.3f') \
                .bind_value(self, '_max_measurement_age') \
                .classes('w-32') \
                .tooltip('Maximum age of measurements to be accepted')
