import asyncio
import math
import os
import struct
import tty
from itertools import count
from types import SimpleNamespace

import pytest

from uavsim import nmea, sensors, uav_task, wire
from uavsim.board import VERSION, BoardState, Estimate, Message, Parameter, Version
from uavsim.bus import TopicBus
from uavsim.nmea import add_checksum
from uavsim.sensors import Motion, Surroundings

PYBOARD = SimpleNamespace(device='/dev/ttyACM1', vid=0xF055, pid=0x9800)
OTHER_USB = SimpleNamespace(device='/dev/ttyACM0', vid=0x2341, pid=0x0043)
BUILT_IN = SimpleNamespace(device='/dev/ttyS0', vid=None, pid=None)

TELEMETRY = {
    'altitude-ft': 328.08,
    'altitude-agl-ft': 50.0,
    'pressure-inhg': 29.92,
    'temperature-degc': 15.0,
    'airspeed-kt': 230.25,
    'magnetic-variation-deg': 7.0,
    'magnetic-dip-deg': 71.0,
}
KP = {'action': 'parameter', 'name': 'KP', 'value': 0.25}


class FakeBoard:
    """The board's end of a pseudo-terminal, which pyserial opens like a real port."""

    def __init__(self):
        self.fd, self._slave = os.openpty()
        tty.setraw(self._slave)
        os.set_blocking(self.fd, False)
        self.path = os.ttyname(self._slave)
        self.received = b''

    def send(self, data: bytes):
        os.write(self.fd, data)

    async def wait_for(self, expected: bytes):
        while expected not in self.received:
            await self.wait_for_more()

    async def wait_until(self, condition):
        """Reads until the condition is true for the messages received so far."""
        while not condition(messages(self.received)):
            await self.wait_for_more()

    async def wait_for_more(self):
        try:
            self.received += os.read(self.fd, 4096)
        except BlockingIOError:
            await asyncio.sleep(0.01)

    def unplug(self):
        for fd in (self.fd, self._slave):
            os.close(fd)


@pytest.fixture
def bus(monkeypatch):
    bus = TopicBus()
    monkeypatch.setattr(uav_task, 'bus', bus)
    monkeypatch.setattr(uav_task, 'RECONNECT_INTERVAL', 0.01)
    monkeypatch.setattr(uav_task, 'CHECK_INTERVAL', 0.01)
    return bus


@pytest.fixture
def ports(monkeypatch):
    ports = []
    monkeypatch.setattr(uav_task, 'comports', lambda: ports)
    return ports


@pytest.fixture
def board():
    return FakeBoard()


def as_port(board):
    return SimpleNamespace(device=board.path, vid=0xF055, pid=0x9800)


def version(*names, number=VERSION, aircraft='T38'):
    return f'{add_checksum(",".join(("EXVER", str(number), aircraft, "1", *names)))}\r\n'.encode()


def start_flying(bus, telemetry=TELEMETRY):
    """Publishes the flight as the simulator does."""

    async def fly():
        bus.publish('sim.telemetry', telemetry)
        for i in count():
            bus.publish('sim.motion', Motion(i * 0.01, 56.5, 21, 100, (100, 0, 0), 0, 0, 0))
            await asyncio.sleep(0.01)

    return asyncio.create_task(fly())


def messages(data):
    return [message for line in data.split(b'\n') if (message := wire.unpack(line.strip()))]


async def stop(task):
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)


def test_detects_the_pyboard_among_other_ports(ports):
    ports.extend([BUILT_IN, OTHER_USB, PYBOARD])

    assert uav_task.detect_device_path() == '/dev/ttyACM1'


def test_detects_nothing_without_a_pyboard(ports):
    ports.extend([BUILT_IN, OTHER_USB])

    assert uav_task.detect_device_path() is None


@pytest.mark.asyncio
async def test_keeps_running_without_a_board(bus, ports):
    task = asyncio.create_task(uav_task.run_uav())
    await asyncio.sleep(0.05)
    bus.publish('sim.telemetry', TELEMETRY)
    bus.publish('experiment.action', KP)
    await asyncio.sleep(0.05)

    assert not task.done()
    await stop(task)


@pytest.mark.asyncio
async def test_keeps_running_when_the_given_port_does_not_exist(bus, tmp_path):
    task = asyncio.create_task(uav_task.run_uav(str(tmp_path / 'missing')))
    await asyncio.sleep(0.05)

    assert not task.done()
    await stop(task)


@pytest.mark.asyncio
async def test_sends_sensors_and_settings_to_a_board_plugged_in_later(bus, ports, board):
    task, flight = asyncio.create_task(uav_task.run_uav()), start_flying(bus)
    await asyncio.sleep(0.05)
    ports.append(as_port(board))
    async with asyncio.timeout(2):
        await board.wait_for(b'$EXGET*')
    assert b'#' not in board.received  # Until the board says which sensors it wants

    board.send(version(*sensors.NAMES))
    bus.publish('experiment.action', KP)

    async with asyncio.timeout(2):
        await board.wait_for(b'$GNRMC,')
        await board.wait_for(b'$GNGGA,')
        await board.wait_for(b'$EXSET,KP,0.25*')
        await board.wait_until(lambda found: {kind for kind, *_ in found} == {0, 1, 2, 3, 4, wire.EXACT})
    numbers = [number for kind, number, _ in messages(board.received) if kind == 0]
    assert numbers == list(range(1, len(numbers) + 1))
    await stop(flight)
    await stop(task)


@pytest.mark.asyncio
async def test_real_sensors_are_not_simulated(bus, board):
    task, flight = asyncio.create_task(uav_task.run_uav(board.path)), start_flying(bus)
    await asyncio.sleep(0.05)
    bus.publish('experiment.action', {'action': 'exact', 'on': False})
    await asyncio.sleep(0.05)
    board.send(version('baro'))

    async with asyncio.timeout(2):
        await board.wait_until(lambda found: len(found) >= 5)
    assert {kind for kind, *_ in messages(board.received)} == {2}
    assert b'$GN' not in board.received

    bus.publish('experiment.action', {'action': 'exact', 'on': True})
    async with asyncio.timeout(2):
        await board.wait_until(lambda found: wire.EXACT in {kind for kind, *_ in found})
    await stop(flight)
    await stop(task)


@pytest.mark.asyncio
async def test_board_with_another_version_gets_no_sensors_and_a_message_is_shown(bus, board):
    reports = bus.subscribe('board.report')
    task, flight = asyncio.create_task(uav_task.run_uav(board.path)), start_flying(bus)
    await asyncio.sleep(0.05)
    board.send(version(*sensors.NAMES, number=99))

    assert isinstance(await asyncio.wait_for(reports.get(), 2), Message)
    with pytest.raises(TimeoutError):
        async with asyncio.timeout(0.2):
            await board.wait_for(b'#')
    await stop(flight)
    await stop(task)


@pytest.mark.asyncio
async def test_warns_once_about_settings_for_another_aircraft(bus, board):
    reports = bus.subscribe('board.report')
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    board.send(version('imu', aircraft='f35-foam'))
    assert (await asyncio.wait_for(reports.get(), 2)).aircraft == 'f35-foam'

    for flown, warning in (('f35-foam', False), ('T38', True), ('T38', False), ('', False)):
        bus.publish('sim.telemetry', TELEMETRY | {'aircraft': flown})
        await asyncio.sleep(0.05)
        assert reports.empty() != warning
        if warning:
            assert 'settings for f35-foam, but FlightGear flies T38' in reports.get_nowait().text

    await stop(task)


@pytest.mark.asyncio
async def test_board_is_told_that_the_simulator_is_paused(bus, board):
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    board.send(version('imu'))
    await asyncio.sleep(0.05)
    bus.publish('sim.telemetry', TELEMETRY | {'paused': True})

    async with asyncio.timeout(2):
        await board.wait_until(bool)
    assert [kind for kind, *_ in messages(board.received)] == [wire.PAUSED]
    await stop(task)


@pytest.mark.asyncio
async def test_publishes_only_complete_and_undamaged_controls(bus, board):
    controls = bus.subscribe('board.controls')
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    data = struct.pack('<BhhhhBBB', 5, 5000, -10000, 0, 0, 200, 255, 0)
    line = wire.pack(wire.CONTROLS, 1, data) + b'\r\n'

    board.send(line.replace(b'#', b'#A') + line[:9])
    await asyncio.sleep(0.05)
    assert controls.empty()

    board.send(line[9:])
    found = await asyncio.wait_for(controls.get(), 2)
    assert (found.seen, found.aileron, found.gear, found.flaps, found.brakes) == (5, -1, 1, None, 0)
    assert found.throttle == 0.5
    await stop(task)


@pytest.mark.asyncio
async def test_link_log_can_be_read(bus, board, tmp_path, monkeypatch):
    monkeypatch.setenv(uav_task.LOG_VARIABLE, str(tmp_path / 'log'))
    task, flight = asyncio.create_task(uav_task.run_uav(board.path)), start_flying(bus)
    await asyncio.sleep(0.05)
    board.send(version('height'))
    async with asyncio.timeout(2):
        await board.wait_until(lambda found: {kind for kind, *_ in found} == {4, wire.EXACT})
    await stop(flight)
    await stop(task)

    text = '\n'.join(wire.decode_log((tmp_path / 'log').read_text()))
    for part in ('> $EXGET', '< $EXVER,', 'height 1: 0.00 m, light ', 'exact 1: position 56.5'):
        assert part in text


def test_errors_of_the_estimates():
    true = Motion(0, 56.5, 179.9999, 1000, (0, -100 * nmea.MS_PER_KNOT, 0), math.radians(5), 0, math.radians(359))
    around = Surroundings(1000, 50, 900, 5, 110, 9, 72)
    estimate = Estimate(4, None, 1, 1002, 101, 108, None, 56.5, -179.9999, ('gps',), 3)
    check = uav_task.compare(estimate, true, around, 2, None)

    assert (check.roll_error_deg, check.pitch_error_deg) == (pytest.approx(-1), None)
    assert (check.heading_error_deg, check.height_error_m) == (pytest.approx(2), 2)
    assert (check.speed_error_kt, check.airspeed_error_kt) == (pytest.approx(1), -2)
    assert check.position_error_m == pytest.approx(12.3, abs=0.1)
    assert (check.faults, check.lost) == (('gps',), 5)


@pytest.mark.asyncio
async def test_reconnects_after_the_board_is_unplugged(bus, ports, board):
    ports.append(as_port(board))
    task = asyncio.create_task(uav_task.run_uav())
    await asyncio.sleep(0.05)

    ports.clear()
    board.unplug()
    bus.publish('sim.telemetry', TELEMETRY)
    await asyncio.sleep(0.05)
    assert not task.done()

    replacement = FakeBoard()
    ports.append(as_port(replacement))
    await asyncio.sleep(0.05)
    bus.publish('experiment.action', KP)

    async with asyncio.timeout(2):
        await replacement.wait_for(b'$EXSET,KP,0.25*')
    await stop(task)


@pytest.mark.asyncio
async def test_asks_for_the_settings_until_the_board_answers(bus, board, monkeypatch):
    monkeypatch.setattr(uav_task, 'ASK_INTERVAL', 0.05)
    reports, controls = bus.subscribe('board.report'), bus.subscribe('board.controls')
    task = asyncio.create_task(uav_task.run_uav(board.path))

    async with asyncio.timeout(2):
        await board.wait_for(b'$EXGET*')
        board.received = b''
        await board.wait_for(b'$EXGET*')

    board.send(b'$EXPAR,KP,damaged*00\r\n')
    for body in (f'EXVER,{VERSION},T38,1', 'EXPAR,KP,0.05,0,1,0,0.05', 'EXSTA,1,0,500,3000,2.5,1,3,0.6,-0.01,ROUTE'):
        board.send(f'{add_checksum(body)}\r\n'.encode())

    assert await asyncio.wait_for(reports.get(), 2) == Version(VERSION, 'T38', 1)
    assert await asyncio.wait_for(reports.get(), 2) == Parameter('KP', 0.05, 0, 1, optional=False, default=0.05)
    assert isinstance(await asyncio.wait_for(reports.get(), 2), BoardState)
    assert controls.empty()

    await asyncio.sleep(0.1)
    board.received = b''
    with pytest.raises(TimeoutError):
        async with asyncio.timeout(0.2):
            await board.wait_for(b'$EXGET*')
    await stop(task)


@pytest.mark.asyncio
async def test_lost_gps_and_delay(bus, board):
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    board.send(version('imu', 'gps'))
    bus.publish('experiment.action', {'action': 'sensor', 'name': 'gps', 'condition': 'silent'})
    bus.publish('experiment.action', {'action': 'sensor', 'name': 'gps', 'condition': 'nonsense'})
    await asyncio.sleep(0.05)
    flight = start_flying(bus)

    async with asyncio.timeout(2):
        await board.wait_until(lambda found: len(found) >= 20)
    assert b'$GN' not in board.received
    await stop(flight)

    bus.publish('experiment.action', {'action': 'sensor', 'name': 'gps', 'condition': 'working'})
    bus.publish('experiment.action', {'action': 'delay', 'seconds': 0.5})
    await asyncio.sleep(0.05)
    board.received = b''
    flight = start_flying(bus)

    with pytest.raises(TimeoutError):
        async with asyncio.timeout(0.3):
            await board.wait_for(b'#')
    async with asyncio.timeout(2):
        await board.wait_for(b'$GNGGA')
    await stop(flight)
    await stop(task)


@pytest.mark.asyncio
async def test_a_board_that_does_not_read_never_holds_up_the_app(bus, board):
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    board.send(version(*sensors.NAMES))
    await asyncio.sleep(0.05)
    bus.publish('sim.telemetry', TELEMETRY)
    await asyncio.sleep(0.01)
    longest = 0

    for i in range(3000):  # Several times the size of the buffer
        before = asyncio.get_running_loop().time()
        bus.publish('sim.motion', Motion(i * 0.05, 56.5, 21, 100, (100, 0, 0), 0, 0, 0))
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        longest = max(longest, asyncio.get_running_loop().time() - before)

    assert longest < 0.1
    await stop(task)
