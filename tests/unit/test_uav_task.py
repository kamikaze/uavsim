import asyncio
import os
import tty
from types import SimpleNamespace

import pytest

from uavsim import uav_task
from uavsim.board import BoardState, Parameter
from uavsim.bus import TopicBus
from uavsim.nmea import add_checksum

PYBOARD = SimpleNamespace(device='/dev/ttyACM1', vid=0xF055, pid=0x9800)
OTHER_USB = SimpleNamespace(device='/dev/ttyACM0', vid=0x2341, pid=0x0043)
BUILT_IN = SimpleNamespace(device='/dev/ttyS0', vid=None, pid=None)

TELEMETRY = {
    'altitude-ft': 100.0,
    'latitude-deg': 56.9236,
    'longitude-deg': 23.9711,
    'heading-deg': 271.5,
    'roll-deg': -3.25,
    'pitch-deg': 4.5,
    'groundspeed-kt': 251.7,
    'airspeed-kt': 230.25,
    'track-deg': 275.0,
    'altitude-agl-ft': 50.0,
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
    monkeypatch.setattr(uav_task, 'POLL_INTERVAL', 0.01)
    monkeypatch.setattr(uav_task, 'RECONNECT_INTERVAL', 0.01)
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
async def test_sends_telemetry_and_settings_to_a_board_plugged_in_later(bus, ports, board):
    task = asyncio.create_task(uav_task.run_uav())
    await asyncio.sleep(0.05)
    ports.append(as_port(board))
    await asyncio.sleep(0.05)
    bus.publish('sim.telemetry', TELEMETRY)
    bus.publish('experiment.action', KP)

    async with asyncio.timeout(2):
        await board.wait_for(b'$GPGGA,')
        await board.wait_for(b'$GPRMC,')
        await board.wait_for(b'$EXAIR,230.25,15.24*')
        await board.wait_for(b'$EXINJ,271.500,-3.250,4.500,271.500,NA*')
        await board.wait_for(b'$EXSET,KP,0.25*')
    await stop(task)


@pytest.mark.asyncio
async def test_publishes_only_complete_command_lines(bus, board):
    commands = bus.subscribe('uav.cmd')
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)

    board.send(b'1,0.500\r\n2,0.')
    assert await asyncio.wait_for(commands.get(), 2) == '1,0.500'
    await asyncio.sleep(0.05)
    assert commands.empty()

    board.send(b'250\r\n')
    assert await asyncio.wait_for(commands.get(), 2) == '2,0.250'
    await stop(task)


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
    reports, commands = bus.subscribe('board.report'), bus.subscribe('uav.cmd')
    task = asyncio.create_task(uav_task.run_uav(board.path))

    async with asyncio.timeout(2):
        await board.wait_for(b'$EXGET*')
        board.received = b''
        await board.wait_for(b'$EXGET*')

    board.send(b'$EXPAR,KP,damaged*00\r\n')
    for body in ('EXPAR,KP,0.05,0,1,0,0.05', 'EXSTA,1,0,500,3000,2.5,1,3,0.6,-0.01,ROUTE'):
        board.send(f'{add_checksum(body)}\r\n'.encode())

    assert await asyncio.wait_for(reports.get(), 2) == Parameter('KP', 0.05, 0, 1, optional=False, default=0.05)
    assert isinstance(await asyncio.wait_for(reports.get(), 2), BoardState)
    assert commands.empty()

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
    bus.publish('experiment.action', {'action': 'gps', 'lost': True})
    await asyncio.sleep(0.01)
    bus.publish('sim.telemetry', TELEMETRY)

    async with asyncio.timeout(2):
        await board.wait_for(b'$EXINJ')
    assert b'$GP' not in board.received

    board.received = b''
    bus.publish('experiment.action', {'action': 'gps', 'lost': False})
    bus.publish('experiment.action', {'action': 'delay', 'seconds': 0.3})
    await asyncio.sleep(0.01)
    bus.publish('sim.telemetry', TELEMETRY)

    with pytest.raises(TimeoutError):
        async with asyncio.timeout(0.2):
            await board.wait_for(b'$GPGGA')
    async with asyncio.timeout(2):
        await board.wait_for(b'$GPGGA')
    await stop(task)


@pytest.mark.asyncio
async def test_a_board_that_does_not_read_never_holds_up_the_app(bus, board):
    task = asyncio.create_task(uav_task.run_uav(board.path))
    await asyncio.sleep(0.05)
    longest = 0

    for _ in range(200):  # Several times the size of the buffer
        before = asyncio.get_running_loop().time()
        bus.publish('sim.telemetry', TELEMETRY)
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        longest = max(longest, asyncio.get_running_loop().time() - before)

    assert longest < 0.1
    await stop(task)
