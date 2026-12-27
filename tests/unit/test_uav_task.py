import asyncio
import os
import tty
from types import SimpleNamespace

import pytest

from uavsim import uav_task
from uavsim.bus import TopicBus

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
}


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
    await bus.publish('sim.telemetry', TELEMETRY)
    await bus.publish('map.pid', (1.0, 2.0, 3.0))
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
async def test_sends_telemetry_and_pid_to_a_board_plugged_in_later(bus, ports, board):
    task = asyncio.create_task(uav_task.run_uav())
    await asyncio.sleep(0.05)
    ports.append(as_port(board))
    await asyncio.sleep(0.05)
    await bus.publish('sim.telemetry', TELEMETRY)
    await bus.publish('map.pid', (1.0, 2.0, 3.0))

    async with asyncio.timeout(2):
        await board.wait_for(b'$GPGGA,')
        await board.wait_for(b'$GPRMC,')
        await board.wait_for(b'$EXINJ,271.5,-3.25,4.5,271.5,NA\n')
        await board.wait_for(b'$EXTPID,1.0,2.0,3.0,NA\n')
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
    await bus.publish('sim.telemetry', TELEMETRY)
    await asyncio.sleep(0.05)
    assert not task.done()

    replacement = FakeBoard()
    ports.append(as_port(replacement))
    await asyncio.sleep(0.05)
    await bus.publish('map.pid', (1.0, 2.0, 3.0))

    async with asyncio.timeout(2):
        await replacement.wait_for(b'$EXTPID,1.0,2.0,3.0,NA\n')
    await stop(task)
