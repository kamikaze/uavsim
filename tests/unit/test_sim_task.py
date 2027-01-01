import asyncio
import socket

import pytest

from uavsim import sim_task
from uavsim.bus import TopicBus
from uavsim.wire import Controls

from .fake_flightgear import FakeFlightGear


@pytest.fixture
def bus(monkeypatch):
    bus = TopicBus()
    monkeypatch.setattr(sim_task, 'bus', bus)
    monkeypatch.setattr(sim_task, 'CONNECT_RETRY_DELAY', 0.05)
    return bus


async def stop(task):
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)


async def wait_until(condition):
    async with asyncio.timeout(2):
        while not condition():  # noqa: ASYNC110
            await asyncio.sleep(0.01)


@pytest.mark.asyncio
async def test_reads_telemetry_twenty_times_per_second(bus):
    flightgear = FakeFlightGear()
    del flightgear.values['/engines/engine[1]/running']
    await flightgear.start()
    telemetry = bus.subscribe('sim.telemetry')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    await asyncio.sleep(1)

    assert 15 <= telemetry.qsize() <= 21
    sample = telemetry.get_nowait()
    assert (sample['latitude-deg'], sample['paused'], sample['engine-running']) == (56.9236, False, 1.0)
    assert 'engine-2-running' not in sample
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_reconnects_when_flightgear_restarts_and_drops_old_commands(bus):
    flightgear = FakeFlightGear()
    await flightgear.start()
    connected = bus.subscribe('sim.connected')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    assert await asyncio.wait_for(connected.get(), 2) is True

    await flightgear.stop()
    assert await asyncio.wait_for(connected.get(), 2) is False
    bus.publish('board.controls', Controls(0, 0.7, 0.7, 0.7, 0.7, None, None, None))
    await flightgear.start()
    while not await asyncio.wait_for(connected.get(), 2):
        pass

    bus.publish('board.controls', Controls(0, 0.1, 0.1, 0.1, 0.1, None, None, None))
    await wait_until(lambda: len(flightgear.sets) == 5)
    assert flightgear.connections == 2
    assert {value for _, value in flightgear.sets} == {'0.1'}
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_reconnects_when_flightgear_stops_answering(bus, monkeypatch):
    monkeypatch.setattr(sim_task, 'ANSWER_TIMEOUT', 0.1)
    flightgear = FakeFlightGear()
    flightgear.frozen = True
    await flightgear.start()
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    await wait_until(lambda: flightgear.connections >= 2)

    assert not task.done()
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_bad_actions_do_not_stop_the_link(bus):
    flightgear = FakeFlightGear()
    del flightgear.values['/engines/engine[1]/running']
    await flightgear.start()
    telemetry = bus.subscribe('sim.telemetry')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    await asyncio.wait_for(telemetry.get(), 2)

    for action in (
        {'action': 'altitude'},
        {'action': 'altitude', 'altitude_m': 'x'},
        {'action': 'engine', 'index': 1, 'running': True},  # The aircraft has one engine
        {'action': 'engine', 'index': 7, 'running': True},
        {'action': 'sensor', 'name': 'gps', 'condition': 'silent'},  # Not for the simulator
        {'action': 'speed', 'speed_kt': 125},
    ):
        bus.publish('experiment.action', action)

    await wait_until(lambda: flightgear.sets)
    assert flightgear.sets == [('/velocities/uBody-fps', '250.0')]
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_paused_simulator_keeps_the_flight_data_coming(bus):
    flightgear = FakeFlightGear()
    flightgear.values['/sim/freeze/master'] = True
    await flightgear.start()
    telemetry = bus.subscribe('sim.telemetry')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    await asyncio.sleep(0.5)

    assert telemetry.qsize() >= 6
    await stop(task)
    await flightgear.stop()


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.mark.asyncio
async def test_motion_comes_from_udp_and_otherwise_from_the_telemetry(bus, monkeypatch):
    monkeypatch.setattr(sim_task, 'MOTION_TIMEOUT', 0.3)
    flightgear = FakeFlightGear()
    await flightgear.start()
    motion = bus.subscribe('sim.motion')
    port = free_port()
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=port))
    found = await asyncio.wait_for(motion.get(), 2)
    assert (found.latitude, found.altitude_m) == (56.9236, pytest.approx(0.3048))

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(b'nonsense\n', ('127.0.0.1', port))
        for i in range(10):
            s.sendto(f'{i}.5\t1.0\t-0.5\t-1000\t100\t50\t-3\t0.1\t0.2\t0.3\n'.encode(), ('127.0.0.1', port))
            await asyncio.sleep(0.02)

    received = [motion.get_nowait() for _ in range(motion.qsize())]
    direct = [item for item in received if item.altitude_m == 1000]
    assert len(direct) == 10
    assert received[-9:] == direct[-9:]  # Nothing from the telemetry in between
    first = direct[0]
    assert (first.time, first.velocity, first.heading, first.pitch, first.roll) == (0.5, (100, 50, -3), 0.1, 0.2, 0.3)
    assert (first.latitude, first.longitude) == (pytest.approx(57.29578), pytest.approx(-28.64789))

    await asyncio.sleep(0.5)
    assert not motion.empty()  # The telemetry takes over again.
    await stop(task)
    await flightgear.stop()


@pytest.mark.parametrize(('height_on_wheels', 'drop'), [('', 2), (0.18, 0.23)])
@pytest.mark.asyncio
async def test_aircraft_waits_above_the_runway_for_the_scenery(bus, monkeypatch, height_on_wheels, drop):
    monkeypatch.setattr(sim_task, 'SCENERY_INTERVAL', 0.1)
    monkeypatch.setattr(sim_task, 'RESTART_SECONDS', 0.1)
    flightgear = FakeFlightGear()
    flightgear.values |= {
        '/sim/sceneryloaded': False,
        '/position/altitude-ft': 1000.0,
        '/position/altitude-agl-ft': 900.0,
        '/engines/engine[1]/running': False,
        '/sim/model/height-on-wheels-m': height_on_wheels,
    }
    await flightgear.start()
    telemetry = bus.subscribe('sim.telemetry')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port, motion_port=0))
    await asyncio.wait_for(telemetry.get(), 2)
    bus.publish(
        'experiment.action',
        {'action': 'runway', 'latitude': 1, 'longitude': 2, 'elevation_m': 20, 'heading_deg': 90},
    )
    await asyncio.sleep(0.4)

    def heights():
        return [float(value) for name, value in flightgear.sets if name == '/fdm/jsbsim/ic/h-sl-ft']

    assert heights() == [pytest.approx(120 / 0.3048)]

    flightgear.values['/sim/sceneryloaded'] = True
    await wait_until(lambda: len(heights()) == 2)
    await wait_until(lambda: ('/fdm/jsbsim/propulsion/set-running', '1') in flightgear.sets)
    assert heights()[1] == pytest.approx(100 + drop / 0.3048)
    assert ('/controls/gear/brake-parking', 'true') in flightgear.sets
    assert ('/fdm/jsbsim/propulsion/set-running', '0') not in flightgear.sets  # It runs already.
    await stop(task)
    await flightgear.stop()
