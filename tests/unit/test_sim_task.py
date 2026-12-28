import asyncio

import pytest

from uavsim import sim_task
from uavsim.bus import TopicBus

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
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port))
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
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port))
    assert await asyncio.wait_for(connected.get(), 2) is True

    await flightgear.stop()
    assert await asyncio.wait_for(connected.get(), 2) is False
    bus.publish('uav.cmd', '3,0.7')
    await flightgear.start()
    while not await asyncio.wait_for(connected.get(), 2):
        pass

    bus.publish('uav.cmd', '3,0.1')
    await wait_until(lambda: flightgear.sets)
    assert flightgear.connections == 2
    assert flightgear.sets == [('/controls/flight/aileron', '0.1')]
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_reconnects_when_flightgear_stops_answering(bus, monkeypatch):
    monkeypatch.setattr(sim_task, 'ANSWER_TIMEOUT', 0.1)
    flightgear = FakeFlightGear()
    flightgear.frozen = True
    await flightgear.start()
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port))
    await wait_until(lambda: flightgear.connections >= 2)

    assert not task.done()
    await stop(task)
    await flightgear.stop()


@pytest.mark.asyncio
async def test_bad_commands_and_actions_do_not_stop_the_link(bus):
    flightgear = FakeFlightGear()
    del flightgear.values['/engines/engine[1]/running']
    await flightgear.start()
    telemetry = bus.subscribe('sim.telemetry')
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port))
    await asyncio.wait_for(telemetry.get(), 2)

    bus.publish('uav.cmd', 'nonsense')
    for action in (
        {'action': 'altitude'},
        {'action': 'altitude', 'altitude_m': 'x'},
        {'action': 'engine', 'index': 1, 'running': True},  # The aircraft has one engine
        {'action': 'engine', 'index': 7, 'running': True},
        {'action': 'gps', 'lost': True},  # Not for the simulator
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
    task = asyncio.create_task(sim_task.run_sim(port=flightgear.port))
    await asyncio.sleep(0.5)

    assert telemetry.qsize() >= 6
    await stop(task)
    await flightgear.stop()
