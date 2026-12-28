import asyncio
import logging

from uavsim.bus import bus
from uavsim.flightgear import actions
from uavsim.flightgear.client import TelnetClient
from uavsim.nmea import FEET_TO_METRES

logger = logging.getLogger(__name__)

CONNECT_RETRY_DELAY = 5
TELEMETRY_INTERVAL = 0.05
# FlightGear answers nothing while it loads scenery. After this long it is more likely gone.
ANSWER_TIMEOUT = 10
# For putting the aircraft on a runway
ABOVE_RUNWAY_M = 100
SCENERY_INTERVAL = 1.5
SCENERY_TIMEOUT = 60
DROP_M = 2  # Aircraft have their centre at different heights above the wheels.


async def _forward_uav_cmd(client: TelnetClient, queue: asyncio.Queue) -> None:
    while True:
        line = await queue.get()

        try:
            client.send_command(line)
        except ValueError as e:
            logger.debug('%s', e)


async def _place_on_runway(client: TelnetClient, action: dict, latest: dict) -> None:
    """Puts the aircraft on a runway anywhere in the world.

    FlightGear knows the height of the ground only after it has loaded the scenery there. So the aircraft waits
    above the runway first.
    """
    place = action['latitude'], action['longitude']
    client.set_properties(actions.stand(*place, action['elevation_m'] + ABOVE_RUNWAY_M, action['heading_deg']))
    started_at = asyncio.get_running_loop().time()
    ground = seen = None

    while seen != ground or ground is None or not latest.get('scenery-loaded'):
        if asyncio.get_running_loop().time() - started_at > SCENERY_TIMEOUT:
            logger.warning('FlightGear has not loaded the scenery of the runway')
            return

        await asyncio.sleep(SCENERY_INTERVAL)
        seen, ground = ground, round((latest['altitude-ft'] - latest['altitude-agl-ft']) * FEET_TO_METRES)

    exact = (latest['altitude-ft'] - latest['altitude-agl-ft']) * FEET_TO_METRES
    client.set_properties(actions.stand(*place, exact + DROP_M, action['heading_deg']))
    client.set_properties(actions.run_engines(latest))
    client.forget_commands()


async def _forward_actions(client: TelnetClient, queue: asyncio.Queue, latest: dict) -> None:
    while True:
        action = await queue.get()

        if action['action'] == 'runway':
            await _place_on_runway(client, action, latest)
            continue

        try:
            properties = actions.properties(action, latest)
        except (IndexError, KeyError, TypeError, ValueError) as e:
            logger.warning('Unable to do %s: %s', action, e)
            continue

        if properties:
            client.set_properties(properties)
            client.forget_commands()


async def _request_telemetry(client: TelnetClient) -> None:
    while True:
        client.request_telemetry()
        await asyncio.sleep(TELEMETRY_INTERVAL)


async def _publish_telemetry(client: TelnetClient, latest: dict) -> None:
    while True:
        async with asyncio.timeout(ANSWER_TIMEOUT):
            telemetry = await client.read_telemetry()

        # Two requests can arrive in one frame. A paused simulator repeats itself too, but the board needs the data.
        repeated = telemetry['elapsed-sec'] == latest.get('elapsed-sec') and not telemetry.get('paused')
        latest.clear()
        latest.update(telemetry)

        if not repeated:
            bus.publish('sim.telemetry', telemetry)


def _drain(queue: asyncio.Queue) -> None:
    while not queue.empty():
        queue.get_nowait()


async def run_sim(host: str = '127.0.0.1', port: int = 5901) -> None:
    """Links FlightGear to the bus, also when it starts later or restarts."""
    commands = bus.subscribe('uav.cmd', maxsize=100)
    requested = bus.subscribe('experiment.action', maxsize=100)
    waiting = False

    while True:
        client = None

        try:
            async with asyncio.timeout(CONNECT_RETRY_DELAY):
                client = await TelnetClient.connect(host, port)

            logger.info('Connected to FlightGear on %s:%s', host, port)
            waiting = False
            # What happened without FlightGear must not reach it now.
            _drain(commands)
            _drain(requested)
            latest = {}
            bus.publish('sim.connected', True)  # noqa: FBT003

            async with asyncio.TaskGroup() as tasks:
                tasks.create_task(_forward_uav_cmd(client, commands))
                tasks.create_task(_forward_actions(client, requested, latest))
                tasks.create_task(_request_telemetry(client))
                tasks.create_task(_publish_telemetry(client, latest))
        except* OSError as e:  # TimeoutError is one too
            if not waiting:
                logger.warning('No FlightGear on %s:%s, waiting for it: %s', host, port, e.exceptions[0])
                waiting = True
        finally:
            if client is not None:
                client.close()

        bus.publish('sim.connected', False)  # noqa: FBT003
        await asyncio.sleep(CONNECT_RETRY_DELAY)
