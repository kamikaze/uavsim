"""Turns the actions of an experiment into FlightGear properties.

Checked with FlightGear 2024.1.8. The start, engine and speed actions need an aircraft that uses JSBSim, the flight
model of most aircraft for FlightGear.
"""

import math

from uavsim.nmea import FEET_TO_METRES

KNOTS_TO_FPS = 1.687810
JSBSIM = '/fdm/jsbsim'
WEATHER = '/environment/config/enabled'


def wind(from_deg: float, speed_kt: float, turbulence: float = 0) -> list[tuple[str, object]]:
    """The same wind at every height, at once. FlightGear's own weather would take minutes to change to it."""
    speed = speed_kt * KNOTS_TO_FPS
    direction = math.radians(from_deg)

    return [
        (WEATHER, False),
        ('/environment/wind-from-north-fps', round(speed * math.cos(direction), 4)),
        ('/environment/wind-from-east-fps', round(speed * math.sin(direction), 4)),
        ('/environment/turbulence/magnitude-norm', turbulence),
    ]


def own_weather() -> list[tuple[str, object]]:
    return [(WEATHER, True)]


def position(latitude: float, longitude: float) -> list[tuple[str, object]]:
    return [('/position/latitude-deg', latitude), ('/position/longitude-deg', longitude)]


def altitude(altitude_m: float) -> list[tuple[str, object]]:
    return [('/position/altitude-ft', altitude_m / FEET_TO_METRES)]


def speed(speed_kt: float, telemetry: dict) -> list[tuple[str, object]]:
    """Changes the airspeed at once. The aircraft has to be moving already."""
    now = telemetry.get('airspeed-kt', 0)

    if now < 30:
        msg = 'The aircraft is too slow to change its airspeed'
        raise ValueError(msg)

    return [('/velocities/uBody-fps', telemetry['uBody-fps'] * speed_kt / now)]


def pause(*, on: bool) -> list[tuple[str, object]]:
    return [('/sim/freeze/master', on), ('/sim/freeze/clock', on)]


def engine(index: int, *, running: bool, telemetry: dict) -> list[tuple[str, object]]:
    """Cuts the fuel of an engine, or starts it again at once. The first engine is 0."""
    index = int(index)

    # The flight model may crash when it is asked for an engine that the aircraft doesn't have.
    if ('engine-running', 'engine-2-running')[index] not in telemetry:
        msg = f'The aircraft has no engine {index + 1}'
        raise ValueError(msg)

    cutoff = (f'/controls/engines/engine[{index}]/cutoff', not running)

    return [cutoff, (f'{JSBSIM}/propulsion/set-running', index)] if running else [cutoff]


def start(
    latitude: float, longitude: float, altitude_m: float, heading_deg: float, speed_kt: float
) -> list[tuple[str, object]]:
    """Puts the aircraft in level flight with these values. The engines keep running."""
    values = {
        'lat-geod-deg': latitude,
        'long-gc-deg': longitude,
        'h-sl-ft': altitude_m / FEET_TO_METRES,
        'phi-deg': 0,
        'theta-deg': 2,
        'psi-true-deg': heading_deg,
        'vc-kts': speed_kt,
        'p-rad_sec': 0,
        'q-rad_sec': 0,
        'r-rad_sec': 0,
    }

    return [(f'{JSBSIM}/ic/{name}', value) for name, value in values.items()] + [(f'{JSBSIM}/simulation/reset', 1)]


def stand(latitude: float, longitude: float, altitude_m: float, heading_deg: float) -> list[tuple[str, object]]:
    """Puts the aircraft down with the brakes on and the wheels out, ready for a take-off."""
    controls = [
        ('/controls/gear/gear-down', True),
        ('/controls/gear/brake-parking', True),
        ('/controls/engines/engine[0]/throttle', 0),
        ('/controls/engines/engine[1]/throttle', 0),
        ('/controls/flight/aileron', 0),
        ('/controls/flight/elevator', 0),
        ('/controls/flight/rudder', 0),
    ]

    return controls + start(latitude, longitude, altitude_m, heading_deg, 0)


def run_engines(telemetry: dict) -> list[tuple[str, object]]:
    """Starts every engine that the aircraft has and that is not running."""
    names = 'engine-running', 'engine-2-running'

    return [
        item
        for index, name in enumerate(names)
        if telemetry.get(name) is False
        for item in engine(index, running=True, telemetry=telemetry)
    ]


def properties(action: dict, telemetry: dict) -> list[tuple[str, object]] | None:
    """Returns None for an action that is not for the simulator. Raises ValueError when it can't be done."""
    match action:
        case {'action': 'wind', **values}:
            return wind(**values)
        case {'action': 'own_weather'}:
            return own_weather()
        case {'action': 'position', **values}:
            return position(**values)
        case {'action': 'altitude', **values}:
            return altitude(**values)
        case {'action': 'speed', **values}:
            return speed(**values, telemetry=telemetry)
        case {'action': 'pause', **values}:
            return pause(**values)
        case {'action': 'engine', **values}:
            return engine(**values, telemetry=telemetry)
        case {'action': 'start', **values}:
            return start(**values)

    return None
