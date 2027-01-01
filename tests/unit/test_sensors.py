"""The simulated sensors, read with the program of the board."""

import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from uavsim import sensors, wire
from uavsim.sensors import AIRSPEED, BAROMETER, COMPASS, GPS, HEIGHT, IMU, Motion, SensorSuite, Surroundings

sys.path.append(str(Path(__file__).parents[2] / 'firmware' / 'board'))

import gps as board_gps
import link as board_link
import sensors as board_sensors

AROUND = Surroundings(3000, 3, 701.1, -4.5, 250, 9, 72)
STANDING = Motion(0, 56.5, 21, 3000, (0, 0, 0), 0, 0, 0)
AXES = (1, -2, -3)


def fly(suite, seconds, motion=STANDING, frame=1 / 30, rates=(0, 0, 0)):
    """Moves along at the speed of the motion and turns at these rates. Returns what the sensors send."""
    found = {name: [] for name in sensors.NAMES}

    for i in range(round(seconds / frame) + 1):
        t = i * frame
        north, east, down = (v * t for v in motion.velocity)
        now = replace(
            motion,
            time=motion.time + t,
            latitude=motion.latitude + north / 111195,
            longitude=motion.longitude + east / 111195 / math.cos(math.radians(motion.latitude)),
            altitude_m=motion.altitude_m - down,
            roll=motion.roll + rates[0] * t,
            pitch=motion.pitch + rates[1] * t,
            heading=motion.heading + rates[2] * t,
        )

        for name, data in suite.add(now):
            found[name].append(data)

    return found


@pytest.fixture
def suite():
    """Nearly perfect sensors."""
    suite = SensorSuite()
    suite.errors.scale = 0
    suite.set_airspeed_range(5)
    suite.set_surroundings(AROUND)
    return suite


def mean(values):
    return [sum(column) / len(column) for column in zip(*values, strict=True)]


def average_motion(found):
    force, rates = zip(*(board_sensors.motion(data) for data in found[IMU]), strict=True)
    return board_sensors.to_aircraft(AXES, *mean(force)), board_sensors.to_aircraft(AXES, *mean(rates))


def test_every_sensor_has_its_own_rate(suite):
    counts = {name: len(data) for name, data in fly(suite, 10).items()}

    for name, rate in ((IMU, 50), (COMPASS, 15), (BAROMETER, 25), (AIRSPEED, 20), (HEIGHT, 20), (GPS, 10)):
        assert counts[name] == pytest.approx(rate * 10, abs=2), name


def test_board_reads_the_same_values(suite):
    found = fly(suite, 5)

    force, rates = average_motion(found)
    assert force == pytest.approx([0, 0, -9.81], abs=0.02)
    assert rates == pytest.approx([0, 0, 0], abs=1e-3)

    x, y, z = board_sensors.to_aircraft(AXES, *mean(board_sensors.field(data) for data in found[COMPASS]))
    assert math.degrees(math.atan2(y, x)) == pytest.approx(9, abs=0.7)
    assert math.degrees(math.atan2(z, math.hypot(x, y))) == pytest.approx(72, abs=0.5)

    assert board_sensors.pressure(found[BAROMETER][-1], board_sensors.SIMULATED_BMP280) == pytest.approx(
        701.1, abs=0.02
    )
    assert board_sensors.airspeed(board_sensors.pitot_pressure(found[AIRSPEED][-1], 5)) == pytest.approx(250, abs=1)
    assert board_sensors.ground_distance(found[HEIGHT][-1], 8) == pytest.approx(3, abs=0.05)


def test_gps_is_a_little_late(suite):
    found = fly(suite, 5, replace(STANDING, velocity=(100, 0, -5)))
    receiver = board_gps.Receiver()
    first, second = found[GPS][-1].split(b'\n')
    assert not receiver.read(first)
    assert receiver.read(second)

    latitude = receiver.lat[0] + receiver.lat[1] / 60
    behind = (56.5 + 500 / 111195 - latitude) * 111195
    assert 0.12 * 100 - 1 < behind < 0.25 * 100
    assert (receiver.north, receiver.east) == (pytest.approx(100, abs=0.05), pytest.approx(0, abs=0.05))


def test_gyroscope_and_accelerometer_feel_a_turn(suite):
    turning = fly(suite, 2, rates=(0.2, 0, 0))
    _, rates = average_motion(turning)
    assert rates == pytest.approx([0.2, 0, 0], abs=2e-3)

    banked = fly(suite, 2, replace(STANDING, time=100, roll=math.radians(30)))
    force, _ = average_motion(banked)
    assert force == pytest.approx([0, -9.81 * 0.5, -9.81 * math.cos(math.radians(30))], abs=0.02)


def test_errors_are_repeatable_and_scale():
    def offsets(scale, seed=1):
        suite = SensorSuite(seed)
        suite.errors.scale = scale
        suite.set_surroundings(AROUND)
        return math.hypot(*average_motion(fly(suite, 20))[1])

    assert offsets(1) == offsets(1) != offsets(1, seed=2)
    assert offsets(0) < 2e-4 < offsets(1) < offsets(5) / 3


def test_silent_and_frozen_sensors(suite):
    fly(suite, 1)
    suite.conditions[GPS] = sensors.SILENT
    suite.conditions[BAROMETER] = sensors.FROZEN
    found = fly(suite, 2, replace(STANDING, time=1, velocity=(0, 0, -10)))

    assert not found[GPS]
    assert len(found[BAROMETER]) > 40
    assert len(set(found[BAROMETER])) == 1
    assert len(set(found[IMU])) > 1


def test_ground_out_of_reach_of_the_laser(suite):
    suite.set_surroundings(replace(AROUND, height_m=6))

    assert board_sensors.ground_distance(fly(suite, 1)[HEIGHT][-1], 8) is None


def test_moved_aircraft_is_not_felt_as_an_acceleration(suite):
    fly(suite, 1)
    found = fly(suite, 1, replace(STANDING, time=1.01, latitude=-10, altitude_m=100, velocity=(200, 0, 0)))

    assert average_motion(found)[0] == pytest.approx([0, 0, -9.8], abs=0.1)


def test_paused_simulator_gives_nothing(suite):
    fly(suite, 1)
    now = replace(STANDING, time=5)
    suite.add(now)

    assert suite.add(now) == []


def test_app_and_board_use_the_same_messages():
    assert board_link.pack(3, 300, b'abc') == wire.pack(3, 300, b'abc')
    assert wire.unpack(board_link.pack(3, 300, b'abc')) == (3, 44, b'abc')
    assert (board_link.CONTROLS, board_link.PAUSED) == (wire.CONTROLS, wire.PAUSED)
    assert board_link.EXACT == wire.EXACT
    assert board_sensors.NAMES == sensors.NAMES
    assert board_sensors.SIMULATED_BMP280 == sensors.Barometer.NUMBERS

    class Controls:
        throttle, aileron, elevator, rudder = 1.0, -0.25, 0.5, 0.0
        gear, flaps, brakes = 1, 0.5, None

    _, number, data = wire.unpack(board_link.controls_message(7, 9, Controls))
    assert (number, wire.parse_controls(data)) == (7, wire.Controls(9, 1, -0.25, 0.5, 0, 1, 0.5, None))
    assert wire.parse_controls(data[:-1]) is None


def test_messages_in_words(suite):
    found = fly(suite, 1)
    log = [f'1.0 > {wire.pack(sensors.NAMES.index(name), 5, found[name][-1]).decode()}' for name in sensors.NAMES[:5]]
    text = '\n'.join(wire.decode_log('\n'.join([*log, '1.1 < $EXGET*4B', '1.2 > #AAAA', '1.3 > ' + 'x'])))

    for part in (
        'imu 5: acceleration',
        'field 0.',
        'baro 5: 701.',
        ' Pa, -4 C',
        'height 5: 3.0',
        '$EXGET*4B',
        'damaged',
    ):
        assert part in text


def test_board_understands_the_exact_values(monkeypatch):
    monkeypatch.setattr(board_sensors, 'time', SimpleNamespace(ticks_diff=lambda a, b: a - b))
    moving = replace(STANDING, latitude=-1.25, longitude=-0.5, velocity=(100, 0, 2), roll=0.1, heading=-math.pi / 2)
    config = SimpleNamespace(SENSORS=dict.fromkeys(sensors.NAMES, 'app'), GPS_DELAY_MS=120, TELEMETRY_TIMEOUT_MS=2000)
    config.AIRSPEED_RANGE_PSI = 1
    program = board_sensors.Sensors(config, {name: board_sensors.Mailbox() for name in sensors.NAMES})
    program.exact(wire.exact(moving, AROUND), 0)
    program.update_state(0)
    state = program.state

    assert state.lat == (1, pytest.approx(15), 'S')
    assert state.lon == (0, pytest.approx(30), 'W')
    assert (state.altitude_m, state.climb, state.height_m) == (3000, -2, 3)
    assert (state.roll, state.heading) == (pytest.approx(math.degrees(0.1)), pytest.approx(270))
    assert (state.speed_kt, state.airspeed_kt) == (pytest.approx(194.384, abs=0.01), 250)

    program.exact(wire.exact(moving, replace(AROUND, height_m=None)), 0)
    program.update_state(0)
    assert state.height_m is None
    assert 'heading 270.0' in wire.describe(wire.pack(wire.EXACT, 1, wire.exact(moving, AROUND)))


def test_barometer_agrees_with_the_example_in_the_data_sheet():
    assert sensors.Barometer.pressure(415148, 519888) == pytest.approx(1006.5327, abs=1e-3)


def test_finer_airspeed_sensor_for_a_small_aircraft(suite):
    def slowest_step(psi):
        """In knots, at 40 kt"""
        suite.set_airspeed_range(psi)
        suite.set_surroundings(replace(AROUND, airspeed_kt=40))
        data = fly(suite, 5)[AIRSPEED][-1]
        pressure = board_sensors.pitot_pressure(data, psi)
        assert board_sensors.airspeed(pressure) == pytest.approx(40, abs=1)
        counts = int.from_bytes(data[:2]) & 0x3FFF
        next_data = (int.from_bytes(data[:2]) + 1).to_bytes(2) + data[2:]
        assert 0 < counts < 0x3FFF
        return board_sensors.airspeed(board_sensors.pitot_pressure(next_data, psi)) - board_sensors.airspeed(pressure)

    assert slowest_step(1) == pytest.approx(slowest_step(5) / 5, rel=0.2)
