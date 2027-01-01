"""Run with the MicroPython unix port: micropython firmware/tests/run.py [part of a test's name]"""

import struct
import sys
import time
from math import atan2, cos, degrees, radians, sin

HERE = __file__.rsplit('/', 1)[0] if '/' in __file__ else '.'
sys.path.insert(0, HERE + '/../board')

import framebuf

import config
import dashboard
import f35_foam
import gps
import link
import sensors
import t38


def settings_of(aircraft):
    return {name: getattr(aircraft, name) for name in dir(aircraft) if not name.startswith('_')}


# The tests here expect the large jet's settings, unless they say otherwise. So this comes before the board code.
for name, value in settings_of(t38).items():
    setattr(config, name, value)

from app import App
from control import EnergyHold, bearing, turn
from estimator import GRAVITY, Estimator, FlightState, expected_airspeed
from guidance import LineGuidance
from magnetic import declination
from parameters import LIMITS, allowed
from pilot import Pilot
from route import Route, distance
from runway import Runway

GGA = b'$GPGGA,190518.000,5655.4160,N,02358.2660,E,1,7,1.15,30.4800,M,23.7,M,,*56'
RMC = b'$GPRMC,190518.000,A,5655.4160,N,02358.2660,E,10,90.00,271226,,,A*59'

DIP = 1.25  # Radians. The magnetic field points steeply down in Riga.


class Port:
    def __init__(self):
        self.incoming = b''
        self.sent = []

    def read(self, size):
        data, self.incoming = self.incoming[:size], self.incoming[size:]
        return data or None

    def write(self, data):
        self.sent.append(data)
        return len(data)


class Screen(framebuf.FrameBuffer):
    def __init__(self):
        self.buffer = bytearray(256 * 64 // 2)
        super().__init__(self.buffer, 256, 64, framebuf.GS4_HMSB)

    def show(self):
        pass


def with_checksum(line):
    line = line.split(b'*')[0]
    c = 0
    for b in line[1:]:
        c ^= b
    return line + b'*%02X' % c


class Settings:
    """The board settings with some replaced. Without runways, unless a test gives them."""

    DEPARTURE = ARRIVAL = None

    def __init__(self, **changes):
        for name in dir(config):
            if not name.startswith('_') and name not in ('DEPARTURE', 'ARRIVAL'):
                setattr(self, name, getattr(config, name))
        for name, value in changes.items():
            setattr(self, name, value)


def matrix(roll, pitch, heading):
    """From the aircraft to the outside, for angles in degrees."""
    r, p, h = radians(roll), radians(pitch), radians(heading)
    return (
        (cos(p) * cos(h), sin(r) * sin(p) * cos(h) - cos(r) * sin(h), cos(r) * sin(p) * cos(h) + sin(r) * sin(h)),
        (cos(p) * sin(h), sin(r) * sin(p) * sin(h) + cos(r) * cos(h), cos(r) * sin(p) * sin(h) - sin(r) * cos(h)),
        (-sin(p), sin(r) * cos(p), cos(r) * cos(p)),
    )


def into_aircraft(m, vector):
    return [sum([m[i][j] * vector[i] for i in range(3)]) for j in range(3)]


def field_in_aircraft(m, lat, lon):
    angle = radians(declination(lat, lon))
    return into_aircraft(m, (0.5 * cos(DIP) * cos(angle), 0.5 * cos(DIP) * sin(angle), 0.5 * sin(DIP)))


def nmea_angle(value, digits, halves):
    whole = int(abs(value))
    return '{:0{}d}{:08.5f},{}'.format(whole, digits, (abs(value) - whole) * 60, halves[value < 0])


def bmp280(hpa, more=0):
    """The bytes for this pressure at 25 degrees, with the numbers of the simulated chip."""
    warm = (519888 << 4).to_bytes(3, 'big')
    low, high = 0, (1 << 20) - 1
    while low < high:  # A smaller number is a higher pressure.
        middle = (low + high) // 2
        if sensors.pressure((middle << 4).to_bytes(3, 'big') + warm, sensors.SIMULATED_BMP280) > hpa:
            low = middle + 1
        else:
            high = middle
    return ((low + more) << 4).to_bytes(3, 'big') + warm


class Chips:
    """The bytes that the sensors would send. The last bit always moves, like in a real sensor."""

    def __init__(self):
        self.shake = 0

    def _shake(self):
        self.shake ^= 1
        return self.shake

    def imu(self, force, rates=(0, 0, 0)):
        """Force in m/s2 and rates in radians per second, forward, right and down."""
        counts = [round(sign * f / GRAVITY * 2048) for f, sign in zip(force, (1, -1, -1))]
        counts += [round(sign * degrees(w) * 16.384) for w, sign in zip(rates, (1, -1, -1))]
        counts[2] += self._shake()
        return struct.pack('>hhhhhh', *counts)

    def compass(self, field):
        x, y, z = field
        return struct.pack('>hhh', round(x * 1100), round(-z * 980) + self._shake(), round(-y * 1100))

    def baro(self, altitude):
        hpa = 1013.25 * (1 - altitude / 44330.8) ** (1 / 0.190263)
        return bmp280(hpa, self._shake())

    def airspeed(self, knots, zero_pa=0):
        pascal = 101325 * ((1 + 0.2 * (knots / 661.479) ** 2) ** 3.5 - 1) + zero_pa
        count = round(1638.3 + 13106.4 * (pascal / (5 * 6894.757) + 1) / 2) + self._shake()
        return struct.pack('>HH', count, 0)

    def height(self, metres):
        return struct.pack('<HH', 0, 20) if metres is None else struct.pack('<HH', round(metres * 100), 900)


def gps_lines(lat, lon, altitude, speed, course, seconds=0.0):
    at = '1905{:06.3f}'.format(seconds % 60)
    place = nmea_angle(lat, 2, 'NS') + ',' + nmea_angle(lon, 3, 'EW')
    return (
        link.sentence('GNRMC', at, 'A', place, speed, course, '271226,,,A'),
        link.sentence('GNGGA', at, place, 1, 12, 0.8, '{:.1f}'.format(altitude), 'M,23.7,M,,'),
    )


CONTROL_NAMES = ('throttle', 'aileron', 'elevator', 'rudder', 'gear', 'flaps', 'brakes')


class Bench:
    """An App with a fake port, clock, button, display and aircraft, which flies level at a steady speed."""

    LAT, LON = 56.9236, 23.9711
    # Milliseconds between two samples, and how many of them until the next is due
    PERIODS = {'imu': 20, 'compass': 70, 'baro': 40, 'airspeed': 50, 'height': 50, 'gps': 100}

    def __init__(self, settings=None, sources=None, servos=None):
        self.now = 0
        self.pressed = False
        self.port = Port()
        settings = settings or Settings()
        self.app = App(self.port, Screen(), lambda: self.pressed, settings, sources, servos, lambda: self.now)
        self.altitude = 3000
        self.lat, self.lon = self.LAT, self.LON
        self.course = 90  # None for a receiver that shows no direction
        self.heading = 90
        self.airspeed = None
        self.height = None  # Above the ground
        self.missing = ()  # Sensors that send nothing
        self.chips = Chips()
        self.numbers = dict([(name, 0) for name in sensors.NAMES])

    def sample(self, name, speed):
        m = matrix(0, 0, self.heading)
        if name == 'imu':
            return self.chips.imu((0, 0, -GRAVITY))
        elif name == 'compass':
            return self.chips.compass(field_in_aircraft(m, self.lat, self.lon))
        elif name == 'baro':
            return self.chips.baro(self.altitude)
        elif name == 'airspeed':
            return self.chips.airspeed(expected_airspeed(speed, self.altitude) if self.airspeed is None else self.airspeed)
        return self.chips.height(self.height)

    def feed(self, name, speed):
        if name == 'gps':
            # The bench has no delay, so the receiver tells where the aircraft was.
            back = -speed * 0.514444 * config.GPS_DELAY_MS / 1000 if self.course is not None else 0
            lines = gps_lines(*self.moved(back), self.altitude, speed, self.course, self.now / 1000)
            self.port.incoming += b''.join(lines)
        else:
            self.numbers[name] += 1
            self.port.incoming += link.pack(sensors.NAMES.index(name), self.numbers[name], self.sample(name, speed))

    def moved(self, metres):
        course = radians(self.course or 0)
        return (
            self.lat + metres * cos(course) / 111195,
            self.lon + metres * sin(course) / 111195 / cos(radians(self.lat)),
        )

    def request(self, *fields):
        self.port.incoming += link.sentence(*fields)

    def reports(self, name):
        """The fields of the lines with this name that the board sent."""
        found = [line for line in self.port.sent if line.startswith(b'$' + name)]
        assert all(gps.checksum_ok(line.strip()) for line in found)
        return [line.decode().split('*')[0].split(',')[1:] for line in found]

    def run(self, ms, speed=None):
        for _ in range(ms // 10):
            self.now += 10
            if speed is not None:
                if self.course is not None:
                    self.lat, self.lon = self.moved(speed * 0.514444 * 0.01)
                for name, period in self.PERIODS.items():
                    if self.now % period < 10 and name not in self.missing:
                        self.feed(name, speed)
            self.app.step()

    def press(self, ms, speed=None):
        self.pressed = True
        self.run(ms, speed)
        self.pressed = False
        self.run(10)

    def engage(self, speed):
        self.run(4000, speed)
        self.press(1100, speed)
        assert self.app.pilot.on

    def moves(self):
        """All controls that the board sent, as (number of the last motion message, dictionary)."""
        found = []
        for line in self.port.sent:
            if line[:1] == b'#':
                kind, _, data = link.unpack(line)
                assert kind == link.CONTROLS
                seen, *values = struct.unpack('<BhhhhBBB', data)
                values = [v / 10000 for v in values[:4]] + [None if v == 255 else v / 200 for v in values[4:]]
                found.append((seen, dict(zip(CONTROL_NAMES, values))))
        return found

    def sent(self, name):
        return [controls[name] for _, controls in self.moves()]


def test_reader_joins_chunks_and_drops_long_lines():
    r = link.LineReader()
    assert r.feed(b'ab') == []
    assert r.feed(b'c\r\nde\n') == [b'abc', b'de']
    assert r.feed(b'x' * 500 + b'\nok\n') == [b'ok']


def test_requests():
    def parse(line):
        return link.parse_request(with_checksum(line))

    assert parse(b'$EXGET') == ('get',)
    assert parse(b'$EXSET,KP,0.5') == ('set', 'KP', 0.5)
    assert parse(b'$EXSET,TARGET_SPEED_KT,') == ('set', 'TARGET_SPEED_KT', None)
    assert parse(b'$EXWPT,1,2,56.5,-21.25,') == ('waypoint', 1, 2, (56.5, -21.25, None))
    assert parse(b'$EXWPT,2,2,56.5,21.25,900') == ('waypoint', 2, 2, (56.5, 21.25, 900))
    assert link.parse_request(link.NO_WAYPOINTS.strip()) == ('waypoint', 0, 0, None)
    assert link.parse_request(link.runway_line('A', None).strip()) == ('runway', 'A', None)
    kind, letter, runway = link.parse_request(link.runway_line('D', config.DEPARTURE).strip())
    assert (kind, letter, runway[0]) == ('runway', 'D', config.DEPARTURE[0])
    assert all(abs(a - b) < 1e-4 for a, b in zip(runway[1:], config.DEPARTURE[1:]))


def test_damaged_requests_are_ignored():
    bad = (b'$', b'$EXRWY,X,,,,,,,', b'$EXRWY,D,A 1,1,1,0,1,1,0', b'$EXRWY,D,A 1,1,1,0,x,1,0', b'$EXWPT,0,1,1,1,',
           b'$EXSET,KP,x', b'$EXSET,KP,inf', b'$EXSET', b'$EXWPT,3,2,1,1,', b'$EXWPT,1,1,91,1,', b'$\xff\xfe,1')
    for line in bad:
        assert link.parse_request(with_checksum(line)) is None, line
    for line in (b'$EXGET', b'$EXGET*00', b'$EXGET*', b'$EXGET*zz'):
        assert link.parse_request(line) is None, line


def test_fast_messages():
    line = link.pack(3, 258, b'\x03\n#\r')
    assert line[:1] == b'#' and line[-1:] == b'\n' and b'\x03' not in line and b'\n' not in line[:-1]
    assert link.unpack(line.strip()) == (3, 2, b'\x03\n#\r')
    assert link.unpack(link.pack(32, 0).strip()) == (32, 0, b'')
    # Changed, cut short or empty
    for i in range(1, len(line) - 1):
        damaged = line[:i] + (b'A' if line[i:i + 1] != b'A' else b'B') + line[i + 1:]
        assert link.unpack(damaged.strip()) is None, i
        assert link.unpack(line[:i]) is None, i


def test_receiver_puts_two_sentences_together():
    r = gps.Receiver()
    assert not r.read(with_checksum(RMC)) and r.read(with_checksum(GGA))
    assert r.lat[0] == 56 and abs(r.lat[1] - 55.416) < 1e-3 and r.lon[0] == 23 and abs(r.lon[1] - 58.266) < 1e-3
    assert abs(r.altitude_m - 30.48) < 1e-3 and abs(r.north) < 1e-5 and abs(r.east - 5.14444) < 1e-4
    assert r.time == '19:05:18'
    # South and west, in the other order, without a course
    lines = gps_lines(-33.5, -70.25, 500, 0, None, 1)
    assert not r.read(lines[1].strip()) and r.read(lines[0].strip())
    assert [round(v, 3) for v in r.lat + r.lon] == [-33, -30, -70, -15] and (r.north, r.east) == (0, 0)


def test_receiver_ignores_what_it_cannot_use():
    r = gps.Receiver()
    bad = (b'$GPGGA', b'$GPGGA,1,x,N,y,E', b'$GNRMC,190518,V,,,,,0,0,,', b'$GPGSV,1,2,3', b'$GPGGA,190518,,,,,0,,,,,,,',
           b'$GNRMC,190518,A,1,N,1,E,nan,0,')
    for line in bad:
        assert not r.read(with_checksum(line)), line
    assert not r.read(GGA[:-1] + b'0')
    assert r.lat is None and r.time is None


def test_bytes_of_the_sensors():
    chips = Chips()
    force, rates = sensors.motion(chips.imu((1, 2, -9.8), (0.1, -0.2, 0.3)))
    for found, expected in zip(sensors.to_aircraft((1, -2, -3), *force), (1, 2, -9.8)):
        assert abs(found - expected) < 0.01
    for found, expected in zip(sensors.to_aircraft((1, -2, -3), *rates), (0.1, -0.2, 0.3)):
        assert abs(found - expected) < 0.002
    assert sensors.to_aircraft((-2, 1, 3), 5, 6, 7) == [-6, 5, 7]
    field = sensors.to_aircraft((1, -2, -3), *sensors.field(chips.compass((0.1, -0.2, 0.4))))
    assert all(abs(a - b) < 0.003 for a, b in zip(field, (0.1, -0.2, 0.4)))
    assert abs(sensors.pressure(chips.baro(0), sensors.SIMULATED_BMP280) - 1013.25) < 0.01
    for knots in (0, 100, 300, 450):
        assert abs(sensors.airspeed(sensors.pitot_pressure(chips.airspeed(knots), 5)) - knots) < (15 if knots == 0 else 1)
    assert sensors.pitot_pressure(b'\x80\x00\x00\x00', 5) is None  # Old data
    assert abs(sensors.ground_distance(chips.height(12.34), 100) - 12.34) < 0.01
    assert sensors.ground_distance(chips.height(None), 100) is None
    assert sensors.ground_distance(struct.pack('<HH', 500, 65535), 100) is None  # Blinded by the sun
    # The example in the data sheet of the BMP280
    example = (415148 << 4).to_bytes(3, 'big') + (519888 << 4).to_bytes(3, 'big')
    assert abs(sensors.pressure(example, sensors.SIMULATED_BMP280) - 1006.5327) < 0.002


def test_mailbox_counts_lost_messages():
    m = sensors.Mailbox(0.02)
    for number in (254, 255, 2):
        m.put(number, b'')
    seconds = []
    while m.take() is not None:
        seconds.append(round(m.seconds, 3))
    assert seconds == [0.02, 0.02, 0.06] and m.lost == 2 and m.number == 2
    m.put(150, b'')  # The app started again.
    m.take()
    assert m.lost == 2


def test_declination():
    for lat, lon, expected in ((56.92, 23.97, 9), (0, 0, -4), (60, -150, 14), (-34, -58, -10)):
        assert abs(declination(lat, lon) - expected) < 2, (lat, lon, declination(lat, lon))


def energy_hold(speed=500, altitude=3000, target_kt=None, target_m=None, **changes):
    hold = EnergyHold(Settings(**changes))
    hold.engage(speed, altitude, target_kt, target_m)
    return hold


def test_throttle_stays_in_range_and_does_not_wind_up():
    hold = energy_hold(200, target_kt=200, KP=0.01, KI=0.1, KD=0, MIN_THROTTLE=0.0)
    for _ in range(1000):
        hold.update(100, 3000, 0.25)
        assert 0 <= hold.throttle <= 1
    assert hold.throttle == 1.0
    for _ in range(20):
        hold.update(260, 3000, 0.25)
    assert hold.throttle == 0.0


def test_hold_reaches_target_speed():
    # A simple aircraft: thrust speeds it up, drag slows it down.
    b = Bench()
    speed = 400.0
    b.engage(speed)
    assert b.app.energy.target_kt == config.TARGET_SPEED_KT
    for i in range(1200):
        b.run(250, speed)
        speed += (b.app.energy.throttle * 800 - speed) * 0.25 / 10
        b.port.sent.clear()
        assert i < 1000 or abs(speed - config.TARGET_SPEED_KT) < 10, speed


def test_hold_can_keep_current_speed_and_height():
    hold = energy_hold(321, 1234)
    assert hold.target_kt == 321 and hold.target_m == 1234


def test_throttle_floor():
    b = Bench()
    b.engage(400)
    b.run(20000, 900)
    assert b.app.energy.throttle == config.MIN_THROTTLE


def test_nothing_is_sent_until_engaged():
    b = Bench()
    b.press(1100)
    assert not b.app.energy.engaged
    b.run(500)
    assert b.reports(b'EXMSG') == [['Wait for attitude; position and speed']]
    b.run(3000, 200)
    assert not b.moves() and b.reports(b'EXSTA') and b.reports(b'EXEST')


def test_short_press_changes_screen_and_long_press_switches_hold():
    b = Bench()
    b.run(4000, 400)
    seen = []
    for _ in range(4):
        b.press(100, 400)
        seen.append(b.app.screen)
    assert seen == [1, 2, 0, 1] and not b.app.energy.engaged
    b.press(3000, 400)
    assert b.app.energy.engaged and b.app.screen == 1
    b.press(1100, 400)
    assert not b.app.energy.engaged


def test_controls_follow_the_motion_sensor():
    b = Bench()
    b.engage(200)
    b.port.sent.clear()
    b.run(6000, 200)
    moves = b.moves()
    assert 148 <= len(moves) <= 151, len(moves)
    # Each tells which motion message it answers. That is always the latest, so there is no delay.
    assert all((b - a) & 255 == 2 for (a, _), (b, _) in zip(moves, moves[1:]))
    assert moves[-1][0] == b.numbers['imu'] & 255 or moves[-1][0] == b.numbers['imu'] - 1 & 255


def test_lost_data_releases_hold():
    b = Bench()
    b.engage(200)
    b.run(3000)
    assert not b.app.link_ok and not b.app.energy.engaged
    b.port.sent.clear()
    b.run(3000, 200)
    assert b.app.link_ok and not b.app.energy.engaged and not b.moves()


def test_release_centres_the_ailerons():
    b = Bench()
    b.engage(200)
    b.press(1100, 200)
    assert not b.app.energy.engaged and b.sent('aileron')[-1] == 0
    b.engage(200)
    b.run(3000)
    assert not b.app.energy.engaged and b.sent('aileron')[-1] == 0


def test_only_motion_and_gps_are_needed():
    for missing in sensors.NAMES:
        b = Bench()
        b.missing = (missing,)
        b.run(4000, 400)
        b.press(1100, 400)
        needed = missing in ('imu', 'gps')
        assert b.app.pilot.on != needed, missing
        b.missing = ()
        if needed:
            b.engage(400)
        b.missing = (missing,)
        b.run(3000, 400)
        assert b.app.pilot.on != needed, missing
        # The app hears about it.
        faults = b.reports(b'EXEST')[-1][-2]
        assert faults[sensors.NAMES.index(missing)] == '1', (missing, faults)
        assert b.reports(b'EXSTA')[-1][0] == ('0' if needed else '1')


def test_a_sensor_that_repeats_itself_has_failed():
    b = Bench()
    b.engage(400)
    good = b.app.sensors.faults(b.now)
    b.chips._shake = lambda: 0
    b.run(5000, 400)
    # The laser says that it sees no ground, again and again, which is right.
    assert good == '000000' and b.app.sensors.faults(b.now) == '111100' and not b.app.pilot.on


def test_bearing_and_turn():
    for args, expected in (
            ((56, 24, 57, 24), 0), ((58, 24, 57, 24), 180), ((0, 10, 0, 11), 90), ((0, 11, 0, 10), 270),
            ((0, 179.5, 0, -179.5), 90),  # across the date line
            ((51.4775, -0.4614, 56.92361, 23.97111), 59.47)):  # London Heathrow to Riga
        assert abs(turn(bearing(*args), expected)) < 0.3, (args, bearing(*args))
    assert turn(350, 10) == 20 and turn(10, 350) == -20


def guidance():
    return LineGuidance(config.L1_PERIOD, config.L1_DAMPING, config.MAX_BANK)


def test_bank_sign_and_limits():
    g = guidance()
    north = (56, 24), (58, 24)  # a line due north
    assert abs(g.bank(57, 24, 0, FAST, *north)) < 0.1
    assert g.bank(57, 23.99, 0, FAST, *north) > 1  # left of the line, so bank to the right
    assert g.bank(57, 24.01, 0, FAST, *north) < -1
    assert g.bank(57, 24, 350, FAST, *north) > 1 and g.bank(57, 24, 10, FAST, *north) < -1
    assert g.bank(57, 24, 200, FAST, *north) == config.MAX_BANK  # shortest way round
    assert g.bank(57, 24, 160, FAST, *north) == -config.MAX_BANK
    # Far to the side it goes back at 45 degrees.
    assert abs(g.bank(57, 23, 45, FAST, *north)) < 3
    # Without a start it goes straight to the end.
    assert abs(g.bank(57, 24, 0, FAST, None, (58, 24))) < 0.1
    assert g.bank(57, 24, 270, FAST, None, (58, 24)) > 1


# Speed at which a 25 degree bank turns with a radius of 14.5 km.
FAST = 500


def route(*waypoints):
    return Route(waypoints, 25, 1000)


def test_distance():
    assert abs(distance(56, 24, 57, 24) - 111195) < 100
    assert abs(distance(0, 179.5, 0, -179.5) - 111195) < 100  # across the date line
    assert abs(distance(51.4775, -0.4614, 56.92361, 23.97111) - 1689400) < 3000  # London Heathrow to Riga
    assert abs(distance(56.92361, 23.97111, 56.92451, 23.97111) - 100) < 2  # with 32-bit floats too


def test_route_turns_early_for_the_next_leg():
    # Flying north to 57, then east: a right angle needs one turn radius.
    r = route((57, 24, None), (57, 26, None))
    assert not r.update(57 - 16000 / 111195, 24, 0, FAST) and r.index == 0
    assert r.update(57 - 13000 / 111195, 24, 0, FAST) and r.index == 1
    # Half the speed needs a quarter of the distance.
    r = route((57, 24, None), (57, 26, None))
    assert not r.update(57 - 5000 / 111195, 24, 0, FAST / 2)
    assert r.update(57 - 3300 / 111195, 24, 0, FAST / 2)


def test_route_goes_over_a_waypoint_that_needs_no_turn():
    r = route((57, 24, None), (58, 24, None))
    assert not r.update(57 - 1500 / 111195, 24, 0, FAST)
    assert r.update(57 - 900 / 111195, 24, 0, FAST)


def test_route_does_not_leave_a_reversal_earlier_than_one_radius():
    r = route((57, 24, None), (56, 24, None))
    assert not r.update(57 - 16000 / 111195, 24, 0, FAST)
    assert r.update(57 - 13000 / 111195, 24, 0, FAST)


def test_route_allows_for_the_time_to_bank():
    waypoints = ((57, 24, None), (57, 26, None))
    r = Route(waypoints, 25, 1000, 10)  # 2.6 km more than one radius
    assert not r.update(57 - 18000 / 111195, 24, 0, FAST)
    assert r.update(57 - 16500 / 111195, 24, 0, FAST)


def test_route_leaves_a_waypoint_that_was_passed_far_to_the_side():
    r = route((57, 24, None), (58, 24, None))
    r.begin(56, 24)
    assert not r.update(56.9, 25, 0, FAST)
    assert r.update(57.1, 25, 0, FAST)
    assert r.index == 1 and r.start == (57, 24)  # The next line starts at the waypoint.


def test_route_returns_to_the_last_waypoint_after_passing_it():
    r = route((57, 24, None))
    r.begin(56, 24)
    r.update(56.9, 24, 0, FAST)
    assert r.start == (56, 24)
    r.update(57.01, 24, 0, FAST)
    assert r.start is None


def test_route_gives_up_a_waypoint_inside_the_turning_circle():
    # The first waypoint is 20 km to the right, so turning toward it would circle it for ever.
    beside = 20000 / 111195 / 0.5446  # degrees of longitude at 57 north
    r = route((57, 24 + beside, None), (58, 24 + beside, None))
    assert not r.update(57, 24, 45, FAST)  # still getting closer
    assert r.update(57, 24, 0, FAST)
    # One straight behind can be reached by turning round.
    r = route((57, 24, None), (58, 24, None))
    assert not r.update(57 + 20000 / 111195, 24, 0, FAST)


def test_route_stays_at_the_last_waypoint():
    r = route((57, 24, None))
    for heading in (0, 90, 180):
        assert not r.update(57, 24, heading, FAST) and r.waypoint()[:2] == (57, 24)


def test_route_keeps_the_last_height_given():
    r = route((57, 24, None), (57, 25, 2000), (57, 26, None), (57, 27, 0))
    heights = []
    for r.index in range(4):
        heights.append(r.height())
    assert heights == [None, 2000, 2000, 0]


# The bench flies at 56.9236, 23.9711.
NEAR, EAST, SOUTH = (56.9236, 23.9711, None), (56.9236, 30, 3500), (50, 23.9711, None)


def test_app_steers_and_climbs_to_the_next_waypoint():
    b = Bench(settings=Settings(WAYPOINTS=((56.9236, 20, None), EAST)))
    b.run(4000, 200)
    b.press(1100, 200)
    assert b.app.route.index == 0 and abs(b.app.energy.target_m - 3000) < 1
    b.run(1000, 200)
    assert b.sent('aileron')[-1] != 0  # heading east, and the first waypoint is west
    b = Bench(settings=Settings(WAYPOINTS=(NEAR, EAST)))
    b.engage(250)
    b.run(1000, 250)
    assert b.app.route.index == 1 and b.app.energy.target_m == 3500
    assert abs(b.sent('aileron')[-1]) < 0.05 and b.sent('elevator')[-1] < 0


def test_app_follows_the_route_only_while_holding():
    b = Bench(settings=Settings(WAYPOINTS=(NEAR, EAST, SOUTH)))
    b.run(2000, 200)
    assert b.app.route.index == 0


def test_app_continues_the_route_when_switched_on_again():
    b = Bench(settings=Settings(WAYPOINTS=(NEAR, EAST, SOUTH)))
    b.engage(200)
    b.run(1000, 200)
    b.press(1100, 200)
    b.engage(200)
    assert b.app.route.index == 1 and b.app.energy.target_m == 3500


def test_waypoint_height_comes_before_the_fixed_height():
    b = Bench(settings=Settings(WAYPOINTS=(EAST,), TARGET_ALTITUDE_M=1000))
    b.engage(200)
    assert b.app.energy.target_m == 3500
    b = Bench(settings=Settings(WAYPOINTS=(SOUTH,), TARGET_ALTITUDE_M=1000))
    b.engage(200)
    assert b.app.energy.target_m == 1000


class Aircraft:
    """A point aircraft at 500 kt, with a roll rate per aileron, 0.75 s of delay and wind."""

    def __init__(self, lat, lon, heading, wind_north=0, wind_east=0, roll_rate=60):
        self.lat, self.lon, self.heading, self.roll = lat, lon, heading, 0.0
        self.wind_north, self.wind_east, self.roll_rate = wind_north, wind_east, roll_rate
        self.speed, self.track = 257, heading
        self.ailerons = [0.0] * 3
        self.last = None

    def step(self, bank):
        from math import tan
        aileron = config.AILERON_PER_BANK_ERROR * (bank - self.roll)
        self.ailerons.append(min(config.MAX_AILERON, max(-config.MAX_AILERON, aileron)))
        self.roll += self.ailerons.pop(0) * self.roll_rate * 0.25
        self.heading = (self.heading + 57.3 * 9.81 * tan(radians(self.roll)) / 257 * 0.25) % 360
        north = 257 * cos(radians(self.heading)) + self.wind_north
        east = 257 * sin(radians(self.heading)) + self.wind_east
        self.speed = (north ** 2 + east ** 2) ** 0.5
        self.lat += north * 0.25 / 111195
        self.lon += east * 0.25 / 111195 / cos(radians(self.lat))
        self.track = degrees(atan2(east, north)) % 360


def test_guidance_follows_the_line_in_a_crosswind():
    g = guidance()
    for wind in (-40, 0, 40):  # m/s from the side
        for start in (23.8, 24.0, 24.2):  # up to 12 km beside the line
            a = Aircraft(55, start, 0, wind_east=wind)
            for i in range(4 * 400):
                a.step(g.bank(a.lat, a.lon, a.track, a.speed / 0.5144, (55, 24), (57, 24)))
                assert abs(a.roll) < 35
                off = (a.lon - 24) * 111195 * 0.56
                assert i < 4 * 200 or abs(off) < 60, (wind, start, i, off)


def test_route_flies_past_every_waypoint_in_order():
    """On the route in the settings and on one with sharp turns, with and without wind."""
    sharp = ((57.0, 22.0, None), (57.0, 23.5, None), (56.2, 22.2, None), (57.4, 22.3, None))
    for waypoints in (config.WAYPOINTS, sharp):
        for start in range(0, 360, 60):
            for wind in (0, 40):
                r = Route(waypoints, config.MAX_BANK, config.ARRIVAL_M, config.ROLL_SECONDS)
                g = guidance()
                a = Aircraft(56.0, 21.0, start, wind_north=wind)
                r.begin(a.lat, a.lon)
                closest = [1e9] * len(waypoints)
                for _ in range(4 * 3000):
                    r.update(a.lat, a.lon, a.track, a.speed / 0.5144)
                    a.step(g.bank(a.lat, a.lon, a.track, a.speed / 0.5144, r.start, r.waypoint()))
                    for i, point in enumerate(waypoints):
                        closest[i] = min(closest[i], distance(a.lat, a.lon, *point[:2]))
                    if r.index == len(waypoints) - 1 and closest[-1] < 500:
                        break
                assert r.index == len(waypoints) - 1 and closest[-1] < 500, (start, wind, r.index, closest)
                assert max(closest) < 14500, (start, wind, closest)  # one turn radius


def test_aircraft_stays_near_the_last_waypoint():
    a = Aircraft(56.5, 24, 0)
    r = route((57, 24, None))
    g = guidance()
    r.begin(a.lat, a.lon)
    for i in range(4 * 1500):
        r.update(a.lat, a.lon, a.track, a.speed / 0.5144)
        a.step(g.bank(a.lat, a.lon, a.track, a.speed / 0.5144, r.start, r.waypoint()))
        assert i < 4 * 250 or distance(a.lat, a.lon, 57, 24) < 50000


def test_flight_screen_shows_the_waypoint():
    b = Bench(settings=Settings(WAYPOINTS=(SOUTH, EAST)))
    b.run(500, 200)
    shown = []

    class Recorder:
        def text(self, text, *_):
            shown.append(text)

    dashboard.flight(Recorder(), b.app)
    assert any('WP 1/2 770 KM' in text for text in shown), shown
    assert max(len(text) for text in shown) <= 32


def test_elevator_sign_and_limits():
    for altitude, sign in ((2990, -1), (3010, 1)):  # positive puts the nose down
        hold = energy_hold(altitude=altitude, target_m=3000)
        hold.update(500, altitude, 0.5)
        assert hold.elevator * sign > 0, altitude
    hold = energy_hold()
    hold.update(500, 3000, 0.5)
    assert hold.elevator == 0 and hold.throttle == config.INITIAL_THROTTLE
    hold.update(500, 3010, 0.5)
    assert hold.elevator > 0  # climbing away
    for _ in range(1000):
        hold.update(0, 0, 0.5)
        assert abs(hold.elevator) <= config.MAX_ELEVATOR


def test_height_error_moves_the_throttle_before_the_speed_changes():
    for target, more in ((3100, True), (2900, False)):
        hold = energy_hold(target_m=target)
        hold.update(500, 3000, 0.5)
        assert (hold.throttle > config.INITIAL_THROTTLE) == more


def test_climb_rate_is_limited():
    hold = energy_hold(altitude=1000, target_m=3000)
    altitude = 1000
    for _ in range(40):
        altitude += config.MAX_CLIMB * 0.5
        hold.update(500, altitude, 0.5)
    assert abs(hold.elevator) < 1e-3  # exactly the largest climb
    hold.update(500, altitude + config.MAX_CLIMB, 0.5)
    assert hold.elevator > 0  # twice as fast


def climb_with_weak_engines(speed_lost):
    """The elevator after 30 s of a steady 10 m/s climb that costs speed."""
    hold = energy_hold(altitude=1000, target_m=5000)
    altitude, speed = 1000, 500
    for _ in range(60):
        altitude += 5
        speed -= speed_lost / 60
        hold.update(speed, altitude, 0.5)
    return hold


def test_climb_gives_way_when_the_throttle_is_not_enough():
    hold = climb_with_weak_engines(30)
    assert hold.throttle == 1.0 and hold.elevator > 0  # nose down
    assert abs(climb_with_weak_engines(0).elevator) < 0.01


def test_aircraft_does_not_descend_to_gain_speed():
    hold = energy_hold(400, 3000, 500)
    for _ in range(200):
        hold.update(400, 3000, 0.5)
    assert hold.throttle == 1.0 and abs(hold.elevator) < 1e-6


def test_bunched_flight_data_does_not_kick_the_controls():
    # A delayed set arrives together with the next one, during a steady climb of 10 m/s.
    hold = energy_hold(altitude=1000, target_m=3000)
    altitude = 1000
    for dt in [0.5] * 20 + [0.95, 0.01, 0.54]:
        altitude += 5
        hold.update(500, altitude, dt)
        assert abs(hold.elevator) < 0.05


def test_height_settles_with_an_aircraft_out_of_trim():
    """Flight path follows the pitch, the elevator sets the pitch rate, and commands take 0.5 s."""
    for effect in (30, 60):
        hold = energy_hold()
        altitude, attack, path, elevators = 3000.0, 0.0, 0.0, [0.0]
        for i in range(200 * 10):
            if i % 5 == 0:
                hold.update(500, altitude, 0.5)
                elevators.append(hold.elevator)
                elevators.pop(0)
            # Needs 0.06 of up elevator to fly level.
            attack += ((-elevators[0] - 0.06) * effect - attack) * 0.1 / 0.5
            path += attack * 0.1
            altitude += 257 * path / 57.3 * 0.1
            assert abs(altitude - 3000) < 250, (effect, i, altitude)
            assert i < 1500 or abs(altitude - 3000) < 3, (effect, i, altitude)
        assert abs(hold.elevator + 0.06) < 0.01


def test_app_steers_by_course():
    # Pointing north but drifting east, on a line to the north.
    b = Bench(settings=Settings(WAYPOINTS=((60, 23.9711, None),)))
    b.heading = 0
    b.engage(500)
    b.run(500, 500)
    assert b.app.pilot.bank == -config.MAX_BANK


def test_paused_simulator_does_not_wind_up_the_controls():
    b = Bench()
    b.engage(450)
    b.altitude = 2990
    b.run(1000, 450)
    throttle, elevator = b.app.energy.throttle, b.app.energy.elevator
    for _ in range(60):
        b.port.incoming += link.pack(link.PAUSED, 0)
        b.run(1000)
        b.port.sent.clear()
    assert b.app.energy.engaged and (b.app.energy.throttle, b.app.energy.elevator) == (throttle, elevator)
    b.run(500, 450)
    assert b.app.energy.engaged and b.app.energy.throttle != throttle


def test_app_reads_and_changes_settings():
    b = Bench(settings=Settings())
    b.run(500, 400)
    b.request('EXGET')
    b.run(1000, 400)
    assert b.reports(b'EXVER') == [[str(link.VERSION), 'T38', '5'] + list(sensors.NAMES)]
    values = {name: fields for name, *fields in b.reports(b'EXPAR')}
    assert sorted(values) == sorted(name for name, _, _ in LIMITS)
    assert values['TARGET_SPEED_KT'] == ['500', '30', '1000', '1', '500'] and values['TARGET_ALTITUDE_M'][0] == ''
    assert values['KP'] == ['0.05', '0', '1', '0', '0.05']
    assert len(b.reports(b'EXWPT')) == len(config.WAYPOINTS)

    b.engage(400)
    for name, value in (('KP', 0.4), ('L1_PERIOD', 50), ('MAX_BANK', 15), ('TARGET_SPEED_KT', 420), ('MAX_CLIMB', 5)):
        b.request('EXSET', name, value)
    b.run(200, 400)
    app = b.app
    assert (app.energy.kp, app.pilot.guidance.period, app.pilot.guidance.max_bank, app.route.max_bank) == (0.4, 50, 15, 15)
    assert app.energy.target_kt == 420 and app.energy.engaged
    assert b.reports(b'EXPAR')[-1][:2] == ['MAX_CLIMB', '5'] and b.reports(b'EXPAR')[-1][-1] == '10'


def test_settings_are_within_their_own_limits():
    for name, _, _ in LIMITS:
        assert allowed(name, getattr(config, name)), name


def test_settings_of_both_aircraft_are_complete_and_within_the_limits():
    both = {name for name in dir(t38) if not name.startswith('_')}
    assert both == {name for name in dir(f35_foam) if not name.startswith('_')}
    for aircraft in (t38, f35_foam):
        for name, _, _ in LIMITS:
            assert name not in both or allowed(name, getattr(aircraft, name)), (aircraft.AIRCRAFT, name)


def test_app_refuses_settings_outside_the_limits():
    b = Bench(settings=Settings())
    b.run(500, 400)
    for name, value in (('KP', 5), ('KP', -1), ('KP', None), ('MAX_BANK', 90), ('WAYPOINTS', 1), ('nothing', 1)):
        b.request('EXSET', name, value)
    b.run(500, 400)
    assert b.app.config.KP == config.KP and b.app.config.WAYPOINTS == config.WAYPOINTS
    # The app hears the value that still applies.
    assert [r[:2] for r in b.reports(b'EXPAR')] == [['KP', '0.05']] * 3 + [['MAX_BANK', '25']]


def test_app_takes_a_new_route_in_flight():
    b = Bench(settings=Settings())
    b.engage(400)
    old = b.app.route.waypoints
    b.request('EXWPT', 1, 2, 57.5, 24.5, 3200)
    b.run(200, 400)
    assert b.app.route.waypoints == old  # Not complete yet
    b.request('EXWPT', 2, 2, 58, 25, None)
    b.run(200, 400)
    assert b.app.route.waypoints == ((57.5, 24.5, 3200), (58, 25, None))
    assert b.app.route.index == 0 and b.app.route.start is not None and b.app.energy.target_m == 3200
    assert b.reports(b'EXWPT') == [['1', '2', '57.50000', '24.50000', '3200'], ['2', '2', '58.00000', '25.00000', '']]
    # One line is lost, so the route stays.
    b.request('EXWPT', 1, 3, 1, 1, None)
    b.request('EXWPT', 3, 3, 1, 1, None)
    b.run(200, 400)
    assert len(b.app.route.waypoints) == 2


def test_app_reports_its_state():
    b = Bench()
    b.run(4000, 400)
    on, low, speed, height, bank, number, count = b.reports(b'EXSTA')[-1][:7]
    assert (on, low, speed, height, bank, number, count) == ('0', '0', '', '', '', '1', str(len(config.WAYPOINTS)))
    roll, pitch, heading, altitude, speed, airspeed, height, lat, lon, faults, lost = b.reports(b'EXEST')[-1]
    assert abs(float(roll)) < 0.5 and abs(float(pitch)) < 0.5 and abs(turn(float(heading), 90)) < 1
    assert abs(float(altitude) - 3000) < 1 and abs(float(speed) - 400) < 1 and height == ''
    assert abs(float(airspeed) - expected_airspeed(400, 3000)) < 3
    assert lat[:5] == '5655.' and len(lat) == 11 and lon[:5] == '2359.' and (faults, lost) == ('000000', '0')
    b.engage(400)
    b.run(1000, 400)
    on, _, speed, height = b.reports(b'EXSTA')[-1][:4]
    assert (on, speed) == ('1', '500') and abs(float(height) - 3000) < 1


def test_low_airspeed_trades_height_for_speed():
    b = Bench()
    b.altitude = 100
    b.engage(200)
    b.airspeed = config.MIN_AIRSPEED_KT - 5
    b.run(1000, 200)
    assert b.app.energy.low_speed and b.app.energy.throttle == 1 and b.sent('elevator')[-1] > 0.05  # nose down
    b.airspeed = config.MIN_AIRSPEED_KT * 1.05
    b.run(500, 200)
    assert b.app.energy.low_speed  # until it is a tenth faster
    b.airspeed = config.MIN_AIRSPEED_KT * 1.11
    b.run(500, 200)
    assert not b.app.energy.low_speed
    # Without the sensor the speed over the ground has to do.
    b.airspeed = config.MIN_AIRSPEED_KT - 5
    b.run(500, 200)
    b.missing = ('airspeed',)
    b.run(2500, 200)
    assert b.app.energy.engaged and b.app.telemetry.airspeed_kt is None and not b.app.energy.low_speed


def test_app_holds_the_height_at_engaging():
    b = Bench(settings=Settings(WAYPOINTS=(SOUTH,)))
    b.altitude = 2500
    b.engage(500)
    assert abs(b.app.energy.target_m - 2500) < 1
    b.run(1000, 500)
    assert b.moves() and max(abs(e) for e in b.sent('elevator')) < 0.01, b.sent('elevator')
    b.altitude = 2480
    b.run(4000, 500)
    assert b.sent('elevator')[-1] < 0
    b.press(1100, 500)
    b.altitude = 2430
    b.run(6000, 500)
    b.engage(500)
    assert abs(b.app.energy.target_m - 2430) < 3


def test_release_leaves_the_steady_elevator():
    b = Bench()
    b.engage(500)
    b.altitude = 2950
    b.run(5000, 500)
    b.run(3000)  # flight data stops
    steady = b.app.energy.elevator
    assert not b.app.energy.engaged and steady < 0
    assert abs(b.sent('elevator')[-1] - steady) < 1e-3
    assert steady > b.sent('elevator')[-2]  # without the correction for the height error
    b.port.sent.clear()
    b.run(2000, 500)
    assert not b.moves()


def test_all_screens_draw_with_and_without_data():
    b = Bench()
    for _ in dashboard.SCREENS:
        b.run(200)
        assert any(b.app.display.buffer)
        b.press(50)
    b.run(4000, 400)
    for _ in dashboard.SCREENS:
        b.run(500, 400)
        b.press(50, 400)
    assert abs(b.app.sensors.magnetic - 80) < 5  # Heading east, so magnetic north is a little less than 90 to the left.


class Source:
    """A real sensor: a function that gives its next bytes, or None."""

    seconds = 0.02

    def __init__(self, take):
        self.take = take


def test_real_and_simulated_sensors_together():
    chips = Chips()
    broken = [False]

    def take():
        if broken[0]:
            raise OSError(5)
        m = matrix(0, 0, 90)
        x, y, z = field_in_aircraft(m, Bench.LAT, Bench.LON)
        # Mounted the other way round, with some iron nearby
        return chips.compass((-x + 0.1, -y, z))

    settings = Settings(COMPASS_AXES=(-1, 2, -3), COMPASS_OFFSET=(0.1, 0, 0), SENSORS=dict(config.SENSORS, compass='board'))
    b = Bench(settings, {'compass': Source(take)})
    b.missing = ('compass',)
    b.engage(200)
    b.request('EXGET')
    b.run(500, 200)
    assert b.reports(b'EXVER')[0] == [str(link.VERSION), 'T38', '5', 'imu', 'baro', 'airspeed', 'height', 'gps']
    assert abs(turn(b.app.telemetry.heading, 90)) < 1, b.app.telemetry.heading
    # What the app sends for a real sensor is ignored, and a loose wire stops nothing.
    b.heading, b.missing = 180, ()
    b.run(3000, 200)
    assert abs(turn(b.app.telemetry.heading, 90)) < 1
    broken[0] = True
    b.run(3000, 200)
    assert b.app.pilot.on and b.app.sensors.faults(b.now)[1] == '1'


def test_controls_go_to_real_servos():
    class Servos:
        def __init__(self):
            self.throttle = []

        def write(self, controls):
            self.throttle.append(controls.throttle)

    servos = Servos()
    b = Bench(servos=servos)
    b.engage(200)
    b.run(1000, 200)
    assert len(servos.throttle) > 20 and servos.throttle[-1] > 0.2 and not b.moves()


class Truth:
    """An aircraft that flies along made up curves, and what its sensors would send to an estimator."""

    def __init__(self, bias=(0, 0, 0), heading=40, speed=100, gps_delay=0.12):
        self.e = Estimator(gps_delay)
        self.state = FlightState()
        self.bias = bias
        self.roll = self.pitch = 0.0
        self.heading, self.speed = heading, speed
        self.north = self.east = 0.0
        self.up = 1000.0
        self.t = 0.0
        self.old = []
        self.velocity = self._velocity()
        self.steps = 0
        self.compass = self.gps = self.baro = True

    def _velocity(self):
        h, p = radians(self.heading), radians(self.pitch)
        return self.speed * cos(p) * cos(h), self.speed * cos(p) * sin(h), -self.speed * sin(p)

    def step(self, roll_rate=0, pitch_rate=0, acceleration=0, turn_rate=None):
        """The rates are in degrees per second. The aircraft turns as its bank wants."""
        dt = 0.02
        before = self.velocity
        rp, rr = radians(self.pitch), radians(self.roll)
        if turn_rate is None:
            turn_rate = degrees(GRAVITY * sin(rr) / cos(rr) / max(self.speed, 1)) if self.speed > 10 else 0
        self.roll += roll_rate * dt
        self.pitch += pitch_rate * dt
        self.heading = (self.heading + turn_rate * dt) % 360
        self.speed += acceleration * dt
        self.velocity = self._velocity()
        rates = (
            radians(roll_rate - turn_rate * sin(rp)),
            radians(pitch_rate * cos(rr) + turn_rate * sin(rr) * cos(rp)),
            radians(-pitch_rate * sin(rr) + turn_rate * cos(rr) * cos(rp)),
        )
        force = [(a - b) / dt for a, b in zip(self.velocity, before)]
        force[2] -= GRAVITY
        m = matrix(self.roll, self.pitch, self.heading)
        self.north += self.velocity[0] * dt
        self.east += self.velocity[1] * dt
        self.up -= self.velocity[2] * dt
        self.steps += 1
        self.old.append((self.north, self.east, self.up, self.velocity))
        if len(self.old) > 7:
            self.old.pop(0)
        self.e.motion(dt, *([r + b for r, b in zip(rates, self.bias)] + into_aircraft(m, force)))
        lat, lon = self.place(self.north, self.east)
        if self.compass and self.steps % 3 == 0:
            self.e.compass(*field_in_aircraft(m, lat, lon))
        if self.baro and self.steps % 2 == 0:
            self.e.pressure(1013.25 * (1 - self.up / 44330.8) ** (1 / 0.190263))
        if self.gps and self.steps % 5 == 0:
            north, east, up, velocity = self.old[0]
            lat, lon = self.place(north, east)
            self.e.fix(split(lat), split(lon), up, velocity[0], velocity[1])
        self.e.publish(self.state)

    def place(self, north, east):
        lat = 56.9 + north / 111120
        return lat, 24 + east / 111120 / cos(radians(lat))

    def fly(self, seconds, **rates):
        worst = 0
        for _ in range(round(seconds * 50)):
            self.step(**rates)
            worst = max(worst, *self.off())
        return worst

    def off(self):
        """How far roll, pitch and heading are off, in degrees."""
        s = self.state
        if s.heading is None:
            return 0, 0, 180
        return abs(s.roll - self.roll), abs(s.pitch - self.pitch), abs(turn(s.heading, self.heading))


def split(value):
    return [int(value), (value - int(value)) * 60]


def test_estimator_follows_turns_and_climbs():
    a = Truth()
    a.fly(5)
    assert max(a.off()) < 0.5, a.off()
    for rates in ({'roll_rate': 20}, {}, {'roll_rate': -20}, {'pitch_rate': 5}, {}, {'pitch_rate': -5}, {'acceleration': 5}):
        assert a.fly(1.5 if rates else 30, **rates) < 1.5, (rates, a.off())
    s = a.state
    lat, lon = a.place(a.north, a.east)
    assert abs(s.altitude_m - a.up) < 2 and abs(s.speed_kt * 0.514444 - a.speed) < 0.5
    assert distance(lat, lon, s.lat[0] + s.lat[1] / 60, s.lon[0] + s.lon[1] / 60) < 10


def test_estimator_learns_the_error_of_the_gyroscope():
    a = Truth(bias=(0.008, -0.008, 0.008))  # Half a degree per second
    a.fly(120)
    assert max(a.off()) < 1, a.off()
    assert all(abs(found - true) < 0.002 for found, true in zip(a.e.bias, a.bias)), a.e.bias


def test_estimator_starts_on_the_ground_and_in_a_dive():
    a = Truth(speed=0, heading=300)
    a.fly(4)
    assert max(a.off()) < 0.5 and a.e.ready
    a = Truth(heading=200)
    a.pitch, a.roll = -20, 30
    a.velocity = a._velocity()
    a.fly(40)
    assert max(a.off()) < 6, a.off()


def test_estimator_does_without_each_sensor():
    for name, seconds, worst in (('compass', 60, 3), ('baro', 60, 1), ('gps', 20, 3)):
        a = Truth()
        a.fly(20)
        setattr(a, name, False)
        a.fly(seconds)
        assert max(a.off()) < worst, (name, a.off())
        assert abs(a.state.altitude_m - a.up) < 5, name


def test_estimator_takes_a_jump_to_another_place():
    a = Truth()
    a.fly(10)
    a.north, a.up, a.heading, a.speed = 50000, 3000, 250, 150
    a.velocity = a._velocity()
    a.old.clear()
    a.fly(15)
    s = a.state
    lat, _ = a.place(a.north, a.east)
    assert abs(s.lat[0] + s.lat[1] / 60 - lat) < 2e-4 and abs(s.altitude_m - a.up) < 3 and max(a.off()) < 3, a.off()


def test_estimator_crosses_the_date_line_and_the_equator():
    e, state = Estimator(0), FlightState()
    chips = 0, 0, 0, 0, 0, -GRAVITY
    for _ in range(20):
        e.motion(0.02, *chips)
    e.fix([0, -0.01], [179, 59.99], 0, 50, 50)
    for _ in range(100):
        e.motion(0.02, *chips)
        e.publish(state)
    assert state.lat[2] == 'N' and state.lat[0] == 0 and 0.03 < state.lat[1] < 0.06, state.lat
    assert state.lon[2] == 'W' and state.lon[0] == 179 and 59.9 < state.lon[1] < 60, state.lon


def angle(value, halves):
    """The way the board writes a position."""
    half = halves[value < 0]
    value = abs(value)
    return int(value), (value - int(value)) * 60, half


def test_runway_geometry():
    r = Runway('A', 56.9, 23.9, 10, 56.92, 23.9, 30)  # Due north
    assert abs(r.length - 2224) < 2 and turn(r.course, 0) < 0.01
    along, right = r.locate(angle(56.91, 'NS'), angle(23.901, 'EW'))
    assert abs(along - 1112) < 2 and abs(right - 60.7) < 1
    assert abs(r.height(1112) - 20) < 0.1 and r.height(-500) == 10 and r.height(9000) == 30
    # There and back, also in the other hemispheres and across the date line.
    for ends in ((56.93, 23.97, 0, 56.91, 23.96, 0), (-33.9, -70.8, 0, -33.95, -70.79, 0), (-17, 179.99, 0, -17, -179.99, 0)):
        r = Runway('A', *ends)
        along, right = r.place(*r.point(-8000, 300))
        assert abs(along + 8000) < 10 and abs(right - 300) < 10, (ends, along, right)


def test_runway_is_exact_enough_for_a_landing_with_32_bit_floats():
    r = Runway('A', 56.935069, 23.973075, 10, 56.912256, 23.969311, 10)
    # One ten thousandth of a minute to the east, about 0.1 m
    here = r.locate((56, 55.4160, 'N'), (23, 58.2660, 'E'))
    there = r.locate((56, 55.4160, 'N'), (23, 58.2670, 'E'))
    assert abs((here[1] - there[1]) - 1.01) < 0.1, (here, there)


FROM = ('AAAA 09', 56, 21, 20, 56, 21.04, 20)  # 2.5 km to the east
TO = ('BBBB 36', 56.3, 21.6, 50, 56.3225, 21.6, 50)  # 2.5 km to the north


class Jet:
    """A simple aircraft that rolls, takes off, flies and lands. Its data goes straight to the pilot."""

    # The height on its wheels in metres, three speeds in m/s: one that carries the aircraft at 10 degrees, one that
    # holds the nose up, and the one where the controls reach normally. Then acceleration, drag and brakes.
    WHEELS, STALLS, ROTATES, REACH, PUSH, DRAG, BRAKES = 1, 80, 60, 206, 4.5, 0.00008, 5

    def __init__(self, terrain=None, **changes):
        self.pilot = Pilot(Settings(**changes))
        start = Runway(*self.pilot.config.DEPARTURE) if self.pilot.config.DEPARTURE else Runway(*FROM)
        self.lat, self.lon = start.point(30, 0)
        self.terrain = terrain
        self.altitude, self.heading = self.ground() + self.WHEELS, start.course
        self.speed = self.path = self.pitch = self.pitch_rate = self.roll = self.sink = 0.0
        self.thrust = 1
        self.t = FlightState()
        self.phases = []
        self.messages = []
        self.observe()

    def ground(self):
        if self.terrain is not None:
            return self.terrain
        return 50 if self.lat > 56.2 else 20

    def observe(self):
        t = self.t
        t.lat, t.lon = angle(self.lat, 'NS'), angle(self.lon, 'EW')
        t.altitude_m, t.height_m = self.altitude, self.altitude - self.ground()
        t.speed_kt = t.airspeed_kt = self.speed / 0.5144
        t.heading, t.course, t.roll, t.pitch = self.heading, self.heading, self.roll, self.pitch

    def move(self, dt):
        p, c = self.pilot, self.pilot.config
        reach = min(3, max(0.3, self.REACH / max(self.speed, 1)))
        lift = (self.speed / self.STALLS) ** 2 / 10 * (1.3 if p.flaps else 1)  # For each degree of the angle of attack
        standing = self.altitude <= self.ground() + self.WHEELS
        aileron = min(1, max(-1, p.roll_trim + reach * c.AILERON_PER_BANK_ERROR * (p.bank - self.roll)))

        wanted = -p.energy.elevator * 60 / reach
        self.pitch_rate += (wanted - self.pitch_rate) * dt / 0.4
        self.pitch += self.pitch_rate * dt
        if standing:
            self.pitch = max(0, self.pitch - (3 * dt if self.speed < self.ROTATES else 0))  # The nose gets heavy.
            self.roll = 0
            self.heading += p.rudder * 15 * dt * (self.speed > 1)
        else:
            self.roll += aileron * 200 / reach * dt
            self.heading += 57.3 * 9.81 * sin(radians(self.roll)) / self.speed * dt
        self.heading %= 360

        load = lift * (self.pitch - self.path)
        self.path += 57.3 * 9.81 / max(self.speed, self.STALLS / 4) * (load - 1) * dt
        climb = self.speed * sin(radians(self.path))
        self.altitude += climb * dt
        if self.altitude < self.ground() + self.WHEELS:
            if not standing:
                self.sink = -climb
            self.altitude, self.path = self.ground() + self.WHEELS, 0.0

        drag = self.DRAG * self.speed ** 2 * (4 if p.gear else 1)
        push = self.PUSH * p.energy.throttle * self.thrust - drag - 9.81 * sin(radians(self.path))
        if standing:
            push -= self.BRAKES * (p.brakes or 0)
        self.speed = max(0, self.speed + push * dt)
        self.lat += self.speed * cos(radians(self.heading)) * dt / 111195
        self.lon += self.speed * sin(radians(self.heading)) * dt / 111195 / cos(radians(self.lat))

    def fly(self, seconds, until=None):
        """In steps of 0.1 s. Returns when the pilot gets to the phase."""
        p = self.pilot
        for _ in range(seconds * 10):
            self.move(0.1)
            self.observe()
            p.update(self.t, 0.1)
            if p.message:
                self.messages.append(p.message)
                p.message = None
            if not self.phases or p.phase != self.phases[-1]:
                self.phases.append(p.phase)
            if p.phase == until:
                return True
        return until is None


WHOLE_FLIGHT = ['TAKEOFF', 'CLIMB', 'ROUTE', 'APPROACH', 'FLARE', 'ROLLOUT', 'LANDED']
PLAN = {'DEPARTURE': FROM, 'ARRIVAL': TO, 'WAYPOINTS': ((56.1, 21.5, 2000),)}


def assert_landed(jet):
    along, right = Runway(*jet.pilot.config.ARRIVAL).locate(jet.t.lat, jet.t.lon)
    assert 200 < along < 2500 and abs(right) < 5, (along, right)
    assert jet.sink < 2 and jet.speed < 1 and jet.pilot.brakes == 1 and jet.pilot.energy.throttle == 0, jet.sink


def test_pilot_flies_from_runway_to_runway():
    jet = Jet(**PLAN)
    jet.pilot.engage(jet.t)
    p = jet.pilot
    assert (p.gear, p.flaps, p.brakes, p.energy.throttle) == (1, config.TAKEOFF_FLAPS, 0, 1)
    assert jet.fly(200, 'ROUTE') and (p.gear, p.flaps) == (0, 0) and p.waypoint_number() == 1
    assert jet.fly(1500, 'APPROACH') and p.waypoint_number() == 2
    assert jet.fly(400, 'FLARE') and p.gear == p.flaps == 1
    assert jet.fly(400, 'LANDED'), jet.phases
    assert jet.phases == WHOLE_FLIGHT and not jet.messages and not p.on
    assert_landed(jet)


def test_pilot_flies_to_the_runway_without_waypoints():
    jet = Jet(**dict(PLAN, WAYPOINTS=()))
    jet.pilot.engage(jet.t)
    assert jet.fly(1500, 'LANDED'), jet.phases
    assert jet.phases == WHOLE_FLIGHT
    assert_landed(jet)


class FoamJet(Jet):
    """Flies at a tenth of the large jet's speed and is as nimble as a small aircraft."""

    WHEELS, STALLS, ROTATES, REACH, PUSH, DRAG, BRAKES = 0.17, 20, 14, 31, 6, 0.004, 1


def test_pilot_flies_a_foam_jet():
    start = (56, 21, 20, 56, 21.016, 20)  # 1 km to the east
    circuit = (56.003, 21.012, 100), (56.003, 21.0, None)
    jet = FoamJet(**dict(settings_of(f35_foam), DEPARTURE=('A',) + start, ARRIVAL=('A',) + start, WAYPOINTS=circuit))
    jet.pilot.engage(jet.t)
    assert jet.fly(400, 'LANDED'), (jet.phases, jet.messages)
    assert jet.phases == WHOLE_FLIGHT, (jet.phases, jet.messages)
    along, right = Runway('A', *start).locate(jet.t.lat, jet.t.lon)
    assert 20 < along < 700 and abs(right) < 2 and jet.sink < 1, (along, right, jet.sink)


def test_take_off_is_refused_unless_lined_up():
    for turned, beside in ((20, 0), (0, 40)):
        jet = Jet(**PLAN)
        jet.heading += turned
        jet.lat += beside / 111195
        jet.observe()
        jet.pilot.engage(jet.t)
        assert not jet.pilot.on and 'lined up' in jet.pilot.message
    jet = Jet(**dict(PLAN, DEPARTURE=None))
    jet.pilot.engage(jet.t)
    assert not jet.pilot.on and 'departure' in jet.pilot.message


def test_take_off_is_given_up():
    short = FROM[:5] + (21.014, 20)  # 870 m
    for thrust, runway, reason in ((0, FROM, 'thrust'), (1, short, 'short')):
        jet = Jet(**dict(PLAN, DEPARTURE=runway))
        jet.thrust = thrust
        jet.pilot.engage(jet.t)
        assert jet.fly(100, 'LANDED') and jet.phases == ['TAKEOFF', 'ROLLOUT', 'LANDED']
        assert len(jet.messages) == 1 and reason in jet.messages[0]
        assert Runway(*runway).locate(jet.t.lat, jet.t.lon)[0] < 870


def test_approach_that_goes_wrong_is_flown_again():
    jet = Jet(**PLAN)
    jet.pilot.engage(jet.t)
    assert jet.fly(1500, 'APPROACH')
    while jet.t.height_m > 80:
        jet.fly(1)
    jet.lon += 0.001  # 60 m to the side
    assert jet.fly(10, 'GO ROUND') and len(jet.messages) == 1
    assert jet.pilot.waypoint_number() == 2
    assert jet.fly(1500, 'LANDED'), jet.phases
    assert jet.phases == WHOLE_FLIGHT[:4] + ['GO ROUND'] + WHOLE_FLIGHT[2:]
    assert_landed(jet)


def test_wrong_elevation_still_ends_in_a_landing():
    for error in (-15, 30):
        jet = Jet(**dict(PLAN, ARRIVAL=TO[:3] + (50 + error, 56.3225, 21.6, 50 + error)))
        jet.pilot.engage(jet.t)
        assert jet.fly(3000, 'LANDED'), jet.phases


def test_new_plan_in_flight_but_not_during_take_off():
    jet = Jet(**PLAN)
    p = jet.pilot
    p.engage(jet.t)
    jet.fly(5)
    old = p.arrival
    assert not p.replace((), None, Runway(*FROM), jet.t) and p.arrival is old and p.message
    p.message = None
    assert jet.fly(200, 'ROUTE')
    back = Runway(*FROM)
    assert p.replace((), None, back, jet.t) and p.phase == 'ROUTE'
    assert jet.fly(2000, 'LANDED'), jet.phases
    assert abs(back.locate(jet.t.lat, jet.t.lon)[1]) < 5


def test_switching_off_on_the_ground_brakes():
    jet = Jet(**PLAN)
    jet.pilot.engage(jet.t)
    jet.fly(5)
    jet.pilot.release()
    assert jet.pilot.energy.throttle == 0 and jet.pilot.brakes == config.BRAKING and not jet.pilot.on


def test_app_takes_off_and_sends_all_controls():
    b = Bench(settings=Settings(DEPARTURE=('A', 56.9236, 23.9705, 0, 56.9236, 24.01, 0)))
    b.height, b.altitude, b.course = 1, 1, None
    b.engage(0)
    assert b.app.pilot.phase == 'TAKEOFF'
    b.run(1000, 0)
    assert [b.sent(name)[-1] for name in ('throttle', 'gear', 'flaps', 'brakes')] == [1, 1, config.TAKEOFF_FLAPS, 0]
    assert b.reports(b'EXSTA')[-1][-1] == 'TAKEOFF'
    b.press(1100, 0)
    assert b.sent('throttle')[-1] == 0 and abs(b.sent('brakes')[-1] - config.BRAKING) < 1e-2


def test_app_tells_why_it_does_not_take_off():
    b = Bench()
    b.height, b.course = 1, None
    b.run(4000, 0)
    b.press(1100, 0)
    b.run(500, 0)
    assert not b.app.pilot.on and b.reports(b'EXMSG') == [['No departure runway is set']]


def test_app_takes_a_plan_with_runways():
    b = Bench()
    b.run(500, 400)
    b.port.incoming += link.runway_line('D', FROM) + link.runway_line('A', TO)
    b.run(200, 400)
    assert b.app.pilot.arrival is None  # Not complete yet
    b.port.incoming += link.NO_WAYPOINTS
    b.run(500, 400)
    assert b.app.pilot.waypoints == () and b.app.pilot.arrival.name == 'BBBB 36'
    assert [fields[:2] for fields in b.reports(b'EXRWY')] == [['D', 'AAAA 09'], ['A', 'BBBB 36']]
    assert b.reports(b'EXWPT') == [['0', '0', '', '', '']]
    # A plan that leads nowhere is refused.
    b.port.incoming += link.runway_line('A', None) + link.NO_WAYPOINTS
    b.run(500, 400)
    assert b.app.pilot.arrival is not None and b.reports(b'EXMSG')


class Pin:
    OUT = 1

    def __init__(self, name, mode=None, value=None):
        pass

    def value(self, level):
        pass


class Spi:
    """An ICM-42688-P."""

    registers = {}

    def __init__(self, bus, **settings):
        self.registers = Spi.registers = {0x75: b'\x47', 0x2D: b'\x08', 0x1F: struct.pack('>6h', 0, 0, 2048, 0, 0, 0)}

    def write_readinto(self, data, received):
        if data[0] & 0x80:
            received[1:] = self.registers[data[0] & 0x7F]
        else:
            self.registers[data[0]] = bytes(data[1:])


class I2c:
    """Chips that always answer the same."""

    chips = {
        (0x1E, 0x03): struct.pack('>3h', 220, 980, 0),
        (0x76, 0xD0): b'\x58',
        (0x76, 0x88): struct.pack('<HhhHhhhhhhhh', *sensors.SIMULATED_BMP280),
        (0x76, 0xF7): bmp280(900),
        (0x10, 0x00): struct.pack('<HH', 500, 900),
        (0x28, None): struct.pack('>HH', 8192 + 1000, 1000 << 5),
    }
    broken = False

    def __init__(self, bus, freq):
        self.settings = {}

    def writeto_mem(self, address, register, data):
        self.settings[address, register] = data

    def readfrom_mem(self, address, register, size):
        if I2c.broken:
            raise OSError(5)
        data = self.chips[address, register]
        assert len(data) == size
        return data

    def readfrom(self, address, size):
        return self.readfrom_mem(address, None, size)


class Uart:
    incoming = b''
    sent = []

    def __init__(self, bus, baud, **settings):
        self.baud = baud

    def write(self, data):
        Uart.sent.append((self.baud, data))

    def read(self, size):
        data, Uart.incoming = Uart.incoming[:size], Uart.incoming[size:]
        return data or None


class Timer:
    PWM = 0
    widths = {}

    def __init__(self, number, freq):
        self.number = number

    def channel(self, channel, mode, pin, pulse_width_percent):
        self.number, output = self.number, Timer(self.number, 50)
        output.key = (self.number, channel)
        return output

    def pulse_width_percent(self, value):
        Timer.widths[self.key] = value


class Module:
    pass


def real_hardware():
    """The drivers with chips that are not there."""
    pyb, machine = Module(), Module()
    pyb.Pin, pyb.Timer = Pin, Timer
    machine.I2C, machine.SPI, machine.UART, machine.Pin = I2c, Spi, Uart, Pin
    sys.modules['pyb'], sys.modules['machine'] = pyb, machine
    I2c.broken = False
    import drivers

    return drivers


def wait(milliseconds):
    end = time.ticks_add(time.ticks_ms(), milliseconds)
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        pass


def test_drivers_read_the_real_sensors():
    found = real_hardware().sources(config, sensors.NAMES)
    wait(70)
    data = {name: source.take() for name, source in found.items() if name != sensors.GPS}

    force, rates = sensors.motion(data[sensors.IMU])
    assert abs(force[2] - GRAVITY) < 0.01 and rates == (0, 0, 0)
    assert found[sensors.IMU].seconds >= 0.06
    assert abs(sensors.pressure(data[sensors.BAROMETER], found[sensors.BAROMETER].numbers) - 900) < 0.01
    assert sensors.ground_distance(data[sensors.HEIGHT], 8) == 5
    assert abs(sensors.field(data[sensors.COMPASS])[0] - 0.2) < 0.01
    assert sensors.pitot_pressure(data[sensors.AIRSPEED], 5) is not None

    Spi.registers[0x2D] = b'\x00'
    assert all(found[name].take() is None for name in found)  # Nothing new yet


def test_driver_of_the_gps_receiver_gives_whole_lines():
    Uart.sent = []
    receiver = real_hardware().sources(config, [sensors.GPS])[sensors.GPS]
    bauds, lines = zip(*Uart.sent)
    assert bauds == (9600, 115200, 115200)
    assert lines[0].startswith(b'$PCAS01,5*') and lines[2] == with_checksum(b'$PCAS02,100') + b'\r\n'
    Uart.incoming = GGA + b'\r\n' + RMC[:20]
    assert receiver.take() == GGA
    assert receiver.take() is None
    Uart.incoming = RMC[20:] + b'\r\n'
    assert receiver.take() == RMC


def test_gps_receiver_that_hangs_counts_as_silent():
    gga, rmc = with_checksum(GGA), with_checksum(RMC)
    receiver = gps.Receiver()
    assert not receiver.read(gga) and receiver.read(rmc)
    assert not receiver.read(gga) and not receiver.read(rmc)


def test_wrong_chip_is_noticed():
    drivers = real_hardware()
    Spi.__init__, before = (lambda self, bus, **settings: setattr(self, 'registers', {0x75: b'\x00'})), Spi.__init__
    try:
        drivers.sources(config, [sensors.IMU])
        raise AssertionError('No error')
    except OSError:
        pass
    finally:
        Spi.__init__ = before


def test_real_and_simulated_sensors_work_together():
    port = Port()
    app = App(port, Screen(), lambda: False, config, real_hardware().sources(config, [sensors.BAROMETER]))
    wait(45)
    port.incoming = with_checksum(b'$EXGET') + b'\n'
    for _ in range(40):
        app.step()

    version = [line for line in port.sent if line.startswith(b'$EXVER')][0]
    assert b'imu' in version and b'baro' not in version
    assert app.sensors.recent(sensors.BAROMETER, time.ticks_ms())

    I2c.broken = True
    wait(45)
    app.step()  # A loose wire does not stop the program


def exact_message(ms, altitude=1234.5, height=float('nan'), south=False):
    lat = -569236000 if south else 569236000
    values = (altitude, 100.0, 0.0, -3.0, 5.0, -2.0, 1.0, 210.0, height)
    return link.pack(link.EXACT, 1, struct.pack('<Hii9f', ms & 0xFFFF, lat, -5000000, *values))


def test_exact_values_replace_the_sensors():
    b = Bench()
    b.run(20000, 20)
    assert abs(b.app.telemetry.altitude_m - 3000) < 5

    for i in range(20):
        b.port.incoming += exact_message(65400 + 20 * i, south=True)
        b.run(20, 20)
    t = b.app.telemetry
    assert (t.altitude_m, t.climb, t.roll, t.pitch, t.heading, t.airspeed_kt) == (1234.5, -3, 5, -2, 1, 210)
    assert t.lat[0] == 56 and abs(t.lat[1] - 55.416) < 1e-3 and t.lat[2] == 'S'
    assert t.lon[0] == 0 and abs(t.lon[1] - 30) < 1e-3 and t.lon[2] == 'W'
    assert abs(t.speed_kt - 194.38) < 0.01 and t.course == 0 and t.height_m is None

    b.run(400, 20)  # Without them the sensors take over at once.
    assert abs(b.app.telemetry.altitude_m - 3000) < 5


def test_exact_values_are_enough_to_fly():
    b = Bench()
    b.missing = sensors.NAMES
    for i in range(100):
        b.port.incoming += exact_message(20 * i, height=20.0)
        b.pressed = 20 < i < 80
        b.run(20, 20)
    assert b.app.pilot.on and b.app.telemetry.height_m == 20
    b.run(4000, 20)
    assert not b.app.pilot.on


def test_real_aircraft_ignores_exact_values():
    settings = Settings()
    settings.CONTROLS = 'servos'
    b = Bench(settings)
    b.port.incoming += exact_message(0)
    b.run(200, 20)
    assert b.app.telemetry.altitude_m != 1234.5


def test_servos_turn_controls_into_pulses():
    servos = real_hardware().Servos(config)
    controls = Module()
    controls.throttle, controls.aileron, controls.elevator, controls.rudder = 1.0, 0.0, -1.0, 0.5
    controls.gear = controls.flaps = controls.brakes = None
    servos.write(controls)

    pulses = {key: round(width * 200) for key, width in Timer.widths.items()}  # In microseconds
    assert pulses == {(9, 1): 2000, (9, 2): 1500, (4, 1): 1100, (4, 2): 1700}


failed = 0
for name, test in sorted((n, f) for n, f in globals().items() if n.startswith('test_') and all(part in n for part in sys.argv[1:])):
    try:
        test()
        print('ok  ', name)
    except Exception as e:
        failed += 1
        print('FAIL', name)
        sys.print_exception(e)

print('{} failed'.format(failed))
sys.exit(1 if failed else 0)
