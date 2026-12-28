"""Run with the MicroPython unix port: micropython firmware/tests/run.py"""

import struct
import sys

HERE = __file__.rsplit('/', 1)[0] if '/' in __file__ else '.'
sys.path.insert(0, HERE + '/../board')

import framebuf

import config
import dashboard
import link
from app import App
from control import EnergyHold, bearing, turn
from guidance import LineGuidance
from lsm303 import LSM303
from parameters import LIMITS, allowed
from route import Route, distance

GGA = b'$GPGGA,190518.000,5655.4160,N,02358.2660,E,1,7,1.15,30.4800,M,23.7,M,,*56'
RMC = b'$GPRMC,190518.000,A,5655.4160,N,02358.2660,E,%s,90.00,271226,,,A*6D'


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


class Bench:
    """An App with a fake port, clock, button and display."""

    def __init__(self, imu=None, settings=config):
        self.now = 0
        self.pressed = False
        self.port = Port()
        self.app = App(self.port, Screen(), lambda: self.pressed, imu, settings, lambda: self.now)
        self.altitude = 3000
        self.position = GGA
        self.course = b'90.00'
        self.airspeed = None
        self.paused = False

    def telemetry(self, speed, attitude=(90, 0)):
        # Real flight data always moves a little. Data that stands still means that the simulator is paused.
        pitch = 0 if self.paused else self.now % 500 / 1e5
        lines = [self.position.replace(b'30.4800', str(self.altitude).encode())]
        lines.append((RMC % str(speed).encode()).replace(b'90.00', self.course))
        if self.airspeed is not None:
            lines.append('$EXAIR,{}'.format(self.airspeed).encode())
        lines.append('$EXINJ,{0},{1},{2},{0},NA'.format(*attitude, pitch).encode())
        self.port.incoming += b''.join(with_checksum(line) + b'\n' for line in lines)

    def request(self, *fields):
        self.port.incoming += link.sentence(*fields)

    def reports(self, name):
        """The fields of the lines with this name that the board sent."""
        found = [line for line in self.port.sent if line.startswith(b'$' + name)]
        assert all(link.checksum_ok(line.strip()) for line in found)
        return [line.decode().split('*')[0].split(',')[1:] for line in found]

    def run(self, ms, speed=None):
        for _ in range(ms // 10):
            self.now += 10
            if speed is not None and self.now % 250 == 0:
                self.telemetry(speed)
            self.app.step()

    def press(self, ms, speed=None):
        self.pressed = True
        self.run(ms, speed)
        self.pressed = False
        self.run(10)

    def engage(self, speed):
        self.run(500, speed)
        self.press(1100, speed)
        assert self.app.energy.engaged

    def sent(self, command):
        """The values sent for one command id."""
        return [float(c[2:]) for c in self.port.sent if c[:2] == command + b',']


def test_reader_joins_chunks_and_drops_long_lines():
    r = link.LineReader()
    assert r.feed(b'ab') == []
    assert r.feed(b'c\r\nde\n') == [b'abc', b'de']
    assert r.feed(b'x' * 500 + b'\nok\n') == [b'ok']


def test_position_and_altitude():
    t = link.Telemetry()
    assert link.parse(GGA, t) == '$GPGGA'
    assert t.lat[0] == 56 and abs(t.lat[1] - 55.416) < 1e-3 and t.lat[2] == 'N'
    assert t.lon[0] == 23 and abs(t.lon[1] - 58.266) < 1e-3 and t.lon[2] == 'E'
    assert abs(t.altitude_m - 30.48) < 1e-3


def test_attitude_course_and_airspeed():
    t = link.Telemetry()
    assert link.parse(b'$EXINJ,271.5,-3.25,4.5,271.5,NA', t) == '$EXINJ'
    assert (t.heading, t.roll, t.pitch, t.yaw) == (271.5, -3.25, 4.5, 271.5)
    assert link.parse(RMC % b'10', t) == '$GPRMC' and (t.speed_kt, t.course) == (10, 90)
    assert link.parse((RMC % b'0').replace(b'90.00', b''), t) == '$GPRMC' and t.course is None
    assert link.parse(b'$EXAIR,250.5', t) == '$EXAIR' and t.airspeed_kt == 250.5


def test_requests():
    t = link.Telemetry()
    assert link.parse(link.sentence('EXGET').strip(), t, True) == ('get',)
    assert link.parse(b'$EXSET,KP,0.5', t) == ('set', 'KP', 0.5)
    assert link.parse(b'$EXSET,TARGET_SPEED_KT,', t) == ('set', 'TARGET_SPEED_KT', None)
    assert link.parse(b'$EXWPT,1,2,56.5,-21.25,', t) == ('waypoint', 1, 2, (56.5, -21.25, None))
    assert link.parse(b'$EXWPT,2,2,56.5,21.25,900', t) == ('waypoint', 2, 2, (56.5, 21.25, 900))


def test_damaged_lines_change_nothing():
    t = link.Telemetry()
    bad = (b'', b'hello', b'$GPGGA', b'$GPGGA,1,x,N,y,E', b'$EXINJ,nan,1,2', b'$EXINJ,1,2',
           b'$EXSET,KP,x', b'$EXSET,KP,inf', b'$EXSET', b'$EXWPT,3,2,1,1,', b'$EXWPT,1,1,91,1,', b'$\xff\xfe,1', b'$GPRMC,1,V,,,,,0,0,,')
    for line in bad:
        assert link.parse(line, t) is None, line
    assert t.lat is None and t.heading is None and t.speed_kt is None


def test_checksum():
    t = link.Telemetry()
    assert link.parse(RMC % b'10', t, True) is None
    assert link.parse(with_checksum(GGA), t, True) == '$GPGGA'
    assert link.parse(b'$EXINJ,1,2,3,1,NA', t, True) is None


def test_command_format_matches_bridge():
    assert link.throttle_command(0, 0.5) == b'1,0.500\n'
    assert link.throttle_command(1, 1.0) == b'2,1.000\n'
    assert link.elevator_command(-0.0584) == b'4,-0.058\n'


class Settings:
    """The board settings with some replaced."""

    def __init__(self, **changes):
        for name in dir(config):
            if not name.startswith('_'):
                setattr(self, name, getattr(config, name))
        for name, value in changes.items():
            setattr(self, name, value)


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
    b.run(3000, 200)
    assert all(line.startswith(b'$') for line in b.port.sent)  # Only reports, no commands


def test_short_press_changes_screen_and_long_press_switches_hold():
    b = Bench()
    b.run(500, 400)
    seen = []
    for _ in range(4):
        b.press(100, 400)
        seen.append(b.app.screen)
    assert seen == [1, 2, 0, 1] and not b.app.energy.engaged
    b.press(3000, 400)
    assert b.app.energy.engaged and b.app.screen == 1
    b.press(1100, 400)
    assert not b.app.energy.engaged


def test_engines_get_the_same_throttle_and_command_rates_are_limited():
    b = Bench()
    b.engage(200)
    b.port.sent.clear()
    b.run(6000, 200)
    throttle = [c for c in b.port.sent if c[:2] in (b'1,', b'2,')]
    assert 58 <= len(throttle) <= 62, len(throttle)
    for surface in (b'3', b'4'):
        assert 58 <= len(b.sent(surface)) <= 61, len(b.sent(surface))
    assert all(a[:2] == b'1,' and b[:2] == b'2,' and a[2:] == b[2:] for a, b in zip(throttle[::2], throttle[1::2]))


def test_lost_telemetry_releases_hold():
    b = Bench()
    b.engage(200)
    b.run(3000)
    assert not b.app.link_ok and not b.app.energy.engaged
    b.port.sent.clear()
    b.run(3000, 200)
    assert b.app.link_ok and not b.app.energy.engaged and not b.sent(b'3')


def test_release_centres_the_ailerons():
    b = Bench()
    b.engage(200)
    b.press(1100, 200)
    assert not b.app.energy.engaged and b.sent(b'3')[-1] == 0
    b.engage(200)
    b.run(3000)
    assert not b.app.energy.engaged and b.sent(b'3')[-1] == 0


def test_each_missing_sentence_prevents_and_releases_holds():
    for missing in range(3):
        b = Bench()

        def feed(ms, skip=None):
            for _ in range(ms // 250):
                lines = [with_checksum(GGA), with_checksum(RMC % b'400'), with_checksum(b'$EXINJ,90,0,0,90,NA')]
                b.port.incoming += b''.join(s + b'\n' for i, s in enumerate(lines) if i != skip)
                b.run(250)

        def press(skip=None):
            b.pressed = True
            feed(1250, skip)
            b.pressed = False
            feed(250, skip)

        feed(500, missing)
        press(missing)
        assert not b.app.energy.engaged
        feed(500)
        press()
        assert b.app.energy.engaged
        feed(3000, missing)
        assert not b.app.energy.engaged
        # The app hears about it, as long as any flight data arrives.
        assert missing == 2 or b.reports(b'EXSTA')[-1][0] == '0'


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
    b.run(500, 200)
    b.press(1100, 200)
    assert b.app.route.index == 0 and b.app.energy.target_m == 3000
    b.run(1000, 200)
    assert b.sent(b'3')[-1] != 0  # heading east, and the first waypoint is west
    b = Bench(settings=Settings(WAYPOINTS=(NEAR, EAST)))
    b.engage(200)
    b.run(1000, 200)
    assert b.app.route.index == 1 and b.app.energy.target_m == 3500
    assert abs(b.sent(b'3')[-1]) < 0.01 and b.sent(b'4')[-1] < 0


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
        from math import atan2, cos, degrees, radians, sin, tan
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
    b.engage(500)
    b.telemetry(500, (0, 0))
    b.run(100)
    assert b.app.bank == -config.MAX_BANK
    # A receiver that stands still gives no course, so the heading has to do.
    b.course = b''
    b.telemetry(500, (0, 1))
    b.run(100)
    assert abs(b.app.bank) < 1


def test_paused_simulator_does_not_wind_up_the_controls():
    b = Bench()
    b.engage(450)
    b.altitude = 2990
    b.run(1000, 450)
    b.paused = True
    b.run(500, 450)
    throttle, elevator = b.app.energy.throttle, b.app.energy.elevator
    b.run(60000, 450)
    assert b.app.energy.engaged and (b.app.energy.throttle, b.app.energy.elevator) == (throttle, elevator)
    b.paused = False
    b.run(500, 450)
    assert b.app.energy.throttle != throttle


def test_app_reads_and_changes_settings():
    b = Bench(settings=Settings())
    b.run(500, 400)
    b.request('EXGET')
    b.run(1000, 400)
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
    assert (app.energy.kp, app.guidance.period, app.guidance.max_bank, app.route.max_bank) == (0.4, 50, 15, 15)
    assert app.energy.target_kt == 420 and app.energy.engaged
    assert b.reports(b'EXPAR')[-1][:2] == ['MAX_CLIMB', '5'] and b.reports(b'EXPAR')[-1][-1] == '10'


def test_settings_are_within_their_own_limits():
    for name, _, _ in LIMITS:
        assert allowed(name, getattr(config, name)), name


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
    b.run(1000, 400)
    on, low, speed, height, bank, number, count = b.reports(b'EXSTA')[-1][:7]
    assert (on, low, speed, height, bank, number, count) == ('0', '0', '', '', '', '1', str(len(config.WAYPOINTS)))
    b.engage(400)
    b.run(1000, 400)
    on, _, speed, height = b.reports(b'EXSTA')[-1][:4]
    assert (on, speed, height) == ('1', '500', '3000')


def test_low_airspeed_trades_height_for_speed():
    b = Bench()
    b.engage(400)
    b.airspeed = config.MIN_AIRSPEED_KT - 5
    b.run(1000, 400)
    assert b.app.energy.low_speed and b.app.energy.throttle == 1 and b.sent(b'4')[-1] > 0.05  # nose down
    b.airspeed = config.MIN_AIRSPEED_KT * 1.05
    b.run(500, 400)
    assert b.app.energy.low_speed  # until it is a tenth faster
    b.airspeed = config.MIN_AIRSPEED_KT * 1.11
    b.run(500, 400)
    assert not b.app.energy.low_speed
    # Without airspeed there is nothing to guard.
    b.airspeed = config.MIN_AIRSPEED_KT - 5
    b.run(500, 400)
    b.airspeed = None
    b.run(2500, 400)
    assert b.app.energy.engaged and not b.app.energy.low_speed


def test_app_holds_the_height_at_engaging():
    b = Bench()
    b.altitude = 2500
    b.engage(500)
    assert b.app.energy.target_m == 2500
    b.run(1000, 500)
    assert b.sent(b'4') and all(e == 0 for e in b.sent(b'4'))
    b.altitude = 2480
    b.run(2000, 500)
    assert b.sent(b'4')[-1] < 0
    b.press(1100, 500)
    b.altitude = 2400
    b.run(1000, 500)
    b.engage(500)
    assert b.app.energy.target_m == 2400


def test_release_leaves_the_steady_elevator():
    b = Bench()
    b.engage(500)
    b.altitude = 2950
    b.run(3000, 500)
    b.run(3000)  # flight data stops
    steady = b.app.energy.elevator
    assert not b.app.energy.engaged and steady < 0
    assert abs(b.sent(b'4')[-1] - steady) < 1e-3
    assert steady > b.sent(b'4')[-2]  # without the correction for the height error
    b.port.sent.clear()
    b.run(2000, 500)
    assert b.sent(b'4') == []


def test_all_screens_draw_with_and_without_data():
    b = Bench()
    for _ in dashboard.SCREENS:
        b.run(200)
        assert any(b.app.display.buffer)
        b.press(50)
    for line in (GGA, b'$EXINJ,1,-2,3,1,NA'):
        b.port.incoming += with_checksum(line) + b'\n'
    b.app.north = -90.0
    for _ in dashboard.SCREENS:
        b.run(500, 400)
        b.press(50, 400)


def test_compass_heading_and_fault():
    class I2C:
        broken = False

        def writeto_mem(self, *_):
            pass

        def readfrom_mem_into(self, address, register, buf):
            if self.broken:
                raise OSError(5)
            buf[:] = struct.pack('>hhh', 0, 7, 100)  # X, Z, Y

    i2c = I2C()
    b = Bench(LSM303(i2c))
    b.engage(200)
    assert abs(b.app.north - 90) < 1e-3
    i2c.broken = True
    b.run(1000, 200)
    assert b.app.north is None and b.app.energy.engaged


failed = 0
for name, test in sorted((n, f) for n, f in globals().items() if n.startswith('test_')):
    try:
        test()
        print('ok  ', name)
    except Exception as e:
        failed += 1
        print('FAIL', name)
        sys.print_exception(e)

print('{} failed'.format(failed))
sys.exit(1 if failed else 0)
