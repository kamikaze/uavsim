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
from control import DirectionHold, HeightHold, SpeedHold, bearing, turn
from lsm303 import LSM303

GGA = b'$GPGGA,190518.000,5655.4160,N,02358.2660,E,1,7,1.15,30.4800,M,23.7,M,,*56'
RMC = b'$GPRMC,190518.000,A,5655.4160,N,02358.2660,E,%s,267.70,271226,,,A*6D'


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

    def __init__(self, imu=None):
        self.now = 0
        self.pressed = False
        self.port = Port()
        self.app = App(self.port, Screen(), lambda: self.pressed, imu, config, lambda: self.now)
        self.altitude = 3000

    def telemetry(self, speed, attitude=(90, 0)):
        for line in (GGA.replace(b'30.4800', str(self.altitude).encode()), RMC % str(speed).encode()):
            self.port.incoming += with_checksum(line) + b'\n'
        self.port.incoming += '$EXINJ,{0},{1},0,{0},NA\n'.format(*attitude).encode()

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
        assert self.app.hold.engaged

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


def test_attitude_and_gains():
    t = link.Telemetry()
    assert link.parse(b'$EXINJ,271.5,-3.25,4.5,271.5,NA', t) == '$EXINJ'
    assert (t.heading, t.roll, t.pitch, t.yaw) == (271.5, -3.25, 4.5, 271.5)
    assert link.parse(b'$EXTPID,0.5,0.25,0.125,NA', t) == (0.5, 0.25, 0.125)


def test_damaged_lines_change_nothing():
    t = link.Telemetry()
    bad = (b'', b'hello', b'$GPGGA', b'$GPGGA,1,x,N,y,E', b'$EXINJ,nan,1,2', b'$EXINJ,1,2',
           b'$EXTPID,a,b,c', b'$EXTPID,inf,0,0,NA', b'$\xff\xfe,1', b'$GPRMC,1,V,,,,,0,0,,')
    for line in bad:
        assert link.parse(line, t) is None, line
    assert t.lat is None and t.heading is None and t.speed_kt is None


def test_checksum():
    t = link.Telemetry()
    assert link.parse(RMC % b'10', t, True) is None
    assert link.parse(with_checksum(GGA), t, True) == '$GPGGA'


def test_command_format_matches_bridge():
    assert link.throttle_command(0, 0.5) == b'1,0.500\n'
    assert link.throttle_command(1, 1.0) == b'2,1.000\n'
    assert link.elevator_command(-0.0584) == b'4,-0.058\n'


def test_throttle_stays_in_range_and_does_not_wind_up():
    hold = SpeedHold(0.01, 0.1, 0.0, 0.6)
    hold.engage(200)
    for _ in range(1000):
        assert 0 <= hold.update(100, 0.25) <= 1
    assert hold.throttle == 1.0
    for _ in range(20):
        hold.update(260, 0.25)
    assert hold.throttle == 0.0


def test_hold_reaches_target_speed():
    # A simple aircraft: thrust speeds it up, drag slows it down.
    b = Bench()
    speed = 400.0
    b.engage(speed)
    assert b.app.hold.target_kt == config.TARGET_SPEED_KT
    for i in range(1200):
        b.run(250, speed)
        speed += (b.app.hold.throttle * 800 - speed) * 0.25 / 10
        b.port.sent.clear()
        assert i < 1000 or abs(speed - config.TARGET_SPEED_KT) < 10, speed


def test_hold_can_keep_current_speed():
    hold = SpeedHold(0.4, 0.2, 0.1, 0.6)
    hold.engage(321)
    assert hold.target_kt == 321


def test_throttle_floor():
    b = Bench()
    b.engage(400)
    b.run(20000, 900)
    assert b.app.hold.throttle == config.MIN_THROTTLE


def test_nothing_is_sent_until_engaged():
    b = Bench()
    b.press(1100)
    assert not b.app.hold.engaged
    b.run(3000, 200)
    assert b.port.sent == []


def test_short_press_changes_screen_and_long_press_switches_hold():
    b = Bench()
    b.run(500, 400)
    seen = []
    for _ in range(4):
        b.press(100, 400)
        seen.append(b.app.screen)
    assert seen == [1, 2, 0, 1] and not b.app.hold.engaged
    b.press(3000, 400)
    assert b.app.hold.engaged and b.app.screen == 1
    b.press(1100, 400)
    assert not b.app.hold.engaged


def test_engines_get_the_same_throttle_and_command_rates_are_limited():
    b = Bench()
    b.engage(200)
    b.port.sent.clear()
    b.run(6000, 200)
    throttle = [c for c in b.port.sent if c[:2] in (b'1,', b'2,')]
    assert 18 <= len(throttle) <= 22, len(throttle)
    for surface in (b'3', b'4'):
        assert 28 <= len(b.sent(surface)) <= 31, len(b.sent(surface))
    assert all(a[:2] == b'1,' and b[:2] == b'2,' and a[2:] == b[2:] for a, b in zip(throttle[::2], throttle[1::2]))


def test_lost_telemetry_releases_hold():
    b = Bench()
    b.engage(200)
    b.run(3000)
    assert not b.app.link_ok and not b.app.hold.engaged
    count = len(b.port.sent)
    b.run(3000, 200)
    assert b.app.link_ok and not b.app.hold.engaged and len(b.port.sent) == count


def test_release_centres_the_ailerons():
    b = Bench()
    b.engage(200)
    b.press(1100, 200)
    assert not b.app.hold.engaged and b.sent(b'3')[-1] == 0
    b.engage(200)
    b.run(3000)
    assert not b.app.hold.engaged and b.sent(b'3')[-1] == 0


def test_each_missing_sentence_prevents_and_releases_holds():
    for missing in range(3):
        b = Bench()

        def feed(ms, skip=None):
            for _ in range(ms // 250):
                lines = [with_checksum(GGA), with_checksum(RMC % b'400'), b'$EXINJ,90,0,0,90,NA']
                b.port.incoming += b''.join(s + b'\n' for i, s in enumerate(lines) if i != skip)
                b.run(250)

        def press(skip=None):
            b.pressed = True
            feed(1250, skip)
            b.pressed = False
            feed(250, skip)

        feed(500, missing)
        press(missing)
        assert not b.app.hold.engaged
        feed(500)
        press()
        assert b.app.hold.engaged
        feed(3000, missing)
        assert not b.app.hold.engaged


def test_bearing_and_turn():
    for args, expected in (
            ((56, 24, 57, 24), 0), ((58, 24, 57, 24), 180), ((0, 10, 0, 11), 90), ((0, 11, 0, 10), 270),
            ((0, 179.5, 0, -179.5), 90),  # across the date line
            ((51.4775, -0.4614, 56.92361, 23.97111), 59.47)):  # London Heathrow to Riga
        assert abs(turn(bearing(*args), expected)) < 0.3, (args, bearing(*args))
    assert turn(350, 10) == 20 and turn(10, 350) == -20


def test_aileron_sign_and_limits():
    d = DirectionHold(56.92361, 23.97111, 1.0, 25, 0.006, 0.3)
    here = (55, 0.0, 'N'), (23, 58.266, 'E')  # south of the airport, which is due north
    assert abs(d.aileron(*here, 0, 0)) < 1e-3
    assert d.aileron(*here, 270, 0) > 0.1 and d.aileron(*here, 90, 0) < -0.1  # shortest way round
    assert abs(d.aileron(*here, 270, 25)) < 1e-3  # already banked enough
    assert d.aileron(*here, 270, 60) < 0  # too steep
    assert d.aileron(*here, 270, -170) == 0.3


def test_direction_hold_flies_to_the_airport():
    """Point aircraft at 500 kt with a roll rate per aileron and 0.75 s of delay, from every heading."""
    from math import cos, radians, sin, tan
    d = DirectionHold(config.TARGET_LAT, config.TARGET_LON, config.BANK_PER_HEADING_ERROR, config.MAX_BANK,
                      config.AILERON_PER_BANK_ERROR, config.MAX_AILERON)
    for start in range(0, 360, 30):
        for roll_rate in (30, 100):
            lat, lon, heading, roll, ailerons = 55.5, 21.0, start, 0.0, [0.0] * 3
            closest = 1e9
            for i in range(4 * 1500):
                ailerons.append(d.aileron((0, lat * 60, 'N'), (0, lon * 60, 'E'), heading, roll))
                roll += ailerons.pop(0) * roll_rate * 0.25
                heading = (heading + 57.3 * 9.81 * tan(radians(roll)) / 257 * 0.25) % 360
                lat += 257 * cos(radians(heading)) * 0.25 / 111200
                lon += 257 * sin(radians(heading)) * 0.25 / 111200 / cos(radians(lat))
                away = ((lat - d.lat) ** 2 + ((lon - d.lon) * cos(radians(lat))) ** 2) ** 0.5 * 111.2
                closest = min(closest, away)
                assert abs(roll) < 35, (start, roll_rate, roll)
            assert closest < 1, (start, roll_rate, closest)
            assert away < 60, (start, roll_rate, away)  # stays near the airport after passing it


def height_hold():
    return HeightHold(config.CLIMB_PER_HEIGHT_ERROR, config.MAX_CLIMB, config.ELEVATOR_PER_PATH_ERROR,
                      config.ELEVATOR_TRIM_RATE, config.MAX_ELEVATOR)


def test_elevator_sign_and_limits():
    for altitude, sign in ((2990, -1), (3010, 1)):  # positive puts the nose down
        hold = height_hold()
        hold.engage(altitude, 3000)
        assert hold.update(altitude, 500, 0.5) * sign > 0, altitude
    hold = height_hold()
    hold.engage(3000)
    assert hold.target_m == 3000 and hold.update(3000, 500, 0.5) == 0
    assert hold.update(3010, 500, 0.5) > 0  # climbing away
    for _ in range(1000):
        assert abs(hold.update(0, 0, 0.5)) <= config.MAX_ELEVATOR


def test_climb_rate_is_limited():
    hold = height_hold()
    hold.engage(1000, 3000)
    assert hold.update(1000 + config.MAX_CLIMB * 0.5, 500, 0.5) == 0  # exactly the largest climb
    assert hold.update(1000 + config.MAX_CLIMB * 1.5, 500, 0.5) > 0  # twice as fast


def test_bunched_altitudes_do_not_kick_the_elevator():
    # A delayed line arrives together with the next one, during a steady climb of 10 m/s.
    hold = height_hold()
    hold.engage(1000, 3000)
    hold.update(1005, 500, 0.5)
    assert abs(hold.update(1010, 500, 0.95)) < 0.05
    assert abs(hold.update(1015, 500, 0.01)) < 0.05
    assert abs(hold.update(1020, 500, 0.54)) < 0.05


def test_height_hold_settles_with_an_aircraft_out_of_trim():
    """Flight path follows the pitch, the elevator sets the pitch rate, and commands take 0.5 s."""
    for effect in (30, 60):
        hold = height_hold()
        hold.engage(3000)
        altitude, attack, path, elevators = 3000.0, 0.0, 0.0, [0.0]
        for i in range(200 * 10):
            if i % 5 == 0:
                elevators.append(hold.update(altitude, 500, 0.5))
                elevators.pop(0)
            # Needs 0.06 of up elevator to fly level.
            attack += ((-elevators[0] - 0.06) * effect - attack) * 0.1 / 0.5
            path += attack * 0.1
            altitude += 257 * path / 57.3 * 0.1
            assert abs(altitude - 3000) < 250, (effect, i, altitude)
            assert i < 1500 or abs(altitude - 3000) < 3, (effect, i, altitude)
        assert abs(hold.elevator + 0.06) < 0.01


def test_app_holds_the_height_at_engaging():
    b = Bench()
    b.altitude = 2500
    b.engage(500)
    assert b.app.height.target_m == 2500
    b.run(1000, 500)
    assert b.sent(b'4') and all(e == 0 for e in b.sent(b'4'))
    b.altitude = 2480
    b.run(2000, 500)
    assert b.sent(b'4')[-1] < 0
    b.press(1100, 500)
    b.altitude = 2400
    b.run(1000, 500)
    b.engage(500)
    assert b.app.height.target_m == 2400


def test_release_leaves_the_steady_elevator():
    b = Bench()
    b.engage(500)
    b.altitude = 2950
    b.run(3000, 500)
    b.run(3000)  # flight data stops
    steady = b.app.height.elevator
    assert not b.app.hold.engaged and steady < 0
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
    assert b.app.north is None and b.app.hold.engaged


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
