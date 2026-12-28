"""The screens. They draw on a 256x64 greyscale display: 32 characters by 8 rows."""

from control import bearing, decimal_degrees
from route import distance

WHITE = 15
GREY = 6


def number(value, pattern):
    return '--' if value is None else pattern.format(value)


def position(angle):
    return '--' if angle is None else '{:3d} {:07.4f} {}'.format(*angle)


def waypoint_km(app):
    t = app.telemetry

    if t.lat is None:
        return None

    lat, lon, _ = app.route.waypoint()
    return distance(decimal_degrees(t.lat), decimal_degrees(t.lon), lat, lon) / 1000


def flight(display, app):
    t, energy = app.telemetry, app.energy
    target = None
    if t.lat is not None:
        lat, lon, _ = app.route.waypoint()
        target = bearing(decimal_degrees(t.lat), decimal_degrees(t.lon), lat, lon)
    display.text('HDG: {} ({})'.format(number(t.heading, '{:.1f}'), number(target, '{:.0f}')), 0, 0, WHITE)
    display.text('ALT: {} ({}) M'.format(
        number(t.altitude_m, '{:.1f}'), number(energy.target_m, '{:.0f}')), 0, 8, WHITE)
    display.text('LAT: ' + position(t.lat), 0, 16, WHITE)
    display.text('LON: ' + position(t.lon), 0, 24, WHITE)
    display.text('SPD: {} ({}) KTS'.format(
        number(t.speed_kt, '{:.1f}'), number(energy.target_kt, '{:.0f}')), 0, 32, WHITE)
    display.text('P{:.5f} I{:.5f} D{:.5f}'.format(energy.kp, energy.ki, energy.kd), 0, 40, WHITE)
    waypoint = 'WP {}/{} {} KM'.format(
        app.route.index + 1, len(app.route.waypoints), number(waypoint_km(app), '{:.0f}'))
    display.text('UTC: {:8}  {}'.format(t.time or '--', waypoint), 0, 48, WHITE)


def attitude(display, app):
    t = app.telemetry
    display.text('ROLL:  ' + number(t.roll, '{:.1f}'), 0, 0, WHITE)
    display.text('PITCH: ' + number(t.pitch, '{:.1f}'), 0, 8, WHITE)
    display.text('YAW:   ' + number(t.yaw, '{:.1f}'), 0, 16, WHITE)


def compass(display, app):
    north = app.north
    display.text('N: ' + number(north, '{:.1f}'), 0, 0, WHITE)

    if north is not None:
        w = int(north / 2)
        display.fill_rect(127 + min(w, 0), 40, abs(w), 8, WHITE)


SCREENS = (flight, attitude, compass)


def draw(display, app):
    display.fill(0)
    SCREENS[app.screen](display, app)

    # Status, the same on every screen
    if not app.link_ok:
        display.fill_rect(192, 0, 64, 9, WHITE)
        display.text('NO DATA', 196, 1, 0)
    else:
        status = 'LOW SPD' if app.energy.low_speed else 'HOLD' if app.energy.engaged else 'MANUAL'
        display.text(status, 196, 1, WHITE)

    # Throttle bar
    display.rect(0, 58, 256, 6, GREY)
    display.fill_rect(0, 58, int(256 * app.energy.throttle), 6, WHITE if app.energy.engaged else GREY)
    display.show()
