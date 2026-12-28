# Board software for the PyBoard v1.1

MicroPython scripts for the UAV dashboard. They are a port of `uav.py` from
[pyboard-examples](https://github.com/kamikaze/pyboard-examples) and need only the official
MicroPython release. They were tested against v1.29.0.

The board reads flight data from the simulator over USB and shows it on the OLED. It can also
hold a speed and a height with the throttles and the elevator, and fly a route of waypoints with the ailerons.

## Wiring

| Part | Connection |
| --- | --- |
| SSD1322 OLED, 256x64, 4-wire SPI | SCK Y6, MOSI Y8, DC Y2, RES Y1, CS Y5 |
| LSM303 compass, I2C (optional) | SCL Y9, SDA Y10 |

The pins are the ones `pyboard-examples` uses. Change them in `board/config.py`.

## Controls

- **Short press on USR:** next screen (flight data, attitude, compass).
- **Hold USR for one second:** switch speed, direction and height hold on or off, all together.

The settings are in `board/config.py`. The app can change most of them, and the route, until the next reset. `TARGET_SPEED_KT` is 500 kt, and `WAYPOINTS` is the
[route](#route). The height is the one the aircraft has when you switch the holds on, until a waypoint gives
another one. To hold a fixed height instead, set `TARGET_ALTITUDE_M` in metres above sea level.

On the first screen, the number in brackets after the heading is the direction to the waypoint, and the one
after the altitude is the height being held. The line with the time also shows the waypoint and the distance
to it, for example `WP 2/3 45 KM`.

- The holds need position, speed and attitude. They release when any of these stops for two seconds.
- On release the ailerons go to the centre and the throttle stays where it was. The elevator stays where
  it kept the aircraft level, so take over the height yourself.
- Climbs and descents are limited to about 10 m/s. The board does not know the height of the ground.
- Switch off any autopilot in the simulator, because it would move the same controls.

Bank is limited to 25 degrees. If the aircraft rocks from side to side, lower `AILERON_PER_BANK_ERROR`.
If the nose keeps going up and down, lower `ELEVATOR_PER_PATH_ERROR` and `ELEVATOR_TRIM_RATE` together.
The green LED means that data is arriving.

## Low airspeed

When the airspeed drops below `MIN_AIRSPEED_KT`, the board gives full throttle and descends until the aircraft is a tenth faster.
The screen shows `LOW SPD`. The default, 180 kt, is a guess for a jet, so set it above the stall speed of your aircraft.

## Speed and height

Speed and height are held together, because a climb costs speed and a descent gives it back. This is known as
total energy control (TECS). The code is in `board/control.py`.

- The throttle corrects the total energy: the speed error plus the height error, converted to knots. So the
  power goes up at the start of a climb, before the aircraft slows down.
- The elevator holds the height.
- When the throttle reaches a limit and that is not enough, the elevator starts to help the speed: the aircraft
  climbs or descends more slowly. It never leaves a height only to correct the speed, so a level aircraft
  with too little power still slows down.
- It aims to change the speed by no more than 1 m/s, about 2 knots, per second (`MAX_ACCELERATION`).

`KP`, `KI` and `KD` have the same units as before:
throttle per knot. They now act on the energy error, which is the speed error when the height is right. The old
defaults, 0.4, 0.2 and 0.1, make the throttle jump between its limits.

## Route

`WAYPOINTS` lists the points to fly to, in order. Each one has a latitude and a longitude in decimal
degrees and a height in metres above sea level:

```python
WAYPOINTS = (
    (57.2, 23.0, 3500),
    (57.2, 24.0, None),  # keeps 3500 m
    (56.92361, 23.97111, 2500),
)
```

- The aircraft starts to climb or descend to a waypoint's height as soon as it sets off toward it.
  `None` keeps the height.
- It turns toward the next waypoint early enough to roll out on the new leg, so it cuts the corner. At
  500 kt a turn has a radius of about 14.5 km, and a right angle passes about 6 km inside the waypoint.
  `ROLL_SECONDS` starts the turn a little earlier, because the aircraft needs time to bank.
- It skips a waypoint that is too close to the side to turn to. At 500 kt, keep waypoints at least 30 km apart.
- It flies over the last waypoint and then turns back toward it, until you switch the holds off.
- When you switch the holds off and on again, the route continues with the same waypoint. Reset the board
  to start from the first one.

The aircraft follows the straight line between two waypoints, also in a crosswind. The first line starts where
you switch the holds on. This is known as L1 guidance: the board aims at a point on the line some distance ahead
and banks for the circle that leads there. It uses the course from the GPS data,
because the heading is different in a crosswind.

If the aircraft weaves around the line, raise `L1_PERIOD`. If it comes back to the line too slowly, lower it.

The list of waypoints is handled in `board/route.py` and the steering in `board/guidance.py`. Like
`board/control.py`, they do not touch the hardware.

## Installing

1. Download the latest release for `PYBV11` from https://micropython.org/download/PYBV11/
   and follow the installation steps on that page.
2. Back up the scripts that are already on the board. The next step overwrites `main.py`.
3. Copy the scripts from this directory, using a computer with the board plugged in:

```
pip install mpremote
mpremote cp board/*.py :
mpremote reset
```

Update the app at the same time. The board drops every sentence without a right checksum, and older versions of the
app send some without one.

`main.py` uses the USB serial port for flight data, so do not add `print` calls to it.
Close `mpremote` before starting the simulator, because both use the same port.

## Starting FlightGear

The holds need FlightGear to answer quickly. At its default rate the height can swing by more than
100 m, so start it as described in
[docs/board-commands.md](../docs/board-commands.md#starting-flightgear):

```
fgfs --telnet=foo,bar,100,foo,5901,bar
```

Use an aircraft that can fly at 500 kt and does not override its throttles.

## Testing without a board

Run the tests with the MicroPython unix port:

```
micropython firmware/tests/run.py
```

## Known limits

- The app does not send the throttle position. Speed hold starts from
  `INITIAL_THROTTLE`, so the throttle can jump when you first switch it on.
- The speed that is held is the speed over the ground. In a strong wind the airspeed differs by up to the wind speed.
  High up, the airspeed that the app shows is also much lower than the real speed through the air.
- It does not send the elevator position either. Height hold starts with the elevator centred, or where
  the last hold left it. Trim the aircraft for level flight first, or it can lose some height.
