# Board software for the PyBoard v1.1

MicroPython scripts for the UAV dashboard. They are a port of `uav.py` from
[pyboard-examples](https://github.com/kamikaze/pyboard-examples) and need only the official
MicroPython release. They were tested against v1.29.0.

The board reads flight data from the simulator over USB and shows it on the OLED. It can also
hold a speed with the throttles, steer toward a point with the ailerons and hold a height with the
elevator.

## Wiring

| Part | Connection |
| --- | --- |
| SSD1322 OLED, 256x64, 4-wire SPI | SCK Y6, MOSI Y8, DC Y2, RES Y1, CS Y5 |
| LSM303 compass, I2C (optional) | SCL Y9, SDA Y10 |

The pins are the ones `pyboard-examples` uses. Change them in `board/config.py`.

## Controls

- **Short press on USR:** next screen (flight data, attitude, compass).
- **Hold USR for one second:** switch speed, direction and height hold on or off, all together.

The targets are in `board/config.py`: `TARGET_SPEED_KT` is 500 kt, and `TARGET_LAT` and `TARGET_LON`
are Riga airport. The height is the one the aircraft has when you switch the holds on. To hold a fixed
height instead, set `TARGET_ALTITUDE_M` in metres above sea level. On the first screen, the number in
brackets after the heading is the direction to the airport, and the one after the altitude is the height
being held.

- The holds need position, speed and attitude. They release when any of these stops for two seconds.
- On release the ailerons go to the centre and the throttle stays where it was. The elevator stays where
  it kept the aircraft level, so take over the height yourself.
- The aircraft flies over the target and then turns back toward it, until you switch the holds off.
- Climbs and descents are limited to 10 m/s. The board does not know the height of the ground.
- Switch off any autopilot in the simulator, because it would move the same controls.
- Direction hold points the nose at the target, so a crosswind makes the path curve.

Bank is limited to 25 degrees. If the aircraft rocks from side to side, lower `AILERON_PER_BANK_ERROR`.
If the nose keeps going up and down, lower `ELEVATOR_PER_PATH_ERROR` and `ELEVATOR_TRIM_RATE` together.
The PID panel on the map replaces
the gains until the next reset. The green LED means that data is arriving.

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

Update the simulator at the same time. The board drops position and speed sentences with a
wrong checksum, which is what older versions of the simulator send.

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

- The simulator does not report the throttle position. Speed hold starts from
  `INITIAL_THROTTLE`, so the throttle can jump when you first switch it on.
- It does not report the elevator position either. Height hold starts with the elevator centred, or where
  the last hold left it. Trim the aircraft for level flight first, or it can lose some height.
