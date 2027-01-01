# Lines between the app and the board

The app and the board send each other lines over the USB serial port. Install both from the same version.

- Fast data starts with `#`: the simulated sensors and the exact motion, to the board, and the controls, to the app. It is binary.
- Settings, flight plans, reports and messages start with `$`. They are text.
- A simulated GPS receiver sends the same text as a real one.

The board decides which sensors it wants from the app. It says so in `EXVER`, together with the version of these lines. The app
shows a warning when the version is not its own, and then sends no sensor data. Raise `VERSION` in `firmware/board/link.py` and
in `src/uavsim/board.py` with every change of a line.

## Fast messages

```
#<base64>\n
```

Base64 costs a third more bytes. In return, a message never contains a line end, a damaged one never hides the next, and Ctrl-C
on the port still stops the program on the board. The bytes inside:

| Bytes | Meaning |
| --- | --- |
| 1 | Kind of message |
| 1 | Number of the message, which counts from 0 to 255 for each kind. A gap means that messages were lost |
| 0 or more | Data |
| 2 | The low half of the CRC-32 of all bytes before it, lowest byte first |

A message with a wrong checksum is dropped.

| Kind | Message | Data | Per second |
| --- | --- | --- | --- |
| 0 | Gyroscope and accelerometer, ICM-42688-P | Registers 0x1F to 0x2A: acceleration x, y, z, turn rate x, y, z. 16 bits each, highest byte first | 50 |
| 1 | Compass, LSM303DLHC | Registers 0x03 to 0x08: field x, z, y. 16 bits each, highest byte first | 15 |
| 2 | Barometer, BMP280 | Registers 0xF7 to 0xFC: pressure and temperature, 20 bits each, highest byte first | 25 |
| 3 | Pitot tube, MS4525DO | Its 4 bytes: pressure difference and temperature | 20 |
| 4 | Laser, Benewake TF-Luna | Registers 0x00 to 0x03: centimetres and strength of the light, 16 bits each, lowest byte first | 20 |
| 16 | Controls, from the board | See below | 25, at once after a motion message |
| 32 | The simulator is paused | None | 2 |
| 33 | Exact motion of the aircraft | See below | Up to 50 |

The data of a sensor is exactly what the real chip gives, so the board reads both with the same code. A real BMP280 also has
calibration numbers of its own. The simulated one uses the example numbers from the data sheet.

The GPS receiver sends `$GNRMC` and `$GNGGA` 10 times per second.

### Exact motion

The app sends it while "Exact values from FlightGear" is chosen, together with the sensors. All numbers have the lowest byte first.

| Bytes | Value |
| --- | --- |
| 2 | Time in the simulator in milliseconds, which starts again from 0 after 65535 |
| 4, 4 | Latitude and longitude in 0.0000001 degrees |
| 4 | Height above sea level in metres, a float like all that follow |
| 4, 4, 4 | Speed to the north, to the east and upward in m/s |
| 4, 4, 4 | Roll, pitch and heading in degrees |
| 4 | Airspeed in knots |
| 4 | Height above the ground in metres, or NaN |

The board flies by these values as long as the last ones are at most 0.2 seconds old, and by its sensors otherwise. It follows the
sensors all the time, so it can change over at once. It ignores this message when it moves real servos.

### Controls

All numbers have the lowest byte first.

| Bytes | Control | Value | Positive value |
| --- | --- | --- | --- |
| 1 | Number of the last motion message that the board had, from which the app works out the delay | | |
| 2 | Throttle, all engines | 0 to 10000 | More power |
| 2 | Aileron | -10000 to 10000 | Rolls right |
| 2 | Elevator | -10000 to 10000 | **Nose down** |
| 2 | Rudder, and the nose wheel | -10000 to 10000 | Yaws right |
| 1 | Landing gear | 0 to 200, 255 for untouched | Down |
| 1 | Flaps | 0 to 200, 255 for untouched | Down |
| 1 | Wheel brakes | 0 to 200, 255 for untouched | Brakes more |

- The app sends FlightGear only the values that changed.
- Full brakes also set the parking brake, and less than that releases it.
- The board leaves gear, flaps and brakes alone until its first take-off or landing.

### Reading the messages

Write everything on the link to a file, and then make it readable:

```
UAVSIM_LINK_LOG=link.log uv run -m uavsim
uv run -m uavsim.wire link.log
```

Each line has the time in seconds, `>` for a line to the board or `<` for one from it, and the line itself.

## Sentences

They have the NMEA 0183 form, `$NAME,field,...*checksum`. The checksum is the XOR of all bytes between
`$` and `*`, as two hexadecimal digits. A line with a wrong checksum is dropped. An empty field means no value.

Requests from the app:

| Sentence | Fields | Answer |
| --- | --- | --- |
| `EXGET` | None | `EXVER`, one `EXPAR` for each setting, two `EXRWY`, and one `EXWPT` for each waypoint |
| `EXSET` | Name, value | `EXPAR` with the value that now applies, which is the old one if the board refused the new one |
| `EXRWY` | `D` for the departure or `A` for the arrival runway, name, latitude, longitude and elevation in metres of its start, the same of its end. All fields after the letter are empty when there is no runway | None, it waits for the waypoints |
| `EXWPT` | Number from 1, count, latitude, longitude, height in metres. `EXWPT,0,0,,,` for a plan without waypoints | The plan that now applies as `EXRWY` and `EXWPT` lines, once every waypoint has arrived in order |

Reports from the board:

| Sentence | Fields |
| --- | --- |
| `EXSTA` | Autopilot on (0 or 1), too slow (0 or 1), target speed in knots, target height in metres, target bank in degrees, next waypoint, number of waypoints, throttle, elevator, phase of the flight. Twice per second |
| `EXVER` | Version of the lines, the aircraft that the board is set up for as FlightGear calls it (`/sim/aero`), range of the airspeed sensor in psi, and the names of the sensors that the app has to simulate: `imu`, `compass`, `baro`, `airspeed`, `height`, `gps` |
| `EXEST` | What the board has worked out from the sensors: roll, pitch, heading in degrees, height in metres, speed over the ground and airspeed in knots, height above the ground in metres, latitude, longitude, one digit per sensor in the order above (1 when it sends nothing useful), number of lost messages. Four times per second |
| `EXPAR` | Name, value, lowest, highest, whether it may be empty (0 or 1), value in `config.py` |
| `EXRWY`, `EXWPT` | As above |
| `EXMSG` | A message for the user, for example why the board does not take off |

The phases are `OFF`, `TAKEOFF`, `CLIMB`, `ROUTE`, `APPROACH`, `FLARE`, `ROLLOUT`, `LANDED` and `GO ROUND`. The next waypoint is
one more than the number of waypoints when the aircraft flies to the arrival runway. A runway that is not sent with the
waypoints stays as it was.

The app writes and reads the lines in `src/uavsim/wire.py`, `nmea.py` and `board.py`, the board in `firmware/board/link.py`. The
settings and their limits are in `firmware/board/parameters.py`.

## Starting FlightGear

FlightGear answers its telnet port only 5 times per second by default, which is too slow for steering.
Ask for 100 times per second instead. The second option makes FlightGear send the motion of the aircraft with every frame,
which the exact values and the simulated sensors need:

```
fgfs --telnet=foo,bar,100,foo,5901,bar --generic=socket,out,100,127.0.0.1,5503,udp,insgns-truth
```

FlightGear comes with the file for it, so there is nothing to install. Without this option the app uses the flight data from
telnet, which are 20 values per second. The board can fly with them, but less precisely.

The app was tested with FlightGear 2024.1.8 from the [official download page](https://www.flightgear.org/download/).
On Linux that is an AppImage, so make it executable once and run it in place of `fgfs`:

```
chmod +x flightgear-2024.1.8-linux-amd64.AppImage
./flightgear-2024.1.8-linux-amd64.AppImage --telnet=foo,bar,100,foo,5901,bar \
  --generic=socket,out,100,127.0.0.1,5503,udp,insgns-truth
```

The first start asks to download the base data files, about 2 GB. Press Download.

If you start FlightGear from its launcher, add both options under Settings, Additional Settings.

With `--telnet` the app gets 20 sets of flight data per second, each about 0.05 s old, measured with FlightGear 2024.1.8 at
78 frames per second. FlightGear answers at most once per frame, so a low frame rate makes the data older.

## The foam F-35

The aircraft that the board is set up for is in `flightgear/f35-foam` of this repository. Add these options to the ones above, with the
full path of your copy:

```
--fg-aircraft=/path/to/uavsim/flightgear --aircraft=f35-foam
```

It is a small electric jet, so look at it from outside with V. Its speeds are far below those of other jets: it takes off at
about 35 kt and its top speed is about 80 kt. The battery never runs out, unlike that of the real one, which lasts 4 to 5 minutes.
The brakes stand for a hand that holds the aircraft until the take-off. [firmware/README.md](../firmware/README.md#aircraft) says what
in the flight model is known and what is a guess.

## Aircraft differences

An aircraft can override these properties. The Cessna 172P that comes with FlightGear 2024.1 has two engine
variants and uses the throttle of the selected one, so with its default engine only the throttle of the first engine
changes the power. Ailerons, elevator and rudder work. In FlightGear 2020.3 the throttle has no effect on it.
