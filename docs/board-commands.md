# Lines between the app and the board

The app and the board send each other text lines over the USB serial port. Install both from the same version.

## Commands from the board

The board controls the aircraft with short lines. Each line sets one control:

```
<id>,<value>\n
```

| Id | Control | Value | Positive value | FlightGear property |
| --- | --- | --- | --- | --- |
| 1 | Throttle, first engine | 0 to 1 | More power | `/controls/engines/engine[0]/throttle` |
| 2 | Throttle, second engine | 0 to 1 | More power | `/controls/engines/engine[1]/throttle` |
| 3 | Aileron | -1 to 1 | Rolls right | `/controls/flight/aileron` |
| 4 | Elevator | -1 to 1 | **Nose down** | `/controls/flight/elevator` |
| 5 | Rudder | -1 to 1 | Yaws right | `/controls/flight/rudder` |

For example, `3,0.250` moves the ailerons a quarter of the way to the right, and `4,-0.100` raises the nose gently.

- Use a decimal point and no spaces. Three decimals are enough.
- A value outside the range is limited to the nearest end of it.
- A line with an unknown id, or with a value that is not a finite number, is skipped.
- A control keeps its last value until a new one arrives. Send 0 to centre a surface when a hold is switched off.
- A value equal to the last one sent for that control is not sent to FlightGear again.

## Sentences

All other lines are sentences in the NMEA 0183 form, `$NAME,field,...*checksum`. The checksum is the XOR of all bytes between
`$` and `*`, as two hexadecimal digits. A line with a wrong checksum is dropped. An empty field means no value.

Flight data, from the app to the board, 20 times per second:

| Sentence | Fields |
| --- | --- |
| `GPGGA`, `GPRMC` | Position, height above sea level, time, speed over the ground and course, as from a GPS receiver |
| `EXAIR` | Airspeed in knots |
| `EXINJ` | Heading, roll, pitch, yaw in degrees, `NA`. The board acts on a set when this last sentence arrives |

Requests from the app:

| Sentence | Fields | Answer |
| --- | --- | --- |
| `EXGET` | None | One `EXPAR` for each setting and one `EXWPT` for each waypoint |
| `EXSET` | Name, value | `EXPAR` with the value that now applies, which is the old one if the board refused the new one |
| `EXWPT` | Number from 1, count, latitude, longitude, height in metres | The whole new route as `EXWPT` lines, once every waypoint has arrived in order |

Reports from the board:

| Sentence | Fields |
| --- | --- |
| `EXSTA` | Holds on (0 or 1), too slow (0 or 1), target speed in knots, target height in metres, target bank in degrees, next waypoint, number of waypoints, throttle, elevator. Twice per second while flight data arrives |
| `EXPAR` | Name, value, lowest, highest, whether it may be empty (0 or 1), value in `config.py` |
| `EXWPT` | As above |

The app writes and reads these in `src/uavsim/nmea.py` and `src/uavsim/board.py`, the board in `firmware/board/link.py`. The
settings and their limits are in `firmware/board/parameters.py`.

## Starting FlightGear

FlightGear answers its telnet port only 5 times per second by default, which is too slow for steering.
Ask for 100 times per second instead:

```
fgfs --telnet=foo,bar,100,foo,5901,bar
```

The app was tested with FlightGear 2024.1.8 from the [official download page](https://www.flightgear.org/download/).
On Linux that is an AppImage, so make it executable once and run it in place of `fgfs`:

```
chmod +x flightgear-2024.1.8-linux-amd64.AppImage
./flightgear-2024.1.8-linux-amd64.AppImage --telnet=foo,bar,100,foo,5901,bar
```

The first start asks to download the base data files, about 2 GB. Press Download.

If you start FlightGear from its launcher, add the `--telnet` option under Settings, Additional Settings.

With this option the app gets 20 sets of flight data per second, each about 0.05 s old, measured with FlightGear 2024.1.8 at
78 frames per second. FlightGear answers at most once per frame, so a low frame rate makes the data older.

## Aircraft differences

An aircraft can override these properties. The Cessna 172P that comes with FlightGear 2024.1 has two engine
variants and uses the throttle of the selected one, so with its default engine only command 1 changes the power.
Commands 3, 4 and 5 work. In FlightGear 2020.3 commands 1 and 2 have no effect on it.
