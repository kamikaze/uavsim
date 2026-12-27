# Commands from the board

The board controls the aircraft by sending text lines over the USB serial port. Each line sets one control:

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

These are times measured with FlightGear 2024.1.8 at about 30 frames per second:

| | `--telnet=5901` | `--telnet=foo,bar,100,foo,5901,bar` |
| --- | --- | --- |
| One telemetry read | 1.4 s | 0.23 s |
| One command | 0.4 s | 0.07 s |

Telemetry and commands share one connection, so a command can also wait for a telemetry read to finish.

## Aircraft differences

An aircraft can override these properties. The Cessna 172P that comes with FlightGear 2024.1 has two engine
variants and uses the throttle of the selected one, so with its default engine only command 1 changes the power.
Commands 3, 4 and 5 work. In FlightGear 2020.3 commands 1 and 2 have no effect on it.
