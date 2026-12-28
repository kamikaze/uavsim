# UAVSim
UAV simulator that sends NMEA sentences to external devices (i.e. a real UAV).

The application is a single-process asyncio program with a lightweight in-memory pub/sub bus. The UI is built with PySide6 and integrated with asyncio via qasync. Components (sim, UAV, stats) run as asyncio tasks and communicate over topics like `sim.telemetry`, `uav.cmd`, `board.report` and `experiment.action`.

## Prerequisites
- Python 3.15.x
- Optional: [FlightGear](https://www.flightgear.org/download/) 2024.1.8 or later, [started with telnet](docs/board-commands.md#starting-flightgear) on 127.0.0.1:5901
- Optional: a PyBoard on USB. The app finds it by its USB id (`f055:9800`, the official MicroPython firmware in its default mode), also when it is plugged in later or reconnected.

## Setup with uv (recommended)
1. Install uv: https://docs.astral.sh/uv/
2. Sync dependencies:
   - `uv sync`
3. Run the app:
   - `uv run -m uavsim`

The lines that the app and the board send each other, and the FlightGear start option that they need, are in
[docs/board-commands.md](docs/board-commands.md).

## Using the app
FlightGear and the board can start, stop and restart at any time. The app connects to them again.

**Map.** Drag to move the map and scroll to zoom. Right-click to move the aircraft or to add a waypoint. The line with the waypoints is the flight plan in the board, with labels for the take-off and the landing and the runways in black. The part that the aircraft has passed is blue and the part ahead is gray, with the next waypoint darker. A plan that is not sent yet is orange. The red line is the flown track.

**Monitor.** Flight data, and plots of the last two minutes with the targets of the board as an orange line.

**Experiment.** Changes the simulated world while the flight goes on:
- Wind and turbulence apply at once and at every height. "FlightGear's weather" gives the weather back to FlightGear.
- Height and airspeed change at once. Airspeed and engine changes need an aircraft that uses the JSBSim flight model.
- Faults: no GPS, late flight data, and engines that stop.
- Scenarios: press "Record a new scenario", make your changes and save it. Playing it brings back the position, height, heading, speed, wind, board settings and flight plan from the start of the recording, and then repeats your changes at the same times. Switch the autopilot on yourself with the USR button. Scenarios are JSON files in `~/.local/share/uavsim/scenarios`.

**Board.** The settings from the board's `config.py`, with their real values. Changes last until the board restarts. The board refuses values outside its limits.

**Flight plan.** Choose the airport and runway for the take-off and for the landing, and add waypoints between them with a right-click on the map. Then press "Send to board". The plan also lasts until the board restarts.

To fly it from runway to runway:
1. Press "Put the aircraft on this runway". FlightGear loads the scenery there, which can take a minute, and the engines start.
2. Hold the USR button on the board for one second. The aircraft takes off, flies along the waypoints, lands and brakes until it stands still. "Autopilot" at the top shows what it is doing.

Hold USR again at any time to take over yourself. In the air, USR continues with the route instead of a take-off. The limits are in [firmware/README.md](firmware/README.md#take-off-and-landing).

The airports are the ones of FlightGear 2024.1, so that the runways match its scenery. They are not for real navigation: some runways have changed since. The elevations of the runway ends come from [OurAirports](https://ourairports.com/data/). To make the list again, run `uv run -m uavsim.airports <apt.dat.gz> <runways.csv>` with `Airports/apt.dat.gz` from FlightGear's data and `runways.csv` from OurAirports.

## Flight recordings
The app records every flight to its own SQLite file, `~/.local/share/uavsim/flights/uavsim-<date>-<time>.sqlite`, 20 times per second. It also records the targets of the board, and every change that you make. An hour takes roughly 80 MB. Set `XDG_DATA_HOME` to keep the files somewhere else. Close the plot first and then the app; the recording is then a single file. If a `-wal` file is left beside it, copy that too.

Plot a value, also while the flight is still being recorded:

```sh
uv run -m uavsim.plot                                  # airspeed of the latest flight
uv run -m uavsim.plot altitude-ft --file flight.sqlite
uv run -m uavsim.plot roll-deg --file one.sqlite --file two.sqlite  # compare flights
```

Dashed lines mark your changes. When all the flights played a scenario, they are lined up at its start, otherwise at the start of the recording.

Any SQLite tool can read the file. Each row of the `sample` table has the Unix time and all values as JSON, and the `event` table has the changes in the same form:

```sql
SELECT time, data ->> 'airspeed-kt', data ->> 'altitude-ft' FROM sample;
```

## Run with Podman
Build the image, then start it on a Linux desktop with X11 or XWayland:

```sh
podman build -t uavsim .
mkdir -p ~/.local/share/uavsim
podman run --rm \
  --network host \
  --env DISPLAY \
  --volume /tmp/.X11-unix:/tmp/.X11-unix \
  --volume ~/.local/share/uavsim:/root/.local/share/uavsim \
  --security-opt label=disable \
  uavsim
```

- The second volume keeps the flight recordings and scenarios.
- `--network host` lets the app reach FlightGear on 127.0.0.1:5901.
- For a board, plug it in first and add `--device /dev/ttyACM0 --group-add keep-groups`. Your user needs access to the port, usually through the `dialout` group.
- If the X server refuses the connection, allow your own user with `xhost +si:localuser:$USER`.

## Development
- Source code is under `src/`.
- Tests are under `tests/` and can be run with `uv run --group testing pytest`.

## Notes
- Crossbar/Autobahn have been removed. The older modules (`uavsim.*_adapter`, `uavsim.launcher`) are gone too.
