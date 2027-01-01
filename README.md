# UAVSim
UAV simulator that gives an external device, such as the PyBoard of a real UAV, the data of its sensors and flies the aircraft in FlightGear with its controls.

The application is a single-process asyncio program with a lightweight in-memory pub/sub bus. The UI is built with PySide6 and integrated with asyncio via qasync. Components (sim, UAV, stats) run as asyncio tasks and communicate over topics like `sim.motion`, `sim.telemetry`, `board.controls`, `board.report` and `experiment.action`.

## Prerequisites
- Python 3.15.x
- Optional: [FlightGear](https://www.flightgear.org/download/) 2024.1.8 or later, [started with these options](docs/board-commands.md#starting-flightgear)
- Optional: a PyBoard on USB. The app finds it by its USB id (`f055:9800`, the official MicroPython firmware in its default mode), also when it is plugged in later or reconnected.

## Setup with uv (recommended)
1. Install uv: https://docs.astral.sh/uv/
2. Sync dependencies:
   - `uv sync`
3. Run the app:
   - `uv run -m uavsim`

The repository has an aircraft for FlightGear, a [foam F-35 with an electric ducted fan](docs/board-commands.md#the-foam-f-35), and the board is set up for it. [Another aircraft](firmware/README.md#aircraft) needs other settings on the board.

The lines that the app and the board send each other, and the FlightGear start options that they need, are in
[docs/board-commands.md](docs/board-commands.md).

To try the autopilot on a real PyBoard, follow [the steps for the first flight](docs/first-board-flight.md).

## Using the app
FlightGear and the board can start, stop and restart at any time. The app connects to them again.

**Map.** Drag to move the map and scroll to zoom. Right-click to move the aircraft or to add a waypoint. The line with the waypoints is the flight plan in the board, with labels for the take-off and the landing and the runways in black. The part that the aircraft has passed is blue and the part ahead is gray, with the next waypoint darker. A plan that is not sent yet is orange. The red line is the flown track.

**Monitor.** Flight data, and plots of the last two minutes with the targets of the board as an orange line. Below them is how far the board's own values are off from the true ones in FlightGear, and the delay from its motion sensor to the controls.

**Experiment.** Changes the simulated world while the flight goes on:
- "What the board flies by" switches between the exact values from FlightGear, for the most precise flight, and [simulated sensors](#simulated-sensors), to see how a real aircraft would fly. It starts with the exact values.
- Wind and turbulence apply at once and at every height. "FlightGear's weather" gives the weather back to FlightGear.
- Height and airspeed change at once. Airspeed and engine changes need an aircraft that uses the JSBSim flight model.
- Faults, which matter only with simulated sensors: each sensor can stop sending (silent) or repeat its last value (frozen), sensor data can be late, and engines can stop. "Sensor errors" makes noise, drift and offsets of all sensors larger, or switches them off with 0.
- Scenarios: press "Record a new scenario", make your changes and save it. Playing it brings back the position, height, heading, speed, wind, board settings and flight plan from the start of the recording, and then repeats your changes at the same times. Switch the autopilot on yourself with the USR button. Scenarios are JSON files in `~/.local/share/uavsim/scenarios`.

**Board.** The settings from the board's `config.py` and the file of its aircraft, with their real values. Changes last until the board restarts. The board refuses values outside its limits.

**Flight plan.** Choose the airport and runway for the take-off and for the landing, and add waypoints between them with a right-click on the map. Then press "Send to board". The plan also lasts until the board restarts.

To fly it from runway to runway:
1. Press "Put the aircraft on this runway". FlightGear loads the scenery there, which can take a minute, and the engines start.
2. Hold the USR button on the board for one second. The aircraft takes off, flies along the waypoints, lands and brakes until it stands still. "Autopilot" at the top shows what it is doing.

Hold USR again at any time to take over yourself. In the air, USR continues with the route instead of a take-off. The limits are in [firmware/README.md](firmware/README.md#take-off-and-landing).

The airports are the ones of FlightGear 2024.1, so that the runways match its scenery. They are not for real navigation: some runways have changed since. The elevations of the runway ends come from [OurAirports](https://ourairports.com/data/). To make the list again, run `uv run -m uavsim.airports <apt.dat.gz> <runways.csv>` with `Airports/apt.dat.gz` from FlightGear's data and `runways.csv` from OurAirports.

## Simulated sensors
With "Simulated sensors" chosen, the board does not use the true position or attitude. It gets the bytes of the inexpensive chips that a real aircraft could have, each at its own rate, and works out the rest itself. [firmware/README.md](firmware/README.md#sensors) lists the chips and says how to replace a simulated one with a real one.

- In `src/uavsim/sensors.py` each chip has its noise, offset, drift, delay and range, mostly from its data sheet. Vibration, the iron in the aircraft, and the 4 m at which the laser first sees a runway are guesses.
- The motion comes from FlightGear with every frame. A steady 60 frames per second or more gives the best result.
- Not simulated: servos (the controls in FlightGear move at once, except on the foam F-35), the bending of the aircraft, ice or water in the pitot tube, buildings that reflect GPS signals, and a failing power supply.

## Flight recordings
The app records every flight to its own SQLite file, `~/.local/share/uavsim/flights/uavsim-<date>-<time>.sqlite`, 20 times per second. It also records the targets of the board, what the board has worked out and how far that is off, and every change that you make. An hour takes roughly 80 MB. Set `XDG_DATA_HOME` to keep the files somewhere else. Close the plot first and then the app; the recording is then a single file. If a `-wal` file is left beside it, copy that too.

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
