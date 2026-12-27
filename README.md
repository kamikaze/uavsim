# UAVSim
UAV simulator that sends NMEA sentences to external devices (i.e. a real UAV).

The application is a single-process asyncio program with a lightweight in-memory pub/sub bus. The UI is built with PySide6 and integrated with asyncio via qasync. Components (sim, UAV, stats) run as asyncio tasks and communicate over topics like `sim.telemetry`, `uav.cmd`, `map.position`, and `map.pid`.

## Prerequisites
- Python 3.15.x
- HDF5 headers, `pkg-config` and a C compiler, because h5py has no ready-made wheel for Python 3.15 yet. On Debian or Ubuntu: `sudo apt install gcc libhdf5-dev pkg-config`. On Fedora: `sudo dnf install gcc hdf5-devel pkgconf-pkg-config`.
- Optional: [FlightGear](https://www.flightgear.org/download/) 2024.1.8 or later, [started with telnet](docs/board-commands.md#starting-flightgear) on 127.0.0.1:5901
- Optional: a PyBoard on USB. The app finds it by its USB id (`f055:9800`, the official MicroPython firmware in its default mode), also when it is plugged in later or reconnected.

## Setup with uv (recommended)
1. Install uv: https://docs.astral.sh/uv/
2. Sync dependencies:
   - `uv sync`
3. Run the app:
   - `uv run -m uavsim`

The commands that the board can send, and the FlightGear start option that they need, are in
[docs/board-commands.md](docs/board-commands.md).

## Run with Podman
Build the image, then start it on a Linux desktop with X11 or XWayland:

```sh
podman build -t uavsim .
podman run --rm \
  --network host \
  --env DISPLAY \
  --volume /tmp/.X11-unix:/tmp/.X11-unix \
  --security-opt label=disable \
  uavsim
```

- `--network host` lets the app reach FlightGear on 127.0.0.1:5901.
- For a board, plug it in first and add `--device /dev/ttyACM0 --group-add keep-groups`. Your user needs access to the port, usually through the `dialout` group.
- If the X server refuses the connection, allow your own user with `xhost +si:localuser:$USER`.

## Development
- Source code is under `src/`.
- Tests are under `tests/` and can be run with `uv run --group testing pytest`.

## Notes
- Crossbar/Autobahn have been removed. The older modules (`uavsim.*_adapter`, `uavsim.launcher`) are gone too.
