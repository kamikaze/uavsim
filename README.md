# UAVSim
UAV simulator that sends NMEA sentences to external devices (i.e. a real UAV).

The application is a single-process asyncio program with a lightweight in-memory pub/sub bus. The UI is built with PyQt5 and integrated with asyncio via qasync. Components (sim, UAV, stats) run as asyncio tasks and communicate over topics like `sim.telemetry`, `uav.cmd`, `map.position`, and `map.pid`.

## Prerequisites
- Python 3.14.x
- Optional: FlightGear (fgfs) running with telnet on 127.0.0.1:5901
- Optional: a PyBoard on USB. The app finds it by its USB id (`f055:9800`, the official MicroPython firmware in its default mode), also when it is plugged in later or reconnected.

## Setup with uv (recommended)
1. Install uv: https://docs.astral.sh/uv/
2. Sync dependencies:
   - `uv sync`
3. Run the app:
   - `uv run -m uavsim`

## Development
- Source code is under `src/`.
- Tests are under `tests/` and can be run with `uv run --group testing pytest`.

## Notes
- Crossbar/Autobahn have been removed. The older modules (`uavsim.*_adapter`, `uavsim.launcher`) are gone too.
