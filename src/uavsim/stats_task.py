import asyncio
import logging
import sqlite3
import time
from pathlib import Path

from uavsim.board import BoardState
from uavsim.bus import bus
from uavsim.recording import Recorder, new_recording_path
from uavsim.storage import flights_dir

logger = logging.getLogger(__name__)


class FlightRecorder:
    """Records telemetry together with what the board wants, so that both can be plotted."""

    def __init__(self, directory: Path):
        self._directory = directory
        self._recorder: Recorder | None = None
        self._board = {}

    def set_board_state(self, state: BoardState) -> None:
        self._board = {
            'hold': state.hold,
            'low-speed': state.low_speed,
            'target-speed-kt': state.target_speed_kt,
            'target-altitude-ft': None if state.target_altitude_m is None else state.target_altitude_m / 0.3048,
            'target-roll-deg': state.target_bank_deg,
            'waypoint': state.waypoint,
            'phase': state.phase,
        }

    def add(self, telemetry: dict) -> None:
        # The file is created with the first sample, so that a start without FlightGear leaves none.
        if self._recorder is None:
            path = new_recording_path(self._directory)
            self._recorder = Recorder(path)
            logger.info('Recording the flight to %s', path)

        self._recorder.add(telemetry['dt'], telemetry | self._board)

    def add_event(self, action: dict) -> None:
        if self._recorder is not None:
            self._recorder.add_event(time.time(), action)

    def close(self) -> None:
        if self._recorder is not None:
            self._recorder.close()


async def _record(queue: asyncio.Queue, handle) -> None:
    while True:
        item = await queue.get()

        try:
            handle(item)
        except (OSError, sqlite3.Error) as e:
            logger.warning('Failed to record the flight: %s', e)


async def run_stats(output_dir: Path | None = None):
    recorder = FlightRecorder(output_dir or flights_dir())
    telemetry = bus.subscribe('sim.telemetry')
    actions = bus.subscribe('experiment.action')
    reports = bus.subscribe('board.report')

    def handle_report(report) -> None:
        if isinstance(report, BoardState):
            recorder.set_board_state(report)

    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(_record(telemetry, recorder.add))
            tasks.create_task(_record(actions, recorder.add_event))
            tasks.create_task(_record(reports, handle_report))
    finally:
        recorder.close()
