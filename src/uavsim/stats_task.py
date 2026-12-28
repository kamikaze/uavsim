import asyncio
import logging
import sqlite3
import time
from pathlib import Path
from typing import TYPE_CHECKING

from uavsim.board import BoardState, Estimate
from uavsim.bus import bus
from uavsim.recording import Recorder, new_recording_path
from uavsim.storage import flights_dir

if TYPE_CHECKING:
    from uavsim.uav_task import Check

logger = logging.getLogger(__name__)


class FlightRecorder:
    """Records telemetry together with what the board wants, so that both can be plotted."""

    def __init__(self, directory: Path):
        self._directory = directory
        self._recorder: Recorder | None = None
        self._board = {}
        self._estimate = {}
        self._check = {}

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

    def set_estimate(self, estimate: Estimate) -> None:
        """What the board has worked out, next to the true values under almost the same names."""
        self._estimate = {
            'estimate-roll-deg': estimate.roll_deg,
            'estimate-pitch-deg': estimate.pitch_deg,
            'estimate-heading-deg': estimate.heading_deg,
            'estimate-altitude-ft': None if estimate.altitude_m is None else estimate.altitude_m / 0.3048,
            'estimate-groundspeed-kt': estimate.speed_kt,
            'estimate-airspeed-kt': estimate.airspeed_kt,
            'sensor-faults': ' '.join(estimate.faults),
        }

    def set_check(self, check: Check) -> None:
        self._check = {
            'position-error-m': check.position_error_m,
            'link-delay-ms': check.delay_ms,
            'link-lost': check.lost,
        }

    def add(self, telemetry: dict) -> None:
        # The file is created with the first sample, so that a start without FlightGear leaves none.
        if self._recorder is None:
            path = new_recording_path(self._directory)
            self._recorder = Recorder(path)
            logger.info('Recording the flight to %s', path)

        self._recorder.add(telemetry['dt'], telemetry | self._board | self._estimate | self._check)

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
    checks = bus.subscribe('board.check')

    def handle_report(report) -> None:
        match report:
            case BoardState():
                recorder.set_board_state(report)
            case Estimate():
                recorder.set_estimate(report)

    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(_record(telemetry, recorder.add))
            tasks.create_task(_record(actions, recorder.add_event))
            tasks.create_task(_record(reports, handle_report))
            tasks.create_task(_record(checks, recorder.set_check))
    finally:
        recorder.close()
