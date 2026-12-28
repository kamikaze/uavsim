import logging
import sqlite3
from pathlib import Path

from uavsim.bus import bus
from uavsim.recording import RECORDINGS_DIR, Recorder, new_recording_path

logger = logging.getLogger(__name__)


async def run_stats(output_dir: Path = RECORDINGS_DIR):
    q = bus.subscribe('sim.telemetry')
    recorder = None

    try:
        while True:
            telemetry = await q.get()

            try:
                # The file is created with the first sample, so that a start without FlightGear leaves none.
                if recorder is None:
                    path = new_recording_path(output_dir)
                    recorder = Recorder(path)
                    logger.info('Recording the flight to %s', path)

                recorder.add(telemetry['dt'], telemetry)
            except (OSError, sqlite3.Error) as e:
                logger.warning('Failed to record telemetry: %s', e)
    finally:
        if recorder is not None:
            recorder.close()
