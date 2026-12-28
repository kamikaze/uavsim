"""Flight recordings: one SQLite file per flight, with one row per telemetry sample.

A sample is stored as JSON, so that new telemetry values need no change here. Everything that knows about the
storage is in this module, so that another database can replace it without touching the recorder task or the plot.
"""

import json
import math
import sqlite3
from contextlib import suppress
from datetime import datetime
from pathlib import Path

RECORDINGS_DIR = Path('/tmp')
SUFFIX = '.sqlite'


def new_recording_path(directory: Path) -> Path:
    # Local time, because the name is for people.
    return directory / f'uavsim-{datetime.now().astimezone():%Y%m%d-%H%M%S}{SUFFIX}'


def latest_recording(directory: Path) -> Path | None:
    return max(directory.glob(f'uavsim-*{SUFFIX}'), default=None)


def _storable(value):
    # JSON has no NaN or infinity.
    return None if isinstance(value, float) and not math.isfinite(value) else value


class Recorder:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self._db = sqlite3.connect(path, autocommit=True)
        # Readers and the recorder do not block each other in this mode.
        self._db.execute('PRAGMA journal_mode = WAL')
        self._db.execute('PRAGMA synchronous = NORMAL')
        self._db.execute(
            'CREATE TABLE IF NOT EXISTS sample (id INTEGER PRIMARY KEY, time REAL NOT NULL, data TEXT NOT NULL)'
        )

    def add(self, time: float, values: dict) -> None:
        data = json.dumps({name: _storable(value) for name, value in values.items()})
        self._db.execute('INSERT INTO sample (time, data) VALUES (?, ?)', (time, data))

    def close(self) -> None:
        # Leaves a single file that can be copied. Not possible while a plot is open, which does no harm.
        with suppress(sqlite3.OperationalError):
            self._db.execute('PRAGMA journal_mode = DELETE')

        self._db.close()


class Recording:
    """Reads a recording, also while it is being written."""

    def __init__(self, path: Path):
        self._db = sqlite3.connect(f'{path.resolve().as_uri()}?mode=ro', uri=True, autocommit=True)

    def signals(self) -> list[str]:
        """Names of the numeric values in the latest sample."""
        row = self._db.execute('SELECT data FROM sample ORDER BY id DESC LIMIT 1').fetchone()

        if row is None:
            return []

        return sorted(name for name, value in json.loads(row[0]).items() if type(value) in (int, float))

    def read(self, signal: str, after_id: int = 0) -> list[tuple[int, float, float | None]]:
        """Returns (id, time, value) of the samples that follow the given id."""
        return self._db.execute(
            'SELECT id, time, data ->> ? FROM sample WHERE id > ? ORDER BY id', (signal, after_id)
        ).fetchall()

    def close(self) -> None:
        self._db.close()
