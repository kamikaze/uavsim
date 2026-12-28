"""Where the app keeps its files."""

import os
from pathlib import Path


def data_dir() -> Path:
    base = os.environ.get('XDG_DATA_HOME')

    return (Path(base) if base else Path.home() / '.local' / 'share') / 'uavsim'


def flights_dir() -> Path:
    return data_dir() / 'flights'


def scenarios_dir() -> Path:
    return data_dir() / 'scenarios'
