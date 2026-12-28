"""Experiments that can be repeated: the state at the start, then every change with its time."""

import json
import logging
import re
from pathlib import Path

from uavsim.nmea import FEET_TO_METRES
from uavsim.sensors import GPS, SILENT, WORKING

logger = logging.getLogger(__name__)

SUFFIX = '.json'


def start_actions(telemetry: dict, parameters: dict, plan: dict, faults: list[dict]) -> list[dict]:
    """The actions that bring back the present situation. Raises KeyError when flight data is missing.

    The faults are actions too, one for the condition of each sensor and so on.
    """
    actions = [
        *faults,
        {
            'action': 'wind',
            'from_deg': telemetry['wind-from-heading-deg'],
            'speed_kt': telemetry['wind-speed-kt'],
            'turbulence': telemetry['turbulence-norm'],
        },
    ]
    actions += [{'action': 'parameter', 'name': name, 'value': value} for name, value in parameters.items()]

    if plan:
        actions.append(plan)

    actions.append(
        {
            'action': 'start',
            'latitude': telemetry['latitude-deg'],
            'longitude': telemetry['longitude-deg'],
            'altitude_m': telemetry['altitude-ft'] * FEET_TO_METRES,
            'heading_deg': telemetry['heading-deg'],
            'speed_kt': telemetry['airspeed-kt'],
        }
    )

    return actions


class ScenarioRecorder:
    """Collects actions with their time in the simulator, which stands still while it is paused."""

    def __init__(self, start: list[dict], elapsed: float):
        self._start = start
        self._started_at = elapsed
        self._steps = []

    def add(self, action: dict, elapsed: float) -> None:
        self._steps.append({'at': round(max(0, elapsed - self._started_at), 2), **action})

    def steps(self) -> list[dict]:
        # An engine that fails in the scenario has to run again when the scenario is repeated.
        engines = sorted({step['index'] for step in self._steps if step['action'] == 'engine'})
        repaired = [{'action': 'engine', 'index': index, 'running': True} for index in engines]

        return [{'at': 0, **action} for action in repaired + self._start] + self._steps


class ScenarioPlayer:
    """Gives back the actions of a scenario when their time has come."""

    def __init__(self, steps: list[dict], elapsed: float):
        self._steps = sorted(steps, key=lambda step: step['at'])
        self._started_at = elapsed

    def due(self, elapsed: float) -> list[dict]:
        """Returns the actions to do now."""
        count = 0

        while count < len(self._steps) and self._steps[count]['at'] <= elapsed - self._started_at:
            count += 1

        ready, self._steps = self._steps[:count], self._steps[count:]

        return [{key: value for key, value in step.items() if key != 'at'} for step in ready]

    @property
    def finished(self) -> bool:
        return not self._steps


def _path(directory: Path, name: str) -> Path:
    if not re.fullmatch(r'\w[\w .-]*', name):
        msg = 'Use letters, digits, spaces, dots and dashes in the name'
        raise ValueError(msg)

    return directory / f'{name}{SUFFIX}'


def save(directory: Path, name: str, steps: list[dict]) -> None:
    path = _path(directory, name)
    directory.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({'steps': steps}, indent=2) + '\n', encoding='utf-8')


def _updated(step: dict) -> dict:
    """Scenarios from before the sensors were simulated know only a lost GPS."""
    match step:
        case {'action': 'gps', 'lost': lost}:
            condition = SILENT if lost else WORKING
            return {'at': step['at'], 'action': 'sensor', 'name': GPS, 'condition': condition}

    return step


def load(directory: Path, name: str) -> list[dict]:
    """Raises OSError or ValueError when there is no usable scenario with this name."""
    steps = json.loads(_path(directory, name).read_text(encoding='utf-8')).get('steps', [])

    if not all(isinstance(step.get('at'), int | float) and isinstance(step.get('action'), str) for step in steps):
        msg = f'Damaged scenario: {name}'
        raise ValueError(msg)

    return [_updated(step) for step in steps]


def names(directory: Path) -> list[str]:
    return sorted(path.stem for path in directory.glob(f'*{SUFFIX}'))
