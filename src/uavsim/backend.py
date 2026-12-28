"""What the window shows and does. The window itself is in resources/main.qml."""

import time
from dataclasses import asdict, astuple
from pathlib import Path
from typing import TYPE_CHECKING

from PySide6.QtCore import Property, QObject, Signal, Slot

from uavsim import airports, scenario
from uavsim.board import (
    ARRIVAL,
    DEPARTURE,
    MAX_WAYPOINTS,
    VERSION,
    BoardState,
    Estimate,
    Message,
    Parameter,
    PlannedRunway,
    Report,
    RoutePoint,
    Runway,
    Version,
)
from uavsim.bus import bus
from uavsim.sensors import CONDITIONS, NAMES, WORKING
from uavsim.storage import scenarios_dir

if TYPE_CHECKING:
    from uavsim.uav_task import Check

# The board reports twice per second.
BOARD_SILENT_AFTER = 3


def _plan_action(waypoints: list[dict], departure: dict, arrival: dict) -> dict:
    return {
        'action': 'route',
        'waypoints': [[point['latitude'], point['longitude'], point.get('height_m')] for point in waypoints],
        'departure': list(astuple(Runway(**departure))) if departure else None,
        'arrival': list(astuple(Runway(**arrival))) if arrival else None,
    }


# PySide6 crashes when a slot's name differs from the name of its method, so QML uses the Python names.
class Backend(QObject):
    """Everything that the window shows and does."""

    telemetry_changed = Signal()
    board_changed = Signal()
    parameters_changed = Signal()
    route_changed = Signal()
    scenarios_changed = Signal()
    sensors_changed = Signal()
    check_changed = Signal()
    message = Signal(str)

    def __init__(self, directory: Path | None = None):
        super().__init__()
        self._directory = directory or scenarios_dir()
        self._telemetry = {}
        self._simulator_connected = False
        self._board_connected = False
        self._board_state = {}
        self._heard_at = 0.0
        self._parameters: dict[str, Parameter] = {}
        self._new_route = []
        self._route = []
        self._runways: dict[str, Runway | None] = {}
        self._sensors = dict.fromkeys(NAMES, WORKING)
        self._sensor_errors = 1.0
        self._exact = True
        self._version: Version | None = None
        self._check = {}
        self._delay = 0.0
        self._recorder: scenario.ScenarioRecorder | None = None
        self._player: scenario.ScenarioPlayer | None = None

    # What the window shows

    def _get_telemetry(self) -> dict:
        return self._telemetry

    def _get_simulator_connected(self) -> bool:
        return self._simulator_connected

    def _heard(self) -> bool:
        return time.monotonic() - self._heard_at < BOARD_SILENT_AFTER

    def _get_board(self) -> dict:
        return self._board_state if self._heard() else {}

    def _get_board_status(self) -> str:
        if not self._board_connected:
            return 'Not connected'

        if self._heard():
            old = self._version is not None and self._version.number != VERSION
            return 'Connected, other version' if old else 'Connected'

        return 'Connected, but silent'

    def _get_parameters(self) -> list:
        return [asdict(parameter) for parameter in self._parameters.values()]

    def _get_route(self) -> list:
        return [asdict(waypoint) for waypoint in self._route]

    def _get_departure(self) -> dict:
        return self._get_runway(DEPARTURE)

    def _get_arrival(self) -> dict:
        return self._get_runway(ARRIVAL)

    def _get_runway(self, kind: str) -> dict:
        """An empty one when there is none, because QML has no null for a map."""
        runway = self._runways.get(kind)
        return {} if runway is None else asdict(runway)

    def _get_scenarios(self) -> list:
        return scenario.names(self._directory)

    def _get_recording(self) -> bool:
        return self._recorder is not None

    def _get_playing(self) -> bool:
        return self._player is not None

    def _get_sensors(self) -> list:
        """Every sensor, its condition in the simulation, and what the board thinks of it."""
        simulated = NAMES if self._version is None else self._version.simulated
        faults = self._get_check().get('faults', ())

        return [
            {
                'name': name,
                'condition': CONDITIONS.index(condition),
                'simulated': name in simulated,
                'fault': name in faults,
            }
            for name, condition in self._sensors.items()
        ]

    def _get_sensor_errors(self) -> float:
        return self._sensor_errors

    def _get_exact(self) -> bool:
        return self._exact

    def _get_check(self) -> dict:
        return self._check if self._heard() else {}

    def _get_delay(self) -> float:
        return self._delay

    telemetry = Property('QVariantMap', _get_telemetry, notify=telemetry_changed)
    simulator_connected = Property(bool, _get_simulator_connected, notify=telemetry_changed)
    board = Property('QVariantMap', _get_board, notify=board_changed)
    board_status = Property(str, _get_board_status, notify=board_changed)
    parameters = Property('QVariantList', _get_parameters, notify=parameters_changed)
    route = Property('QVariantList', _get_route, notify=route_changed)
    departure = Property('QVariantMap', _get_departure, notify=route_changed)
    arrival = Property('QVariantMap', _get_arrival, notify=route_changed)
    scenarios = Property('QVariantList', _get_scenarios, notify=scenarios_changed)
    recording = Property(bool, _get_recording, notify=scenarios_changed)
    playing = Property(bool, _get_playing, notify=scenarios_changed)
    sensors = Property('QVariantList', _get_sensors, notify=sensors_changed)
    sensor_errors = Property(float, _get_sensor_errors, notify=scenarios_changed)
    exact = Property(bool, _get_exact, notify=scenarios_changed)
    check = Property('QVariantMap', _get_check, notify=check_changed)
    delay = Property(float, _get_delay, notify=scenarios_changed)

    # What arrives from the simulator and the board

    def set_telemetry(self, telemetry: dict) -> None:
        self._telemetry = telemetry
        self.telemetry_changed.emit()
        self._play()

    def set_simulator_connected(self, connected: bool) -> None:  # noqa: FBT001
        self._simulator_connected = connected

        if not connected:
            self._telemetry = {}
            self._stop_scenario()

        self.telemetry_changed.emit()

    def set_board_connected(self, connected: bool) -> None:  # noqa: FBT001
        self._board_connected = connected

        if not connected:
            # Another board, or the same one after a reset, can have other values.
            self._parameters = {}
            self._route = []
            self._runways = {}
            self._board_state = {}
            self._version = None
            self._set_check({})
            self.parameters_changed.emit()
            self.route_changed.emit()

        self.board_changed.emit()

    def add_report(self, report: Report) -> None:
        self._heard_at = time.monotonic()

        match report:
            case BoardState():
                self._board_state = asdict(report)
            case Parameter():
                self._parameters[report.name] = report
                self.parameters_changed.emit()
            case RoutePoint():
                self._add_route_point(report)
            case PlannedRunway():
                self._runways[report.kind] = report.runway
                self.route_changed.emit()
            case Message():
                self.message.emit(report.text)
            case Version():
                self._version = report
                self.sensors_changed.emit()
            case Estimate():
                pass  # The check has the interesting part.

        self.board_changed.emit()

    def set_check(self, check: Check) -> None:
        self._set_check(asdict(check))

    def _set_check(self, check: dict) -> None:
        before, self._check = self._check, check
        self.check_changed.emit()

        # Not every time, or a list that is open in the window would close.
        if before.get('faults') != check.get('faults'):
            self.sensors_changed.emit()

    def _add_route_point(self, point: RoutePoint) -> None:
        if point.number <= 1:
            self._new_route = []

        if point.waypoint is not None:
            self._new_route.append(point.waypoint)

        if point.number == point.count == len(self._new_route):
            self._route = self._new_route
            self._new_route = []
            self.route_changed.emit()

    @Slot()
    def refresh(self) -> None:
        """The board status depends on the time, so QML calls this once per second."""
        self.board_changed.emit()
        self.check_changed.emit()

    # What the window can do

    @Slot('QVariantMap')
    def act(self, action: dict) -> None:
        """Changes something in the simulator, the link or the board."""
        if self._recorder is not None and 'elapsed-sec' in self._telemetry:
            self._recorder.add(action, self._telemetry['elapsed-sec'])

        self._publish(action)

    def _publish(self, action: dict) -> None:
        match action:
            case {'action': 'sensor', 'name': name, 'condition': condition}:
                self._sensors[name] = condition
                self.sensors_changed.emit()
            case {'action': 'sensor_errors', 'scale': scale}:
                self._sensor_errors = scale
                self.scenarios_changed.emit()
            case {'action': 'exact', 'on': on}:
                self._exact = on
                self.scenarios_changed.emit()
            case {'action': 'delay', 'seconds': seconds}:
                self._delay = seconds
                self.scenarios_changed.emit()

        bus.publish('experiment.action', action)

    @Slot(str, str)
    def set_parameter(self, name: str, text: str) -> None:
        parameter = self._parameters[name]
        text = text.strip().replace(',', '.')

        try:
            value = float(text) if text else None
        except ValueError:
            self.message.emit(f'{text} is not a number')
            self.parameters_changed.emit()  # Shows the old value again
            return

        if value is None and not parameter.optional:
            self.message.emit(f'{name} needs a value')
        elif value is not None and not parameter.lowest <= value <= parameter.highest:
            self.message.emit(f'{name} must be from {parameter.lowest:g} to {parameter.highest:g}')
        else:
            self.act({'action': 'parameter', 'name': name, 'value': value})
            return

        self.parameters_changed.emit()

    @Slot()
    def restore_defaults(self) -> None:
        for name, parameter in self._parameters.items():
            if parameter.value != parameter.default:
                self.act({'action': 'parameter', 'name': name, 'value': parameter.default})

    @Slot(str, result='QVariantList')
    def find_airports(self, text: str) -> list:
        return [{'ident': ident, 'name': name} for ident, name in airports.find(text)]

    @Slot(str, result='QVariantList')
    def runways(self, ident: str) -> list:
        return airports.directions(ident)

    @Slot(str, str, bool, result='QVariantMap')
    def runway(self, ident: str, name: str, landing: bool) -> dict:  # noqa: FBT001
        return asdict(airports.runway(ident, name, landing=landing))

    @Slot('QVariantList', 'QVariantMap', 'QVariantMap')
    def send_plan(self, waypoints: list, departure: dict, arrival: dict) -> None:
        """An empty runway means that there is none."""
        if len(waypoints) > MAX_WAYPOINTS:
            self.message.emit(f'A route has at most {MAX_WAYPOINTS} waypoints')
        elif not waypoints and not arrival:
            self.message.emit('A flight plan needs a waypoint or a landing runway')
        else:
            self.act(_plan_action(waypoints, departure, arrival))

    @Slot('QVariantMap')
    def place_on_runway(self, departure: dict) -> None:
        latitude, longitude, heading = Runway(**departure).line_up()
        self.act(
            {
                'action': 'runway',
                'latitude': latitude,
                'longitude': longitude,
                'elevation_m': departure['elevation_m'],
                'heading_deg': heading,
            }
        )

    # Scenarios

    @Slot()
    def record_scenario(self) -> None:
        parameters = {name: parameter.value for name, parameter in self._parameters.items()}
        known = self._route or self._runways
        plan = _plan_action(self._get_route(), self._get_departure(), self._get_arrival()) if known else {}

        try:
            start = scenario.start_actions(self._telemetry, parameters, plan, self._faults())
        except KeyError:
            self.message.emit('A scenario needs flight data from FlightGear')
            return

        self._recorder = scenario.ScenarioRecorder(start, self._telemetry['elapsed-sec'])
        self.scenarios_changed.emit()

    def _faults(self) -> list[dict]:
        return [
            *({'action': 'sensor', 'name': name, 'condition': condition} for name, condition in self._sensors.items()),
            {'action': 'sensor_errors', 'scale': self._sensor_errors},
            {'action': 'delay', 'seconds': self._delay},
            {'action': 'exact', 'on': self._exact},
        ]

    @Slot(str, int)
    def set_sensor(self, name: str, condition: int) -> None:
        self.act({'action': 'sensor', 'name': name, 'condition': CONDITIONS[condition]})

    @Slot(str)
    def save_scenario(self, name: str) -> None:
        if self._recorder is None:
            return

        try:
            scenario.save(self._directory, name.strip(), self._recorder.steps())
        except (OSError, ValueError) as e:
            self.message.emit(f'The scenario is not saved: {e}')
            return

        self._recorder = None
        self.scenarios_changed.emit()

    @Slot()
    def discard_scenario(self) -> None:
        self._recorder = None
        self.scenarios_changed.emit()

    @Slot(str)
    def play_scenario(self, name: str) -> None:
        if 'elapsed-sec' not in self._telemetry:
            self.message.emit('A scenario needs flight data from FlightGear')
            return

        try:
            steps = scenario.load(self._directory, name)
        except (OSError, ValueError) as e:
            self.message.emit(f'Unable to play the scenario: {e}')
            return

        self._player = scenario.ScenarioPlayer(steps, self._telemetry['elapsed-sec'])
        # Only for the flight recording, so that flights can be compared from here.
        self._publish({'action': 'scenario', 'name': name})
        self.scenarios_changed.emit()
        self._play()

    @Slot()
    def stop_scenario(self) -> None:
        self._stop_scenario()

    def _stop_scenario(self) -> None:
        if self._player is not None:
            self._player = None
            self.scenarios_changed.emit()

    def _play(self) -> None:
        if self._player is None or 'elapsed-sec' not in self._telemetry:
            return

        for action in self._player.due(self._telemetry['elapsed-sec']):
            self._publish(action)

        if self._player.finished:
            self._stop_scenario()
