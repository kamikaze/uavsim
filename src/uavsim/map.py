import asyncio
import logging
import sys
import time
from dataclasses import asdict
from importlib.resources import files
from pathlib import Path

from PySide6.QtCore import Property, QObject, Signal, Slot
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine
from qasync import QEventLoop

from uavsim import scenario
from uavsim.board import MAX_WAYPOINTS, BoardState, Parameter, RoutePoint
from uavsim.bus import bus
from uavsim.storage import scenarios_dir

logging.basicConfig(stream=sys.stdout, level=logging.INFO)
logger = logging.getLogger(__name__)

# The board reports twice per second while it receives flight data.
BOARD_SILENT_AFTER = 3

# The event loop keeps only weak references to tasks, so hold them until they finish.
_tasks: set[asyncio.Task] = set()


def _keep(task: asyncio.Task) -> None:
    _tasks.add(task)
    task.add_done_callback(_tasks.discard)


async def _stop_tasks() -> None:
    tasks = list(_tasks)

    for task in tasks:
        task.cancel()

    await asyncio.gather(*tasks, return_exceptions=True)


# PySide6 crashes when a slot's name differs from the name of its method, so QML uses the Python names.
class Backend(QObject):
    """Everything that the window shows and does."""

    telemetry_changed = Signal()
    board_changed = Signal()
    parameters_changed = Signal()
    route_changed = Signal()
    scenarios_changed = Signal()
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
        self._gps_lost = False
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
            return 'Connected'

        return 'Connected, but silent' if self._simulator_connected else 'Connected, no flight data'

    def _get_parameters(self) -> list:
        return [asdict(parameter) for parameter in self._parameters.values()]

    def _get_route(self) -> list:
        return [asdict(waypoint) for waypoint in self._route]

    def _get_scenarios(self) -> list:
        return scenario.names(self._directory)

    def _get_recording(self) -> bool:
        return self._recorder is not None

    def _get_playing(self) -> bool:
        return self._player is not None

    def _get_gps_lost(self) -> bool:
        return self._gps_lost

    def _get_delay(self) -> float:
        return self._delay

    telemetry = Property('QVariantMap', _get_telemetry, notify=telemetry_changed)
    simulator_connected = Property(bool, _get_simulator_connected, notify=telemetry_changed)
    board = Property('QVariantMap', _get_board, notify=board_changed)
    board_status = Property(str, _get_board_status, notify=board_changed)
    parameters = Property('QVariantList', _get_parameters, notify=parameters_changed)
    route = Property('QVariantList', _get_route, notify=route_changed)
    scenarios = Property('QVariantList', _get_scenarios, notify=scenarios_changed)
    recording = Property(bool, _get_recording, notify=scenarios_changed)
    playing = Property(bool, _get_playing, notify=scenarios_changed)
    gps_lost = Property(bool, _get_gps_lost, notify=scenarios_changed)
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
            self._board_state = {}
            self.parameters_changed.emit()
            self.route_changed.emit()

        self.board_changed.emit()

    def add_report(self, report: BoardState | Parameter | RoutePoint) -> None:
        self._heard_at = time.monotonic()

        match report:
            case BoardState():
                self._board_state = asdict(report)
            case Parameter():
                self._parameters[report.name] = report
                self.parameters_changed.emit()
            case RoutePoint():
                self._add_route_point(report)

        self.board_changed.emit()

    def _add_route_point(self, point: RoutePoint) -> None:
        if point.number == 1:
            self._new_route = []

        self._new_route.append(point.waypoint)

        if point.number == point.count == len(self._new_route):
            self._route = self._new_route
            self._new_route = []
            self.route_changed.emit()

    @Slot()
    def refresh(self) -> None:
        """The board status depends on the time, so QML calls this once per second."""
        self.board_changed.emit()

    # What the window can do

    @Slot('QVariantMap')
    def act(self, action: dict) -> None:
        """Changes something in the simulator, the link or the board."""
        if self._recorder is not None and 'elapsed-sec' in self._telemetry:
            self._recorder.add(action, self._telemetry['elapsed-sec'])

        self._publish(action)

    def _publish(self, action: dict) -> None:
        match action:
            case {'action': 'gps', 'lost': lost}:
                self._gps_lost = lost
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

    @Slot('QVariantList')
    def send_route(self, waypoints: list) -> None:
        if not 1 <= len(waypoints) <= MAX_WAYPOINTS:
            self.message.emit(f'A route needs 1 to {MAX_WAYPOINTS} waypoints')
            return

        points = [[point['latitude'], point['longitude'], point.get('height_m')] for point in waypoints]
        self.act({'action': 'route', 'waypoints': points})

    # Scenarios

    @Slot()
    def record_scenario(self) -> None:
        parameters = {name: parameter.value for name, parameter in self._parameters.items()}
        waypoints = [[point.latitude, point.longitude, point.height_m] for point in self._route]

        try:
            start = scenario.start_actions(
                self._telemetry, parameters, waypoints, gps_lost=self._gps_lost, delay=self._delay
            )
        except KeyError:
            self.message.emit('A scenario needs flight data from FlightGear')
            return

        self._recorder = scenario.ScenarioRecorder(start, self._telemetry['elapsed-sec'])
        self.scenarios_changed.emit()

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


async def _pass_on(topic: str, handle) -> None:
    queue = bus.subscribe(topic)

    while True:
        handle(await queue.get())


def run_map(extra_tasks=None):
    app = QGuiApplication(sys.argv)
    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)

    backend = Backend()
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty('backend', backend)
    engine.load(str(files('uavsim.resources') / 'main.qml'))

    if not engine.rootObjects():
        sys.exit('Unable to load the window')

    # Before the other tasks, so that no message is missed.
    for topic, handle in (
        ('sim.telemetry', backend.set_telemetry),
        ('sim.connected', backend.set_simulator_connected),
        ('board.connected', backend.set_board_connected),
        ('board.report', backend.add_report),
    ):
        _keep(loop.create_task(_pass_on(topic, handle)))

    # Schedule extra tasks (other components)
    for task in extra_tasks or ():
        _keep(loop.create_task(task()))

    with loop:
        loop.run_forever()
        # The window is closed. Let the tasks clean up, for example finish the flight recording.
        loop.run_until_complete(_stop_tasks())

    # Before the backend, which the window still uses while it closes.
    del engine
