from dataclasses import asdict, astuple

import pytest

from uavsim import backend as backend_module
from uavsim import scenario
from uavsim.board import Message, Parameter, PlannedRunway, RoutePoint, Runway, Waypoint
from uavsim.bus import TopicBus

FLIGHT = {
    'elapsed-sec': 100.0,
    'latitude-deg': 56.5,
    'longitude-deg': 21.0,
    'altitude-ft': 10000.0,
    'heading-deg': 90.0,
    'airspeed-kt': 300.0,
    'wind-from-heading-deg': 180.0,
    'wind-speed-kt': 10.0,
    'turbulence-norm': 0.0,
}
EVLA = Runway('EVLA 07', 56.514486, 21.081756, 5, 56.520561, 21.112364, 5)
KP = Parameter('KP', 0.05, 0, 1, optional=False, default=0.05)
SPEED = Parameter('TARGET_SPEED_KT', 500, 30, 1000, optional=True, default=500)


@pytest.fixture
def actions(monkeypatch):
    bus = TopicBus()
    monkeypatch.setattr(backend_module, 'bus', bus)
    queue = bus.subscribe('experiment.action')

    def take():
        return [queue.get_nowait() for _ in range(queue.qsize())]

    return take


@pytest.fixture
def backend(actions, tmp_path):
    backend = backend_module.Backend(tmp_path)
    backend.set_simulator_connected(True)
    backend.set_telemetry(FLIGHT)
    backend.set_board_connected(True)
    for report in (KP, SPEED, RoutePoint(1, 1, Waypoint(57, 22))):
        backend.add_report(report)
    return backend


def test_settings_are_checked_before_they_are_sent(backend, actions):
    messages = []
    backend.message.connect(messages.append)

    for text in ('', '2', '-1', 'x'):
        backend.set_parameter('KP', text)
    assert actions() == []
    assert len(messages) == 4

    backend.set_parameter('KP', '0,1')
    backend.set_parameter('TARGET_SPEED_KT', '')
    assert [action['value'] for action in actions()] == [0.1, None]


def test_restore_defaults_sends_only_changed_settings(backend, actions):
    backend.add_report(Parameter('KP', 0.4, 0, 1, optional=False, default=0.05))
    backend.restore_defaults()

    assert actions() == [{'action': 'parameter', 'name': 'KP', 'value': 0.05}]


def test_unplugged_board_takes_its_settings_with_it(backend):
    backend.set_board_connected(False)

    assert backend.parameters == backend.route == []


def test_incomplete_route_is_not_shown(backend):
    backend.add_report(RoutePoint(1, 3, Waypoint(1, 1)))
    backend.add_report(RoutePoint(3, 3, Waypoint(3, 3)))

    assert [point['latitude'] for point in backend.route] == [57]


def test_scenario_repeats_the_start_and_the_changes(backend, actions, tmp_path):
    backend.record_scenario()
    backend.set_telemetry(FLIGHT | {'elapsed-sec': 105.0})
    backend.act({'action': 'engine', 'index': 0, 'running': False})
    backend.save_scenario('engine out')
    assert backend.scenarios == ['engine out']
    actions()

    backend.set_telemetry(FLIGHT | {'elapsed-sec': 900.0})
    backend.play_scenario('engine out')
    begin = actions()
    assert [action['action'] for action in begin] == [
        'scenario', 'engine', 'gps', 'delay', 'wind', 'parameter', 'parameter', 'route', 'start',
    ]  # fmt: skip
    assert begin[1]['running'] is True
    assert begin[-1]['altitude_m'] == pytest.approx(3048)

    backend.set_telemetry(FLIGHT | {'elapsed-sec': 904.9})
    assert actions() == []
    assert backend.playing
    backend.set_telemetry(FLIGHT | {'elapsed-sec': 905.0})
    assert actions() == [{'action': 'engine', 'index': 0, 'running': False}]
    assert not backend.playing


def test_damaged_or_missing_scenario_only_shows_a_message(backend, actions, tmp_path):
    messages = []
    backend.message.connect(messages.append)
    (tmp_path / 'bad.json').write_text('{"steps": [{"at": "x"}]}')

    for name in ('bad', 'missing', '../etc'):
        backend.play_scenario(name)

    assert len(messages) == 3
    assert actions() == []


def test_scenario_name_cannot_leave_the_directory(tmp_path):
    with pytest.raises(ValueError, match='name'):
        scenario.save(tmp_path, '../x', [])


def test_flight_plan_of_the_board_is_shown(backend):
    backend.add_report(PlannedRunway('D', EVLA))
    backend.add_report(PlannedRunway('A', None))
    backend.add_report(RoutePoint(0, 0, None))

    assert backend.departure == asdict(EVLA)
    assert backend.arrival == {}
    assert backend.route == []


def test_plan_is_checked_before_it_is_sent(backend, actions):
    messages = []
    backend.message.connect(messages.append)
    point = {'latitude': 57, 'longitude': 22, 'height_m': None}

    backend.send_plan([], asdict(EVLA), {})
    backend.send_plan([point] * 51, {}, {})
    assert len(messages) == 2
    assert actions() == []

    backend.send_plan([point], asdict(EVLA), {})
    assert actions() == [
        {'action': 'route', 'waypoints': [[57, 22, None]], 'departure': list(astuple(EVLA)), 'arrival': None}
    ]


def test_runway_is_chosen_by_airport_and_name(backend, actions):
    airport = backend.find_airports('evla')[0]
    assert airport['ident'] == 'EVLA'

    name = backend.runways('EVLA')[0]['name']
    backend.place_on_runway(backend.runway('EVLA', name, False))  # noqa: FBT003

    (action,) = actions()
    assert action['action'] == 'runway'
    assert action['latitude'] == pytest.approx(56.5175, abs=0.02)


def test_message_of_the_board_is_shown(backend):
    messages = []
    backend.message.connect(messages.append)
    backend.add_report(Message('Take-off stopped'))

    assert messages == ['Take-off stopped']
