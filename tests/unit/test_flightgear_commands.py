from dataclasses import replace

import pytest

from uavsim.flightgear.client import TelnetClient, parse_property
from uavsim.wire import Controls


class Writer:
    def __init__(self):
        self.received = []

    def write(self, data):
        self.received.append(data)


@pytest.fixture
def flightgear():
    return Writer()


@pytest.fixture
def client(flightgear):
    return TelnetClient(None, flightgear)


@pytest.mark.parametrize(
    ('line', 'expected'),
    [
        ("/> /position/altitude-ft = '15000.5' (double)\r\n", ('/position/altitude-ft', 15000.5)),
        ("/controls/engines/engine[1]/throttle =\t'0.5'\t(double)", ('/controls/engines/engine[1]/throttle', 0.5)),
        ("/sim/freeze/master = 'true' (bool)", ('/sim/freeze/master', True)),
        ("/sim/frame-rate = '78' (int)", ('/sim/frame-rate', 78.0)),
        ("/velocities/groundspeed-kt = '' (none)", None),
        ("/position/altitude-ft = 'x' (double)", None),
        ('Valid commands are:', None),
        ('', None),
    ],
)
def test_parse_property(line, expected):
    assert parse_property(line) == expected


CONTROLS = Controls(0, 0.5, 0.25, -0.125, -1.0, None, None, None)


def test_controls_set_the_properties_of_flightgear(client, flightgear):
    client.send_controls(CONTROLS)

    assert b''.join(flightgear.received).decode().splitlines() == [
        'set /controls/engines/engine[0]/throttle 0.5',
        'set /controls/engines/engine[1]/throttle 0.5',
        'set /controls/flight/aileron 0.25',
        'set /controls/flight/elevator -0.125',
        'set /controls/flight/rudder -1.0',
    ]


def test_only_changed_controls_are_sent_again(client, flightgear):
    client.send_controls(CONTROLS)
    flightgear.received.clear()
    client.send_controls(CONTROLS)
    assert flightgear.received == []

    client.send_controls(replace(CONTROLS, aileron=0.1))
    assert flightgear.received == [b'set /controls/flight/aileron 0.1\r\n']


@pytest.mark.parametrize(
    ('changes', 'expected'),
    [
        ({'gear': 0.0}, {'/controls/gear/gear-down false'}),
        ({'gear': 1.0}, {'/controls/gear/gear-down true'}),
        ({'flaps': 0.5}, {'/controls/flight/flaps 0.5'}),
        (
            {'brakes': 0.7},
            {'/controls/gear/brake-left 0.7', '/controls/gear/brake-right 0.7', '/controls/gear/brake-parking false'},
        ),
        (
            {'brakes': 1.0},
            {'/controls/gear/brake-left 1.0', '/controls/gear/brake-right 1.0', '/controls/gear/brake-parking true'},
        ),
    ],
)
def test_gear_flaps_and_brakes(client, flightgear, changes, expected):
    client.send_controls(CONTROLS)
    flightgear.received.clear()
    client.send_controls(replace(CONTROLS, **changes))

    assert {line.decode().strip().removeprefix('set ') for line in flightgear.received} == expected


def test_same_controls_are_sent_again_after_something_else_moved_them(client, flightgear):
    client.send_controls(CONTROLS)
    client.forget_controls()
    client.send_controls(CONTROLS)

    assert len(flightgear.received) == 10
