import pytest

from uavsim.flightgear.client import TelnetClient, parse_property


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


@pytest.mark.parametrize(
    ('command', 'expected'),
    [
        ('1,0.500', b'set /controls/engines/engine[0]/throttle 0.500\r\n'),
        ('2,1.000', b'set /controls/engines/engine[1]/throttle 1.000\r\n'),
        ('3,0.250', b'set /controls/flight/aileron 0.250\r\n'),
        ('4,-0.125', b'set /controls/flight/elevator -0.125\r\n'),
        ('5,-1.000', b'set /controls/flight/rudder -1.000\r\n'),
    ],
)
def test_command_sets_its_flightgear_property(client, flightgear, command, expected):
    client.send_command(command)

    assert flightgear.received == [expected]


@pytest.mark.parametrize(
    ('command', 'expected'),
    [
        ('1,1.5', b'set /controls/engines/engine[0]/throttle 1.0\r\n'),
        ('2,-0.5', b'set /controls/engines/engine[1]/throttle 0.0\r\n'),
        ('3,1.5', b'set /controls/flight/aileron 1.0\r\n'),
        ('4,-1.5', b'set /controls/flight/elevator -1.0\r\n'),
        ('5,2', b'set /controls/flight/rudder 1.0\r\n'),
    ],
)
def test_value_outside_the_range_is_limited(client, flightgear, command, expected):
    client.send_command(command)

    assert flightgear.received == [expected]


@pytest.mark.parametrize('command', ['', '3', '3,', '3,nan', '3,inf', '3,left', '3,0.1,0.2', 'x,0.1', '0,0.1', '9,0.1'])
def test_damaged_command_raises_and_sends_nothing(client, flightgear, command):
    with pytest.raises(ValueError, match='command'):
        client.send_command(command)

    client.send_command('3,0.5')
    assert flightgear.received == [b'set /controls/flight/aileron 0.5\r\n']


def test_repeated_value_is_sent_once_per_control(client, flightgear):
    for command in ('3,0.1', '4,0.1', '3,0.1', '4,0.1', '3,0.2'):
        client.send_command(command)

    assert flightgear.received == [
        b'set /controls/flight/aileron 0.1\r\n',
        b'set /controls/flight/elevator 0.1\r\n',
        b'set /controls/flight/aileron 0.2\r\n',
    ]


@pytest.mark.parametrize(
    ('command', 'expected'),
    [
        ('6,0.000', {'/controls/gear/gear-down 0.000'}),
        ('7,0.500', {'/controls/flight/flaps 0.500'}),
        (
            '8,0.700',
            {
                '/controls/gear/brake-left 0.700',
                '/controls/gear/brake-right 0.700',
                '/controls/gear/brake-parking false',
            },
        ),
        (
            '8,1.000',
            {
                '/controls/gear/brake-left 1.000',
                '/controls/gear/brake-right 1.000',
                '/controls/gear/brake-parking true',
            },
        ),
    ],
)
def test_gear_flaps_and_brakes(client, flightgear, command, expected):
    client.send_command(command)

    assert {line.decode().strip().removeprefix('set ') for line in flightgear.received} == expected


def test_same_command_is_sent_again_after_something_else_moved_the_controls(client, flightgear):
    client.send_command('3,0.1')
    client.forget_commands()
    client.send_command('3,0.1')

    assert len(flightgear.received) == 2
