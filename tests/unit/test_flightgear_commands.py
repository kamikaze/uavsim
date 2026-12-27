import socket
import threading

import pytest

from uavsim.flightgear.client import TelnetClient

PROMPT = b'/> '


class FakeFlightGear:
    """A TCP server that answers like the FlightGear telnet interface and records what it receives."""

    def __init__(self):
        self.server = socket.create_server(('127.0.0.1', 0))
        self.port = self.server.getsockname()[1]
        self.received = []
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        conn, _ = self.server.accept()
        with conn, conn.makefile('rb') as lines:
            for line in lines:
                self.received.append(line)
                conn.sendall(PROMPT)


@pytest.fixture
def flightgear():
    server = FakeFlightGear()
    yield server
    server.server.close()


@pytest.fixture
def client(flightgear):
    telnet = TelnetClient('127.0.0.1', flightgear.port)
    telnet.connect()
    yield telnet
    telnet.conn.close()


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


@pytest.mark.parametrize('command', ['', '3', '3,', '3,nan', '3,inf', '3,left', '3,0.1,0.2', 'x,0.1', '0,0.1', '6,0.1'])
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
