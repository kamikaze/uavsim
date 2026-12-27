import logging
import math
import re
import socket

import telnetlib3

logger = logging.getLogger(__name__)


AP_CMD_ENGINE0_THROTTLE = 1
AP_CMD_ENGINE1_THROTTLE = 2
AP_CMD_AILERON = 3
AP_CMD_ELEVATOR = 4
AP_CMD_RUDDER = 5

# Command id: (FlightGear property, lowest value, highest value). See docs/board-commands.md.
FG_COMMANDS = {
    AP_CMD_ENGINE0_THROTTLE: ('/controls/engines/engine[0]/throttle', 0.0, 1.0),
    AP_CMD_ENGINE1_THROTTLE: ('/controls/engines/engine[1]/throttle', 0.0, 1.0),
    AP_CMD_AILERON: ('/controls/flight/aileron', -1.0, 1.0),
    AP_CMD_ELEVATOR: ('/controls/flight/elevator', -1.0, 1.0),
    AP_CMD_RUDDER: ('/controls/flight/rudder', -1.0, 1.0),
}
FG_PROP_REGEXP = re.compile(r'([^=]*)\s+=\s*\'([^\']*)\'\s*\(([^\r]*)\)')


def parse_command(line):
    """Splits a board command such as '3,0.250' into its id, FlightGear property and value.

    A value outside the control's range is limited to it. Raises ValueError for a damaged or unknown command.
    """
    try:
        cmd_id, data = line.split(',')
        cmd_id = int(cmd_id)
        name, lowest, highest = FG_COMMANDS[cmd_id]
        data = data.strip()
        value = float(data)
    except (KeyError, ValueError) as e:
        msg = f'Bad command: {line!r}'
        raise ValueError(msg) from e

    if not math.isfinite(value):
        msg = f'Bad command: {line!r}'
        raise ValueError(msg)

    if not lowest <= value <= highest:
        data = str(min(highest, max(lowest, value)))

    return cmd_id, name, data


class AbstractClient:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.conn = None
        self.last_cmds = {}

    def connect(self):
        raise NotImplementedError

    def read_telemetry(self):
        pass

    def send_command(self, cmd):
        pass

    def set_property(self, name, value):
        pass

    def set_position(self, lat, lon):
        pass


class TelnetClient(AbstractClient):
    def connect(self):
        if not self.conn:
            self.conn = telnetlib3.Telnet(host=self.host, port=self.port)

    def set_property(self, name, value):
        cmd = f'set {name} {value}\r\n'
        logger.info(cmd)

        self.conn.write(cmd.encode('ascii'))
        self.conn.read_until(b'/> ')

    def send_command(self, cmd):
        cmd_id, name, data = parse_command(cmd)

        last_cmd = self.last_cmds.get(cmd_id)
        logger.info(f'{cmd_id} {last_cmd}')

        if last_cmd == data:
            return

        self.set_property(name, data)
        self.last_cmds[cmd_id] = data

    def set_position(self, lat, lon):
        self.set_property('position/latitude-deg', lat)
        self.set_property('position/longitude-deg', lon)

    def read_fg_data(self, path):
        self.conn.write(f'ls {path}\r\n'.encode('ascii'))
        received_data = self.conn.read_until(b'/> ').decode('ascii')
        telemetry = {}

        for row in received_data.split('\r\n')[:-1]:
            match = FG_PROP_REGEXP.match(row)

            if not match:
                continue

            key, value, t = match.groups()

            if not value:
                continue

            if t == 'double':
                # TODO: use Decimal when AutobahnPython will start using cbor2 which supports this
                value = float(value)
            elif t == 'bool':
                value = value == 'true'

            telemetry[key] = value

        return telemetry


class UDPClient(AbstractClient):
    def connect(self):
        if not self.conn:
            self.conn = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.conn.bind((self.host, self.port))
