import asyncio

from uavsim.flightgear.client import SIGNALS

VALUES = dict.fromkeys(SIGNALS, 1.0) | {
    '/position/latitude-deg': 56.9236,
    '/position/longitude-deg': 23.9711,
    '/velocities/airspeed-kt': 250.0,
    '/velocities/uBody-fps': 500.0,
    '/sim/freeze/master': False,
    '/environment/pressure-inhg': 29.92,
}


class FakeFlightGear:
    """Answers like FlightGear's telnet server and records what it is told to set."""

    def __init__(self):
        self.values = dict(VALUES)
        self.sets = []
        self.connections = 0
        self.frozen = False
        self.port = 0
        self._server = None
        self._writers = []

    async def start(self):
        self._server = await asyncio.start_server(self._serve, '127.0.0.1', self.port)
        self.port = self._server.sockets[0].getsockname()[1]

    async def stop(self):
        self._server.close()
        for writer in self._writers:
            writer.close()
        self._writers.clear()

    async def _serve(self, reader, writer):
        self.connections += 1
        self._writers.append(writer)

        while line := await reader.readline():
            command, name, *value = line.decode().split()

            if command == 'set':
                self.sets.append((name, value[0]))
            elif name in self.values and not self.frozen:
                found = self.values[name]
                kind, text = ('bool', str(found).lower()) if isinstance(found, bool) else ('double', str(found))
                writer.write(f"{name} = '{text}' ({kind})\r\n/> ".encode())

                if name == '/sim/time/elapsed-sec':
                    self.values[name] += 0.05
