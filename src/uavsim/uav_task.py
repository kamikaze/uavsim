import asyncio
import logging
from serial import Serial
from serial.serialutil import SerialException

from uavsim.bus import bus
from uavsim.nmea import generate_nmea_sentences

logger = logging.getLogger(__name__)


async def run_uav(serial_path: str | None = None):
    sp: Serial | None = None

    async def ensure_serial() -> Serial | None:
        nonlocal sp
        if sp is None:
            if not serial_path:
                # No auto-detection for simplicity in this refactor; just skip if unspecified
                return None
            try:
                sp = Serial(serial_path)
                logger.info('Connected to serial port %s', serial_path)
            except SerialException:
                logger.warning('Unable to open serial port at %s', serial_path)
                sp = None
        return sp

    async def writer():
        q = bus.subscribe('map.pid')
        while True:
            kp, ki, kd = await q.get()
            s = await ensure_serial()
            if s:
                try:
                    s.write(f'$EXTPID,{kp},{ki},{kd},NA\n'.encode())
                except (AttributeError, SerialException):
                    sp.close() if sp else None
                    sp = None

    async def telemetry_to_nmea():
        q = bus.subscribe('sim.telemetry')
        while True:
            telemetry = await q.get()
            try:
                sentences = generate_nmea_sentences(telemetry)
            except Exception as e:
                logger.debug('Failed to build NMEA: %s', e)
                continue
            s = await ensure_serial()
            if s:
                for nmea in sentences:
                    try:
                        s.write(f'{nmea}\n'.encode())
                    except (AttributeError, SerialException):
                        sp.close() if sp else None
                        sp = None

    async def reader():
        # Poll serial port and publish uav.cmd
        while True:
            if sp:
                try:
                    if sp.in_waiting:
                        line = sp.readline().decode('utf-8').rstrip('\n')
                        await bus.publish('uav.cmd', line)
                except (OSError, SerialException, UnicodeDecodeError):
                    try:
                        sp.close()
                    except Exception:
                        pass
                    sp = None
            await asyncio.sleep(0.5)

    # Start tasks
    asyncio.create_task(writer())
    asyncio.create_task(telemetry_to_nmea())
    await reader()
