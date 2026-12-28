import asyncio
import logging
import sys
from decimal import Decimal
from importlib.resources import files

from PySide6.QtCore import QObject, Signal, Slot
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine
from qasync import QEventLoop

from uavsim.bus import bus

logging.basicConfig(stream=sys.stdout, level=logging.DEBUG)
logger = logging.getLogger(__name__)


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


def _publish(topic: str, payload) -> None:
    _keep(asyncio.create_task(bus.publish(topic, payload)))


# PySide6 crashes when a slot's name differs from the name of its method, so the methods carry the QML names.
class Locator(QObject):
    # Exposed to QML to receive map clicks and emit location updates
    def __init__(self):
        super().__init__()
        self.lat = None
        self.lng = None

    locationUpdate = Signal(  # noqa: N815 (QML name)
        float,
        float,
        float,
        arguments=(
            'lat',
            'lng',
            'heading',
        ),
        name='locationUpdate',
    )

    @Slot(str, str)
    def setLocation(self, lat, lng):  # noqa: N802 (QML name)
        # Called periodically by QML; we don't pull from a queue anymore
        # Values are updated via telemetry subscriber task that emits locationUpdate
        self.lat = Decimal(lat)
        self.lng = Decimal(lng)

    @Slot(str, str)
    def forceLocation(self, lat, lng):  # noqa: N802 (QML name)
        # Publish a forced position to the bus
        try:
            lat_f = float(lat)
            lng_f = float(lng)
        except Exception:
            logger.warning('Invalid lat/lng: %s, %s', lat, lng)
            return

        _publish('map.position', (lat_f, lng_f))


class PIDManager(QObject):
    def __init__(self):
        super().__init__()
        self.kp = None
        self.ki = None
        self.kd = None

    pidUpdate = Signal(  # noqa: N815 (QML name)
        float,
        float,
        float,
        arguments=(
            'kp',
            'ki',
            'kd',
        ),
        name='pidUpdate',
    )

    @Slot(str, str)
    def setPID(self, kp, ki, kd):  # noqa: N802 (QML name)
        # Values are updated via telemetry or retained; currently just cache
        try:
            self.kp = float(kp)
            self.ki = float(ki)
            self.kd = float(kd)
        except Exception:
            logger.warning('Invalid PID values: %s, %s, %s', kp, ki, kd)

    @Slot(float, float, float)
    def forcePID(self, kp, ki, kd):  # noqa: N802 (QML name)
        _publish('map.pid', (kp, ki, kd))


async def _telemetry_to_ui(locator: Locator):
    q = bus.subscribe('sim.telemetry')
    while True:
        telemetry = await q.get()
        try:
            lat = float(telemetry['latitude-deg'])
            lng = float(telemetry['longitude-deg'])
            heading = float(telemetry['heading-deg'])
        except Exception as e:
            logger.debug('Bad telemetry: %s', e)
            continue
        # Emit into QML (we are inside the Qt/async loop via qasync)
        locator.locationUpdate.emit(lat, lng, heading)


def run_map(extra_tasks=None):
    app = QGuiApplication(sys.argv)
    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)

    engine = QQmlApplicationEngine()
    ctx = engine.rootContext()

    locator = Locator()
    pid_manager = PIDManager()

    ctx.setContextProperty('locator', locator)
    ctx.setContextProperty('pidManager', pid_manager)
    ctx.setContextProperty('main', engine)

    qml_path = files('uavsim.resources') / 'main.qml'
    engine.load(str(qml_path))

    # Start telemetry bridge task before the loop runs; schedule on the loop explicitly
    _keep(loop.create_task(_telemetry_to_ui(locator)))
    # Schedule extra tasks (other components)
    if extra_tasks:
        for t in extra_tasks:
            try:
                c = t() if callable(t) else t
                _keep(loop.create_task(c))
            except Exception:
                logger.exception('Failed to schedule task')

    with loop:
        loop.run_forever()
        # The window is closed. Let the tasks clean up, for example finish the flight recording.
        loop.run_until_complete(_stop_tasks())
