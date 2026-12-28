import asyncio
import logging
import sys
from importlib.resources import files

from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine
from qasync import QEventLoop

from uavsim.backend import Backend
from uavsim.bus import bus

logging.basicConfig(stream=sys.stdout, level=logging.INFO)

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
        ('board.check', backend.set_check),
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
