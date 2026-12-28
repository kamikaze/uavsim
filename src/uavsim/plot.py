"""Plots one value of one or more flight recordings, and follows it while a flight is being recorded."""

import argparse
import sys
from pathlib import Path

import numpy as np
import pyqtgraph as pg

from uavsim.recording import Recording, latest_recording
from uavsim.storage import flights_dir

REFRESH_MS = 250


def describe(action: dict) -> str:
    values = [f'{value:.5g}' if isinstance(value, float) else str(value) for key, value in action.items()]

    return ' '.join(values) if len(values) <= 5 else values[0]


def scenario_start(recording: Recording) -> float | None:
    """When the last scenario of the flight started."""
    times = [time for time, action in recording.events() if action['action'] == 'scenario']

    return times[-1] if times else None


class SignalPlot:
    def __init__(self, recording: Recording, signal: str, plot: pg.PlotItem, *, name: str, colour, start: float | None):
        self.recording = recording
        self.signal = signal
        self.last_id = 0
        self.start = start
        self.times = np.array([])
        self.values = np.array([])
        self.curve = plot.plot(name=name, pen=colour)

    def update(self) -> None:
        rows = self.recording.read(self.signal, self.last_id)

        if not rows:
            return

        ids, times, values = zip(*rows, strict=True)
        self.last_id = ids[-1]

        if self.start is None:
            self.start = times[0]

        self.times = np.append(self.times, np.array(times) - self.start)
        self.values = np.append(self.values, np.array(values, dtype=float))  # a missing value becomes a gap
        self.curve.setData(self.times, self.values, connect='finite')


class EventMarks:
    """Vertical lines where something was changed during the flight."""

    def __init__(self, signal_plot: SignalPlot, plot: pg.PlotItem):
        self.signal_plot = signal_plot
        self.plot = plot
        self.shown = 0

    def update(self) -> None:
        if self.signal_plot.start is None:
            return

        events = self.signal_plot.recording.events()
        last = None

        for time, action in events[self.shown :]:
            # A scenario starts with dozens of changes at once. One line says enough.
            if last is None or time - last > 0.5:
                line = pg.InfiniteLine(
                    time - self.signal_plot.start,
                    pen=pg.mkPen('#888888', style=pg.QtCore.Qt.PenStyle.DashLine),
                    label=describe(action),
                    labelOpts={'position': 0.95, 'rotateAxis': (1, 0), 'anchors': [(1, 0), (1, 0)]},
                )
                self.plot.addItem(line)
                last = time

        self.shown = len(events)


def main() -> None:
    parser = argparse.ArgumentParser(prog='uavsim.plot', description=__doc__)
    parser.add_argument('signal', nargs='?', default='airspeed-kt', help='value to plot (default: %(default)s)')
    parser.add_argument(
        '--file',
        type=Path,
        action='append',
        help=f'recording to open, repeat it to compare flights (default: the latest in {flights_dir()})',
    )
    args = parser.parse_args()

    paths = args.file or [latest_recording(flights_dir())]
    missing = [path for path in paths if path is None or not path.is_file()]

    if missing:
        parser.error(f'no recording at {missing[0] or flights_dir()}')

    recordings = [Recording(path) for path in paths]

    for path, recording in zip(paths, recordings, strict=True):
        signals = recording.signals()

        if signals and args.signal not in signals:
            parser.error(f'no value {args.signal!r} in {path}, choose from: {", ".join(signals)}')

    # Flights of the same scenario are compared from its start, others from the start of the recording.
    starts = [scenario_start(recording) for recording in recordings]

    if len(recordings) == 1 or None in starts:
        starts = [None] * len(recordings)

    pg.mkQApp()
    window = pg.plot(title=' and '.join(path.name for path in paths))
    plot = window.getPlotItem()
    plot.setLabel('bottom', 'Time since the start', units='s')
    plot.setLabel('left', args.signal)
    plot.setDownsampling(auto=True, mode='peak')
    plot.setClipToView(True)

    if len(paths) > 1:
        plot.addLegend()

    curves = [
        SignalPlot(recording, args.signal, plot, name=path.name, colour=pg.intColor(i, hues=len(paths)), start=start)
        for i, (path, recording, start) in enumerate(zip(paths, recordings, starts, strict=True))
    ]
    marks = EventMarks(curves[0], plot)

    def update() -> None:
        for item in (*curves, marks):
            item.update()

    update()
    timer = pg.QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(REFRESH_MS)

    sys.exit(pg.exec())


if __name__ == '__main__':
    main()
