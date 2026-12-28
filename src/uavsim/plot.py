"""Plots one value of a flight recording and follows it while the flight is being recorded."""

import argparse
import sys
from pathlib import Path

import numpy as np
import pyqtgraph as pg

from uavsim.recording import RECORDINGS_DIR, Recording, latest_recording

REFRESH_MS = 250


class SignalPlot:
    def __init__(self, recording: Recording, signal: str, plot: pg.PlotItem):
        self.recording = recording
        self.signal = signal
        self.last_id = 0
        self.start = None
        self.times = np.array([])
        self.values = np.array([])
        self.curve = plot.plot()
        plot.setDownsampling(auto=True, mode='peak')
        plot.setClipToView(True)
        plot.setLabel('bottom', 'Time since the start', units='s')
        plot.setLabel('left', signal)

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


def main() -> None:
    parser = argparse.ArgumentParser(prog='uavsim.plot', description=__doc__)
    parser.add_argument('signal', nargs='?', default='airspeed-kt', help='value to plot (default: %(default)s)')
    parser.add_argument('--file', type=Path, help=f'recording to open (default: the latest in {RECORDINGS_DIR})')
    args = parser.parse_args()

    path = args.file or latest_recording(RECORDINGS_DIR)

    if path is None or not path.is_file():
        parser.error(f'no recording at {path or RECORDINGS_DIR}')

    recording = Recording(path)
    signals = recording.signals()

    if signals and args.signal not in signals:
        parser.error(f'no value {args.signal!r} in {path}, choose from: {", ".join(signals)}')

    pg.mkQApp()
    window = pg.plot(title=path.name)
    signal_plot = SignalPlot(recording, args.signal, window.getPlotItem())
    signal_plot.update()

    timer = pg.QtCore.QTimer()
    timer.timeout.connect(signal_plot.update)
    timer.start(REFRESH_MS)

    sys.exit(pg.exec())


if __name__ == '__main__':
    main()
