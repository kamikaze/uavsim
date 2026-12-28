import asyncio
import contextlib
import shutil

import pytest

from uavsim import stats_task
from uavsim.board import BoardState
from uavsim.bus import TopicBus
from uavsim.recording import Recorder, Recording, latest_recording

SAMPLE = {'dt': 100.0, 'airspeed-kt': 250.5, 'altitude-ft': 3000.0, 'gear-down': True, 'name': 'T38'}


def test_reads_new_samples_while_recording(tmp_path):
    path = tmp_path / 'flight.sqlite'
    recorder = Recorder(path)
    recorder.add(100.0, SAMPLE)
    recording = Recording(path)

    assert recording.read('airspeed-kt') == [(1, 100.0, 250.5)]

    recorder.add(100.25, SAMPLE | {'airspeed-kt': 251.0})

    assert recording.read('airspeed-kt', after_id=1) == [(2, 100.25, 251.0)]

    recording.close()
    recorder.close()


def test_lists_only_numeric_values(tmp_path):
    path = tmp_path / 'flight.sqlite'
    recorder = Recorder(path)
    recording = Recording(path)

    assert recording.signals() == []

    recorder.add(100.0, SAMPLE)

    assert recording.signals() == ['airspeed-kt', 'altitude-ft', 'dt']

    recording.close()
    recorder.close()


def test_missing_and_non_finite_values_read_as_none(tmp_path):
    path = tmp_path / 'flight.sqlite'
    recorder = Recorder(path)
    recorder.add(1.0, {'a': float('nan'), 'b': 1.0})
    recorder.close()
    recording = Recording(path)

    assert recording.read('a') == [(1, 1.0, None)]
    assert recording.read('c') == [(1, 1.0, None)]

    recording.close()


def test_closed_recording_is_one_file_that_can_be_copied(tmp_path):
    path = tmp_path / 'flight.sqlite'
    recorder = Recorder(path)
    recorder.add(100.0, SAMPLE)
    recorder.close()

    assert [p.name for p in tmp_path.iterdir()] == ['flight.sqlite']

    copy = shutil.copy(path, tmp_path / 'copy.sqlite')
    recording = Recording(copy)

    assert len(recording.read('airspeed-kt')) == 1

    recording.close()


@pytest.mark.asyncio
async def test_records_a_flight_from_the_first_sample(tmp_path, monkeypatch):
    bus = TopicBus()
    monkeypatch.setattr(stats_task, 'bus', bus)
    task = asyncio.create_task(stats_task.run_stats(tmp_path))
    await asyncio.sleep(0.01)

    assert latest_recording(tmp_path) is None

    bus.publish('board.report', BoardState(True, False, 500, 3048, None, 1, 3, 0.5, 0, 'ROUTE'))  # noqa: FBT003
    await asyncio.sleep(0.01)
    bus.publish('sim.telemetry', SAMPLE)
    await asyncio.sleep(0.01)
    bus.publish('experiment.action', {'action': 'altitude', 'altitude_m': 900})
    await asyncio.sleep(0.01)
    task.cancel()

    with contextlib.suppress(asyncio.CancelledError):
        await task

    recording = Recording(latest_recording(tmp_path))

    assert recording.read('altitude-ft') == [(1, 100.0, 3000.0)]
    assert recording.read('target-altitude-ft')[0][2] == pytest.approx(10000)
    assert [action for _, action in recording.events()] == [{'action': 'altitude', 'altitude_m': 900}]

    recording.close()
