import asyncio

import pytest

from uavsim import sim_task


class RefusingClient:
    host = '127.0.0.1'
    port = 5901

    def __init__(self, *_):
        self.attempts = 0
        self.retried = asyncio.Event()

    def connect(self):
        self.attempts += 1

        if self.attempts == 3:
            self.retried.set()

        raise ConnectionRefusedError


@pytest.mark.asyncio
async def test_waiting_for_flightgear_does_not_block_other_tasks(monkeypatch):
    client = RefusingClient()
    monkeypatch.setattr(sim_task, 'TelnetClient', lambda *_: client)
    monkeypatch.setattr(sim_task, 'CONNECT_RETRY_DELAY', 0.01, raising=False)

    task = asyncio.create_task(sim_task.run_sim())
    await asyncio.wait_for(client.retried.wait(), 2)

    assert not task.done()
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)
