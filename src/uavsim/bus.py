import asyncio
from collections import defaultdict
from typing import Any


class TopicBus:
    def __init__(self):
        self._subs: dict[str, list[asyncio.Queue]] = defaultdict(list)

    def subscribe(self, topic: str, maxsize: int = 0) -> asyncio.Queue:
        """Returns a queue of the topic's messages. With a maxsize, new messages push out the oldest ones."""
        q: asyncio.Queue[Any] = asyncio.Queue(maxsize)
        self._subs[topic].append(q)
        return q

    def publish(self, topic: str, payload: Any) -> None:
        for q in self._subs.get(topic, []):
            if q.full():
                q.get_nowait()

            q.put_nowait(payload)


# Global bus instance for simple wiring
bus = TopicBus()
