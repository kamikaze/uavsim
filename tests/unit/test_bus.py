import pytest

from uavsim.bus import TopicBus


@pytest.mark.asyncio
async def test_publish_reaches_every_subscriber_of_the_topic_only():
    bus = TopicBus()
    first, second, other = bus.subscribe('a'), bus.subscribe('a'), bus.subscribe('b')

    await bus.publish('a', 1)

    assert (first.get_nowait(), second.get_nowait()) == (1, 1)
    assert other.empty()
