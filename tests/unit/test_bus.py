from uavsim.bus import TopicBus


def test_publish_reaches_every_subscriber_of_the_topic_only():
    bus = TopicBus()
    first, second, other = bus.subscribe('a'), bus.subscribe('a'), bus.subscribe('b')

    bus.publish('a', 1)

    assert (first.get_nowait(), second.get_nowait()) == (1, 1)
    assert other.empty()


def test_a_full_queue_loses_the_oldest_message():
    bus = TopicBus()
    queue = bus.subscribe('a', maxsize=2)

    for i in range(4):
        bus.publish('a', i)

    assert [queue.get_nowait(), queue.get_nowait()] == [2, 3]
