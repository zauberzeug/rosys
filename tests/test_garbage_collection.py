import asyncio
import gc
import weakref

from nicegui import core

import rosys
from rosys import rosys as rosys_module
from rosys.testing import forward


class Node:
    peer: 'Node'


async def test_startup_freezes_the_heap_and_collects_cycles_periodically(monkeypatch):
    core.loop = asyncio.get_running_loop()
    rosys.reset_before_test()
    with monkeypatch.context() as m:
        m.setattr(rosys_module, 'is_test', False)  # NOTE: tests skip the freeze, which would pin every test's objects
        await rosys.startup()
    try:
        assert gc.get_freeze_count() > 0
        assert gc.isenabled()

        gc.disable()  # NOTE: leave the cycle to the periodic collection alone
        a, b = Node(), Node()
        a.peer, b.peer = b, a
        reference = weakref.ref(a)
        del a, b
        await forward(rosys.config.garbage_collection_interval + 1)
        assert reference() is None
    finally:
        gc.unfreeze()
        gc.disable()
        rosys_module.Repeater.stop_all()
        rosys.reset_after_test()
