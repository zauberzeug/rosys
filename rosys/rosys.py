import asyncio
import gc
import inspect
import logging
import os
import signal
import threading
import time as pytime
import warnings
import weakref
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Any, ClassVar, Literal

import numpy as np
from nicegui import Client, Event, app, background_tasks, ui

from . import core, helpers, run
from .config import Config
from .geometry.frame3d_registry import frame_registry
from .helpers import call_on_loop, invoke, is_stopping
from .persistence import Persistable

warnings.filterwarnings('once', category=DeprecationWarning, module='rosys')

log = logging.getLogger('rosys.core')

translator: Any | None = None

core.is_test = is_test = helpers.is_test()


@dataclass(slots=True, kw_only=True)
class Notification:
    time: float
    message: str


NEW_NOTIFICATION = Event[str]()
"""notify the user (string argument: message)"""


class _state:
    start_time: float = 0.0 if is_test else pytime.time()
    time = start_time
    last_time_request: float = start_time
    startup_finished: bool = False
    is_simulation: bool = False


def is_simulation() -> bool:
    """Returns whether system time is being simulated."""
    return _state.is_simulation


def enter_simulation() -> None:
    """Enter system time simulation mode."""
    _state.is_simulation = True


notifications: list[Notification] = []
startup_handlers: list[Callable] = []
shutdown_handlers: list[Callable] = []
tasks: list[asyncio.Task] = []


def notify(message: str,
           type: Literal[  # pylint: disable=redefined-builtin
               'positive',
               'negative',
               'warning',
               'info',
               'ongoing',
           ] | None = None, *,
           log_level: int = logging.INFO,
           **kwargs) -> None:
    log.log(log_level, message, stacklevel=2)
    notifications.append(Notification(time=time(), message=message))
    NEW_NOTIFICATION.emit(message)
    # NOTE show notifications on all pages
    for client in Client.instances.values():
        if not client.has_socket_connection:
            continue
        with client:
            try:
                ui.notify(message, type=type, **kwargs)
            except Exception:
                log.exception('failed to call notify')


time_lock = threading.Lock()
_sleepers_awaiting_tick: list[asyncio.Future[None]] = []


def time() -> float:
    if is_test:
        return _state.time
    with time_lock:
        now = pytime.time()
        if _state.is_simulation:
            _state.time += (now - _state.last_time_request) * config.simulation_speed
        else:
            _state.time = now
        _state.last_time_request = now
    return _state.time


def set_time(value: float) -> None:
    assert is_test, 'only tests can change the time'
    _state.time = value
    _tick_test_clock()


def _tick_test_clock() -> None:
    waiting = _sleepers_awaiting_tick.copy()
    _sleepers_awaiting_tick.clear()
    for tick in waiting:
        if not tick.done() and not tick.get_loop().is_closed():
            tick.set_result(None)


async def _wait_for_next_tick() -> None:
    tick = asyncio.get_running_loop().create_future()
    _sleepers_awaiting_tick.append(tick)
    await tick


def uptime() -> float:
    return time() - _state.start_time


async def sleep(seconds: float) -> None:
    if is_test:
        sleep_end_time = time() + seconds
        while time() <= sleep_end_time:
            if run.running_cpu_bound_processes:
                await _wait_for_next_tick()  # NOTE: idle instead of competing with the cpu_bound job for the CPU
            else:
                await asyncio.sleep(0)
    else:
        if config.simulation_speed <= 0:
            config.simulation_speed = 0.01
        scaled_seconds = seconds / config.simulation_speed
        count = int(np.ceil(scaled_seconds))
        if count > 0:
            for _ in range(count):
                await asyncio.sleep(scaled_seconds / count)
        else:
            await asyncio.sleep(0)


def _handler_name(handler: Callable) -> str:
    return getattr(handler, '__qualname__', repr(handler))  # partials and callable instances lack __qualname__


def _run_handler(handler: Callable) -> None:
    try:
        result = handler()
        if isinstance(result, Awaitable):
            task = background_tasks.create(result, name=_handler_name(handler))
            tasks.append(task)
            task.add_done_callback(_forget_task)
    except Exception:
        log.exception('error while starting handler "%s"', _handler_name(handler))


def _forget_task(task: asyncio.Task) -> None:
    if task in tasks:  # NOTE: shutdown may already have cleared the registry
        tasks.remove(task)


class _WeakHandler:
    def __init__(self, method: Callable) -> None:
        self._weak = weakref.WeakMethod(method)
        self.__qualname__ = method.__qualname__

    @property
    def alive(self) -> bool:
        return self._weak() is not None

    def __call__(self, *args: Any, **kwargs: Any) -> Any:
        method = self._weak()
        return None if method is None else method(*args, **kwargs)


def _prepare_handler(handler: Callable) -> Callable:
    """Weaken bound methods so the repetition ends with their object; keep plain functions strong.

    Lambdas, capturing closures, partials and other callables are rejected
    because no single lifetime behavior can serve their intent.
    """
    if inspect.ismethod(handler):
        try:
            return _WeakHandler(handler)
        except TypeError as e:
            raise TypeError(f'the object behind "{handler.__qualname__}" does not support weak references; '
                            'add "__weakref__" to its __slots__ or use "weakref_slot=True" for dataclasses') from e
    if inspect.isfunction(handler):
        if handler.__name__ == '<lambda>':
            raise TypeError('lambdas are not supported; '
                            'pass a bound method (bind arguments as attributes or default parameters) '
                            'or a plain function to repeat until shutdown')
        if handler.__closure__:
            unwrapped = inspect.unwrap(handler)  # NOTE: decorators create closures but only wrap transparently
            if unwrapped is handler or not inspect.isfunction(unwrapped) or unwrapped.__closure__:
                raise TypeError(f'"{handler.__qualname__}" captures variables; '
                                'turn them into attributes of a bound method '
                                'or default parameters of a plain function')
        return handler
    raise TypeError(f'unsupported handler {_handler_name(handler)}; '
                    'pass a bound method (repeats until its object dies) '
                    'or a plain function (repeats until shutdown)')


class Repeater:
    """Repeatedly invokes a handler, waiting ``interval`` seconds between invocations.

    The lifetime of the repetition is derived from the type of the handler:
    a bound method is held weakly and repeats until its object is garbage-collected,
    a plain function repeats until shutdown.
    Static methods count as plain functions; class methods are bound to their long-lived class.
    Lambdas, capturing closures, partials and other callables are rejected with a ``TypeError``.
    """

    tasks: ClassVar[set[asyncio.Task]] = set()

    def __init__(self, handler: Callable, interval: float) -> None:
        self.interval = interval
        self._task: asyncio.Task | None = None
        self.handler = _prepare_handler(handler)
        if isinstance(self.handler, _WeakHandler):
            on_startup(self._warn_if_object_was_never_stored)

    async def _warn_if_object_was_never_stored(self) -> None:
        # NOTE: an object that is already gone once control returns to the event loop can never have been stored
        if not self._alive:
            log.warning('"%s" will never be called because its object has already been garbage-collected; '
                        'store the object to define the lifetime of the repetition, '
                        'or use ui.timer for page-scoped UI updates',
                        _handler_name(self.handler))

    @property
    def _alive(self) -> bool:
        return not isinstance(self.handler, _WeakHandler) or self.handler.alive  # strong handlers are always alive

    def start(self) -> None:
        if self.running or not self._alive:
            return
        if _state.startup_finished:
            self._task = background_tasks.create(self._repeat())
            self.tasks.add(self._task)
            self._task.add_done_callback(self._handle_task_done)
        elif self.start not in startup_handlers:
            startup_handlers.append(self.start)

    def _handle_task_done(self, task: asyncio.Task) -> None:
        self.tasks.discard(task)
        if self._task is task:  # not a stale callback from a task replaced by a restart
            self._task = None

    async def _repeat(self) -> None:
        await sleep(self.interval)  # NOTE delaying first execution so not all actors rush in at the same time
        while self._alive:  # a weak handler whose object was collected ends the loop
            start = time()
            try:
                if is_stopping():
                    log.info('%s must be stopped', _handler_name(self.handler))
                    break
                await invoke(self.handler)
                dt = time() - start
            except (asyncio.CancelledError, GeneratorExit):
                return
            except Exception:
                dt = time() - start
                log.exception('error in "%s"', _handler_name(self.handler))
                if self.interval == 0 and dt < 0.1:
                    delay = 0.1 - dt
                    log.warning(
                        f'"{_handler_name(self.handler)}" would be called to frequently ' +
                        f'because it only took {dt*1000:.0f} ms; ' +
                        f'delaying this step for {delay*1000:.0f} ms')
                    await sleep(delay)
            try:
                await sleep(self.interval - dt)
            except (asyncio.CancelledError, GeneratorExit):
                return
        if not self._alive:
            log.debug('"%s" stops repeating because its object was garbage-collected', _handler_name(self.handler))

    def stop(self) -> None:
        call_on_loop(self._stop)  # NOTE: the garbage collector may call this from a finalizer in any thread

    def _stop(self) -> None:
        if self.start in startup_handlers:
            startup_handlers.remove(self.start)  # queued but not yet started: cancel the pending start
        if not self._task:
            return

        if not self._task.done():
            self._task.cancel()

        self.tasks.discard(self._task)
        self._task = None

    @property
    def running(self) -> bool:
        return self._task is not None and not self._task.done()

    @staticmethod
    def stop_all() -> None:
        for repeater in Repeater.tasks:
            repeater.cancel()


def on_repeat(handler: Callable, interval: float) -> Repeater:
    """Repeatedly call the handler, waiting ``interval`` seconds between invocations (see ``Repeater``).

    A bound method repeats until its object is garbage-collected;
    the repeater does not keep the object alive, so store it to define the lifetime of the repetition.
    A plain function repeats until shutdown.
    """
    repeater = Repeater(handler, interval)
    repeater.start()
    return repeater


def on_startup(handler: Callable) -> None:
    if _state.startup_finished:
        _run_handler(handler)
    else:
        startup_handlers.append(handler)


def on_shutdown(handler: Callable) -> None:
    """Call the handler on shutdown; a bound method is held weakly, so a discarded object is not kept alive.

    A bound method whose object does not support weak references is held strongly and a warning is logged.
    """
    if inspect.ismethod(handler):
        try:
            weak_handler = _WeakHandler(handler)
        except TypeError:
            log.warning('"%s" stays alive until shutdown because its object does not support weak references',
                        handler.__qualname__)
        else:
            shutdown_handlers.append(weak_handler)
            # NOTE: "handler" still references the object, so the finalizer cannot fire before the append above
            weakref.finalize(handler.__self__, call_on_loop, _forget_shutdown_handler, weak_handler)
            return
    shutdown_handlers.append(handler)


def _forget_shutdown_handler(handler: Callable) -> None:
    if handler in shutdown_handlers:  # NOTE: shutdown may already have cleared the registry
        shutdown_handlers.remove(handler)


async def startup() -> None:
    if _state.startup_finished:
        raise RuntimeError('should be only executed once')

    _state.startup_finished = True

    for handler in list(startup_handlers):  # NOTE: a handler may stop a repeater, removing its pending start
        _run_handler(handler)
    startup_handlers.clear()  # NOTE: release the handlers so they don't keep their objects alive forever
    if not is_test:
        _freeze_startup_heap()


def _freeze_startup_heap() -> None:
    gc.collect()
    gc.freeze()  # NOTE: the startup heap lives as long as the process, so collections can skip it
    gc.enable()  # NOTE: young collections stay short without the startup heap
    on_repeat(_garbage_collection, config.garbage_collection_interval)


async def _garbage_collection() -> None:
    start = pytime.perf_counter()
    gc.collect()  # NOTE: also collect cycles that reached the oldest generation
    log.debug('garbage collection took %.1f ms', (pytime.perf_counter() - start) * 1000)


async def shutdown() -> None:
    for handler in list(shutdown_handlers):  # NOTE: a finalizer may drop entries while we await
        log.debug('invoking shutdown handler "%s"', _handler_name(handler))
        try:
            await invoke(handler)
        except Exception:
            log.exception('error while invoking shutdown handler "%s"', _handler_name(handler))
    log.debug('tear down "run" tasks')
    run.tear_down()
    log.debug('stopping all repeaters')
    Repeater.stop_all()
    log.debug('canceling all remaining tasks')
    for task in tasks:
        task.cancel()
    log.debug('clearing tasks')
    tasks.clear()

    # NOTE: kill own process and all its children after uvicorn has finished (we had many restart freezes before)
    def delayed_kill():
        pytime.sleep(1)
        os.kill(os.getpid(), signal.SIGKILL)
    if not is_test:
        threading.Thread(target=delayed_kill).start()
    log.debug('finished shutdown')


def reset_before_test() -> None:
    assert is_test
    set_time(0)  # NOTE: in tests we start at zero for better readability


def reset_after_test() -> None:
    assert is_test
    startup_handlers.clear()
    tasks.clear()
    _state.startup_finished = False
    shutdown_handlers.clear()
    _sleepers_awaiting_tick.clear()
    frame_registry.clear()

    Persistable.instances.clear()


gc.disable()  # NOTE: no collections while the system is built; startup() freezes the result and enables them

app.on_startup(startup)
app.on_shutdown(shutdown)

core.on_repeat = on_repeat
core.on_startup = on_startup
core.on_shutdown = on_shutdown
core.sleep = sleep
core.time = time

config = Config().persistent()
