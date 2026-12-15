# RoSys - The Robot System

RoSys provides an easy-to-use robot system.
Its purpose is similar to [ROS](https://www.ros.org/).
But RoSys is fully based on modern web technologies and focusses on mobile robotics.

The full documentation is available at [rosys.io](https://rosys.io/).

## Principles

### All Python

Python is great to write business logic.
Computation-heavy tasks are wrapped in processes, accessed through WebSockets or called via C++ bindings.
Like you would do in any other Python program.

### Modularity

You can structure your code as you please.
RoSys provides its magic without assuming a specific file structure, configuration files or enforced naming.

### Event Loop

Thanks to [asyncio](https://docs.python.org/3/library/asyncio.html) you can write your business logic without locks and mutexes.
The execution is [parallel but not concurrent](https://realpython.com/python-concurrency/) which makes it easier to read, write and debug.
In real-case scenarios this is also much faster than [ROS](https://www.ros.org/).
Its multiprocessing architecture requires too much inter-process communication.

### Web UI

Most machines need some kind of human interaction.
RoSys is built from the ground up to make sure your robot can be operated fully off the grid with any web browser.
This is done by incorporating [NiceGUI](https://nicegui.io/), a wonderful all-Python UI web framework.
It is also possible to proxy the user interface through a gateway for remote operation.

### Simulation

Robot hardware is often slower than your own computer.
To rapidly test out new behavior and algorithms, RoSys provides a simulation mode.
Here, all hardware is mocked and can even be manipulated to test wheel blockages and similar.

### Testing

You can use [pytest](https://docs.pytest.org/) to write high-level integration tests.
It is based on the above-described simulation mode and accelerates the robot's time for super fast execution.

## Architecture and Features

### Modules

RoSys modules are just Python modules which encapsulate certain functionality.
They can hold their own state, register lifecycle hooks, run methods repeatedly and subscribe to or raise [events](#events).
Modules can depend on other modules which is mostly implemented by passing them into the constructor.

### Lifecycle Hooks and Loops

Modules can register functions via `rosys.on_startup` or `rosys.on_shutdown` as well as repeatedly with a given interval with `rosys.on_repeat`.

The lifetime of such a repetition is derived from the type of the callback:
a bound method repeats until its object is garbage-collected — the repeater does not keep the object alive, so its owner defines the lifetime of the repetition by storing it;
a plain function repeats until shutdown.
Lambdas, capturing closures and partials are rejected because no single lifetime rule fits them.

For a bound method, "storing" means keeping a strong reference to the object:
a module kept in your robot assembly repeats until shutdown, while a short-lived object stops as soon as it is discarded.

`rosys.on_shutdown` follows the same rule for bound methods — they are held weakly and simply skipped if their object has been discarded — while plain functions, lambdas and other callables are held strongly and run at shutdown.

```python
class Camera:
    def __init__(self) -> None:
        rosys.on_repeat(self.step, 0.1)  # ends when this camera is dropped

    def step(self) -> None:
        ...


cameras: dict[str, Camera] = {}
cameras['front'] = Camera()  # stored, so it repeats
del cameras['front']         # dropped, so the repetition ends without leaking
```

> [!NOTE]
> `rosys.on_repeat` drives robot-side module behavior and honors simulated time.
> For page-scoped periodic UI updates use NiceGUI's `ui.timer` instead:
> it is tied to the client and stops when the page is closed, whereas an object is not kept alive just because the page that created it is still open.

> [!NOTE]
> Note that NiceGUI's `app` object also provides methods `app.on_startup` and `app.on_shutdown`, but it is recommended to use RoSys' counterparts:
> `rosys.on_startup` ensures the callback is executed _after_ persistent modules have been loaded from storage.
> If you, e.g., set the `rosys.config.simulation_speed` programmatically via `app.on_startup()` instead of `rosys.on_startup`,
> the change is overwritten by RoSys' `persistence.restore()`.

> [!NOTE]
> At the end of startup, RoSys moves everything built so far into the garbage collector's permanent generation (`gc.freeze()`), so later collections do not walk it again.
> Then it enables automatic collection and runs a full collection every `rosys.config.garbage_collection_interval` seconds.
> Synchronous startup handlers finish before the freeze, but async ones are only started, so what they build is not frozen.
> An app that loads a lot in an async startup handler should call `gc.collect()` and `gc.freeze()` again once it is done.

### Events

Modules can provide events to allow connecting otherwise separated modules of the system.
For example, one module might read sensor data and raise an event `NEW_SENSOR_DATA`, without knowing of any consumers.
Another module can register on `NEW_SENSOR_DATA` and act accordingly when being called.

### Automations

RoSys provides an `Automator` module for running "automations".
Automations are coroutines that can not only be started and stopped, but also paused and resumed, e.g. using `AutomationControls`.
Have a look at our [Click-and-drive](https://rosys.io/examples/click-and-drive/) example.

### Persistence

Modules can register backup and restore methods to read and write their state to disk.

### Time

RoSys uses its own time which is accessible through `rosys.time`.
This way the time can advance much faster in simulation and tests if no CPU-intensive operation is performed.
To delay the execution of a coroutine, you should invoke `await rosys.sleep(seconds: float)`.
This creates a delay until the provided amount of _RoSys time_ has elapsed.

### Threading and Multiprocessing

RoSys makes extensive use of [async/await](#async) to achieve parallelism without threading or multiprocessing.
But not every piece of code you want to integrate is offering an asyncio interface.
Therefore RoSys provides two handy wrappers:

IO-bound:
If you need to read from an external device or use a non-async HTTP library like [requests](https://requests.readthedocs.io/),
you should wrap the code in a function and await it with `await rosys.run.io_bound(...)`.

CPU-bound:
If you need to do some heavy computation and want to spawn another process,
you should wrap the code in a function and await it with `await rosys.run.cpu_bound(...)`.

RoSys starts helper processes (MJPEG stream workers, path planning) with the `spawn` start method, which re-imports your main script in the child.
A script that creates these at import time must therefore put its startup under `if __name__ == '__main__':`, or the helpers start recursively.
The workers of `rosys.run.cpu_bound` are spawned as well, so anything your main script does at import time runs once per worker.
A worker that opens the serial port a second time disturbs the running connection to the microcontroller:
it resets the baud rate and flushes the input, which corrupts incoming lines.
So create such hardware under `if __name__ == '__main__':` and pass `reload=False` to `ui.run`, as in the [remote camera example](https://rosys.io/examples/cameras/).
With `reload=True` the guard does not help, because the server itself then runs as `__mp_main__`, just like the workers.

Spawned workers also cost memory and start-up time:
on a Jetson Orin, six workers of a bare RoSys app take about 700 MB, and the first round of calls waits about 3 seconds for them.
An application can choose another start method by setting `nicegui.run.process_pool_start_method` before calling `ui.run`.
`'forkserver'` saves most of the memory but still re-imports the main script.
`'fork'` avoids both, but NiceGUI considers it unsafe in a process that runs threads.

### Safety

Python (and Linux) is fast enough for most high-level logic, but has no realtime guarantees.
Safety-relevant behavior should therefore be put on a suitable microcontroller.
It governs the hardware of the robot and must be able to perform safety actions like triggering emergency hold etc.

We suggest to use an industrial PC with an integrated controller like the [Zauberzeug Robot Brain](https://www.zauberzeug.com/products/robot-brain).
It provides a Linux system to run RoSys, offers AI acceleration via NVidia Jetson, two integrated [ESP32](https://www.espressif.com/en/products/socs/esp32) microcontrollers and six I/O sockets with up to 24 GPIOs for digital I/Os, CAN, RS485, SPI, I2C, etc.
It also has two hardware ENABLE switches and one which is controllable via software.

To have flexible configuration for the microcontroller we created another open source project called [Lizard](https://lizard.dev/).
It is a domain-specific language interpreted by the microcontroller which enables you to write reactive hardware behavior without recompiling and flashing.

### User Interface

RoSys builds upon the open source project [NiceGUI](https://nicegui.io/) and offers many robot-related UI elements.
NiceGUI is a high-level UI framework for the web.
This means you can write all UI code in Python and the state is automatically reflected in the browser through WebSockets.
See any of our [examples](https://rosys.io/examples/steering/).

RoSys can also be used with other user interfaces or interaction models if required, for example a completely app-based control through Bluetooth Low Energy with Flutter.

### Notifications

Modules can notify the user through `rosys.notify('message to the user')`.
When using NiceGUI, the notifications will show as snackbar messages.
The history of notifications is stored in the list `rosys.notifications`.

## Contributing

Thank you for your interest in contributing to RoSys!
We are thrilled to have you on board and appreciate your efforts to make this project even better.

As a growing open-source project, we understand that it takes a community effort to achieve our goals.
That's why we welcome all kinds of contributions, no matter how small or big they are.
Whether it's adding new features, fixing bugs, improving documentation, or suggesting new ideas,
we believe that every contribution counts and adds value to our project.

We have provided a detailed guide on how to contribute to RoSys in our
[CONTRIBUTING.md](https://github.com/zauberzeug/rosys/blob/main/CONTRIBUTING.md) file.
We encourage you to read it carefully before making any contributions to ensure that your work aligns with the project's goals and standards.

If you have any questions or need help with anything, please don't hesitate to reach out to us.
We are always here to support and guide you through the contribution process.
