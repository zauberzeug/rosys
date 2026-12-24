# Cameras

RoSys provides instant camera access for object detection, remote operation and similar use cases.

## Setup

USB camera devices are discovered through video4linux (v4l) and accessed with openCV.
Therefore the program `v4l2-ctl` (from the `v4l-utils` package) and openCV (including python bindings) must be available.
We recommend to use the [RoSys Docker image](https://hub.docker.com/r/zauberzeug/rosys) which provides the full required software stack.
Make sure the container can access the USB devices by starting it with `--privileged` or explicitly passing the specific `--device`s.

## Show Captured Images

Using `rosys.ui` you can show the latest captured images from each camera:

```python
{! examples/cameras/images.py !}
```

The `ui.timer` regularly updates the source property of the `ui.image`.
The cameras `latest_image_uri` property provides the URI to the latest captured image.

This example uses a `SimulatedCamera` for demonstration.
You can directly replace the camera with a `UsbCamera` or `RtspCamera` if you know their ids
or use their respective providers to discover them automatically.

## Remote Operation

A fairly often required use case on real mobile robots is the remote operation.
In a simple use case you may only need to visualize one camera and have some steering controls.
Here we use the `NEW_CAMERA` event to display the first camera to control real [Hardware](../hardware/README.md):

```python
{! examples/cameras/remote.py !}
```

By adding a `Joystick` and `KeyboardControl` the robot is ready to go for remote operation.

## Controlling the Camera

The following example creates a web interface for controlling multiple camera types.
It displays cameras in a grid, showing their live feeds along with controls to connect/disconnect and adjust settings like FPS, quality, exposure, and color.
The demo supports RTSP, MJPEG, USB, and simulated cameras.
It automatically updates every 0.1 seconds to detect and display new cameras, and initializes with one simulated camera.

```python
{! examples/cameras/control.py !}
```

## Automatic Reconnection

Cameras can lose their connection due to network glitches, a bad cable or a power hiccup.
Every camera reconnects on its own: after `connect()`, the underlying device keeps trying to restore its stream every `reconnect_interval` seconds (default 3.0) for as long as the camera stays active.
Reconnection runs until the camera is disconnected, so `disconnect()` both stops the retries and tears down the device connection.
`is_connected` tells whether a camera is streaming right now, while `is_active` tells whether a connection is wanted at all, i.e. whether the camera keeps trying to reconnect.

`connect()` always creates a Device, even when the camera cannot be reached at all — because its address is not known yet, or no `/dev/video*` node exists.
Such a camera reports `is_active` but not `is_connected`, and starts streaming as soon as the address or the video device appears.

Camera providers therefore do not reconnect cameras themselves.
A newly discovered camera still connects on its own, because `connect_after_init` defaults to `True`.
A deliberately disconnected camera stays disconnected, even with `auto_scan` enabled.

## Streaming RTSP Cameras

The following example shows how to stream images from an RTSP camera.

```python
{! examples/cameras/streams.py !}
```

## GMSL Cameras on NVIDIA Jetson

GMSL2/FPD-Link cameras (e.g. a global-shutter camera on a Jetson GMSL carrier board) are accessed through NVIDIA's Argus stack via `nvarguscamerasrc`, so the hardware ISP performs debayering, white balance and tone mapping.
Each camera is identified by its Argus `sensor_id` (the GMSL port on the board), and exposure and gain can either run on the ISP's auto algorithms or be pinned to fixed values for long-exposure capture.
This requires a Jetson with the accelerated GStreamer stack (`gst-launch-1.0` with `nvarguscamerasrc`) and the vendor's GMSL driver installed.
GMSL cameras cannot be discovered; register each one with `GmslCameraProvider.add_camera()`.

A persistent `GmslCameraProvider` restores its cameras before the application adds its own.
`add_camera()` with an id the provider already holds replaces only the provider's entry: the restored camera is not disconnected, and both cameras try to open the same sensor.
The application must therefore not add a camera whose id was restored.
`GmslCameraProvider.add_camera_if_missing()` avoids the clash: it adds a camera only if the provider does not hold its id yet, and otherwise returns the restored camera with its saved settings.

```python
provider = GmslCameraProvider().persistent()
camera = provider.add_camera_if_missing(sensor_id=0, auto_exposure=False, exposure=0.05)
```
