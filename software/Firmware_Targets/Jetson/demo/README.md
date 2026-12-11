# Ball Tracking & Gimbal Control

A local web demo for a fixed ZED 2i and a separate two-axis I2C camera gimbal. The ZED observes the room. Automatic mode uses the measured 3D ball position to point the gimbal. The ZED preview stays fixed as the gimbal turns.

## Start in testing mode

Run from the directory containing `Jetson/`. Use Python 3.10 or newer.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r Jetson/demo/requirements.txt
cp Jetson/demo/.env.example Jetson/demo/.env
```

Set `DEMO_PASSWORD` in `Jetson/demo/.env`, then launch:

```sh
python -m Jetson.demo.app --testing
```

Open [http://127.0.0.1:8000](http://127.0.0.1:8000), sign in, select **Simulated scene**, and apply setup. Try the pitch and yaw sliders and then select **Automatic tracking**. The simulated controllers, synthetic camera, and deterministic ball throws exercise the same worker, control logic, trajectory fitter, and browser protocol used in real mode. The simulation panel toggles loss of detections and controller connections and injects a timeout into the next yaw transaction. Set `DEMO_SIM_FAULT=pitch-offline` to start with a disconnected controller.

The listener defaults to loopback. To open it to the demo LAN, launch with `--host 0.0.0.0` and browse to the Jetson's LAN address and port. Run one server process. Keep the demo bus free of other applications that issue hardware commands.

## Start on the Jetson

1. Install the NVIDIA JetPack release supported by your ZED SDK and install the SDK and matching `pyzed` wrapper into the Python environment used for the demo. Confirm `python -c 'import pyzed.sl'` works. [Jetson SDK installation](https://docs.stereolabs.com/docs/development/zed-sdk/linux/work-with-nvidia-jetson/) · [Python wrapper installation](https://docs.stereolabs.com/docs/development/api-languages/python)
2. Install `python -m pip install -r Jetson/demo/requirements-hardware.txt`. Place your ZED-compatible YOLO ONNX exports in `Jetson/demo/models/`, or set `DEMO_MODEL_DIR`. Create the directory if needed. The model must use class **0 for person** and **1 for ball** for both classes to appear. The dropdown selects a local file. Models can be changed from **Camera setup** without restarting the server. [ZED native YOLO model integration](https://docs.stereolabs.com/docs/integrations/yolo/yolo-samples)
3. Set `DEMO_I2C_BUS` to the adapter for the wired controllers and grant the launch account access to its `/dev/i2c-N` device. The default controller addresses are pitch `0x55` and yaw `0x54`. Provide `DEMO_REGISTER_HEADER` with the existing firmware enum, or configure `DEMO_REG_READY`, `DEMO_REG_CURRENT_ANGLE`, and `DEMO_REG_TARGET_ANGLE` using the actual firmware values. The demo can run the camera while missing register configuration is reported in the controls.
4. Verify the firmware's yaw sign. Set `DEMO_YAW_RIGHT_SIGN=1` if increasing yaw turns right and `-1` if it turns left. This sign is required for automatic tracking and left/right nudges. Absolute yaw targets use firmware radians directly.
5. Launch `python -m Jetson.demo.app --host 0.0.0.0`. Sign in, choose your ONNX model, and configure the camera pose through **Settings**. Select **No camera** to use the available gimbal controls without starting the image pipeline.

Package installation can use a local wheelhouse. On the matching Jetson, prepare the SDK's required camera calibration and AI resources and warm up each selected model before the demo. Verify real mode once with internet access disconnected. The browser assets are local. [Stereolabs offline deployment](https://docs.stereolabs.com/docs/development/zed-sdk/offline-deployment)

## Controls and calibration

| Setting | Meaning |
|---|---|
| Pitch target | Firmware radians. Zero points straight down, increasing values raise the head, and the travel range ends at `4.18879 rad`. |
| Yaw target | Firmware radians. Zero points forward. The head can turn continuously and the firmware represents its angle modulo `2π`. The upper slider endpoint maps to zero. |
| Camera X, Y, Z | Position of the **left optical center** relative to the gimbal base reference point, in meters, expressed in base axes. +X right, +Y up, −Z forward. Use the nominal intersection of the pitch and yaw axes for the reference point. |
| Camera pitch, yaw, roll | Camera orientation relative to the gimbal base with nominal forward optical axis −Z. Offsets are entered in degrees. Positive pitch tilts up about +X, positive yaw turns right about −Y, and positive roll uses the right-hand rule about +Z. |

Use a level base, point the gimbal forward, and measure the camera's fixed position and orientation with respect to that base. At orientation offsets of zero, the fixed camera looks level along the gimbal-base forward direction. Open **Settings** in the dashboard header to edit X, Y, and Z in meters and pitch, yaw, and roll in degrees, then select **Save calibration**. The settings can be saved before camera setup or while the dashboard is running. Saved offsets apply to subsequent automatic tracking commands and persist across application restarts. **Cancel** discards unsaved edits. Invalid values and save failures appear in the dialog. The selected model and offsets share one persistent state file. In deployment the default state file is `demo/data/calibration.json`. Testing mode defaults to a separate `demo/data/simulation.json`.

For a column vector measured in the left-camera frame, the transform is
`point_base = R_y(-yaw) R_x(pitch) R_z(roll) point_camera + translation_base`.
This applies roll, pitch, yaw, then translation. Convert the resulting vector to yaw using `atan2(X, -Z)` and pitch using `atan2(hypot(X, Z), -Y)`. Near the vertical axis, keep the measured yaw rather than swinging toward an unstable azimuth. Automatic mode uses the principal pitch solution from 0 through π to avoid switching over the top. Manual mode exposes the full firmware pitch range. With materially separated pivots, the single-origin model can miss nearby targets. Measure that geometry before extending the model.

The ZED SDK provides the optical frame and a separate gravity-aligned world pose. Ballistic fitting uses gravity-aligned world meters, with gravity along −Y. The 3D display expresses positions in the calibrated gimbal base frame, in meters. For every matched detection, the app transforms the centroid from the optical frame into the world frame. It reprojects predicted world points into the rectified left image using the inverse camera pose and left intrinsics. The latest valid camera-local 3D ball position is sufficient for gimbal aiming. Gimbal angle samples are used as control feedback. They do not enter the world transform because the camera is fixed. A nonlevel or moving base needs an updated calibration, and physically moving the ZED requires reacquiring the world frame. [ZED coordinate frames](https://docs.stereolabs.com/docs/development/zed-sdk/modules/positional-tracking/coordinate-frames)

Check calibration by placing a ball at known locations centered, left, right, high, and low relative to the gimbal base. Use the dashboard to confirm the directions before running a moving-ball demonstration.

## 3D view origin and hardware markers

The gimbal base is the 3D graph origin at `(0, 0, 0)`. A labelled **Gimbal (origin)** marker identifies that point. The labelled **Camera** marker is at the saved camera X, Y, and Z offsets, using the left optical center as the camera reference point. The graph axes follow the gimbal base convention, with +X right, +Y up, and −Z forward. Mouse orbit rotates around the gimbal, while pan and zoom adjust the view.

Ball points, their detection histories, live people, active predictions, and saved trajectory lines all use this same display frame. Each world-space point is transformed with `p_base = R_base_camera R_world_camera.T (p_world - t_world_camera) + t_base_camera`, using the pose associated with the displayed scene and the saved calibration. Ballistic calculations and video overlays use the gravity-aligned world data.

Saving calibration updates both hardware markers and the rendered tracking geometry on the next display update. With zero positional offsets, camera and gimbal occupy the same point. A ring and a filled dot, with separately placed labels, identify both markers there. Hardware markers are available while waiting for a valid camera world pose.

## CP2112 transmitter recovery

`DEMO_I2C_TRANSMITTER_TIMEOUT` defaults to 10 seconds. Set it to `0` to disable
automatic reset. The first failed bus transfer starts this timer, and any successful
read or write on the shared bus clears it. If the timer expires, the worker sends
the CP2112 the same reset report used by `HidSmbus_Reset`, waits for USB
re-enumeration, and reopens the adapter on its original USB interface. A later
reset requires another full failure window. This timer is separate from the
per-controller failure grace period.

Set `DEMO_I2C_BUS` to the CP2112's initial Linux bus number. The app user needs
access to `/dev/i2c-*` for transactions and read/write access to the matching
`/dev/hidraw*` for recovery, including after re-enumeration. Check the app log for
reset and permission errors. Reset restores the bridge's SMBus configuration to
its defaults. Testing mode uses a simulated bus and does not access USB. If a
kernel transfer blocks, the worker must wait for it to return before sending the
reset.

## Temporary I2C failures

Set `DEMO_I2C_FAILURE_GRACE_S=2.0` in `.env` to configure the failure grace period in seconds, then restart the app. Each gimbal controller has its own timer. A failed transaction marks that controller offline immediately and starts its timer. Repeated failures keep the original deadline. Any successful transaction to that controller, including a setpoint write or a ready, angle, or target read, clears the failure streak. Manual controls become unavailable when the entire grace period passes without a successful transaction. A later success enables them again.

Controls become available after the controller has supplied an initial valid angle. During temporary failures, the sliders remain usable while measurement freshness is reported separately. New absolute setpoints can supersede an uncertain write during the grace period. Directional nudges use a fresh measured angle or, when that measurement is stale, the last confirmed target. Automatic tracking continues to require fresh angle feedback. Set the grace period to zero for immediate disabling on a failure.

Hardware warnings, controller errors, LED errors, and rejected hardware commands appear in the fixed-height **Hardware status** area below the controls. Longer messages scroll within that area, so they do not move the sliders or buttons.

## Live frame rates

Two FPS readings appear below the live camera feed.

| Reading | Measurement |
|---|---|
| Capture / depth | The shared camera capture and depth-processing FPS returned by ZED SDK `getCurrentFPS()`, exposed in Python as `get_current_fps()`. |
| Web | Decoded JPEG preview frames scheduled for display in the visible browser tab. |

The camera adapter enables the existing ZED handler's SDK FPS sampling and forwards its reported value to the dashboard. Capture and depth share this one reading. Unavailable, invalid, or stale camera readings show `—`. An SDK-reported zero is displayed as zero.

The browser independently uses a bounded two-second rolling window for its web FPS. A stalled preview falls to zero, and a source reset clears its samples. Testing mode supplies a simulated camera FPS based on the synthetic scene's delivered cadence through the same telemetry field. The configured capture mode remains `DEMO_CAMERA_FPS`, and the default web update limit remains 20 FPS. [ZED frame rate and latency](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/frame-rate-and-latency)

## LED controls

The hardware panel includes a **0–20%** slider and an **Activate** button, each with its own **Arm** switch. Arming enables the corresponding controller and its control. Disarming disables only that controller. Both remain available in automatic tracking mode, and LED commands are accepted before camera setup. The button sends one action per click, and the action count confirms that the stub received it. Both controllers are disarmed on logout, page closure, connection loss, and shutdown.

The two controllers share the small stub driver at `Jetson/I2C_Driver/I2C_Devices/LED_Controller_Driver.py`. Its `set_armed`, `set_percentage`, and `activate` methods currently update in-memory state. They are called on the shared I2C worker and receive its `transfer` function. When the controller protocol is available, register its addresses in `Demo.__init__` and replace the stub method bodies with the device transactions. Update the stored status after a successful operation. The stub is used in both launch modes and performs no physical LED communication.

The server validates the 0–20% range and requires the respective controller to be armed. Pending absolute percentage updates coalesce to the newest value. Button actions are submitted individually with one outstanding action per controller, and failed actions are reported without an automatic retry. Mode changes affect gimbal movement commands only.

## Architecture and tuning

- `ZedHandler.py` owns acquisition, the native detector and SDK tracking. The web app opts into people. The original standalone viewer remains ball-only by default. Default VGA capture is 60 FPS, with about 50 FPS of usable SDK processing expected from your measurements. Measure this on the target system.
- The camera and processing threads exchange only latest detection and preview snapshots. The calibration-aware controller uses live observations, and `projectileMotion.py` provides the ballistic calculation and quality checks. Ball histories hold 30 samples for fitting and show the last 10 valid points. The UI keeps person positions only for the current observation and retains the last three distinct flight records.
- The browser requests a single authenticated preview at a time over WebSocket. The preview contains telemetry and, when available, one newly encoded JPEG. Pillow handles preview drawing and encoding. The standalone debug viewers use OpenCV when their display is enabled. Continuous data defaults to 20 FPS. Manual sliders send during dragging at up to 40 updates per second. Actual writes share the worker and keep only the latest pending absolute target per axis.
- The I2C worker owns the bus and schedules due callbacks from a registry. It yields telemetry opportunities after a short command burst, spaces transfers, backs off failed polls, and exposes stale measurements. Each axis independently reads the ready bit and measured angle. Readback or a new successful absolute setpoint resolves an uncertain target after a timed-out write. Directional nudges are discrete commands. Mode changes discard pending gimbal writes and wait for any committed write to return.
- With no connected dashboard, the app requests pitch and yaw zero on usable controllers. Automatic mode parks after the target-loss interval if no suitable ball remains. After a disconnect or app shutdown, a controller can continue toward its last accepted target if the park write was never delivered. Firmware has no watchdog. If the I2C call stalls, the dashboard reports the fault and the bus stays under its original owner. A caller timeout cannot cancel the kernel transfer. [Linux i2c-dev interface](https://github.com/torvalds/linux/blob/master/drivers/i2c/i2c-dev.c)
- The authenticated session stays active while the page is open, including idle and background tabs. A network interruption retains the login while the hardware parks and disarms. The browser reconnects using the same session. Closing or navigating away from the dashboard releases the session after a two-second grace period, which allows a page refresh to reconnect. Explicit logout releases it immediately. A close signal identifies its owning connection so closing a second, occupied tab cannot release the active dashboard. Browser crashes and offline closures can prevent delivery of the close signal. If a session remains reserved, reopen the dashboard in the same browser and log out, or restart the demo. HTTP carries the password, cookie, and video without encryption. Use a trusted LAN or terminate HTTPS in a local WebSocket-capable proxy, set `DEMO_PUBLIC_ORIGIN` to the HTTPS origin, and bind the application to loopback behind the proxy. The server then sets a Secure session cookie. [OWASP session management](https://cheatsheetseries.owasp.org/cheatsheets/Session_Management_Cheat_Sheet.html) · [Browser page lifecycle limitations](https://developer.mozilla.org/en-US/docs/Web/API/Window/pagehide_event)

| Configuration group | Tuning |
|---|---|
| Display | `DEMO_DISPLAY_FPS` defaults to 20. Reduce it for bandwidth or CPU constraints. |
| Detection | `DEMO_CAMERA_FPS` sets capture mode, and `DEMO_CONFIDENCE` sets the model confidence threshold in percent. |
| Tracking | `DEMO_FIT_HZ` and `DEMO_CONTROL_HZ` set processing schedules. `DEMO_LOST_TARGET_S` sets how long to retain an ID through a short miss. `DEMO_CONTROL_SMOOTHING`, `DEMO_BALL_DEADBAND_RAD`, `DEMO_AUTO_GAIN`, and `DEMO_AUTO_RAD_PER_S` govern jitter and response. Automatic speed controls limit incremental setpoint changes. Firmware determines motor speed. |
| Bus | `DEMO_POLL_S` sets the nominal interval after each completed poll. `DEMO_BUS_GAP_S` sets a bus-wide minimum gap and `DEMO_DEVICE_GAP_S` sets the per-device gap. Increase these on a bus that drops transactions under load. `DEMO_STALE_S` sets the measurement freshness threshold for automatic tracking and stale-value indicators. `DEMO_I2C_FAILURE_GRACE_S` sets the per-controller manual-control failure grace period in seconds, defaulting to 2.0. `DEMO_BLOCKED_S` is the stall reporting threshold. Neither is a kernel timeout. |
| Session | `DEMO_BIND`, `DEMO_PORT`, and `DEMO_PUBLIC_ORIGIN` configure access. Session lifetime follows page closure and explicit logout. Existing `DEMO_HEARTBEAT_TIMEOUT_S` entries are ignored. |

### Add another I2C device

Add the device and its callbacks alongside the registration block in `Demo.__init__`. Use exactly one worker for the chosen adapter. Callbacks execute on the worker, so keep them short and call the provided `transfer` function instead of submitting another job and waiting for it. A poll can update a small locked state snapshot. A device without polls can still submit commands. The example uses stub operations and can run without a physical device.

```python
from Jetson.I2C_Driver.I2C_Handler import Jetson_I2C_Handler

# The demo supplies its bus owner in production.
worker = Jetson_I2C_Handler()
dummy = {"reading": 0, "requested": 0}
worker.register_device("dummy", 0x33)

def poll_dummy(_transfer):
    dummy["reading"] = dummy["requested"]

def set_dummy(value):
    def apply(_transfer):
        dummy["requested"] = value
    return apply

worker.register_poll("dummy", "reading", 0.2, poll_dummy)
worker.startDriverThread()
try:
    worker.submit(set_dummy(7), replace_key=("dummy", "target")).result(1)
finally:
    worker.close()
```

Your device callback can use `transfer(I2CTransaction(...))` to communicate. Keep its register addresses and encoding with the driver. Omit `replace_key` for relative or side-effectful commands so they retain submission order. Add its own endpoints and controls when needed.

## Troubleshooting

| Symptom | Check |
|---|---|
| Demo occupied | Return to the controlling tab and log out, or close it and allow two seconds for release. If a crash or offline closure prevented notification, reopen in the same browser to log out or restart the demo. Browser tabs using the same cookie share one control socket. |
| No ONNX models | Check the configured directory and use a regular file with an `.onnx` extension. Ensure model export, class IDs, and SDK version are compatible. |
| Camera unavailable | Check USB 3, SDK and wrapper compatibility, model cache, and the Jetson logs. Start once with the required offline resources in place. |
| No trajectories | A ball needs enough timestamped 3D observations and a valid gravity-aligned pose. Held balls and inconsistent depth measurements usually fail the fit checks. Longer, well-lit throws tend to give more usable depth samples. |
| Axis offline or stale | Check the selected bus, address, access permissions, and register values. If errors appear under load, increase the bus and device gaps. Adjust `DEMO_I2C_FAILURE_GRACE_S` to tolerate short failure streaks while monitoring the Hardware status area. |
| Absolute yaw works, automatic aiming is disabled | Set the verified `DEMO_YAW_RIGHT_SIGN`. |
| Automatic tracking resumes slowly | Inspect target confidence and depth quality first, then tune the deadband, gain, and independent control rate. |

The hardware path, installed ZED SDK behavior, physical calibration, controller transfer framing and pacing, and Jetson throughput require bench verification. See [REPORT.md](REPORT.md) for the file change and verification report.
