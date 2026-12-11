# File changes and verification

## Reconstructed source files

The workspace contained five uploads and no Git checkout. I copied the supplied sources into their canonical `Jetson/` paths and made the changes below. The original uploads were left intact.

| Source upload | Reconstructed path | Changes |
|---|---|---|
| `ZedHandler(1).py` | `software_predictor/ZedHandler.py` | Added opt-in person detection and a camera-frame option. Exposed boxes, image pixels, object timestamps and pose timestamps separately. Made capture FPS configurable. Kept the standalone viewer's ball-only defaults. |
| `projectileMotion(1).py` | `software_predictor/projectileMotion.py` | Moved SDK imports into the standalone path or type checking. Exposed the existing recent-window fit and projectile validity checks for use by the demo. Retained the debug entry point and existing fixed-gravity algorithm. |
| `I2C_Handler(4).py` | `I2C_Driver/I2C_Handler.py` | Replaced the double dequeue and duplicate transfer implementation with a single worker, an injectable transport and a bounded scheduler. Added due polls, command replacement, completion on error, retry backoff and bus health. Retained the raw `I2CTransaction` and `I2CResult` compatibility entry points. Generic device error polling is now registered explicitly. |
| `Jetson_Gimbal_Controller_Driver(4).py` | `I2C_Driver/I2C_Devices/Jetson_Gimbal_Controller_Driver.py` | Replaced the combined pitch/yaw class with two independently registered instances of one axis driver in the same file. Kept READY, CURRENT_ANGLE and TARGET_ANGLE encoding. Removed the global header lookup and added response validation. |
| `address_map_grabber(2).py` | `I2C_Driver/I2C_Devices/address_map_grabber.py` | Always returns `frozendict` and removes the version-dependent branch. Kept the header parser and CLI. |

## New files

| Path under `Jetson/` | Purpose |
|---|---|
| `.gitignore` | Excludes credentials, local calibration, bytecode, and ONNX files staged in the demo model directory. |
| `demo/app.py` | FastAPI routes, WebSocket, rate cap and CLI. |
| `demo/config.py` | Settings, firmware configuration, model enumeration and persistent calibration. |
| `demo/session.py` | Atomic single-session ownership, page-close handling and login throttling. |
| `demo/runtime.py` | Device registration, independent camera and processing threads, write arbitration, parking and shutdown. |
| `demo/vision.py` | Camera adapter, frame types, projection and preview encoding. |
| `demo/tracking.py` | Fixed-camera calibration, target selection, pointing control and bounded history. |
| `demo/simulation.py` | Synthetic camera, ground-truth moving objects and I2C transport with injected faults. |
| `demo/static/index.html`, `demo/static/dashboard.css`, `demo/static/dashboard.js` | Login, responsive dashboard, fast sliders and interactive 3D canvas. |
| `demo/.env.example` | Local configuration template. |
| `demo/requirements.txt`, `demo/requirements-hardware.txt`, `demo/requirements-test.txt` | Runtime, hardware and test dependencies. |
| `demo/README.md`, `demo/REPORT.md` | Setup, tuning, extension example, change report and verification. |
| `demo/tests/test_app.py`, `demo/tests/test_i2c.py`, `demo/tests/test_tracking.py` | Simulated app, scheduler and spatial/trajectory tests. |

No files were deleted or renamed.

## Verified in simulation

- **32 automated tests passed** with `python -m unittest discover -s Jetson/demo/tests -v`. The suite covers simultaneous authentication, retained sessions and protected streams, replacing pending setpoints, validation failures, independent device probing and recovery, nonoverlapping I2C transfers, duplicate polling prevention, dummy-device registration and fairness, ambiguous writes, mode-switch races, both parking paths, trajectory validity, bounded history, calibration and JPEG overlays.
- **Chromium desktop and mobile walkthrough passed.** Verified password sign-in, local assets, setup, JPEG video, both sliders, automatic-mode lockout, the 3D graph's orbit, pan and zoom controls, no-ball parking, mobile width, logout, and graceful server shutdown.
- JavaScript syntax validation passed with `node --check Jetson/demo/static/dashboard.js`. A launch log confirmed the standalone Uvicorn command ran the simulated service without ZED, I2C hardware, or OpenCV. The stream's configured 20 FPS cap was checked by sending a preview request early and verifying that the server deferred it.

## Physical tests still required

The ZED 2i, Jetson and gimbal controllers were unavailable for this verification. Before enabling the live demonstration, confirm the firmware register numbers, verify the yaw sign on the bench, and test real transactions and timing on the selected Jetson adapter. Check the physical response near pitch endpoints and at the yaw wrap, zero parking during socket loss and no-ball conditions, and the behavior if the bus disconnects mid-move. Confirm native ONNX inference, person and ball detection, timestamp alignment, stable world pose, offline SDK resources, achievable Jetson FPS and acceptable end-to-end tracking latency.

## Changes to the original plan

The fixed camera uses a calibration relative to the stationary gimbal base. World-space trajectories use the ZED pose without gimbal compensation. The application assumes a common aiming pivot and uses the principal pitch solution in automatic mode. Motion controls use radians, fast absolute sliders and optional nudges. The register parser retains `frozendict`. Setup includes a local ONNX chooser and offers camera-free manual operation. Preview encoding uses Pillow, so OpenCV remains optional for the standalone Python viewers. Parking uses zero setpoints and does not rely on a firmware watchdog. Deployment keeps the supplied firmware protocol but requires the operator to supply register values or the firmware header.


## Calibration settings update

The dashboard header now includes **Settings**, which opens a dedicated camera-to-gimbal calibration dialog. Operators can save all six offsets before camera setup or during a session. The backend validates and persists the settings, invalidates pending movement using the previous calibration, and applies the new offsets to subsequent aiming commands. Saving retains the selected model and operating mode. Cancel leaves the saved calibration intact.

Modified files for this update are `demo/static/index.html`, `demo/static/dashboard.css`, `demo/static/dashboard.js`, `demo/app.py`, `demo/runtime.py`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. No files were added, deleted, or renamed.

Update verification passed all 17 automated tests, including live calibration saving, validation, save failure handling, and restoration after restart. A Chromium walkthrough verified the Settings dialog on desktop and mobile, saving before setup and during automatic mode, canceling edits, and retrieving saved offsets after a page reload. Physical hardware verification remains pending.


## LED controls update

Added a 0–20% percentage slider and one-action-per-click button to the hardware panel. Each has an independent Arm switch. LED controls remain available in automatic mode, and the backend accepts LED operations independently of the gimbal mode. Disarming cancels the corresponding controller's queued actions, and disconnect, logout, page closure, and shutdown request both controllers to turn off.

The new `I2C_Driver/I2C_Devices/LED_Controller_Driver.py` is a single in-memory stub driver for both controllers, as requested. Physical addresses and register encodings remain to be supplied when implementing the real LED transactions. The stub commands execute on the existing shared worker, which was used without changes.

Modified files for this update are `demo/runtime.py`, `demo/app.py`, `demo/static/index.html`, `demo/static/dashboard.css`, `demo/static/dashboard.js`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. One stub driver was added. No files were deleted or renamed.

Verification passed all 20 automated tests, including independent arming, server range validation, operation in automatic mode, percentage coalescing, cancellation on disarm, session cleanup, and failed action reporting without replay. A desktop and mobile Chromium walkthrough verified both switches, slider endpoints, one action per click, automatic mode availability, independent disarming, and reset on a new session. Physical LED operation remains unverified because the driver is a stub.


## Session lifetime update

Removed idle expiration, heartbeat-based expiration, the periodic expiry task, and the heartbeat setting. Sessions stay authenticated while the page is open, including background tabs and temporary socket interruptions. Transport loss still revokes hardware control, parks the gimbal, and disarms both LED stubs.

The page sends an authenticated close notification using a beacon and a WebSocket close reason. Closing or navigating away releases its session after a two-second grace period. A page refresh can reconnect during that period, and a delayed close notification from an earlier connection cannot close a replacement connection. Logout releases the session immediately. Browser crashes or closure while offline may prevent notification and leave a session reserved. Reopening the same browser to log out or restarting the demo releases that reservation.

Modified files are `demo/session.py`, `demo/app.py`, `demo/config.py`, `demo/runtime.py`, `demo/static/dashboard.js`, `demo/.env.example`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. No files were added, deleted, or renamed.

Automated verification passed all 22 tests, including a session surviving a simulated day without heartbeats, reconnection with the same cookie, close ownership checks, release after a page-close signal, and refresh protection against delayed close notifications. Physical hardware verification remains pending.

A Chromium walkthrough also passed with an idle background tab sending no traffic for 16 seconds, exceeding the previous default timeout. It verified that a socket interruption and page refresh retain the same authentication cookie, closing an occupied second tab preserves the active session, and closing the controlling page releases the session so another user can sign in.


## Live FPS display update

The live feed shows one **Capture / depth** FPS reading from the ZED SDK's `getCurrentFPS()` API, exposed in Python as `get_current_fps()`, and a separate browser **Web** FPS reading. The camera adapter enables the existing ZED handler's SDK sampling and forwards the reported value. Capture and depth share this common reading. Zero is preserved, and invalid or stale SDK samples show a dash. The browser FPS uses a bounded two-second sample window of decoded preview frames scheduled for display.

Testing mode supplies its synthetic camera cadence through the same camera FPS field. The SDK-specific test uses a mocked SDK to verify the actual `ZedHandler.grab()` call path and direct propagation through the camera adapter. This verifies SDK method usage independently of physical hardware.

Modified files for this correction are `software_predictor/ZedHandler.py`, `demo/vision.py`, `demo/simulation.py`, `demo/runtime.py`, `demo/static/index.html`, `demo/static/dashboard.js`, `demo/tests/test_tracking.py`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. No files were added, deleted, or renamed.

All 24 automated tests passed. Regression checks cover SDK FPS sampling, exact value propagation, zero and invalid samples, reset on camera stop, and the existing application behavior. Physical Jetson and ZED verification remains pending.

The desktop and mobile Chromium walkthrough passed for the shared camera/depth readout, independent browser FPS, stalled preview display, stale telemetry, and recovery. The camera value in this walkthrough came from the synthetic camera.


## I2C failure grace and stable controls update

Added `DEMO_I2C_FAILURE_GRACE_S`, measured in seconds and defaulting to 2.0. Each initialized gimbal controller is marked offline immediately when a transaction fails. The first failure starts a deadline, subsequent failures preserve that deadline, and any successful transaction to the same controller clears it. Controller status and measured-angle freshness are independent of manual control availability. Both the backend acceptance and dispatch checks use the grace period. A failed pitch transaction does not disable yaw.

The application observes all axis transactions through the existing worker, covering ready reads, current-angle reads, target readback, and target writes. New absolute targets can be sent during the grace period, including while a previous write is uncertain. A successful new absolute write establishes the confirmed target. Directional nudges use the latest confirmed target when measured feedback is stale, and automatic control continues to require fresh feedback. An initial valid measurement is still required before manual movement becomes available.

Moved bus warnings, axis errors, LED errors, and hardware-command rejections into a fixed-height, scrollable Hardware status area below all hardware controls. Hardware command failures use this area instead of the page-level banner. Reserved status text space and single-line controller badges prevent control positions from changing as communication status changes.

Modified files are `demo/config.py`, `demo/.env.example`, `demo/runtime.py`, `demo/static/index.html`, `demo/static/dashboard.css`, `demo/static/dashboard.js`, `demo/tests/test_i2c.py`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. No files were added, deleted, or renamed.

All 29 automated tests passed, including grace expiry, successful-transaction reset, independent device status, environment parsing, initial connection failures, delayed manual lockout, recovery, and existing regressions. A Chromium walkthrough verified live slider dragging during injected failures, disabling after the configured deadline, recovery, an unaffected second axis, and stable control positions through long errors and status changes on desktop and mobile. Physical hardware verification remains pending.


## Gimbal origin and labelled hardware points update

The 3D display now uses the calibrated gimbal base as its origin. Camera and Gimbal (origin) markers are labelled directly in the graph and have distinct colors and marker styles. The camera point uses the saved positional offsets. Labels are separated when the markers coincide at zero offsets, and graph rotation uses the gimbal as its pivot.

The telemetry presentation converts ball histories, people, live trajectories, and saved trajectories from their stored gravity-aligned world coordinates into the gimbal frame. This reuses the existing camera-to-gimbal calibration, applies the inverse camera world pose, and creates a transformed display copy. Calibration changes update that copy on the next telemetry request. Hardware markers are supplied even before a world pose is available.

Modified files are `demo/tracking.py`, `demo/runtime.py`, `demo/static/index.html`, `demo/static/dashboard.css`, `demo/static/dashboard.js`, `demo/tests/test_tracking.py`, `demo/tests/test_app.py`, `demo/README.md`, and `demo/REPORT.md`. No files were added, deleted, or renamed.

All 32 automated tests passed, including nonidentity pose and calibration transforms for every displayed geometry type, preservation of source world data, hardware markers before world pose, and calibration updates through the authenticated API. Chromium checks passed on desktop and mobile for both labels, coincident markers, rotation about the gimbal origin, pan and reset, live calibration updates, and trajectory display. Physical verification of calibration on the Jetson remains pending.
## CP2112 transmitter recovery

Added a 10-second bus-wide failure timer configured by `DEMO_I2C_TRANSMITTER_TIMEOUT`.
Successful I2C transactions clear the timer. A sustained failure triggers the
CP2112 HID reset report from the shared worker, which then reopens the adapter
after re-enumeration.

Added `I2C_Driver/cp2112.py` for Linux adapter discovery and the HID reset report.
Updated `I2C_Driver/I2C_Handler.py` for timing and transport recovery,
`demo/config.py` and `demo/runtime.py` to load and apply the setting,
`demo/.env.example` and `demo/README.md` to document it, and
`demo/tests/test_i2c.py` for recovery and bus-renumbering coverage. No files were
deleted or renamed.

All 34 automated tests passed. Tests use fake transports, a temporary sysfs
layout, and a mocked HID ioctl. USB reset and re-enumeration on the Jetson still
need physical verification.

## LED connection status and failure grace

The dashboard shows one connection indicator for the LED device at `0x62`.
Both arm switches, the percentage slider, and Activate follow the existing
`DEMO_I2C_FAILURE_GRACE_S` setting. A valid transaction on that device clears
the failure window. The worker checks the window again before sending queued
commands and can still attempt to disarm on disconnect.

Modified `I2C_Driver/I2C_Devices/LED_Controller_Driver.py` to centralize the
availability decision in `demo/runtime.py`, which tracks transfer health and
publishes connection state. Updated `demo/static/index.html` and
`demo/static/dashboard.js` for the indicator and control gating,
`demo/tests/test_app.py` for the grace-period regression, and this report and
`demo/README.md` to document the behavior. No files were added or removed.

All 35 automated tests passed. A Chromium check used the simulated dashboard
and injected presentation states to verify the labels, enable/disable behavior,
and stable slider position. Physical Jetson testing remains pending.

