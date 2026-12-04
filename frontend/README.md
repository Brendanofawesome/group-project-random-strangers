# Launcher dashboard

Run `python frontend/webpage.py` from the project root in the existing Jetson environment, then open `http://localhost:5001`. The server requires the project's camera, TensorRT, CUDA, and I2C dependencies.

## Frontend structure

- `templates/dashboard.html`: page layout and assets.
- `templates/components/`: sidebar, summary metrics, camera, controls, telemetry, and activity panels.
- `static/css/dashboard.css`: dashboard styling and responsive layouts.
- `static/js/dashboard.js`: status polling, camera state, point selection, fullscreen, reset feedback, and session activity.

The frontend uses local assets and browser APIs, with no JavaScript build step or CDN dependencies. Camera point selection supports both clicking and arrow keys followed by Enter. It sends the displayed image dimensions to the existing `/manual_click` endpoint.

Status polling pauses when the tab is hidden and retries when the service is unavailable. Camera and service connectivity are displayed separately. Telemetry shows the latest values reported by `/status`; that endpoint does not provide capture timestamps. Reset uses the existing `/reset` endpoint to clear the launch latch, and does not clear tracking history.
