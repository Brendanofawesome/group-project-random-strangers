"""Launch with python -m Jetson.demo.app [--testing]."""
from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager, suppress
import json
import logging
from pathlib import Path
from secrets import token_urlsafe
from time import monotonic

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
import uvicorn

from .config import DEMO_DIR, Settings
from .runtime import Demo
from .session import COOKIE, Sessions

STATIC = DEMO_DIR / "static"
PAGE_CLOSE_GRACE_S = 2.0


def create_app(settings: Settings) -> FastAPI:
    demo = Demo(settings)
    sessions = Sessions(settings.password)
    secure = bool(settings.public_origin and settings.public_origin.startswith("https://"))

    closing_pages: dict[str, asyncio.Task] = {}

    def page_closed(token: str | None, owner: str) -> None:
        if owner in closing_pages or not sessions.begin_page_close(token, owner):
            return
        demo.set_connected(False)

        async def release_closed_page() -> None:
            try:
                # Refreshing the page can attach a new owner during this grace period.
                await asyncio.sleep(PAGE_CLOSE_GRACE_S)
                sessions.finish_page_close(token, owner)
            finally:
                closing_pages.pop(owner, None)

        closing_pages[owner] = asyncio.create_task(release_closed_page())

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        demo.start()
        try:
            yield
        finally:
            pending = list(closing_pages.values())
            for task in pending:
                task.cancel()
            await asyncio.gather(*pending, return_exceptions=True)
            await asyncio.to_thread(demo.close)

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
    app.state.demo = demo
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    def same_origin(conn: Request | WebSocket) -> bool:
        host = conn.headers.get("host")
        scheme = {"ws": "http", "wss": "https"}.get(conn.url.scheme, conn.url.scheme)
        expected = settings.public_origin or f"{scheme}://{host}"
        return bool(host) and conn.headers.get("origin") == expected

    @app.middleware("http")
    async def response_headers(request: Request, call_next):
        response = await call_next(request)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; img-src 'self' blob:; object-src 'none'; base-uri 'none'; frame-ancestors 'none'"
        )
        return response

    @app.get("/")
    async def index():
        return FileResponse(STATIC / "index.html")

    @app.get("/api/session")
    async def session(request: Request):
        return JSONResponse({"authenticated": True}) if sessions.owns(request.cookies.get(COOKIE)) else JSONResponse(
            {"authenticated": False}, status_code=401)

    @app.post("/api/login")
    async def login(request: Request):
        if not same_origin(request):
            return JSONResponse({"message": "Request origin rejected"}, status_code=403)
        body = bytearray()
        async for chunk in request.stream():
            body.extend(chunk)
            if len(body) > 4096:
                return JSONResponse({"message": "Login request too large"}, status_code=413)
        try:
            payload = json.loads(body)
            password = payload["password"]
            if not isinstance(password, str):
                raise ValueError
            password.encode("utf-8")
        except (KeyError, ValueError, TypeError):
            return JSONResponse({"message": "Enter your password"}, status_code=400)
        result, token = sessions.login(password, request.client.host if request.client else "")
        statuses = {"occupied": (409, "The demo is currently occupied"),
                    "limited": (429, "Too many attempts. Try again shortly."),
                    "denied": (401, "Incorrect password")}
        if result in statuses:
            status, message = statuses[result]
            return JSONResponse({"message": message}, status_code=status)
        response = JSONResponse({"authenticated": True})
        response.set_cookie(COOKIE, token, httponly=True, secure=secure, samesite="strict")
        return response

    @app.post("/api/logout")
    async def logout(request: Request):
        if not same_origin(request):
            return JSONResponse({"message": "Request origin rejected"}, status_code=403)
        released = sessions.release(request.cookies.get(COOKIE))
        if released:
            demo.set_connected(False)
        response = JSONResponse({"authenticated": False}, status_code=200 if released else 401)
        response.delete_cookie(COOKIE, secure=secure, httponly=True, samesite="strict")
        return response

    @app.websocket("/live")
    async def live(socket: WebSocket):
        token = socket.cookies.get(COOKIE)
        if not same_origin(socket) or not sessions.owns(token):
            await socket.close(code=1008)
            return
        owner = token_urlsafe(24)
        if not sessions.attach(token, owner):
            await socket.accept()
            await socket.send_json({"type": "occupied", "message": "The dashboard is already open in another tab."})
            await socket.close(code=1008)
            return
        demo.set_connected(True)
        try:
            await socket.accept()
            await socket.send_json({"type": "setup", "connection_id": owner, **demo.setup_info()})
            next_preview = 0.0
            sent = -1
            while sessions.owns(token, owner):
                data = await socket.receive_text()
                if not sessions.owns(token, owner):
                    break
                kind = None
                try:
                    message = json.loads(data)
                    if not isinstance(message, dict):
                        raise ValueError("Expected an action object")
                    kind = message.get("type")
                    if kind == "preview":
                        now = monotonic()
                        if now < next_preview:
                            await socket.send_json({"type": "pacing", "wait_ms": int((next_preview - now) * 1000) + 1})
                            continue
                        next_preview = now + 1 / settings.display_fps
                        status, image = demo.preview()
                        sequence = status["image_sequence"]
                        needs_image = image is not None and sequence != sent
                        await asyncio.wait_for(socket.send_json({
                            "type": "preview", **status, "jpeg": needs_image, "has_image": image is not None,
                        }), timeout=2)
                        if needs_image and sessions.owns(token, owner):
                            await asyncio.wait_for(socket.send_bytes(image), timeout=2)
                            sent = sequence
                        continue
                    if kind == "configure":
                        demo.configure(message.get("model"), message["calibration"])
                    elif kind == "calibration":
                        offsets = demo.update_calibration(message["calibration"])
                        await socket.send_json({"type": "ack", "action": kind, "calibration": offsets})
                        continue
                    elif kind == "mode":
                        demo.change_mode(message["mode"])
                    elif kind == "target":
                        demo.manual(message["axis"], angle=message["angle"])
                    elif kind == "nudge":
                        demo.manual(message["axis"], step=message["step"])
                    elif kind == "led":
                        demo.control_led(message["controller"], message["operation"], message.get("value"))
                    elif kind == "simulate" and settings.testing:
                        demo.faults.set_fault(message["fault"])
                    else:
                        raise ValueError("Unknown action")
                    if kind != "target" or message.get("ack"):
                        await socket.send_json({"type": "ack", "action": kind})
                except asyncio.TimeoutError:
                    raise
                except (ValueError, KeyError, TypeError, OSError, RuntimeError, OverflowError) as error:
                    await socket.send_json({"type": "error", "action": kind, "message": str(error)})
        except WebSocketDisconnect as error:
            if error.reason == "page closed" and error.code in (1000, 1001):
                page_closed(token, owner)
        except asyncio.TimeoutError:
            pass
        finally:
            if sessions.detach(token, owner):
                demo.set_connected(False)
            with suppress(RuntimeError, WebSocketDisconnect):
                await socket.close()

    @app.post("/api/page-close")
    async def close_page(request: Request):
        if not same_origin(request):
            return JSONResponse({"message": "Request origin rejected"}, status_code=403)
        token = request.cookies.get(COOKIE)
        if not sessions.owns(token):
            return JSONResponse({"authenticated": False}, status_code=401)
        body = bytearray()
        async for chunk in request.stream():
            body.extend(chunk)
            if len(body) > 256:
                return JSONResponse({"message": "Close request too large"}, status_code=413)
        try:
            owner = json.loads(body)["connection_id"]
            if not isinstance(owner, str):
                raise ValueError
        except (ValueError, KeyError, TypeError):
            return JSONResponse({"message": "Invalid page-close request"}, status_code=400)
        page_closed(token, owner)
        return JSONResponse({"received": True})

    return app


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the Jetson ball tracking dashboard")
    parser.add_argument("--testing", action="store_true", help="Use simulated camera and controllers")
    parser.add_argument("--env-file", type=Path, default=DEMO_DIR / ".env")
    parser.add_argument("--host", help="Override the configured listener address")
    parser.add_argument("--port", type=int, help="Override the configured listener port")
    options = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s %(message)s")
    try:
        settings = Settings.load(options.testing, options.env_file)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    uvicorn.run(create_app(settings), host=options.host or settings.bind, port=options.port or settings.port,
                workers=1, proxy_headers=False, ws_max_size=16_384, ws_max_queue=4, timeout_graceful_shutdown=3)


if __name__ == "__main__":
    main()
