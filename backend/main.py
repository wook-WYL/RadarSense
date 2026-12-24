import asyncio
import fcntl
import json
import os
import time
from contextlib import asynccontextmanager
from itertools import islice
from pathlib import Path
from typing import Annotated

import uvicorn
import yaml
from fastapi import Body, FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from .auth import configured_token, token_authorized
from . import calibration as calibration_api
from .camera import Camera
from .geometry import geometry
from .gimbal import GimbalError
from .gimbal_follow import GimbalFollowBridge, GimbalFollowError
from .gimbal_service import GimbalService
from .radar import Radar
from .storage import Store, rows, export
from .tracking import TrackingService, TrackerAlgorithmError

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = Path(os.getenv("RADARSENSE_CONFIG", ROOT/"config.yaml"))
CONFIG = yaml.safe_load(CONFIG_PATH.read_text())
Page = Annotated[int, Query(ge=1)]
Size = Annotated[int, Query(ge=1, le=1000)]


def create_app(cfg):
    model = geometry(cfg)

    @asynccontextmanager
    async def lifespan(app):
        nonlocal store, camera, radars, gimbal, tracking, gimbal_follow
        fd = os.open(ROOT, os.O_RDONLY)
        started = []
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            store = Store(ROOT/cfg["storage"]["directory"], model)
            camera = Camera(cfg["camera"])
            radars = {}
            paths = set()
            for c in cfg["radars"]:
                if c["id"] in radars:
                    raise ValueError("duplicate radar id")
                worker = Radar(c, store)
                radars[c["id"]] = worker
                if c["enabled"]:
                    port = Path(c["port"]).resolve()
                    if port in paths:
                        worker.info.update(state="error", error="duplicate port")
                        continue
                    paths.add(port)
                    started.append(worker)
            if camera.cfg["enabled"]:
                started.append(camera)
            gimbal = GimbalService(cfg.get("gimbal"), [c["port"] for c in cfg["radars"]])
            if gimbal.cfg.enabled:
                started.append(gimbal)
            tracking = TrackingService(cfg.get("tracking"), model, radars, gimbal=gimbal)
            if tracking.runnable:
                started.append(tracking)
            gimbal_follow = GimbalFollowBridge((cfg.get("tracking") or {}).get("gimbal_follow"), tracking, gimbal)
            if gimbal_follow.runnable:
                started.append(gimbal_follow)
            for w in started:
                w.start()
            app.state.workers = started
            yield
        finally:
            for w in started:
                w.stop_event.set()
            for w in started:
                if w.ident:
                    await asyncio.to_thread(w.join, 12)
            if store and store.current:
                await asyncio.to_thread(store.stop)
            os.close(fd)

    store = camera = radars = gimbal = tracking = gimbal_follow = None
    app = FastAPI(title="RadarSense", lifespan=lifespan)
    api_token = configured_token()

    @app.middleware("http")
    async def require_token(request: Request, call_next):
        # Optional shared-token auth (RADARSENSE_TOKEN).  Unset = legacy
        # trusted-LAN behaviour.  /api/health stays open for liveness checks.
        if api_token and request.url.path.startswith("/api/") \
                and request.url.path != "/api/health":
            if not token_authorized(api_token,
                                    request.headers.get("authorization"),
                                    request.query_params.get("token")):
                return JSONResponse({"detail": "unauthorized"}, status_code=401)
        return await call_next(request)

    def ws_authorized(ws):
        return token_authorized(api_token, ws.headers.get("authorization"),
                                ws.query_params.get("token"))
    origins = cfg["server"].get("origins", [])
    if origins:
        if "*" in origins:
            raise ValueError("explicit origins required")
        app.add_middleware(CORSMiddleware, allow_origins=origins, allow_methods=["GET","POST"])

    @app.exception_handler(OSError)
    async def io_error(request, exc):
        return JSONResponse({"detail": str(exc)}, status_code=507 if exc.errno == 28 else 500)

    @app.get("/api/geometry")
    def installation():
        return model

    @app.get("/api/health")
    def health():
        return {"ok": True, "pid": os.getpid()}

    @app.get("/api/radar/status")
    def radar_status():
        return {k: r.status() for k, r in radars.items()}

    @app.get("/api/camera/status")
    def camera_status():
        return camera.status()

    @app.get("/api/devices")
    def devices():
        return dict(radars=radar_status(), camera=camera_status(),
                    gimbal=gimbal.status() if gimbal is not None else {"state": "disabled"},
                    alarm={"state":"disabled"})

    def require_gimbal():
        if gimbal is None or not gimbal.cfg.enabled:
            raise HTTPException(409, "gimbal disabled")
        return gimbal

    @app.get("/api/gimbal/status")
    def gimbal_status():
        return gimbal.status() if gimbal is not None else {"state": "disabled"}

    @app.get("/api/gimbal/ports")
    def gimbal_ports():
        if gimbal is None:
            raise HTTPException(503, "gimbal service unavailable")
        return gimbal.detect_ports()

    @app.post("/api/gimbal/aim")
    def gimbal_aim(payload: dict = Body(...)):
        service = require_gimbal()
        if "bearing_deg" not in payload:
            raise HTTPException(422, "bearing_deg required")
        was_following = bool(gimbal_follow is not None and gimbal_follow.status().get("enabled"))
        if gimbal_follow is not None:
            gimbal_follow.pause("manual aim")
        try:
            result = service.set_target_bearing(payload["bearing_deg"], payload.get("hold_ms"))
        except GimbalError as exc:
            if was_following:
                gimbal_follow.set_enabled(True)
            raise HTTPException(422, str(exc))
        if result.get("port") is None:
            service.clear_target()
            raise HTTPException(503, result.get("error") or "gimbal unavailable")
        return result

    @app.post("/api/gimbal/stop")
    def gimbal_stop():
        service = require_gimbal()
        if gimbal_follow is not None:
            gimbal_follow.pause("manual stop")
        service.request_stop()
        service.wait_stop(2.0)
        return service.status()

    @app.get("/api/gimbal/follow")
    def gimbal_follow_status():
        if gimbal_follow is None:
            raise HTTPException(503, "gimbal follow bridge unavailable")
        return gimbal_follow.status()

    @app.post("/api/gimbal/follow")
    def gimbal_follow_set(payload: dict = Body(...)):
        if gimbal_follow is None:
            raise HTTPException(503, "gimbal follow bridge unavailable")
        if "enabled" not in payload:
            raise HTTPException(422, "enabled required")
        try:
            return gimbal_follow.set_enabled(payload["enabled"])
        except GimbalFollowError as exc:
            raise HTTPException(422, str(exc))

    @app.get("/api/tracking/status")
    def tracking_status():
        return tracking.status() if tracking is not None else {"state": "disabled"}

    @app.post("/api/tracking/algorithm")
    def tracking_algorithm(payload: dict = Body(...)):
        if tracking is None:
            raise HTTPException(503, "tracking service unavailable")
        if "algorithm" not in payload:
            raise HTTPException(422, "algorithm required")
        try:
            return tracking.set_algorithm(payload["algorithm"])
        except TrackerAlgorithmError as exc:
            raise HTTPException(422, str(exc))

    @app.post("/api/tracking/mode")
    def tracking_mode(payload: dict = Body(...)):
        if tracking is None:
            raise HTTPException(503, "tracking service unavailable")
        if "mode" not in payload:
            raise HTTPException(422, "mode required")
        try:
            return tracking.set_target_mode(payload["mode"])
        except TrackerAlgorithmError as exc:
            raise HTTPException(422, str(exc))

    @app.post("/api/tracking/select")
    def tracking_select(payload: dict = Body(...)):
        if tracking is None:
            raise HTTPException(503, "tracking service unavailable")
        if "x_m" not in payload or "y_m" not in payload:
            raise HTTPException(422, "x_m and y_m (global metres) required")
        try:
            return tracking.select_target(payload["x_m"], payload["y_m"],
                                          payload.get("radar_id"), payload.get("slot"))
        except TrackerAlgorithmError as exc:
            raise HTTPException(422, str(exc))

    @app.post("/api/tracking/clear_selection")
    def tracking_clear_selection():
        if tracking is None:
            raise HTTPException(503, "tracking service unavailable")
        try:
            return tracking.clear_target_selection()
        except TrackerAlgorithmError as exc:
            raise HTTPException(422, str(exc))

    @app.post("/api/tracking/reset")
    def tracking_reset():
        if tracking is None:
            raise HTTPException(503, "tracking service unavailable")
        try:
            return tracking.reset()
        except TrackerAlgorithmError as exc:
            raise HTTPException(409, str(exc))

    @app.get("/api/status")
    def status():
        return dict(**devices(), recording=store.status(), geometry=model,
                    tracking=tracking.status() if tracking is not None else {"state": "disabled"},
                    gimbal_follow=gimbal_follow.status() if gimbal_follow is not None else {"state": "unavailable"})

    @app.get("/api/radar/latest")
    def latest():
        return {k:r.latest for k,r in radars.items()}

    @app.get("/api/radar/{radar_id}/latest")
    def single(radar_id: str):
        if radar_id not in radars:
            raise HTTPException(404, "unknown radar")
        return radars[radar_id].latest

    @app.websocket("/ws/radar")
    async def websocket(ws: WebSocket):
        if not ws_authorized(ws):
            await ws.close(code=1008)
            return
        origin = ws.headers.get("origin")
        if origin and origin not in origins and origin != "http://"+ws.headers.get("host",""):
            await ws.close(code=1008)
            return
        await ws.accept()
        seen = {}
        try:
            while True:
                for k, r in radars.items():
                    frame = r.latest
                    if frame and frame["frame_id"] != seen.get(k) and r.status()["state"]=="connected":
                        await asyncio.wait_for(ws.send_json(frame), 2)
                        seen[k] = frame["frame_id"]
                try:
                    if (await asyncio.wait_for(ws.receive(), .015))["type"]=="websocket.disconnect":
                        break
                except TimeoutError:
                    pass
        except (WebSocketDisconnect, OSError, TimeoutError):
            return

    @app.websocket("/ws/tracking")
    async def websocket_tracking(ws: WebSocket):
        if not ws_authorized(ws):
            await ws.close(code=1008)
            return
        origin = ws.headers.get("origin")
        if origin and origin not in origins and origin != "http://"+ws.headers.get("host",""):
            await ws.close(code=1008)
            return
        await ws.accept()
        seen = None
        try:
            while True:
                snapshot = (tracking.live_snapshot() if tracking is not None
                            else {"type": "tracking", "revision": 0, "state": "disabled", "latest": None})
                revision = snapshot.get("revision")
                if revision != seen:
                    await asyncio.wait_for(ws.send_json(snapshot), 2)
                    seen = revision
                try:
                    if (await asyncio.wait_for(ws.receive(), .05))["type"]=="websocket.disconnect":
                        break
                except TimeoutError:
                    pass
        except (WebSocketDisconnect, OSError, TimeoutError):
            return

    @app.get("/api/camera/stream")
    def stream():
        if camera.status()["state"] != "connected":
            raise HTTPException(503, "camera unavailable")

        async def images():
            prev = None
            while not camera.stop_event.is_set():
                image = await asyncio.to_thread(camera.jpeg, prev)
                if image:
                    prev, data, _ = image
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"+data+b"\r\n"
                else:
                    await asyncio.sleep(.015)
        return StreamingResponse(images(), media_type="multipart/x-mixed-replace; boundary=frame")

    @app.post("/api/camera/capture")
    def capture():
        image = camera.jpeg()
        if not image:
            raise HTTPException(503, "camera unavailable or stale")
        return store.capture(image)

    def existing(folder, key, suffix):
        if len(key)!=32 or not key.isalnum():
            raise HTTPException(404)
        path = folder/(key+suffix)
        if not path.is_file():
            raise HTTPException(404)
        return path

    @app.get("/api/captures")
    def captures():
        return sorted((json.loads(p.read_text()) for p in store.captures.glob("*.json")),
                      key=lambda x:x["timestamp"], reverse=True)

    @app.get("/api/captures/{id}")
    def photo(id: str):
        return FileResponse(existing(store.captures,id,".jpg"),media_type="image/jpeg")

    @app.get("/api/recording/status")
    def recording():
        return store.status()

    def change(action):
        try:
            return action()
        except ValueError as exc:
            raise HTTPException(409, str(exc))

    @app.post("/api/recording/start")
    def start():
        return change(store.start)

    @app.post("/api/recording/stop")
    def stop():
        return change(store.stop)

    @app.get("/api/sessions/{id}")
    def session(id: str):
        with store.lock:
            if id == store.current:
                return store.meta.copy()
        return json.loads(existing(store.sessions,id,"/metadata.json").read_text())

    @app.get("/api/sessions")
    def sessions():
        return sorted((session(p.parent.name) for p in store.sessions.glob("*/metadata.json")),
                      key=lambda x:x["start_ns"], reverse=True)

    @app.get("/api/sessions/{id}/frames")
    def history(id: str, page: Page=1, page_size: Size=100):
        path = existing(store.sessions,id,"/frames.jsonl")
        offset = (page-1)*page_size
        items = list(islice(rows(path),offset,offset+page_size+1))
        return dict(page=page,page_size=page_size,items=items[:page_size],has_more=len(items)>page_size)

    @app.get("/api/sessions/{id}/export")
    def download(id: str):
        path = existing(store.sessions,id,"/frames.jsonl")
        return StreamingResponse(export(path),media_type="text/csv",
                                 headers={"Content-Disposition":f"attachment; filename={id}.csv"})
    # ---- Guided calibration wizard (see backend/calibration.py) ----
    # All under /api/, so the optional RADARSENSE_TOKEN middleware applies.
    @app.get("/api/calibration/now")
    def calibration_now():
        # Server wall-clock ns, same clock as frames.jsonl timestamp_ns.
        return {"timestamp_ns": time.time_ns()}

    @app.post("/api/calibration/points")
    def calibration_save_points(payload: dict = Body(...)):
        try:
            return calibration_api.save_points(
                store.sessions, payload.get("session_id"), payload.get("points"))
        except ValueError as exc:
            raise HTTPException(422, str(exc))

    @app.get("/api/calibration/points/{session_id}")
    def calibration_load_points(session_id: str):
        try:
            return calibration_api.load_points(store.sessions, session_id)
        except ValueError as exc:
            raise HTTPException(404, str(exc))

    @app.post("/api/calibration/run")
    async def calibration_run(payload: dict = Body(...)):
        try:
            return await asyncio.wait_for(asyncio.to_thread(
                calibration_api.run_calibration, store.sessions,
                payload.get("session_id"), payload.get("points"),
                payload.get("min_samples", 20)), timeout=120)
        except TimeoutError:
            raise HTTPException(504, "标定计算超时（120 秒）")
        except ValueError as exc:
            raise HTTPException(422, str(exc))

    @app.post("/api/calibration/apply")
    def calibration_apply(payload: dict = Body(...)):
        report = payload.get("report") or {}
        acceptance = report.get("acceptance") or {}
        if not acceptance.get("accepted") and payload.get("force") is not True:
            raise HTTPException(
                409, "标定未达验收线，确认风险后以 force=true 再次提交")
        try:
            return calibration_api.apply_calibration(
                CONFIG_PATH, report, payload.get("version"))
        except ValueError as exc:
            raise HTTPException(422, str(exc))

    dist = ROOT/"frontend"/"dist"
    if (dist/"index.html").is_file():
        app.mount("/assets", StaticFiles(directory=dist/"assets"), name="assets")

        @app.get("/", include_in_schema=False)
        @app.get("/analytics", include_in_schema=False)
        @app.get("/calibration", include_in_schema=False)
        def frontend():
            return FileResponse(dist/"index.html", headers={"Cache-Control": "no-cache"})

    return app


app = create_app(CONFIG)
if __name__ == "__main__":
    server = CONFIG["server"]
    uvicorn.run(app, host=server["host"], port=server["port"], workers=1,
                timeout_graceful_shutdown=3)
