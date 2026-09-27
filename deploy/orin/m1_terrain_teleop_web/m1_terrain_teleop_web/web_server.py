"""Status server with guarded autonomy control and one-way estop."""

import asyncio
from contextlib import suppress
import json
import uuid

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response


def create_app(bridge, static):
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware('http')
    async def http_boundary(request, call_next):
        if request.method != 'GET':
            return JSONResponse({'detail': 'READ_ONLY_HTTP'}, status_code=405)
        response = await call_next(request)
        response.headers['Cache-Control'] = 'no-store'
        response.headers['X-Content-Type-Options'] = 'nosniff'
        response.headers['Content-Security-Policy'] = (
            "default-src 'self'; script-src 'self'; style-src 'self'; "
            "connect-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        return response

    @app.get('/')
    def dashboard():
        return FileResponse(static / 'index.html')

    @app.get('/app.js')
    def javascript():
        return FileResponse(static / 'app.js', media_type='application/javascript')

    @app.get('/style.css')
    def styles():
        return FileResponse(static / 'style.css', media_type='text/css')

    @app.get('/pointcloud_viewer.js')
    def pointcloud_viewer():
        return FileResponse(
            static / 'pointcloud_viewer.js', media_type='application/javascript')

    @app.get('/terrain_viewer.js')
    def terrain_viewer():
        return FileResponse(
            static / 'terrain_viewer.js', media_type='application/javascript')

    @app.get('/vendor/{filename}')
    def vendor(filename: str):
        if filename not in ('three.module.min.js', 'three.core.min.js'):
            return JSONResponse({'detail': 'NOT_FOUND'}, status_code=404)
        return FileResponse(
            static / filename, media_type='application/javascript')

    @app.get('/api/status')
    def status():
        return bridge.snapshot('http_client')

    @app.get('/api/pointcloud')
    def pointcloud(source: str = 'downsampled'):
        try:
            cloud = bridge.pointcloud_snapshot(source)
        except ValueError:
            return JSONResponse({'detail': 'INVALID_SOURCE'}, status_code=400)
        if cloud is None:
            return JSONResponse({'detail': 'POINTCLOUD_UNAVAILABLE'},
                                status_code=503)
        return cloud

    @app.get('/api/elevation-map')
    def elevation_map():
        terrain = bridge.elevation_map_snapshot()
        if terrain is None:
            return JSONResponse({'detail': 'ELEVATION_MAP_UNAVAILABLE'},
                                status_code=503)
        return terrain

    @app.get('/api/camera-frame')
    def camera_frame():
        frame = bridge.camera_snapshot()
        if frame is None:
            return JSONResponse({'detail': 'CAMERA_FRAME_UNAVAILABLE'},
                                status_code=503)
        return Response(
            content=frame['jpeg'],
            media_type='image/jpeg',
            headers={
                'X-Camera-Frame': frame['frame_id'],
                'X-Camera-Age': str(frame['age_s']),
                'X-Camera-Size': '%dx%d' % (
                    frame['width'], frame['height']),
            },
        )

    @app.get('/api/health')
    def health():
        return {
            'monitor_alive': True,
            'mode': 'DISPLAY_NAVIGATION_ESTOP',
            'motion_control_available': False,
            'autonomous_navigation_control_available': True,
            'target': bridge.target,
        }

    @app.websocket('/ws/status')
    async def status_socket(ws: WebSocket):
        origin = ws.headers.get('origin')
        if origin and origin not in (
                'http://' + ws.headers.get('host', ''),
                'https://' + ws.headers.get('host', '')):
            await ws.close(code=1008)
            return
        await ws.accept()
        client_id = str(uuid.uuid4())
        bridge.client_connected(client_id)

        async def push():
            while True:
                await asyncio.wait_for(
                    ws.send_json(bridge.snapshot(client_id)), timeout=2.0)
                await asyncio.sleep(0.2)

        push_task = asyncio.get_event_loop().create_task(push())
        try:
            while True:
                raw = await ws.receive_text()
                try:
                    message = json.loads(raw)
                except ValueError:
                    await ws.send_json({
                        'type': 'error', 'error': 'malformed_json'})
                    continue
                accepted, error = bridge.handle_message(client_id, message)
                if not accepted:
                    await ws.send_json({'type': 'error', 'error': error})
                elif message.get('type') == 'emergency_stop':
                    await ws.send_json({
                        'type': 'emergency_stop_ack', 'accepted': True})
                elif message.get('type') == 'set_navigation':
                    await ws.send_json({
                        'type': 'navigation_ack',
                        'accepted': True,
                        'enabled': message.get('enabled'),
                        'mode': message.get('mode'),
                    })
        except WebSocketDisconnect:
            pass
        finally:
            push_task.cancel()
            with suppress(
                    asyncio.CancelledError, asyncio.TimeoutError,
                    WebSocketDisconnect):
                await push_task
            bridge.client_disconnected(client_id)

    return app
