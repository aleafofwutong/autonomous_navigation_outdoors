#!/usr/bin/env python3
"""Open an interactive local Three.js viewer for an M1 lidar snapshot."""

import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import threading
import webbrowser

import numpy as np


REPO_DIR = Path(__file__).resolve().parents[1]
THREE_JS = (
    REPO_DIR / 'deploy' / 'orin' / 'm1_terrain_teleop_web'
    / 'static' / 'three.module.min.js'
)
THREE_CORE_JS = THREE_JS.with_name('three.core.min.js')


HTML = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>M1 雷达点云查看器</title>
<style>
  * { box-sizing: border-box; }
  html, body { width: 100%; height: 100%; margin: 0; overflow: hidden; }
  body { font: 14px/1.4 system-ui, sans-serif; color: #e8edf1; background: #0e1419; }
  header { height: 54px; display: flex; align-items: center; gap: 18px;
    padding: 0 16px; border-bottom: 1px solid #2b3942; background: #151e24; }
  h1 { margin: 0; font-size: 17px; font-weight: 650; white-space: nowrap; }
  #meta { color: #a8b6bf; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  #viewer { position: absolute; inset: 54px 0 0; }
  .toolbar { position: absolute; left: 14px; top: 68px; z-index: 2;
    display: flex; flex-wrap: wrap; align-items: center; gap: 8px; max-width: calc(100% - 28px);
    padding: 8px; border: 1px solid #34454f; background: rgba(20,29,35,.94); }
  button, select, input { font: inherit; }
  button, select { height: 32px; border: 1px solid #465b66; color: #e8edf1;
    background: #22313a; padding: 0 10px; cursor: pointer; }
  button:hover, select:hover { background: #2c414c; }
  label { display: flex; align-items: center; gap: 7px; color: #bac6cc; }
  input[type=range] { width: 110px; accent-color: #39b7c9; }
  .help { position: absolute; right: 14px; bottom: 12px; z-index: 2;
    padding: 7px 10px; color: #aebbc2; border: 1px solid #30414a;
    background: rgba(16,23,28,.86); }
  canvas { display: block; }
</style>
</head>
<body>
<header><h1>M1 雷达点云</h1><div id="meta">加载中...</div></header>
<div class="toolbar">
  <button id="reset">重置</button><button id="top">俯视</button>
  <button id="front">正视</button><button id="side">侧视</button>
  <label>着色 <select id="color"><option value="height">高度</option>
    <option value="intensity">强度</option></select></label>
  <label>点大小 <input id="size" type="range" min="1" max="12" value="4"></label>
</div>
<div id="viewer"></div>
<div class="help">左键旋转 · 右键平移 · 滚轮缩放 · 双击重置</div>
<script>
window.addEventListener('error', event => {
  document.querySelector('#meta').textContent = `加载失败：${event.message}`;
});
window.addEventListener('unhandledrejection', event => {
  document.querySelector('#meta').textContent = `加载失败：${event.reason}`;
});
</script>
<script type="module">
import * as THREE from '/three.module.min.js';

const data = await (await fetch('/cloud.json', {cache: 'no-store'})).json();
document.querySelector('#meta').textContent =
  `${data.display_points}/${data.total_points} 点 · ${data.frame_id} · ${data.source}`;
const container = document.querySelector('#viewer');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0e1419);
const camera = new THREE.PerspectiveCamera(52, 1, 0.01, 2000);
camera.up.set(0, 1, 0);
const renderer = new THREE.WebGLRenderer({antialias: true});
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
container.appendChild(renderer.domElement);

const geometry = new THREE.BufferGeometry();
const vertices = new Float32Array(data.points.length * 3);
const colors = new Float32Array(data.points.length * 3);
for (let i = 0; i < data.points.length; i++) {
  const [x, y, z] = data.points[i];
  vertices.set([x, z, -y], i * 3);
}
geometry.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
geometry.computeBoundingBox();
geometry.computeBoundingSphere();
const material = new THREE.PointsMaterial({vertexColors: true, size: 0.04, sizeAttenuation: true});
const cloud = new THREE.Points(geometry, material);
scene.add(cloud);

const box = geometry.boundingBox;
const center = box.getCenter(new THREE.Vector3());
const spans = box.getSize(new THREE.Vector3());
const gridSize = Math.max(4, Math.ceil(Math.max(spans.x, spans.z) / 2) * 2);
const grid = new THREE.GridHelper(gridSize, gridSize, 0x49606a, 0x263740);
grid.position.y = Math.min(0, box.min.y);
scene.add(grid);
const axes = new THREE.AxesHelper(Math.max(0.8, gridSize * 0.08));
axes.position.set(center.x, grid.position.y + 0.01, center.z);
scene.add(axes);

let target = center.clone();
let radius = Math.max(2, geometry.boundingSphere.radius * 1.8);
let azimuth = -0.8;
let altitude = 0.48;
const initial = {target: target.clone(), radius, azimuth, altitude};

function percentile(values, fraction) {
  const sorted = [...values].filter(Number.isFinite).sort((a, b) => a - b);
  if (!sorted.length) return 0;
  return sorted[Math.min(sorted.length - 1, Math.floor(fraction * (sorted.length - 1)))];
}
function updateColors(mode) {
  const values = data.points.map(p => mode === 'intensity' && p.length > 3 ? p[3] : p[2]);
  const low = percentile(values, 0.02);
  const high = percentile(values, 0.98);
  const scale = Math.max(high - low, 1e-6);
  const color = new THREE.Color();
  for (let i = 0; i < values.length; i++) {
    const t = Math.max(0, Math.min(1, (values[i] - low) / scale));
    color.setHSL(0.66 * (1 - t), 0.88, 0.58);
    colors.set(color.toArray(), i * 3);
  }
  geometry.attributes.color.needsUpdate = true;
  draw();
}
function draw() {
  camera.position.set(
    target.x + radius * Math.cos(altitude) * Math.cos(azimuth),
    target.y + radius * Math.sin(altitude),
    target.z + radius * Math.cos(altitude) * Math.sin(azimuth),
  );
  camera.lookAt(target);
  renderer.render(scene, camera);
}
function resetView() {
  target.copy(initial.target); radius = initial.radius;
  azimuth = initial.azimuth; altitude = initial.altitude; draw();
}
function resize() {
  const width = Math.max(1, container.clientWidth);
  const height = Math.max(1, container.clientHeight);
  camera.aspect = width / height; camera.updateProjectionMatrix();
  renderer.setSize(width, height, false); draw();
}
new ResizeObserver(resize).observe(container);

let drag = null;
renderer.domElement.addEventListener('contextmenu', event => event.preventDefault());
renderer.domElement.addEventListener('pointerdown', event => {
  drag = {x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey};
  renderer.domElement.setPointerCapture(event.pointerId);
});
renderer.domElement.addEventListener('pointerup', () => { drag = null; });
renderer.domElement.addEventListener('pointermove', event => {
  if (!drag) return;
  const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
  if (drag.pan) {
    const forward = target.clone().sub(camera.position).normalize();
    const right = new THREE.Vector3().crossVectors(forward, camera.up).normalize();
    const up = new THREE.Vector3().crossVectors(right, forward).normalize();
    const amount = radius * 0.0014;
    target.addScaledVector(right, -dx * amount).addScaledVector(up, dy * amount);
  } else {
    azimuth -= dx * 0.006;
    altitude = Math.max(-1.48, Math.min(1.48, altitude + dy * 0.006));
  }
  drag.x = event.clientX; drag.y = event.clientY; draw();
});
renderer.domElement.addEventListener('wheel', event => {
  event.preventDefault();
  radius = Math.max(0.15, Math.min(1000, radius * Math.exp(event.deltaY * 0.001)));
  draw();
}, {passive: false});
renderer.domElement.addEventListener('dblclick', resetView);
document.querySelector('#reset').onclick = resetView;
document.querySelector('#top').onclick = () => { azimuth = -Math.PI / 2; altitude = 1.47; draw(); };
document.querySelector('#front').onclick = () => { azimuth = Math.PI; altitude = 0; draw(); };
document.querySelector('#side').onclick = () => { azimuth = -Math.PI / 2; altitude = 0; draw(); };
document.querySelector('#color').onchange = event => updateColors(event.target.value);
document.querySelector('#size').oninput = event => { material.size = Number(event.target.value) * 0.01; draw(); };
updateColors('height'); resize();
</script>
</body>
</html>'''


def latest_snapshot():
    candidates = list((REPO_DIR / 'artifacts' / 'sensor_snapshots').glob(
        '**/*lidar*.npz'
    ))
    if not candidates:
        raise FileNotFoundError(
            'no lidar NPZ found; run get_m1_lidar_frame.sh first'
        )
    return max(candidates, key=lambda path: path.stat().st_mtime)


def capture_snapshot(sensor):
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    output = (
        REPO_DIR / 'artifacts' / 'sensor_snapshots'
        / f'{sensor}_lidar_{timestamp}.npz'
    )
    subprocess.run([
        str(REPO_DIR / 'scripts' / 'get_m1_lidar_frame.sh'),
        '--sensor', sensor,
        '--output', str(output),
    ], check=True)
    return output


def cloud_payload(snapshot_path, maximum_points):
    snapshot = np.load(snapshot_path)
    points = np.asarray(snapshot['points'], dtype=np.float32)
    points = points[np.isfinite(points[:, :3]).all(axis=1)]
    total_points = int(points.shape[0])
    if total_points == 0:
        raise ValueError('point-cloud snapshot is empty')
    if total_points > maximum_points:
        indices = np.linspace(
            0, total_points - 1, maximum_points, dtype=np.int64
        )
        points = points[indices]
    fields = [str(value) for value in snapshot.get(
        'fields', np.asarray(('x', 'y', 'z'))
    )]
    keep_columns = min(points.shape[1], 4)
    return {
        'source': snapshot_path.name,
        'frame_id': str(snapshot.get('frame_id', 'unknown')),
        'total_points': total_points,
        'display_points': int(points.shape[0]),
        'fields': fields[:keep_columns],
        'points': np.round(points[:, :keep_columns], 4).tolist(),
    }


def serve(snapshot_path, host, port, maximum_points, open_browser):
    if not THREE_JS.is_file():
        raise FileNotFoundError(f'bundled Three.js not found: {THREE_JS}')
    if not THREE_CORE_JS.is_file():
        raise FileNotFoundError(
            f'bundled Three.js core not found: {THREE_CORE_JS}'
        )
    payload = json.dumps(
        cloud_payload(snapshot_path, maximum_points),
        separators=(',', ':'),
    ).encode('utf-8')
    html = HTML.encode('utf-8')
    three = THREE_JS.read_bytes()
    three_core = THREE_CORE_JS.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path == '/':
                content, mime = html, 'text/html; charset=utf-8'
            elif path == '/cloud.json':
                content, mime = payload, 'application/json'
            elif path == '/three.module.min.js':
                content, mime = three, 'text/javascript; charset=utf-8'
            elif path == '/three.core.min.js':
                content, mime = three_core, 'text/javascript; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, _format, *_args):
            pass

    server = ThreadingHTTPServer((host, port), Handler)
    url = f'http://{host}:{server.server_port}/'
    print(f'Viewing {snapshot_path}')
    print(f'Open {url} (Ctrl+C to stop)')
    if open_browser:
        threading.Timer(0.25, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\nViewer stopped')
    finally:
        server.server_close()


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', nargs='?', type=Path)
    parser.add_argument('--capture', choices=('front', 'rear'))
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=0)
    parser.add_argument('--maximum-points', type=int, default=60000)
    parser.add_argument('--no-open', action='store_true')
    args = parser.parse_args()
    if args.input and args.capture:
        parser.error('input and --capture are mutually exclusive')
    if not 0 <= args.port <= 65535:
        parser.error('--port must be between 0 and 65535')
    if args.maximum_points < 100:
        parser.error('--maximum-points must be at least 100')
    return args


def main():
    args = parse_args()
    if args.capture:
        snapshot_path = capture_snapshot(args.capture)
    elif args.input:
        snapshot_path = args.input.expanduser().resolve()
    else:
        snapshot_path = latest_snapshot()
    if not snapshot_path.is_file():
        raise SystemExit(f'input file not found: {snapshot_path}')
    serve(
        snapshot_path,
        args.host,
        args.port,
        args.maximum_points,
        not args.no_open,
    )


if __name__ == '__main__':
    main()
