import * as THREE from "/vendor/three.module.min.js";

const COLOR_STOPS = [
  [0.00, new THREE.Color(0x2166ac)],
  [0.38, new THREE.Color(0x2ca25f)],
  [0.68, new THREE.Color(0xf2c14e)],
  [1.00, new THREE.Color(0xd94841)],
];

function elevationColor(value) {
  const t = Math.max(0, Math.min(1, value));
  for (let i = 1; i < COLOR_STOPS.length; i++) {
    const [rightAt, right] = COLOR_STOPS[i];
    const [leftAt, left] = COLOR_STOPS[i - 1];
    if (t <= rightAt) {
      return left.clone().lerp(right, (t - leftAt) / (rightAt - leftAt));
    }
  }
  return COLOR_STOPS[COLOR_STOPS.length - 1][1].clone();
}

function createRobotMarker() {
  const group = new THREE.Group();
  const body = new THREE.Mesh(
    new THREE.BoxGeometry(0.72, 0.24, 0.34),
    new THREE.MeshBasicMaterial({color: 0xf5f7fa}),
  );
  body.position.y = 0.18;
  group.add(body);

  const heading = new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0),
    new THREE.Vector3(0, 0.34, 0),
    0.78,
    0x34d399,
    0.24,
    0.16,
  );
  group.add(heading);

  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.48, 0.53, 48),
    new THREE.MeshBasicMaterial({color: 0x34d399, side: THREE.DoubleSide}),
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = 0.02;
  group.add(ring);
  group.visible = false;
  return group;
}

export function createTerrainViewer(container) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b1218);
  const camera = new THREE.PerspectiveCamera(48, 1, 0.02, 1200);
  camera.up.set(0, 1, 0);
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  container.appendChild(renderer.domElement);

  const axes = new THREE.AxesHelper(1.2);
  scene.add(axes);
  const robot = createRobotMarker();
  scene.add(robot);

  let terrain = null;
  let grid = null;
  let center = new THREE.Vector3();
  let radius = 12;
  let azimuth = Math.PI / 4;
  let altitude = 0.72;
  let lookup = new Map();
  let resolution = 0.1;

  const draw = () => {
    camera.position.set(
      center.x + radius * Math.cos(altitude) * Math.cos(azimuth),
      center.y + radius * Math.sin(altitude),
      center.z + radius * Math.cos(altitude) * Math.sin(azimuth),
    );
    camera.lookAt(center);
    renderer.render(scene, camera);
  };
  const resize = () => {
    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
    draw();
  };
  new ResizeObserver(resize).observe(container);

  let drag = null;
  renderer.domElement.addEventListener("pointerdown", event => {
    drag = [event.clientX, event.clientY];
    renderer.domElement.setPointerCapture(event.pointerId);
  });
  renderer.domElement.addEventListener("pointerup", () => { drag = null; });
  renderer.domElement.addEventListener("pointermove", event => {
    if (!drag) return;
    azimuth -= (event.clientX - drag[0]) * 0.007;
    altitude = Math.max(0.08, Math.min(1.45,
      altitude + (event.clientY - drag[1]) * 0.007));
    drag = [event.clientX, event.clientY];
    draw();
  });
  renderer.domElement.addEventListener("wheel", event => {
    event.preventDefault();
    radius = Math.max(1.5, Math.min(240, radius * Math.exp(event.deltaY * 0.001)));
    draw();
  }, {passive: false});

  const nearestElevation = pose => {
    const column = Math.round(pose.x / resolution);
    const row = Math.round(pose.y / resolution);
    for (let extent = 0; extent <= 2; extent++) {
      for (let dy = -extent; dy <= extent; dy++) {
        for (let dx = -extent; dx <= extent; dx++) {
          const value = lookup.get(`${column + dx}:${row + dy}`);
          if (Number.isFinite(value)) return value;
        }
      }
    }
    return pose.z;
  };

  resize();
  return {
    showMap(data) {
      if (terrain) {
        scene.remove(terrain);
        terrain.geometry.dispose();
        terrain.material.dispose();
      }
      if (grid) {
        scene.remove(grid);
        grid.geometry.dispose();
        grid.material.dispose();
      }
      const points = data.points || [];
      if (!points.length) {
        terrain = null;
        draw();
        return;
      }
      resolution = Number(data.map?.resolution_m) || 0.1;
      lookup = new Map();
      const vertices = new Float32Array(points.length * 3);
      const colors = new Float32Array(points.length * 3);
      const zMin = Number(data.elevation_min_m);
      const zMax = Number(data.elevation_max_m);
      const zSpan = Math.max(0.05, zMax - zMin);
      for (let i = 0; i < points.length; i++) {
        const [x, y, z] = points[i];
        vertices.set([x, z, -y], i * 3);
        colors.set(elevationColor((z - zMin) / zSpan).toArray(), i * 3);
        lookup.set(`${Math.round(x / resolution)}:${Math.round(y / resolution)}`, z);
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(vertices, 3));
      geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      geometry.computeBoundingBox();
      geometry.computeBoundingSphere();
      terrain = new THREE.Points(geometry, new THREE.PointsMaterial({
        vertexColors: true,
        size: Math.max(0.08, Math.min(0.24, resolution * 1.45)),
        sizeAttenuation: true,
      }));
      scene.add(terrain);
      center = geometry.boundingSphere.center.clone();
      center.y += Math.max(0.2, geometry.boundingSphere.radius * 0.08);
      radius = Math.max(4, geometry.boundingSphere.radius * 1.55);
      const bounds = geometry.boundingBox;
      const gridSize = Math.max(4,
        Math.ceil(Math.max(bounds.max.x - bounds.min.x,
          bounds.max.z - bounds.min.z) / 2) * 2);
      grid = new THREE.GridHelper(gridSize, Math.min(80, Math.max(10, gridSize * 2)),
        0x51606c, 0x26323b);
      grid.position.set(
        (bounds.min.x + bounds.max.x) / 2,
        bounds.min.y - 0.04,
        (bounds.min.z + bounds.max.z) / 2,
      );
      scene.add(grid);
      this.setPose(data.robot_pose);
      draw();
    },
    setPose(pose) {
      if (!pose || !Number.isFinite(pose.x) || !Number.isFinite(pose.y)) {
        robot.visible = false;
        draw();
        return;
      }
      const ground = nearestElevation(pose);
      robot.position.set(pose.x, ground + 0.06, -pose.y);
      const basis = new THREE.Quaternion(-Math.SQRT1_2, 0, 0, Math.SQRT1_2);
      const ros = new THREE.Quaternion(pose.qx, pose.qy, pose.qz, pose.qw);
      robot.quaternion.copy(basis).multiply(ros).multiply(basis.clone().invert());
      robot.visible = true;
      draw();
    },
  };
}
