import * as THREE from "/vendor/three.module.min.js";

export function createCloudViewer(container) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x10171d);
  const camera = new THREE.PerspectiveCamera(55, 1, 0.02, 1000);
  camera.up.set(0, 1, 0);
  const renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  container.appendChild(renderer.domElement);
  const grid = new THREE.GridHelper(30, 30, 0x34454b, 0x25353b);
  grid.position.y = -0.18;
  scene.add(grid);
  scene.add(new THREE.AxesHelper(1));
  let points = null;
  let center = new THREE.Vector3();
  let radius = 5;
  let azimuth = Math.PI / 4;
  let altitude = 0.45;
  const resize = () => {
    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
    draw();
  };
  const draw = () => {
    camera.position.set(
      center.x + radius * Math.cos(altitude) * Math.cos(azimuth),
      center.y + radius * Math.sin(altitude),
      center.z + radius * Math.cos(altitude) * Math.sin(azimuth),
    );
    camera.lookAt(center);
    renderer.render(scene, camera);
  };
  const observer = new ResizeObserver(resize);
  observer.observe(container);
  let drag = null;
  renderer.domElement.addEventListener("pointerdown", event => {
    drag = [event.clientX, event.clientY];
    renderer.domElement.setPointerCapture(event.pointerId);
  });
  renderer.domElement.addEventListener("pointerup", () => { drag = null; });
  renderer.domElement.addEventListener("pointermove", event => {
    if (!drag) return;
    azimuth -= (event.clientX - drag[0]) * 0.007;
    altitude = Math.max(-1.3, Math.min(1.3,
      altitude + (event.clientY - drag[1]) * 0.007));
    drag = [event.clientX, event.clientY];
    draw();
  });
  renderer.domElement.addEventListener("wheel", event => {
    event.preventDefault();
    radius = Math.max(0.3, Math.min(150, radius * Math.exp(event.deltaY * 0.001)));
    draw();
  }, {passive: false});
  resize();

  return {
    show(samples) {
      if (points) {
        scene.remove(points);
        points.geometry.dispose();
        points.material.dispose();
      }
      if (!samples.length) { points = null; draw(); return; }
      const vertices = new Float32Array(samples.length * 3);
      const colors = new Float32Array(samples.length * 3);
      for (let i = 0; i < samples.length; i++) {
        const [x, y, z] = samples[i];
        vertices.set([x, z, -y], i * 3);
        const hue = Math.max(0.03, Math.min(0.65, (z + 1) / 4));
        const color = new THREE.Color().setHSL(0.61 - hue * 0.58, 0.85, 0.72);
        colors.set(color.toArray(), i * 3);
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(vertices, 3));
      geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      geometry.computeBoundingSphere();
      center = geometry.boundingSphere.center.clone();
      radius = Math.max(2.5, geometry.boundingSphere.radius * 1.9);
      points = new THREE.Points(geometry, new THREE.PointsMaterial({
        vertexColors: true, size: 0.11, sizeAttenuation: true,
      }));
      scene.add(points);
      draw();
    },
  };
}
