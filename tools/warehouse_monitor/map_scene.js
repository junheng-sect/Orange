import { Group, PerspectiveCamera, Scene, WebGLRenderer } from "three";
import { CSS2DRenderer } from "three/addons/renderers/CSS2DRenderer.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { droneModel, makeCloud, wideLine } from "./scene_parts.js";
export function createMapScene(viewport, colors, redraw) {
  const renderer = new WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setClearColor(0x111b25);
  viewport.prepend(renderer.domElement);
  const labels = new CSS2DRenderer();
  labels.domElement.className = "waypoint-overlay";
  viewport.append(labels.domElement);
  const world = new Scene();
  const camera = new PerspectiveCamera(40, viewport.clientWidth / Math.max(1, viewport.clientHeight), .025, 800);
  camera.up.set(0, 0, 1);
  camera.position.set(4, 6, 5);
  const controls = new OrbitControls(camera, renderer.domElement);
  // OrbitControls already pans on Shift + left drag. Avoid browser right-button gestures.
  controls.mouseButtons.RIGHT = null;
  controls.minDistance = .20;
  controls.maxDistance = 360;
  controls.addEventListener("change", redraw);

  const layers = new Group();
  const drone = droneModel();
  const trail = wideLine([0, 0, 0, .01, 0, 0], { color: colors.trail, linewidth: 3.2 });
  trail.geometry.setPositions(new Float32Array(4800 * 3));
  trail.frustumCulled = false;
  const plan = wideLine([0, 0, 0, .01, 0, 0], { color: colors.plan, linewidth: 2.7 });
  const cloud = makeCloud([], 0xb297ff, 2.6, .88);
  cloud.frustumCulled = false;
  cloud.renderOrder = 1;
  world.add(layers, drone, trail, plan, cloud);
  const observer = new ResizeObserver(() => {
    if (!viewport.clientWidth || !viewport.clientHeight) return;
    camera.aspect = viewport.clientWidth / Math.max(1, viewport.clientHeight);
    camera.updateProjectionMatrix();
    renderer.setSize(viewport.clientWidth, viewport.clientHeight, false);
    labels.setSize(viewport.clientWidth, viewport.clientHeight);
    redraw();
  });
  observer.observe(viewport);
  return { renderer, labels, world, camera, controls, layers, drone, trail, plan, cloud };
}
