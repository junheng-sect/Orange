import {
  Box3, DynamicDrawUsage, Group, Mesh, MeshBasicMaterial, OctahedronGeometry,
  SphereGeometry, TorusGeometry, Vector3,
} from "three";
import { CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import { createMapScene } from "../warehouse_common/map_scene.js";
import { createLayers } from "../warehouse_common/map_viewer.js";
import { sample, upperBound } from "./replay_time.mjs";
import { ugvModel, tetherCurvePoints, wideLine } from "../warehouse_common/scene_parts.js";
import mixedMapRooms from "../warehouse_common/mixed_map_rooms.json";

const colors = {
  trail: "#4fdfec", ugv: "#ffad69", tether: "#9ae8b7", plan: "#ffd182",
  takeoff: "#86efac", landing: "#fda4af",
};

function tag(kind, text, above = true) {
  const element = document.createElement("span");
  element.className = "replay-tag";
  element.dataset.kind = kind;
  element.textContent = text;
  const object = new CSS2DObject(element);
  object.center.set(.5, above ? 1.45 : -.45);
  return object;
}

function line(color, width, count = 1) {
  const object = wideLine(new Float32Array((count + 1) * 3), {color, linewidth: width});
  object.frustumCulled = false;
  object.visible = false;
  object.geometry.attributes.instanceStart.data.setUsage(DynamicDrawUsage);
  return object;
}

// A trail is a list of independent segments, not a connected polyline. The prefix
// count gives O(log n) seeking in either direction without re-uploading the bag.
function createTrail(world, past, name) {
  const color = past.material.color;
  const tip = line(color, past.material.linewidth);
  const future = line(color, 1.8);
  past.frustumCulled = false;
  past.name = name;
  tip.name = name + "-tip";
  future.name = name + "-future";
  Object.assign(future.material, {transparent: true, opacity: .28, depthWrite: false});
  world.add(tip, future);
  let rows = [], prefix;

  function reset(samples) {
    rows = samples;
    prefix = new Uint32Array(rows.length);
    const segments = new Float32Array(Math.max(0, rows.length - 1) * 6);
    let count = 0;
    for (let i = 1; i < rows.length; i++) {
      const a = rows[i - 1], b = rows[i];
      if (a[8] === b[8] && a[0] < b[0] &&
          (a[1] !== b[1] || a[2] !== b[2] || a[3] !== b[3])) {
        for (let j = 0; j < 3; j++) {
          segments[6 * count + j] = a[j + 1];
          segments[6 * count + j + 3] = b[j + 1];
        }
        count++;
      }
      prefix[i] = count;
    }
    past.visible = tip.visible = future.visible = false;
    past.geometry.dispose();
    future.geometry.dispose();
    past.geometry = new LineSegmentsGeometry();
    future.geometry = new LineSegmentsGeometry();
    if (!count) return;
    past.geometry.setPositions(segments.subarray(0, 6 * count));
    // The faint full path under the opaque elapsed path uses the same GPU buffer.
    for (const name of ["instanceStart", "instanceEnd"]) {
      future.geometry.setAttribute(name, past.geometry.attributes[name]);
    }
    future.geometry.instanceCount = count;
  }

  function update(t, pose, visible, showFuture) {
    const i = upperBound(rows, t) - 1;
    const count = prefix?.[i] ?? 0;
    past.geometry.instanceCount = count;
    past.visible = visible && count > 0;
    future.visible = visible && showFuture && prefix?.[rows.length - 1] > count;
    const a = rows[i], b = rows[i + 1];
    tip.visible = !!(visible && pose && a && b && a[8] === b[8] && pose[8] === a[8] &&
      t > a[0] && (a[1] !== pose[1] || a[2] !== pose[2] || a[3] !== pose[3]));
    if (!tip.visible) return;
    const buffer = tip.geometry.attributes.instanceStart.data;
    for (let j = 0; j < 3; j++) {
      buffer.array[j] = a[j + 1];
      buffer.array[j + 3] = pose[j + 1];
    }
    buffer.needsUpdate = true;
  }
  return {reset, update};
}

function createTether(world) {
  const cable = line(colors.tether, 2.5, 16);
  const label = tag("tether", "");
  const buffer = cable.geometry.attributes.instanceStart.data;
  world.add(cable, label);
  return ends => {
    cable.visible = label.visible = !!ends;
    if (!ends) return;
    const start = ends.slice(1, 4), end = ends.slice(4, 7);
    // Use the same illustrative sag as the live view. The number is the straight
    // distance between recorded endpoints, not a measurement of paid-out line.
    const curve = tetherCurvePoints(start, end);
    for (let i = 1; i < curve.length; i++) {
      buffer.array.set(curve[i - 1], (i - 1) * 6);
      buffer.array.set(curve[i], (i - 1) * 6 + 3);
    }
    buffer.needsUpdate = true;
    label.position.fromArray(curve[8]);
    const distance = Math.hypot(start[0] - end[0], start[1] - end[1], start[2] - end[2]);
    const text = "端距 " + distance.toFixed(2) + " m";
    if (label.element.textContent !== text) label.element.textContent = text;
  };
}

function createMarkers(world) {
  const goals = new Group(), events = new Group(), target = new Group();
  const dot = new SphereGeometry(.026, 12, 8);
  const ring = new TorusGeometry(.12, .014, 8, 28);
  const gold = new MeshBasicMaterial({color: colors.plan});
  const takeoff = new MeshBasicMaterial({color: colors.takeoff});
  const landing = new MeshBasicMaterial({color: colors.landing});
  target.add(new Mesh(new OctahedronGeometry(.065), new MeshBasicMaterial({color:colors.plan, wireframe:true})), tag("target", "目标", false));
  world.add(goals, events, target);
  let route;

  function reset(data) {
    // Labels are direct group children so clear() also removes their DOM nodes.
    goals.clear();
    events.clear();
    if (route) {
      route.geometry.dispose();
      route.material.dispose();
      route = null;
    }
    const points = data?.goals ?? [];
    if (points.length >= 2) {
      route = wideLine(points.flat(), {
        color: colors.plan, linewidth: 2, dashed: true, dashSize: .12, gapSize: .08,
      });
      route.name = "waypoint-route";
      goals.add(route);
    }
    for (const [i, xyz] of points.entries()) {
      const marker = new Mesh(dot, gold);
      const label = tag("goal", String(i + 1));
      marker.position.fromArray(xyz);
      label.position.copy(marker.position);
      goals.add(marker, label);
    }
    const samples = data?.uav ?? [];
    for (const {kind, t} of data?.events ?? []) {
      if (kind !== "takeoff" && kind !== "landing") continue;
      // Use the player's exact interpolation and gap policy at the event time.
      const pose = sample(samples, t);
      if (!pose) continue;
      const up = kind === "takeoff";
      const marker = new Mesh(ring, up ? takeoff : landing);
      marker.position.fromArray(pose, 1);
      const text = tag(kind, up ? "离地" : "着地", up);
      text.position.copy(marker.position);
      events.add(marker, text);
    }
  }

  function update(row, options) {
    goals.visible = options.goals;
    events.visible = options.events;
    target.visible = !!(options.goals && row);
    if (target.visible) target.position.fromArray(row, 1);
  }
  return {reset, update};
}

function trajectoryBounds(data) {
  const bounds = new Box3(), p = new Vector3();
  for (const rows of [data?.uav, data?.ugv, data?.target, data?.ends]) {
    for (const row of rows ?? []) {
      bounds.expandByPoint(p.fromArray(row, 1));
      if (rows === data.ends) bounds.expandByPoint(p.fromArray(row, 4));
    }
  }
  for (const point of data?.goals ?? []) bounds.expandByPoint(p.fromArray(point));
  if (bounds.isEmpty()) bounds.set(new Vector3(-2, -2, 0), new Vector3(2, 2, 2));
  return bounds.expandByScalar(.45);
}

export function createReplayScene() {
  let scheduled = false, view = "room", following = false, fitOnResize = true;
  let map, frameName, bounds = trajectoryBounds(null), aspect = 0;
  const rig = createMapScene(document.getElementById("viewport"), colors, redraw);
  const {world, camera, controls, uav, trail, plan, cloud} = rig;
  const layers = createLayers(rig, redraw, () => {
    if (view === "room" || view === "top") setView(view);
  });
  const ugv = ugvModel();
  uav.scale.setScalar(1.28);
  uav.add(tag("air", "无人机"));
  ugv.add(tag("ugv", "M65"));
  const ugvTrail = line(colors.ugv, 2.5);
  world.add(ugv, ugvTrail);
  cloud.visible = false;
  const flight = createTrail(world, trail, "uav-trail");
  const drive = createTrail(world, ugvTrail, "ugv-trail");
  const target = createTrail(world, plan, "target-trail");
  const tether = createTether(world), markers = createMarkers(world);
  const center = new Vector3(), offset = new Vector3();
  controls.addEventListener("start", () => { fitOnResize = false; });

  // Keep labels off the models. Hide a lower priority caption when projected
  // markers overlap. The corresponding 3D rings, points and paths stay visible.
  function placeLabels() {
    const occupied = [];
    const priority = ["air","ugv","goal","tether","takeoff","landing","target"];
    const nodes = [...rig.labels.domElement.children]
      .filter(n => n.style.display !== "none")
      .sort((a,b) => priority.indexOf(a.dataset.kind) - priority.indexOf(b.dataset.kind));
    const boxes = nodes.map(n => n.getBoundingClientRect());
    const viewport = rig.renderer.domElement.getBoundingClientRect();
    for (const [i,n] of nodes.entries()) {
      const r = boxes[i];
      const hide = r.left < viewport.left || r.right > viewport.right || r.top < viewport.top ||
        r.bottom > viewport.bottom || occupied.some(o => r.right+2 > o.left && r.left < o.right+2 &&
          r.top < o.bottom+2 && r.bottom+2 > o.top);
      n.style.visibility = hide ? "hidden" : "";
      if (!hide) occupied.push(r);
    }
  }

  function redraw() {
    if (scheduled) return;
    scheduled = true;
    requestAnimationFrame(() => {
      if (aspect !== camera.aspect) {
        aspect = camera.aspect;
        if (fitOnResize) setView(view);
      }
      rig.renderer.render(world, camera);
      rig.labels.render(world, camera);
      placeLabels();
      scheduled = false;
    });
  }

  function follow(reset) {
    const dual = view === "dual";
    if ((!dual && view !== "close") || !(uav.visible || ugv.visible)) {
      following = false;
      return;
    }
    const both = dual && uav.visible && ugv.visible;
    center.copy(uav.visible ? uav.position : ugv.position);
    if (both) center.lerp(ugv.position, .5);
    const narrow = Math.max(1, 1.15 / Math.max(.42, camera.aspect));
    const minimum = both ? uav.position.distanceTo(ugv.position) * 1.7 * narrow : 0;
    if (reset || !following) {
      if (dual) offset.set(.78, .95, .72).multiplyScalar(Math.max(2.3 * narrow, minimum));
      else offset.set(1.25, 1.65, 1.25).multiplyScalar(narrow);
    } else {
      offset.copy(camera.position).sub(controls.target);
      if (offset.length() < minimum) offset.setLength(minimum);
    }
    controls.target.copy(center);
    camera.position.copy(center).add(offset);
    controls.update();
    following = true;
  }

  function setView(name) {
    view = name;
    rig.labels.domElement.dataset.view = name;
    fitOnResize = true;
    follow(true);
    if (!following) {
      const indoor = mixedMapRooms[map?.id]?.bounds ?? map?.focusBounds;
      const corners = layers.indoorOnly() && indoor ? indoor : map?.bounds;
      const box = corners ? new Box3(...corners.map(p => new Vector3(...p))) : bounds;
      box.getCenter(center);
      const extent = box.getSize(new Vector3());
      const direction = (view === "top" ? new Vector3(0, -.001, 1) : new Vector3(.79, 1.01, .69)).normalize();
      const right = new Vector3().crossVectors(camera.up, direction).normalize();
      const up = new Vector3().crossVectors(direction, right);
      const tanY = Math.tan(camera.fov * Math.PI / 360), tanX = tanY * Math.max(.01, camera.aspect);
      let distance = 1;
      for (const x of [-.5, .5]) for (const y of [-.5, .5]) for (const z of [-.5, .5]) {
        const delta = new Vector3(x, y, z).multiply(extent);
        const margin = Math.max(Math.abs(delta.dot(right)) / tanX, Math.abs(delta.dot(up)) / tanY);
        distance = Math.max(distance, delta.dot(direction) + 1.17 * margin);
      }
      controls.maxDistance = Math.max(360, distance * 6);
      camera.far = Math.max(800, controls.maxDistance * 2);
      camera.updateProjectionMatrix();
      controls.target.copy(center);
      camera.position.copy(center).addScaledVector(direction, distance);
      controls.update();
    }
    redraw();
  }

  function setMap(value) {
    map = frameName === "uav_map" ? value : null;
    layers.setMap(map);
    setView(view);
  }

  function setData(data) {
    frameName = data?.frame;
    bounds = trajectoryBounds(data);
    flight.reset(data?.uav ?? []);
    drive.reset(data?.ugv ?? []);
    target.reset(data?.target ?? []);
    markers.reset(data);
    markers.update(null, {goals: true, events: true});
    uav.visible = ugv.visible = false;
    tether(null);
    setMap(null);
  }

  function draw(frame, options) {
    for (const [model, row, enabled] of [[uav, frame.uav, options.uav], [ugv, frame.ugv, options.ugv]]) {
      model.visible = !!(enabled && row);
      if (!model.visible) continue;
      model.position.fromArray(row, 1);
      model.quaternion.fromArray(row, 4).normalize();
    }
    flight.update(frame.t, frame.uav, options.uav, options.future);
    drive.update(frame.t, frame.ugv, options.ugv, options.future);
    target.update(frame.t, frame.target, options.goals, options.future);
    markers.update(frame.target, options);
    tether(options.tether ? frame.ends : null);
    follow(false);
    redraw();
  }

  setData(null);
  return {setData, setMap, setView, draw};
}
