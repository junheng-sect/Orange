import { BufferGeometry, Float32BufferAttribute, Group, Vector3 } from 'three';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { createMapScene } from './map_scene.js';
import { carModel, makeCloud, tetherCurvePoints, wideLine } from './scene_parts.js';
import { styles } from './map_layers.js';
import { carPoseToDroneMap } from './tether_math.js';
const $ = id => document.getElementById(id);
function setLine(line, coords) {
  line.visible = coords.length >= 6;
  if (!line.visible) return;
  line.geometry.dispose();
  line.geometry = new LineGeometry().setPositions(coords);
}

function tag(text) {
  const element = document.createElement('span');
  element.className = 'world-tag';
  element.textContent = text;
  return new CSS2DObject(element);
}

export function tetherScene() {
  let dirty = true,
    rig;
  try {
    rig = createMapScene($('viewport'), {
      trail: '#4fdfec',
      plan: '#ffd182'
    }, () => {
      dirty = true;
    });
  } catch {
    $('render-error').hidden = false;
    $('render-error').textContent = '三维视图需要 WebGL 2。';
    return null;
  }
  const car = carModel(),
    carTrail = wideLine([0, 0, 0, 0, 0, 0], {
      color: '#ffad69',
      linewidth: 2.4
    });
  const tether = wideLine([0, 0, 0, 0, 0, 0], {
      color: '#9ae8b7',
      linewidth: 2.5
    }),
    label = tag('');
  const exitRing = car.getObjectByName("cable-exit");
  const points = new Group();
  rig.world.add(car, carTrail, tether, label, points);
  for (const o of [car, carTrail, tether, label, rig.drone, rig.trail, rig.plan, rig.cloud]) o.visible = false;
  let map = null,
    history = [],
    motionKey = null,
    pointSet = null,
    mode = 'room',
    focus = null;
  const buttons = [...document.querySelectorAll('[data-view]')];
  function frame(value) {
    mode = value;
    buttons.forEach(b => b.setAttribute('aria-pressed', String(b.dataset.view === mode)));
    const bounds = map?.bounds || [[-2, -2, 0], [2, 2, 2]];
    const lo = new Vector3(...bounds[0]),
      hi = new Vector3(...bounds[1]),
      center = lo.clone().lerp(hi, .5);
    let span = Math.max(2, hi.distanceTo(lo));
    const poses = [focus?.drone, focus?.car].filter(Boolean).map(p => new Vector3(p.x, p.y, p.z));
    if (value === 'dual' && poses.length) {
      center.copy(poses[0]);
      if (poses.length === 2) center.lerp(poses[1], .5);
      span = Math.max(2.3, poses.length === 2 ? 1.7 * poses[0].distanceTo(poses[1]) : 2.3);
    } else if (value === 'close' && focus?.drone) {
      center.copy(poses[0]);
      span = 2.1;
    }
    const offset = value === 'top' ? new Vector3(0, -.001, 1.5) : new Vector3(.78, .95, .72);
    rig.camera.position.copy(center).addScaledVector(offset, span * Math.max(1, 1 / rig.camera.aspect));
    rig.controls.target.copy(center);
    rig.controls.update();
    dirty = true;
  }
  buttons.forEach(b => b.onclick = () => frame(b.dataset.view));
  function layers() {
    const checked = new Set([...document.querySelectorAll('[data-layer]:checked')].map(el => el.dataset.layer));
    const available = new Set(rig.layers.children.map(child => child.name).flatMap(n => n.split('.')));
    for (const el of document.querySelectorAll('[data-layer]')) el.parentElement.hidden = !available.has(el.dataset.layer);
    for (const child of rig.layers.children) child.visible = child.name.split('.').every(k => checked.has(k));
    points.visible = $('show-points').checked;
    dirty = true;
  }
  for (const el of document.querySelectorAll('[data-layer],#show-points')) el.onchange = layers;
  function setMap(value) {
    map = value;
    for (const obj of [...rig.layers.children]) {
      obj.geometry.dispose();
      obj.material.dispose();
      obj.removeFromParent();
    }
    for (const [name, coords] of Object.entries(map?.layers || {})) {
      const obj = makeCloud(coords, ...styles[name.split('.')[0]]);
      obj.name = name;
      rig.layers.add(obj);
    }
    $('map-layers').hidden = !map;
    $('point-count').textContent = map ? Object.values(map.counts).reduce((a, b) => a + b, 0).toLocaleString() + ' 点' : '';
    layers();
    frame('room');
  }
  function droneData(trail, plan, cloud) {
    if (trail) setLine(rig.trail, trail.flat());
    if (plan) setLine(rig.plan, plan);
    if (cloud) {
      rig.cloud.geometry.dispose();
      rig.cloud.geometry = new BufferGeometry();
      rig.cloud.geometry.setAttribute('position', new Float32BufferAttribute(cloud, 3));
      rig.cloud.visible = cloud.length > 0;
    }
    dirty = true;
  }
  function update(drone, vehicle, geometry, alignment, navi, key) {
    const freshFrame = !focus?.drone && drone || !focus?.car && vehicle;
    focus = {
      drone,
      car: vehicle
    };
    if (key !== motionKey || !vehicle) {
      history = [];
      carTrail.visible = false;
      pointSet = null;
      motionKey = key;
    }
    car.visible = !!vehicle;
    rig.drone.visible = !!drone;
    if (drone) {
      rig.drone.position.set(drone.x, drone.y, drone.z);
      rig.drone.quaternion.fromArray(drone.quaternion);
    }
    if (vehicle) {
      exitRing.position.fromArray(alignment.carAnchorOffset);
      car.position.set(vehicle.x, vehicle.y, vehicle.z);
      car.rotation.z = vehicle.yawDeg * Math.PI / 180;
      const p = [vehicle.x, vehicle.y, vehicle.z],
        last = history.at(-1);
      if (!last || Math.hypot(...p.map((v, i) => v - last[i])) > .035) {
        history.push(p);
        if (history.length > 1200) history.shift();
        setLine(carTrail, history.flat());
      }
    }
    if (pointSet !== navi || !vehicle) {
      for (const o of [...points.children]) {
        o.element.remove();
        o.removeFromParent();
      }
      if (vehicle) for (const p of navi) {
        const q = carPoseToDroneMap(alignment.droneFromCar, p, alignment.carBaseHeight);
        const o = tag(p.name);
        o.position.set(q.x, q.y, q.z);
        points.add(o);
      }
      pointSet = navi;
    }
    label.visible = tether.visible = !!geometry;
    if (geometry) {
      const curve = tetherCurvePoints(geometry.anchorPos, geometry.attachPos);
      setLine(tether, curve.flat());
      label.position.fromArray(curve[8]);
      label.element.textContent = geometry.dist3dM.toFixed(2) + ' m';
    }
    if (freshFrame && (mode === 'dual' || mode === 'close')) {
      frame(mode);
    } else if ((mode === 'dual' && (drone || vehicle)) || (mode === 'close' && drone)) {
      const target = (drone ? rig.drone : car).position.clone();
      if (mode === 'dual' && drone && vehicle) target.lerp(car.position, .5);
      const offset = rig.camera.position.clone().sub(rig.controls.target);
      if (mode === 'dual' && drone && vehicle) {
        const minimum = rig.drone.position.distanceTo(car.position) * 1.7 * Math.max(1, 1 / rig.camera.aspect);
        if (offset.length() < minimum) offset.setLength(minimum);
      }
      rig.controls.target.copy(target);
      rig.camera.position.copy(target).add(offset);
      rig.controls.update();
    }
    dirty = true;
  }
  function draw() {
    if (dirty && !document.hidden) {
      rig.renderer.render(rig.world, rig.camera);
      rig.labels.render(rig.world, rig.camera);
      dirty = false;
    }
    requestAnimationFrame(draw);
  }
  draw();
  frame('room');
  return {
    setMap,
    droneData,
    update
  };
}
