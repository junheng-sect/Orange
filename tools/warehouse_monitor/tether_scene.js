import { Group } from 'three';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { carModel, tetherCurvePoints, wideLine } from './scene_parts.js';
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

// Attach only the car and tether to the scene. Drone rendering and the camera
// are owned by scene.js, including when the car is disconnected.
export function tetherScene(rig, redraw) {
  if (!rig) return null;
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
  for (const o of [car, carTrail, tether, label]) o.visible = false;
  let history = [], motionKey = null, pointSet = null;
  $('show-points').onchange = () => {
    points.visible = $('show-points').checked;
    redraw();
  };

  return function update(vehicle, geometry, alignment, navi, key) {
    if (key !== motionKey || !vehicle) {
      history = [];
      carTrail.visible = false;
      pointSet = null;
      motionKey = key;
    }
    car.visible = !!vehicle;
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
      pointSet = vehicle ? navi : null;
    }
    label.visible = tether.visible = !!geometry;
    if (geometry) {
      const curve = tetherCurvePoints(geometry.anchorPos, geometry.attachPos);
      setLine(tether, curve.flat());
      label.position.fromArray(curve[8]);
      label.element.textContent = geometry.dist3dM.toFixed(2) + ' m';
    }
    redraw();
  };
}
