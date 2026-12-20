import { Group } from 'three';
import { CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { ugvModel, tetherCurvePoints, wideLine } from '../warehouse_common/scene_parts.js';
import { ugvPoseToUavMap } from './tether_math.js';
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

// Attach only the ugv and tether to the scene. Uav rendering and the camera
// are owned by scene.js, including when the ugv is disconnected.
export function tetherScene(rig, redraw) {
  if (!rig) return null;
  const ugv = ugvModel(),
    ugvTrail = wideLine([0, 0, 0, 0, 0, 0], {
      color: '#ffad69',
      linewidth: 2.4
    });
  const tether = wideLine([0, 0, 0, 0, 0, 0], {
      color: '#9ae8b7',
      linewidth: 2.5
    }),
    label = tag('');
  const exitRing = ugv.getObjectByName("cable-exit");
  const points = new Group();
  rig.world.add(ugv, ugvTrail, tether, label, points);
  for (const o of [ugv, ugvTrail, tether, label]) o.visible = false;
  let history = [], motionKey = null, pointSet = null;
  $('show-points').onchange = () => {
    points.visible = $('show-points').checked;
    redraw();
  };

  return function update(vehicle, geometry, alignment, navi, key, ugvMapId) {
    if (key !== motionKey || !vehicle) {
      history = [];
      ugvTrail.visible = false;
      pointSet = null;
      motionKey = key;
    }
    ugv.visible = !!vehicle;
    if (vehicle) {
      exitRing.position.fromArray(alignment.ugvAnchorOffset);
      ugv.position.set(vehicle.x, vehicle.y, vehicle.z);
      ugv.rotation.z = vehicle.yawDeg * Math.PI / 180;
      const p = [vehicle.x, vehicle.y, vehicle.z],
        last = history.at(-1);
      if (!last || Math.hypot(...p.map((v, i) => v - last[i])) > .035) {
        history.push(p);
        if (history.length > 1200) history.shift();
        setLine(ugvTrail, history.flat());
      }
    }
    if (pointSet !== navi || !vehicle) {
      for (const o of [...points.children]) {
        o.element.remove();
        o.removeFromParent();
      }
      if (vehicle) for (const p of navi) {
        // MN 走廊「地图2」的点1遮挡车模。仅跳过实时态势标签，保留控制台导航点。
        if (String(ugvMapId) === '1797652541960' && String(p.id) === '1797652500302') continue;
        const q = ugvPoseToUavMap(alignment.uavFromUgv, p, alignment.ugvBaseHeight);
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
