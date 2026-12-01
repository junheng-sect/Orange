// Row-major rigid transforms, column vectors. Distances in metres, public yaw in degrees.
const rad = a => a * Math.PI / 180;
const deg = a => a * 180 / Math.PI;
const wrap = a => ((a + 180) % 360 + 360) % 360 - 180;
export function se2Matrix(x, y, z, yawDeg) {
  const c = Math.cos(rad(yawDeg)),
    s = Math.sin(rad(yawDeg));
  return [c, -s, 0, x, s, c, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
}

export function mulMat4(a, b) {
  return Array.from({
    length: 16
  }, (_, i) => {
    const r = Math.floor(i / 4) * 4,
      c = i % 4;
    return a[r] * b[c] + a[r + 1] * b[c + 4] + a[r + 2] * b[c + 8] + a[r + 3] * b[c + 12];
  });
}

export function invertRigid(m) {
  const t = [m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[2], m[6], m[10], 0, 0, 0, 0, 1];
  for (const r of [0, 4, 8]) t[r + 3] = -(t[r] * m[3] + t[r + 1] * m[7] + t[r + 2] * m[11]);
  return t;
}

export function matrixToSe2(m) {
  return {
    x: m[3],
    y: m[7],
    z: m[11],
    yawDeg: deg(Math.atan2(m[4], m[0]))
  };
}
export const poseMatrix = p => se2Matrix(p.x, p.y, p.z, p.yawDeg);
export function carPoseToDroneMap(transform, car, height) {
  return matrixToSe2(mulMat4(poseMatrix(transform), poseMatrix({
    ...car,
    z: height
  })));
}

export function solveCoLocatedAlignment(drone, car, offset = [0, 0, .35], height = .2, relativeYawDeg = 0) {
  const reference = mulMat4(poseMatrix({
    ...car,
    z: height
  }), se2Matrix(...offset, relativeYawDeg));
  return matrixToSe2(mulMat4(poseMatrix(drone), invertRigid(reference)));
}

function attachment(p, offset) {
  const [x, y, z] = offset;
  if (p.quaternion) {
    const [i, j, k, w] = p.quaternion;
    const tx = 2 * (j * z - k * y),
      ty = 2 * (k * x - i * z),
      tz = 2 * (i * y - j * x);
    return [p.x + x + w * tx + j * tz - k * ty, p.y + y + w * ty + k * tx - i * tz, p.z + z + w * tz + i * ty - j * tx];
  }
  const a = rad(p.yawDeg);
  return [p.x + Math.cos(a) * x - Math.sin(a) * y, p.y + Math.sin(a) * x + Math.cos(a) * y, p.z + z];
}

export function computeRelativeTether(drone, car, droneOffset, carOffset) {
  const attachPos = attachment(drone, droneOffset),
    anchorPos = attachment(car, carOffset);
  return relativeEndpoints(anchorPos, attachPos, car.yawDeg, drone.yawDeg);
}

export function relativeEndpoints(anchorPos, attachPos, carYaw, droneYaw) {
  const [dx, dy, dz] = attachPos.map((v, i) => v - anchorPos[i]),
    a = rad(carYaw);
  return {
    attachPos,
    anchorPos,
    dx,
    dy,
    dz,
    horizM: Math.hypot(dx, dy),
    dist3dM: Math.hypot(dx, dy, dz),
    carForward: dx * Math.cos(a) + dy * Math.sin(a),
    carLeft: -dx * Math.sin(a) + dy * Math.cos(a),
    relYawDeg: wrap(droneYaw - carYaw)
  };
}
export class RadialVelocityEstimator {
  constructor() {
    this.reset();
  }
  reset() {
    this.samples = [];
    this.trend = 'steady';
    this.vr = null;
  }
  update(time, distance) {
    const prev = this.samples.at(-1);
    if (prev && (time < prev[0] || time - prev[0] > .5)) this.reset();
    if (!prev || time !== prev[0]) this.samples.push([time, distance]);
    this.samples = this.samples.filter(s => time - s[0] <= .5);
    if (this.samples.length < 3 || time - this.samples[0][0] < .15) return null;
    const n = this.samples.length,
      t = this.samples.reduce((a, p) => a + p[0], 0) / n,
      d = this.samples.reduce((a, p) => a + p[1], 0) / n;
    let cov = 0,
      variance = 0;
    for (const [x, y] of this.samples) {
      cov += (x - t) * (y - d);
      variance += (x - t) ** 2;
    }
    this.vr = cov / variance;
    if (this.vr > .03) this.trend = 'paying_out';else if (this.vr < -.03) this.trend = 'reeling_in';else if (this.trend === 'paying_out' && this.vr < .015 || this.trend === 'reeling_in' && this.vr > -.015) this.trend = 'steady';
    return this.vr;
  }
}

export function boardTetherGeometry(points, transform, carYaw, droneYaw) {
  if (!transform || !Array.isArray(points) || points.length !== 2 ||
      !points.every(p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite))) return null;
  const inv = invertRigid(poseMatrix(transform));
  const [anchor, attach] = points.map(([x,y,z]) =>
    [0,4,8].map(i => inv[i]*x + inv[i+1]*y + inv[i+2]*z + inv[i+3]));
  return relativeEndpoints(anchor, attach, carYaw, droneYaw);
}
