// A paused historical sample never expires on the wall clock. Use bag time for all lookups.
export function upperBound(rows, t) {
  let lo = 0, hi = rows.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (rows[mid][0] <= t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

export function stepTime(rows, t, direction, duration) {
  const next = upperBound(rows, t);
  if (direction > 0) return rows[next]?.[0] ?? duration;
  const i = next - (rows[next - 1]?.[0] === t ? 2 : 1);
  return rows[i]?.[0] ?? 0;
}

// Pose rows have a quaternion and a segment index. Endpoints have two XYZ triples.
export function sample(rows, t) {
  const next = upperBound(rows, t);
  const a = rows[next - 1], b = rows[next];
  if (!a) return null;
  if (t === a[0]) return a;
  if (!b) return t - a[0] < .12 ? a : null;
  if (a.at(-1) !== b.at(-1)) return null;
  const k = (t - a[0]) / (b[0] - a[0]);
  const row = a.slice();
  row[0] = t;
  const pose = row.length === 9;
  for (let i = 1; i <= (pose ? 3 : 6); i++) row[i] += k * (b[i] - a[i]);
  if (pose) {
    let dot = 0;
    for (let i = 4; i <= 7; i++) dot += a[i] * b[i];
    const sign = dot < 0 ? -1 : 1;
    const angle = Math.acos(Math.min(1, Math.abs(dot)));
    const scale = Math.sin(angle);
    const wa = scale > 1e-6 ? Math.sin((1-k) * angle) / scale : 1-k;
    const wb = scale > 1e-6 ? Math.sin(k * angle) / scale : k;
    for (let i = 4; i <= 7; i++) row[i] = wa * a[i] + sign * wb * b[i];
  }
  return row;
}

export function poseStats(rows, row) {
  if (!row) return [];
  const [t,x,y,z,qx,qy,qz,qw] = row;
  const yaw = Math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz)) * 180 / Math.PI;
  const i = upperBound(rows, t) - 1;
  const b = rows[i + 1]?.[8] === row[8] ? rows[i + 1] : rows[i];
  const a = b === rows[i] ? rows[i - 1] : rows[i];
  const speed = a && a[8] === b[8] && b[0] > a[0] ?
    Math.hypot(b[1]-a[1], b[2]-a[2], b[3]-a[3]) / (b[0]-a[0]) : null;
  return [x, y, z, yaw, speed];
}

export function relative({drone, car, ends}) {
  const both = drone && car;
  const horizontal = ends && Math.hypot(ends[1]-ends[4], ends[2]-ends[5]);
  const vertical = ends && Math.abs(ends[3]-ends[6]);
  const distance = ends && Math.hypot(horizontal, vertical);
  return [
    both && Math.hypot(drone[1]-car[1], drone[2]-car[2]), both && drone[3]-car[3],
    distance, distance > 0 ? Math.atan2(horizontal, vertical) * 180 / Math.PI : null,
  ];
}

export function clock(t) {
  const ms = Math.round(1000 * t);
  const pad = n => String(n).padStart(2, "0");
  return pad(Math.floor(ms / 60000)) + ":" + pad(Math.floor(ms / 1000) % 60) + "." + String(ms % 1000).padStart(3, "0");
}
