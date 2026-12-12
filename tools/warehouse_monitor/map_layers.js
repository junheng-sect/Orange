import mixedMapRooms from "./mixed_map_rooms.json";

const outdoorMap = "20261105_114605_outdoor";
export const styles = {
  floor: [0x648796, 2.5, .62],
  structure: [0x9baeba, 2.1, .66],
  walls: [0x708b9e, 2.2, .67],
  near: [0x9babb6, 2.1, .65],
  roof: [0x8c9fae, 2.4, .59],
  rear: [0x9baeba, 2.1, .66],
};

let catalogRequest;
export function getMapCatalog() {
  // Both the scene and task console need exactly the same list of cached versions.
  return catalogRequest ??= fetch("/maps").then(response => {
    if (response.status === 404) return null; // standalone monitor.py
    if (!response.ok) throw new Error(`地图列表读取失败（HTTP ${response.status}）`);
    return response.json();
  }).catch(error => {
    catalogRequest = null;
    throw error;
  });
}

export function asFloats(encoded) {
  const raw = atob(encoded);
  const buffer = Uint8Array.from(raw, ch => ch.charCodeAt(0));
  return new Float32Array(buffer.buffer);
}

// Wall runs use offsets within the original layer. Split the runs along with
// the coordinates so that indoor/outdoor and wall filters always address the same points.
function splitLayer(layers, wallRuns, key, yesKey, noKey, matches) {
  const points = layers[key];
  const mask = new Uint8Array(points.length / 3);
  let split = 0;
  for (let i = 0; i < points.length; i += 3) {
    if (matches(points[i], points[i + 1], points[i + 2])) {
      mask[i / 3] = 1;
      split += 3;
    }
  }
  const packed = new Float32Array(points.length);
  let yes = 0, no = split;
  const runs = wallRuns[key];
  const yesRuns = [], noRuns = [];
  let start = 0;
  for (const [end, wall] of runs ?? [[mask.length, null]]) {
    const beforeYes = yes, beforeNo = no;
    for (let i = start; i < end; i++) {
      const offset = mask[i] ? yes : no;
      packed[offset] = points[i * 3];
      packed[offset + 1] = points[i * 3 + 1];
      packed[offset + 2] = points[i * 3 + 2];
      if (mask[i]) yes += 3;
      else no += 3;
    }
    if (yes > beforeYes) yesRuns.push([yes / 3, wall]);
    if (no > beforeNo) noRuns.push([(no - split) / 3, wall]);
    start = end;
  }
  delete layers[key];
  layers[yesKey] = packed.subarray(0, split);
  layers[noKey] = packed.subarray(split);
  if (runs) {
    delete wallRuns[key];
    wallRuns[yesKey] = yesRuns;
    wallRuns[noKey] = noRuns;
  }
}

export function decodeMap(buffer, id) {
  const len = new DataView(buffer).getUint32(0, true);
  const metadata = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, len)));
  const coordinates = new Float32Array(buffer.slice(4 + len));
  let offset = 0;
  const layers = {};
  for (const [key, count] of Object.entries(metadata.counts)) {
    layers[key] = coordinates.subarray(offset, offset + count * 3);
    offset += count * 3;
  }
  if (offset !== coordinates.length) throw new Error("地图点数不符");
  const room = mixedMapRooms[id];
  const wallRuns = metadata.wallRuns ?? {};
  if (room) {
    const [lo, hi] = room.bounds;
    const inside = (x, y, z) => x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1] && z >= lo[2] && z <= hi[2];
    for (const kind of Object.keys(layers)) {
      splitLayer(layers, wallRuns, kind, kind + ".indoor", kind + ".outdoor", inside);
    }
  }
  if (id === outdoorMap && layers.structure) {
    splitLayer(layers, wallRuns, "structure", "rear", "structure", (x, y, z) => x < 0 && z > .30);
  }
  return { ...metadata, layers, wallRuns };
}
