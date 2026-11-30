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
export function asFloats(encoded) {
  const raw = atob(encoded);
  const buffer = Uint8Array.from(raw, ch => ch.charCodeAt(0));
  return new Float32Array(buffer.buffer);
}

function partitionPoints(points, matches) {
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
  for (let i = 0; i < points.length; i += 3) {
    const offset = mask[i / 3] ? yes : no;
    packed[offset] = points[i];
    packed[offset + 1] = points[i + 1];
    packed[offset + 2] = points[i + 2];
    if (mask[i / 3]) yes += 3;
    else no += 3;
  }
  return [packed.subarray(0, split), packed.subarray(split)];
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
  if (room) {
    const [lo, hi] = room.bounds;
    const inside = (x, y, z) => x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1] && z >= lo[2] && z <= hi[2];
    for (const [kind, points] of Object.entries(layers)) {
      [layers[kind + ".indoor"], layers[kind + ".outdoor"]] = partitionPoints(points, inside);
      delete layers[kind];
    }
  }
  if (id === outdoorMap && layers.structure) {
    [layers.rear, layers.structure] = partitionPoints(layers.structure, (x, y, z) => x < 0 && z > .30);
  }
  return { ...metadata, layers };
}
