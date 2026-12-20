import { styles } from "../warehouse_common/map_layers.js";

// 左右以从通道开口朝端墙（沿货架轴 +U）看为准。
const aisleLayers = {
  rackLeft: {title: "左侧货架", visible: true, style: [0x76d9ec, 1.9, .72]},
  rackRight: {title: "右侧货架", visible: true, style: [0xffc483, 1.9, .72]},
  aisleFloor: {title: "通道地面", style: styles.floor},
  floor: {title: "其余地面"},
  structure: {title: "周边货架与墙体"},
  roof: {title: "顶棚与高处结构"},
};

const registeredLayers = {
  ugvGrid: {title: "M65 占据栅格", visible: true, style: [0xffab68, 2.3, .86]},
  uavSlice: {title: "无人机近地投影", visible: true, style: [0x67d7ff, 2.8, .7]},
  ...aisleLayers,
  rackLeft: {...aisleLayers.rackLeft, visible: false},
  rackRight: {...aisleLayers.rackRight, visible: false},
};
const sourceId = "20261219_105647_warehouse";
const sourceSha = "d2896fc8845da26b1e1ad096a16a3dc8350c0d67d01eb61c830f89f8d1402bc3";
// 四站融合图已经变换至上午 uav_map，可直接复用货架分层，车图外参由场地提供。
const fusedId = "20261219_164053_MN_four_fused";
const fusedSha = "9128752cc9a4b81b4286a7a87319314d34b6e9108fd2ad51e2d3430bd069103f";

// MN 走廊的两张车图共用楼层，但分别保存了原点、航向和栅格。
const registrations = new Map([
  [sourceId + "_m65", {
    ugvMapId: "1797649731878", initialId: "1797649700581",
    gridSha256: "b3cc6ff412dd48959c1701d265112474e4d8c0f9e750962b4d870ac1558f378b",
  }],
  [sourceId + "_m65_2", {
    ugvMapId: "1797652541960", initialId: "1797652526441",
    gridSha256: "89a183f6180c06e19a42222b67b799c0d67e6ba8347448a01211d2c9c154978f",
  }],
]);

// 12.19 原图量得的显示范围，单位 m。只旋转分类坐标，渲染仍用地图原坐标。
const angle = 1.3 * Math.PI / 180;
const cos = Math.cos(angle), sin = Math.sin(angle);
function layerAt(x, y, z) {
  const u = x * cos + y * sin, v = y * cos - x * sin;
  const along = u >= -23 && u <= 7.97;
  if (z <= -.56 - .003 * u) return along && v >= -2.48 && v <= .8 ? "aisleFloor" : "floor";
  if (z >= 7.2) return "roof";
  if (along) {
    // 左排后半段只有单深货架，避开其背后的隔墙。
    if (v >= .35 && v <= (u < -4.8 ? 3.2 : 1.98)) return "rackLeft";
    if (v >= -4.9 && v <= -1.95) return "rackRight";
  }
  return "structure";
}

export function warehouseAisle(map) {
  const expected = registrations.get(map?.id);
  const registration = expected ? map.registration : null;
  if (expected) {
    if (registration?.sourceSha256 !== sourceSha || registration.floorId !== "1797649731878" ||
        registration.ugvMapId !== expected.ugvMapId || registration.initialId !== expected.initialId ||
        registration.gridSha256 !== expected.gridSha256 ||
        !map.layers.ugvGrid || !map.layers.uavSlice) throw new Error("仓库配准版本与点云或车图不符");
  } else if (map?.id === fusedId) {
    if (map.sha256 !== fusedSha) return null;
  } else if (map?.id !== sourceId || map.sha256 !== sourceSha) return null;

  // 旧显示缓存的地面层含底层横梁，两个源图层须一起重新分配。
  // 配准图只在分类时反变换回原测量坐标，显示和巡检点始终用初始点坐标。
  const t = registration?.uavFromHome;
  const yaw = (t?.yaw_deg ?? 0) * Math.PI / 180, c = Math.cos(yaw), s = Math.sin(yaw);
  const layers = Object.fromEntries(Object.keys(aisleLayers).map(key => [key, []]));
  for (const coords of [map.layers.floor, map.layers.structure]) {
    for (let i = 0; i < coords.length; i += 3) {
      const x = coords[i], y = coords[i + 1], z = coords[i + 2];
      const kind = t ? layerAt(c*x - s*y + t.x, s*x + c*y + t.y, z + t.z) : layerAt(x, y, z);
      layers[kind].push(x, y, z);
    }
  }
  if (registration) {
    layers.uavSlice = map.layers.uavSlice;
    layers.ugvGrid = map.layers.ugvGrid;
    return {layers, preset: registeredLayers, bounds: registration.aisleBounds, registration};
  }
  return {layers, preset: aisleLayers, bounds: [[-23.1, -5.45, -.85], [8.1, 3.2, 7.2]]};
}
