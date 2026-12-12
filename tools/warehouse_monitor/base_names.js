// Profile IDs belong to the board protocol. Keep task names, map keys and
// recorder prefixes separate from the capability names shown to operators.
const bases = new Map([
  ["tether_test2_base", ["车机协同（标准）", "小车作为移动锚点，启用定位、路径规划、车机控制与同步录包。"]],
  ["tether_scan_base", ["车机协同（扫码）", "在标准车机协同基础上，增加相机预览和扫码识别。"]],
  ["tether_fixed_base", ["固定系留（自动）", "固定锚点，启用重定位和自动垂直起降，不启用路径规划。"]],
  ["handfly_winch_base", ["固定系留（手飞）", "固定锚点，由飞手控制飞行，启用定位、录包和绞盘收放。"]],
  ["debug_car_winch", ["小车与绞盘调试", "飞控和雷达断电时使用，只启动小车坐标桥、运动控制和调试绞盘。"]],
  ["debug_lidar", ["手持雷达调试", "仅启用雷达定位和录包，不向飞控发送定位数据。"]],
]);

export function baseName(id) {
  return bases.get(id)?.[0] ?? id;
}

export function baseDescription(profile) {
  return bases.get(profile.id)?.[1] ?? profile.description;
}

// Older boards send plain-text notices containing an ID. Only translate
// complete identifiers for presentation, leaving backend records untouched.
export function baseNotice(text) {
  return text?.replace(/底座 Profile/g, "底座").replace(/\b[a-z][a-z0-9_]*\b/g, baseName);
}
