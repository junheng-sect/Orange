// Profile IDs belong to the board protocol. Keep task names, map keys and
// recorder prefixes separate from the capability names shown to operators.
const bases = new Map([
  ["ugv", ["车载系留", "移动锚点"]], ["fixed", ["固定系留", "固定锚点"]],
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
