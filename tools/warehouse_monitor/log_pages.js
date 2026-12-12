// A terminal receives overlapping snapshots, not a stream of individual events.
// Keep retained entries by identity so a reader can stay on a historical page.
function reconcile(previous, entries) {
  const keys = entries.map(item => JSON.stringify([item.time, item.level, item.text]));
  let shared = Math.min(previous.length, keys.length);
  while (shared && !previous.slice(-shared).every((row, i) => row.key === keys[i])) shared--;
  const retained = previous.slice(previous.length - shared);
  return retained.concat(entries.slice(shared).map((item, index) => ({
    key: keys[index + shared], text: String(item.text ?? ""), time: item.time || "", level: item.level,
  })));
}

function logLine(row, text) {
  const line = document.createElement("div");
  line.className = row.empty ? "log-empty" : "log-line";
  if (row.level) line.dataset.level = row.level;
  if (!row.empty) {
    const timestamp = document.createElement("span");
    timestamp.className = "log-time";
    timestamp.textContent = row.time;
    line.append(timestamp);
  }
  const message = document.createElement("span");
  message.className = "log-text";
  message.textContent = text;
  line.append(message);
  return line;
}

const segmenter = typeof Intl.Segmenter === "function" ? new Intl.Segmenter() : null;

// Measure with the browser's real fallback fonts, line breaks, tabs and status styles.
// Only messages taller than a whole page require splitting into smaller pieces.
function measure(row, line, height) {
  const parts = [];
  const message = line.lastElementChild;
  let start = 0;
  if (line.offsetHeight > height) {
    const chars = segmenter ? Array.from(segmenter.segment(row.text), s => s.segment) : Array.from(row.text);
    let from = 0;
    while (from < chars.length && line.offsetHeight > height) {
      let lo = from + 1, hi = chars.length;
      while (lo < hi) {
        const mid = Math.ceil((lo + hi) / 2);
        message.textContent = chars.slice(from, mid).join("");
        if (line.offsetHeight <= height) lo = mid;
        else hi = mid - 1;
      }
      const text = chars.slice(from, lo).join("");
      message.textContent = text;
      parts.push({row, start, text, height: line.offsetHeight});
      start += text.length;
      from = lo;
      message.textContent = row.text.slice(start);
    }
  }
  if (!parts.length || start < row.text.length) {
    parts.push({row, start, text: row.text.slice(start), height: line.offsetHeight});
  }
  return parts;
}

export function createLogPages(container) {
  const actions = container.closest(".term-box").querySelector(".task-term-actions");
  const controls = document.createElement("div");
  controls.className = "log-pages";
  controls.setAttribute("role", "group");
  controls.setAttribute("aria-label", (container.getAttribute("aria-label") || "日志") + "翻页");
  const number = document.createElement("span");
  number.id = container.id + "-page";
  number.className = "log-page-number";
  function button(suffix, text, title, click) {
    const b = document.createElement("button");
    b.id = container.id + "-" + suffix;
    b.type = "button";
    b.textContent = text;
    b.title = title;
    b.setAttribute("aria-label", title);
    b.setAttribute("aria-controls", container.id);
    b.addEventListener("click", click);
    return b;
  }
  const back = button("prev", "‹", "上一页", () => show(page - 1));
  const next = button("next", "›", "下一页", () => show(page + 1));
  const latest = button("latest", "最新", "回到最新", () => show(pages.length - 1));
  controls.append(back, number, next, latest);
  actions.insertBefore(controls, actions.querySelector("#" + container.id + "-clear"));
  container.classList.add("paged-log");

  let rows = [], pages = [], page = 0, following = true, cleared = false;
  let empty = {empty: true, text: ""};
  let measurements = new WeakMap(), size = "";
  function show(index) {
    page = Math.max(0, Math.min(index, pages.length - 1));
    following = page >= pages.length - 1;
    back.disabled = page === 0;
    next.disabled = latest.disabled = following;
    number.textContent = (page + 1) + "/" + Math.max(1, pages.length);
    container.replaceChildren(...(pages[page] || []).map(p => logLine(p.row, p.text)));
  }

  function paginate() {
    const height = container.clientHeight - 2; // Reserve space for glyph descenders.
    if (height < 1 || !container.clientWidth) return; // ResizeObserver resumes on tab activation.
    const currentSize = [container.clientWidth, height, getComputedStyle(container).font].join("/");
    if (currentSize !== size) {
      size = currentSize;
      measurements = new WeakMap();
    }
    const anchor = !following && pages[page]?.[0];
    let visible = rows.filter(row => !row.cleared);
    if (!visible.length) visible = [empty];
    const missing = visible.filter(row => !measurements.has(row));
    if (missing.length) {
      const ruler = document.createElement("div");
      ruler.className = "log-ruler";
      ruler.setAttribute("aria-hidden", "true");
      const lines = missing.map(row => logLine(row, row.text));
      ruler.append(...lines);
      container.append(ruler);
      missing.forEach((row, i) => measurements.set(row, measure(row, lines[i], height)));
      ruler.remove();
    }

    // Fill from the newest entry so the live page always shows as much context as fits.
    const parts = visible.flatMap(row => measurements.get(row));
    const groups = [];
    let used = 0, group;
    for (let i = parts.length - 1; i >= 0; i--) {
      const part = parts[i];
      if (!group || used + part.height > height) {
        groups.push(group = []);
        used = 0;
      }
      group.unshift(part);
      used += part.height;
    }
    pages = groups.reverse();
    let target = pages.length - 1;
    if (anchor) {
      const found = pages.findIndex(items => items.some(p => p.row === anchor.row
        && p.start <= anchor.start && p.start + p.text.length > anchor.start));
      if (found !== -1) target = found;
    }
    show(target);
  }

  function render(entries, emptyText) {
    const updated = reconcile(rows, entries || []);
    if (updated.length === rows.length && rows.every((row, i) => row === updated[i])
        && (rows.length || cleared || empty.text === emptyText)) return;
    rows = updated;
    if (rows.some(row => !row.cleared)) cleared = false;
    if (!cleared) empty = {empty: true, text: emptyText || ""};
    paginate();
  }

  function clear() {
    for (const row of rows) row.cleared = true;
    cleared = following = true;
    empty = {empty: true, text: "显示已清空，等待新输出…"};
    paginate();
  }

  show(0);
  new ResizeObserver(paginate).observe(container);
  document.fonts?.ready.then(() => {
    size = "";
    paginate();
  });
  return {render, clear};
}
