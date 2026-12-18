'use strict';

const $ = selector => document.querySelector(selector);
const entry = location.hash.slice(1);
// Consume the launch action once. Reloading only reads status.
if (entry) history.replaceState(null, '', location.pathname + location.search);

const labels = {
  idle: '等待归档', running: '正在归档', done: '归档完成', partial: '部分归档',
  failed: '归档失败', cancelled: '已取消',
};
const rowLabels = {
  pending: '待处理', working: '处理中', done: '已归档', partial: '待补齐', failed: '失败', skipped: '已跳过',
};
const transports = {usb: '本机 USB', mavros: '板端 MAVROS', board_copy: '板端副本'};
const selectedRaw = new Set();
let snapshot = {state: 'idle', rows: []};
let poll, requestNumber = 0, sending = false;

function size(n) {
  if (!Number.isFinite(n) || n < 0) return '—';
  const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];
  let i = 0;
  while (n >= 1024 && i < units.length - 1) { n /= 1024; i++; }
  return n.toLocaleString('zh-CN', {maximumFractionDigits: 1}) + ' ' + units[i];
}

function lockControls() {
  const busy = snapshot.state === 'running';
  $('#start').hidden = busy;
  $('#start').disabled = $('#history').disabled = busy || sending;
  $('#cancel').hidden = !busy;
  $('#cancel').disabled = sending;
  for (const item of document.querySelectorAll('.controls :is(input,button)')) item.disabled = busy || sending;
}

function drawRows() {
  const {rows, state, mode} = snapshot;
  const filter = $('#query').value.trim().toLowerCase();
  const date = $('#date').value;
  const matches = rows.filter(r => (!date || r.run?.startsWith(date + '/')) &&
    (!filter || (r.name + ' ' + r.run).toLowerCase().includes(filter)));
  $('#clear').hidden = !filter && !date;
  $('#count').textContent = matches.length + ' / ' + rows.length + ' 趟';
  $('table').hidden = !matches.length;
  $('#empty').hidden = !!matches.length;
  $('#empty').textContent = rows.length ? '没有符合筛选条件的实验' :
    state === 'running' ? '正在查找实验…' :
    state === 'idle' ? '飞控和板端重新上电后，点击「开始归档」。' : '暂无实验记录';
  const fragment = document.createDocumentFragment();
  for (const r of matches) {
    const row = $('#entry').content.firstElementChild.cloneNode(true);
    const cell = selector => row.querySelector(selector);
    row.dataset.state = r.state;
    cell('.name').textContent = r.name;
    cell('.time').textContent = r.run ? r.run.replace(/^(\d{4}-\d\d-\d\d)\/(\d\d)(\d\d)(\d\d)_.*/, '$1 $2:$3:$4') : '录制时间未知';
    cell('.time').title = r.run || '';
    cell('.size').textContent = r.size ? size(r.size) : '—';
    for (const key of ['bag', 'car', 'ulog', 'quality']) {
      const field = cell('.' + key);
      field.textContent = r[key] || '—';
      if (['异常', '待恢复'].includes(r[key])) field.classList.add('bad');
      else if (['有告警', '待补取', '需核验', '无候选', '时间窗不符', '候选不唯一', '缺少可信 TIMESYNC'].includes(r[key])) {
        field.classList.add('warn');
      }
    }
    cell('.ulog-transport').textContent = transports[r.ulog_transport] || '';
    cell('.status').textContent = rowLabels[r.state] || '待检查';
    cell('.note').textContent = r.note || '';
    const raw = cell('input');
    if (r.raw > 0 && r.id && r.run) {
      cell('label').hidden = false;
      cell('label span').textContent = '含原包 ' + size(r.raw);
      raw.checked = selectedRaw.has(r.id);
      raw.onchange = () => raw.checked ? selectedRaw.add(r.id) : selectedRaw.delete(r.id);
    }
    const retry = cell('.retry');
    retry.hidden = !r.id || !r.run;
    retry.textContent = r.archived ? '补取' : mode === 'history' ? '归档' : '重试';
    retry.onclick = () => request('retry', {id: r.id, raw: raw.checked});
    fragment.append(row);
  }
  $('tbody').replaceChildren(fragment);
  lockControls();
}

function render() {
  const {state, mode, message, progress, done, total, root, free, board, px4} = snapshot;
  const scan = mode === 'history';
  const titles = scan ? {running: '正在扫描历史', done: '历史扫描完成', partial: '部分历史可用', failed: '扫描失败'} : {};
  $('.summary').dataset.state = state;
  $('#state').textContent = titles[state] || (mode === 'retry' && state === 'running' ? '正在补取' : labels[state]);
  $('#list-title').textContent = scan ? '历史实验' : '本批实验';
  $('#cancel').textContent = scan ? '取消扫描' : '取消归档';
  $('#message').textContent = message || '等待操作';
  $('#progress').value = progress;
  $('#percent').textContent = Math.round($('#progress').value) + '%';
  $('#bytes').textContent = total > 0 ? '当前文件 ' + size(done) + ' / ' + size(total) : '';
  $('#root').textContent = root || '未配置';
  $('#free').textContent = size(free);
  $('#board').textContent = board;
  $('#px4').textContent = px4;
  $('#transport').textContent = [transports[snapshot.ulog_transport], snapshot.usb_note].filter(Boolean).join(' · ');
  drawRows();
}

function clearFilters() {
  $('#query').value = $('#date').value = '';
}

async function request(action = 'status', data = {}) {
  if (sending) return;
  const seq = ++requestNumber;
  clearTimeout(poll);
  const post = action !== 'status';
  if (post) {
    sending = true;
    lockControls();
    $('#error').hidden = true;
  }
  try {
    const options = post ? {
      method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(data)
    } : {};
    const response = await fetch('/api/archive/' + action, {...options, signal: AbortSignal.timeout(15000)});
    const result = await response.json();
    if (seq !== requestNumber) return;
    if (!response.ok || result.error) throw Error(result.error || '归档请求失败');
    if (snapshot.job !== result.job) {
      clearFilters();
      selectedRaw.clear();
    }
    snapshot = result;
    if (snapshot.state === 'running') poll = setTimeout(() => request(), 900);
    if (post || $('#error').dataset.kind === 'status') $('#error').hidden = true;
    render();
  } catch (e) {
    if (seq !== requestNumber) return;
    $('#error').hidden = false;
    $('#error').dataset.kind = action;
    $('#error').textContent = (post ? '操作未确认。' : '暂时无法更新进度，将自动重连。') + e.message;
    // A lost POST response does not mean the job was rejected. Never repeat it.
    poll = setTimeout(() => request(), 2500);
  } finally {
    if (seq === requestNumber) { sending = false; lockControls(); }
  }
}

$('#query').oninput = $('#date').oninput = drawRows;
$('#clear').onclick = () => { clearFilters(); drawRows(); };
$('#start').onclick = () => request('start');
$('#history').onclick = () => request('history');
$('#cancel').onclick = () => request('cancel');
window.addEventListener('pageshow', event => { if (event.persisted) request(); });
request(['start', 'history'].includes(entry) ? entry : 'status');
