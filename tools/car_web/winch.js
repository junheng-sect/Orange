'use strict';

(() => {
  const el = id => document.getElementById(id);
  const http = ['http:', 'https:'].includes(location.protocol);
  const slider = el('winch-slider'), input = el('winch-input'), presets = el('winch-presets');
  const defaults = [[0, '零力矩'], [10, '放线'], [100, '默认'], [220, '收线'], [300, '强收']]
    .map(([value, desc]) => ({ value, label: String(value), desc }));
  let state = {}, message = '', presetKey = '', timer = 0;
  let sending = false, polling = false, revision = 0;

  function dutyValue() {
    return /^\d+$/.test(input.value) && input.valueAsNumber <= 500 ? input.valueAsNumber : null;
  }

  function render() {
    const items = state.presets || defaults;
    const key = JSON.stringify(items);
    if (key !== presetKey) {
      presetKey = key;
      presets.replaceChildren(...items.map(item => {
        const button = document.createElement('button'), desc = document.createElement('small');
        button.type = 'button';
        button.dataset.duty = item.value;
        desc.textContent = item.desc;
        button.append(item.label, desc);
        return button;
      }));
    }
    const locked = sending || !http || !state.configured;
    for (const button of presets.children) {
      button.disabled = locked;
      button.setAttribute('aria-pressed', String(Number(button.dataset.duty) === state.last_sent_duty));
    }
    slider.disabled = input.disabled = locked;
    el('winch-send').disabled = locked || dutyValue() === null;
    el('winch-probe').disabled = !http || polling || sending;
    const online = state.online;
    const badge = online === true ? '在线' : online === false ? '离线' : '待探测';
    const level = online === true ? 'ok' : online === false ? 'bad' : 'muted';
    el('winch-badge').textContent = badge;
    el('winch-badge').dataset.level = el('c-winch').dataset.level = level;
    el('c-winch').lastElementChild.textContent = badge + (online && state.rtt_ms != null ? ' · ' + state.rtt_ms + ' ms' : '');
    el('winch-last-duty').textContent = state.last_sent_duty ?? '—';
    el('winch-last-duty').title = state.last_send_time ? new Date(state.last_send_time * 1000).toLocaleString() : '';
    el('winch-rtt').textContent = state.rtt_ms ?? '—';
    el('winch-endpoint').textContent = state.configured ? state.host + ':' + state.port : '—';
    const info = el('winch-msg');
    info.dataset.level = state.error ? 'bad' : 'muted';
    info.textContent = sending ? '正在下发…' : state.error || message;
  }

  function schedule(started = performance.now()) {
    clearTimeout(timer);
    if (http && !document.hidden) timer = setTimeout(() => probe(false), Math.max(0, 3000 - (performance.now() - started)));
  }

  async function readResponse(response) {
    const data = await response.json();
    if (typeof data.configured !== 'boolean') throw new Error(data.error || '控制台服务返回了无效状态');
    return data;
  }

  async function probe(force) {
    if (document.hidden || sending || polling) return;
    const version = revision, started = performance.now();
    polling = true;
    render();
    try {
      const response = await fetch('/api/winch/status' + (force ? '?probe=1' : ''), { cache: 'no-store' });
      const data = await readResponse(response);
      if (version === revision) state = data;
    } catch (error) {
      if (version === revision) state = { ...state, online: null, configured: false, error: '无法读取绕线器状态：' + error.message };
    } finally {
      polling = false;
      render();
      schedule(started);
    }
  }

  async function send(value) {
    if (sending || !state.configured || !Number.isInteger(value) || value < 0 || value > 500) return;
    ++revision;
    clearTimeout(timer);
    sending = true;
    slider.value = input.value = String(value);
    render();
    try {
      const response = await fetch('/api/winch/duty', { method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ duty: value }) });
      state = await readResponse(response);
      message = response.ok ? '已下发 DUTY ' + value : '';
    } catch (error) {
      state = { ...state, online: null, error: '下发结果待核对：' + error.message };
      message = state.error;
    } finally {
      sending = false;
      render();
      schedule();
    }
  }

  presets.onclick = event => {
    const button = event.target.closest('button');
    if (button) send(Number(button.dataset.duty));
  };
  slider.oninput = () => { input.value = slider.value; render(); };
  input.oninput = () => { if (dutyValue() !== null) slider.value = input.value; render(); };
  el('winch-form').onsubmit = event => { event.preventDefault(); send(dutyValue()); };
  el('winch-probe').onclick = () => probe(true);
  document.addEventListener('visibilitychange', () => {
    clearTimeout(timer);
    if (http && !document.hidden) probe(false);
  });
  if (!http) message = '需通过 car-web 或 serve.sh 启动服务以控制绕线器。';
  render();
  if (http) probe(false);
})();
