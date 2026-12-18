'use strict';

(() => {
  const el = id => document.getElementById('winch-' + id);
  const chip = document.getElementById('c-winch');
  const slider = el('slider'), input = el('input'), send = el('send');
  const http = ['http:', 'https:'].includes(location.protocol);
  const duty = () => /^\d+$/.test(input.value) && input.valueAsNumber <= 500 ? input.valueAsNumber : null;
  let state = {}, pollTimer, holdTimer, writing = false;

  function render() {
    const badge = !http ? '未启用' : state.online ? '在线' : state.online === false ? '离线' :
      state.configured === false ? '未配置' : '待探测';
    el('badge').textContent = badge;
    el('badge').dataset.level = chip.dataset.level = state.online ? 'ok' : state.online === false ? 'bad' : 'muted';
    chip.lastElementChild.textContent = badge + (state.rtt_ms == null ? '' : ' · ' + state.rtt_ms + ' ms');
    el('request').textContent = duty() ?? '—';
    el('last-duty').textContent = state.last_sent_duty ?? '—';
    el('rtt').textContent = state.rtt_ms ?? '—';
    el('endpoint').textContent = state.configured ? state.host + ':' + state.port : '—';
    slider.disabled = input.disabled = !state.configured || !!holdTimer;
    send.disabled = !state.configured || duty() === null;
    el('zero').disabled = !state.configured;
    el('probe').disabled = !http || !!holdTimer;
    for (const b of el('presets').children) {
      b.disabled = slider.disabled;
      b.setAttribute('aria-pressed', String(Number(b.dataset.duty) === duty()));
    }
    el('msg').textContent = !http ? '请通过 ugv-web 或 serve.sh 打开控制台。' :
      state.configured === false ? '请配置绕线器地址。' : state.online === false ? '通信失败，请核对设备和线盘状态。' : '';
  }

  async function poll(force = false) {
    clearTimeout(pollTimer);
    if (!http || document.hidden) return;
    try {
      if (holdTimer || writing) return;
      const res = await fetch('/api/winch/status' + (force ? '?probe=1' : ''), {cache: 'no-store'});
      const data = await res.json();
      if (!holdTimer && !writing) state = data;
    } catch {
      state.online = false;
    } finally {
      render();
      clearTimeout(pollTimer);
      if (!document.hidden) pollTimer = setTimeout(() => poll(), 2000);
    }
  }

  async function write(value) {
    if (value && writing) return;
    writing = true;
    try {
      const res = await fetch('/api/winch/duty', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({duty: value}), keepalive: value === 0
      });
      const data = await res.json();
      if (!value || holdTimer) state = data;
      if (!res.ok) throw Error();
    } catch {
      state.online = false;
      if (value) stop();
    } finally {
      writing = false;
      render();
    }
  }

  function stop(force = false) {
    if (!holdTimer && !force) return;
    clearInterval(holdTimer);
    holdTimer = null;
    render();
    void write(0);
  }

  function begin() {
    if (send.disabled || holdTimer) return;
    const value = duty();
    if (value === 0) return stop(true);
    holdTimer = setInterval(() => write(value), 200);
    render();
    void write(value);
  }

  for (const [value, desc] of [[0,'回零'],[10,'放线'],[100,'默认'],[130,'中档'],[140,'高档'],[220,'预收'],[300,'强收']]) {
    const b = document.createElement('button'), label = document.createElement('small');
    b.type = 'button'; b.dataset.duty = value; label.textContent = desc; b.append(value, label);
    b.onclick = () => { slider.value = input.value = String(value); render(); };
    el('presets').append(b);
  }
  el('form').onsubmit = e => e.preventDefault();
  el('zero').onclick = () => stop(true);
  el('probe').onclick = () => poll(true);
  slider.oninput = () => { input.value = slider.value; render(); };
  input.oninput = () => { if (duty() !== null) slider.value = input.value; render(); };
  send.onpointerdown = e => {
    if (e.button !== 0 || !e.isPrimary || holdTimer) return;
    e.preventDefault(); send.setPointerCapture(e.pointerId); begin();
  };
  for (const evt of ['pointerup','pointercancel','lostpointercapture','blur']) send.addEventListener(evt, () => stop());
  send.onkeydown = e => {
    if ([' ', 'Enter'].includes(e.key)) { e.preventDefault(); if (!e.repeat) begin(); }
  };
  send.onkeyup = e => { if ([' ', 'Enter'].includes(e.key)) { e.preventDefault(); stop(); } };
  window.addEventListener('blur', () => stop());
  window.addEventListener('pagehide', () => stop());
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) { clearTimeout(pollTimer); stop(); }
    else void poll();
  });
  render();
  void poll();
})();
